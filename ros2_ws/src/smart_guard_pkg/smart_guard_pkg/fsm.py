"""Pure Python finite state machine for the Smart Guard mobile robot."""

from dataclasses import dataclass
from enum import Enum
import math
from typing import Optional

PRESENCE_NONE = 0
PRESENCE_STATIC = 1
PRESENCE_MOVING = 2

DIR_MOVING_AWAY = -1
DIR_NONE = 0
DIR_APPROACHING = 1


class GuardState(str, Enum):
    """Operational states of the Smart Guard FSM."""

    PATROL = "PATROL"
    TARGET_LOCK = "TARGET_LOCK"
    HOLD_DISTANCE = "HOLD_DISTANCE"
    EVADE = "EVADE"
    STATIC_ALERT = "STATIC_ALERT"


@dataclass(frozen=True)
class RadarReading:
    """Normalized sensor payload matching guard_interfaces/HumanRadarState."""

    presence_state: int = PRESENCE_NONE
    movement_energy: int = 0
    direction: int = DIR_NONE
    ir_obstacle: bool = False


@dataclass(frozen=True)
class VelocityCommand:
    """2D planar velocity command mapped to geometry_msgs/Twist."""

    linear_x: float = 0.0
    angular_z: float = 0.0


@dataclass(frozen=True)
class FsmConfig:
    """Configurable parameters for SmartGuardFSM."""

    patrol_linear_speed: float = 0.20
    ir_avoid_angular_speed: float = 0.80
    follow_min_linear_speed: float = 0.12
    follow_max_linear_speed: float = 0.45
    follow_oscillation_amplitude: float = 0.25
    follow_oscillation_freq_hz: float = 0.50
    proximity_energy_threshold: int = 75
    evade_energy_threshold: int = 88
    release_hold_energy_threshold: int = 60
    evade_linear_speed: float = -0.15
    static_timeout_sec: float = 10.0
    sensor_watchdog_timeout_sec: float = 1.0
    target_lost_timeout_sec: float = 0.0


@dataclass(frozen=True)
class FsmOutput:
    """Result produced by each FSM evaluation or watchdog tick."""

    state: GuardState
    cmd: VelocityCommand
    watchdog_active: bool = False
    static_elapsed_sec: float = 0.0
    alert_active: bool = False
    reason: str = ""


def sanitize_reading(reading: RadarReading) -> RadarReading:
    """Clamp and validate raw radar/IR sensor fields."""
    presence = (
        int(reading.presence_state)
        if reading.presence_state in (PRESENCE_NONE, PRESENCE_STATIC, PRESENCE_MOVING)
        else PRESENCE_NONE
    )
    energy = max(0, min(100, int(reading.movement_energy)))
    direction = (
        int(reading.direction)
        if reading.direction in (DIR_MOVING_AWAY, DIR_NONE, DIR_APPROACHING)
        else DIR_NONE
    )
    return RadarReading(
        presence_state=presence,
        movement_energy=energy,
        direction=direction,
        ir_obstacle=bool(reading.ir_obstacle),
    )


class SmartGuardFSM:
    """Deterministic finite state machine for Smart Guard behavior."""

    def __init__(self, config: Optional[FsmConfig] = None) -> None:
        self._config = config if config is not None else FsmConfig()
        self._state = GuardState.PATROL
        self._had_moving_target = False
        self._static_since: Optional[float] = None
        self._target_lost_since: Optional[float] = None
        self._lock_start_time: Optional[float] = None
        self._last_reading_time: Optional[float] = None
        self._last_reading: Optional[RadarReading] = None
        self._last_output = FsmOutput(
            state=GuardState.PATROL,
            cmd=VelocityCommand(0.0, 0.0),
            watchdog_active=True,
            static_elapsed_sec=0.0,
            alert_active=False,
            reason="awaiting_sensor_data",
        )

    @property
    def config(self) -> FsmConfig:
        """Return active immutable FSM configuration."""
        return self._config

    @config.setter
    def config(self, new_config: FsmConfig) -> None:
        """Update FSM configuration dynamically."""
        self._config = new_config

    @property
    def state(self) -> GuardState:
        """Return the current FSM state."""
        return self._state

    @property
    def last_reading(self) -> Optional[RadarReading]:
        """Return the most recent sanitized reading, if any."""
        return self._last_reading

    @property
    def last_output(self) -> FsmOutput:
        """Return the latest emitted FSM output."""
        return self._last_output

    def reset(self) -> None:
        """Reset all internal FSM timers and return to initial PATROL state."""
        self._state = GuardState.PATROL
        self._had_moving_target = False
        self._static_since = None
        self._target_lost_since = None
        self._lock_start_time = None
        self._last_reading_time = None
        self._last_reading = None
        self._last_output = FsmOutput(
            state=GuardState.PATROL,
            cmd=VelocityCommand(0.0, 0.0),
            watchdog_active=True,
            static_elapsed_sec=0.0,
            alert_active=False,
            reason="awaiting_sensor_data",
        )

    def update(self, reading: RadarReading, now_sec: float) -> FsmOutput:
        """Ingest a new sensor reading at timestamp `now_sec` and update state."""
        sanitized = sanitize_reading(reading)
        self._last_reading_time = now_sec
        self._last_reading = sanitized
        self._last_output = self._evaluate(sanitized, now_sec)
        return self._last_output

    def tick(self, now_sec: float) -> FsmOutput:
        """Evaluate periodic timers and sensor watchdog without refreshing sample time."""
        if self._last_reading_time is None or self._last_reading is None:
            self._last_output = FsmOutput(
                state=self._state,
                cmd=VelocityCommand(0.0, 0.0),
                watchdog_active=True,
                static_elapsed_sec=self._current_static_elapsed(now_sec),
                alert_active=(self._state == GuardState.STATIC_ALERT),
                reason="sensor_watchdog_timeout",
            )
            return self._last_output

        if (now_sec - self._last_reading_time) > self._config.sensor_watchdog_timeout_sec:
            self._last_output = FsmOutput(
                state=self._state,
                cmd=VelocityCommand(0.0, 0.0),
                watchdog_active=True,
                static_elapsed_sec=self._current_static_elapsed(now_sec),
                alert_active=(self._state == GuardState.STATIC_ALERT),
                reason="sensor_watchdog_timeout",
            )
            return self._last_output

        self._last_output = self._evaluate(self._last_reading, now_sec)
        return self._last_output

    def _current_static_elapsed(self, now_sec: float) -> float:
        if self._static_since is None:
            return 0.0
        return max(0.0, now_sec - self._static_since)

    def _patrol_command(self, ir_obstacle: bool) -> VelocityCommand:
        if ir_obstacle:
            return VelocityCommand(0.0, self._config.ir_avoid_angular_speed)
        return VelocityCommand(self._config.patrol_linear_speed, 0.0)

    def _compute_follow_velocity(
        self, energy: int, direction: int, now_sec: float
    ) -> VelocityCommand:
        cfg = self._config
        min_spd = max(0.0, cfg.follow_min_linear_speed)
        max_spd = max(min_spd, cfg.follow_max_linear_speed)

        denom = max(1, cfg.proximity_energy_threshold)
        norm = min(1.0, energy / denom)
        base = max_spd - norm * (max_spd - min_spd)

        if direction == DIR_MOVING_AWAY:
            linear_x = min(max_spd, base * 1.2)
        elif direction == DIR_APPROACHING:
            linear_x = max(min_spd, base * 0.65)
        else:
            linear_x = base
        linear_x = max(min_spd, min(max_spd, linear_x))

        if cfg.follow_oscillation_amplitude == 0.0:
            angular_z = 0.0
        else:
            lock_origin = now_sec if self._lock_start_time is None else self._lock_start_time
            elapsed = max(0.0, now_sec - lock_origin)
            angular_z = cfg.follow_oscillation_amplitude * math.sin(
                2.0 * math.pi * cfg.follow_oscillation_freq_hz * elapsed
            )
        return VelocityCommand(linear_x=linear_x, angular_z=angular_z)

    def _evaluate(self, reading: RadarReading, now_sec: float) -> FsmOutput:
        cfg = self._config

        if reading.presence_state == PRESENCE_NONE:
            self._static_since = None
            if self._state != GuardState.PATROL:
                if cfg.target_lost_timeout_sec > 0.0:
                    if self._target_lost_since is None:
                        self._target_lost_since = now_sec
                    if (now_sec - self._target_lost_since) < cfg.target_lost_timeout_sec:
                        return FsmOutput(
                            state=self._state,
                            cmd=VelocityCommand(0.0, 0.0),
                            watchdog_active=False,
                            static_elapsed_sec=0.0,
                            alert_active=(self._state == GuardState.STATIC_ALERT),
                            reason="target_lost_grace_period",
                        )
                self._state = GuardState.PATROL
                self._had_moving_target = False
                self._lock_start_time = None
                self._target_lost_since = None

            cmd = self._patrol_command(reading.ir_obstacle)
            reason = "ir_obstacle_avoidance" if reading.ir_obstacle else "patrol_cruising"
            return FsmOutput(
                state=self._state,
                cmd=cmd,
                watchdog_active=False,
                static_elapsed_sec=0.0,
                alert_active=False,
                reason=reason,
            )

        if reading.presence_state == PRESENCE_MOVING:
            self._static_since = None
            self._target_lost_since = None
            self._had_moving_target = True

            energy = reading.movement_energy
            direction = reading.direction
            too_close = reading.ir_obstacle or (
                energy >= cfg.evade_energy_threshold and direction == DIR_APPROACHING
            )
            was_holding_or_evading = self._state in (
                GuardState.HOLD_DISTANCE,
                GuardState.EVADE,
            )
            at_proximity = (
                energy >= cfg.proximity_energy_threshold and direction != DIR_MOVING_AWAY
            ) or (
                was_holding_or_evading
                and energy >= cfg.release_hold_energy_threshold
                and direction != DIR_MOVING_AWAY
            )

            if too_close:
                self._state = GuardState.EVADE
                reason = (
                    "evade_ir_obstacle"
                    if reading.ir_obstacle
                    else "evade_target_too_close"
                )
                return FsmOutput(
                    state=self._state,
                    cmd=VelocityCommand(cfg.evade_linear_speed, 0.0),
                    watchdog_active=False,
                    static_elapsed_sec=0.0,
                    alert_active=False,
                    reason=reason,
                )

            if at_proximity:
                self._state = GuardState.HOLD_DISTANCE
                return FsmOutput(
                    state=self._state,
                    cmd=VelocityCommand(0.0, 0.0),
                    watchdog_active=False,
                    static_elapsed_sec=0.0,
                    alert_active=False,
                    reason="hold_target_distance",
                )

            if self._state != GuardState.TARGET_LOCK:
                self._lock_start_time = now_sec
            self._state = GuardState.TARGET_LOCK
            cmd = self._compute_follow_velocity(energy, direction, now_sec)
            return FsmOutput(
                state=self._state,
                cmd=cmd,
                watchdog_active=False,
                static_elapsed_sec=0.0,
                alert_active=False,
                reason="target_lock_follow",
            )

        # PRESENCE_STATIC
        self._target_lost_since = None
        if self._had_moving_target:
            if self._static_since is None:
                self._static_since = now_sec
            elapsed = max(0.0, now_sec - self._static_since)
            if elapsed >= cfg.static_timeout_sec:
                self._state = GuardState.STATIC_ALERT
                return FsmOutput(
                    state=self._state,
                    cmd=VelocityCommand(0.0, 0.0),
                    watchdog_active=False,
                    static_elapsed_sec=elapsed,
                    alert_active=True,
                    reason="static_alert_timeout",
                )
            self._state = GuardState.HOLD_DISTANCE
            return FsmOutput(
                state=self._state,
                cmd=VelocityCommand(0.0, 0.0),
                watchdog_active=False,
                static_elapsed_sec=elapsed,
                alert_active=False,
                reason="static_monitoring",
            )

        self._state = GuardState.PATROL
        return FsmOutput(
            state=self._state,
            cmd=self._patrol_command(reading.ir_obstacle),
            watchdog_active=False,
            static_elapsed_sec=0.0,
            alert_active=False,
            reason="patrol_static_ignored_without_lock",
        )
