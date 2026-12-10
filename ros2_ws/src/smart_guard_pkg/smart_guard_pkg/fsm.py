"""Pure Python finite state machine for the Smart Guard mobile robot.

All decision making, human tracking, search-rotation, vital-sign verification,
and safety calculations run on the PC in this module. Both ESP32 micro-ROS nodes
act strictly as thin sensor/actuator I/O endpoints.
"""

from dataclasses import dataclass
from enum import Enum
import math
from typing import Optional

# Presence constants (matching guard_interfaces/msg/HumanRadarState)
PRESENCE_NONE = 0
PRESENCE_STATIC = 1
PRESENCE_MOVING = 2
PRESENCE_UNKNOWN = 255

# Proximity trend constants (matching guard_interfaces/msg/HumanRadarState)
TREND_MOVING_AWAY = -1
TREND_NONE = 0
TREND_APPROACHING = 1

# Breathing status constants
BREATH_NONE = 0
BREATH_NORMAL = 1
BREATH_RAPID = 2
BREATH_SLOW = 3
BREATH_UNKNOWN = 255

# Bed status constants
BED_OUT = 0
BED_IN = 1
BED_UNKNOWN = 255

# Sleep state constants
SLEEP_NONE = 0
SLEEP_AWAKE = 1
SLEEP_LIGHT = 2
SLEEP_DEEP = 3
SLEEP_UNKNOWN = 255

# Chassis operating modes (matching guard_interfaces/msg/MotorStatus)
MODE_AUTO = 0
MODE_STANDBY = 1


class GuardState(str, Enum):
    """Operational states of the Smart Guard FSM."""

    SEARCH = "SEARCH"
    TARGET_LOCK = "TARGET_LOCK"
    HOLD_DISTANCE = "HOLD_DISTANCE"
    EVADE = "EVADE"
    STATIC_ALERT = "STATIC_ALERT"


@dataclass(frozen=True)
class RadarReading:
    """Normalized R24BBD1 radar payload matching guard_interfaces/HumanRadarState."""

    presence_state: int = PRESENCE_NONE
    proximity_trend: int = TREND_NONE
    heart_rate_bpm: int = 0
    breathing_rate_rpm: int = 0
    breathing_status: int = BREATH_NONE
    body_sign: float = 0.0
    in_out_bed: int = BED_UNKNOWN
    sleep_state: int = SLEEP_UNKNOWN
    sensor_online: bool = True
    valid_frames: int = 0
    crc_errors: int = 0
    uptime_ms: int = 0


@dataclass(frozen=True)
class ChassisStatus:
    """Normalized chassis telemetry matching guard_interfaces/MotorStatus."""

    motors_enabled: bool = True
    estop_active: bool = False
    watchdog_tripped: bool = False
    ir_obstacle: bool = False
    robot_mode: int = MODE_AUTO


@dataclass(frozen=True)
class VelocityCommand:
    """3-DOF planar velocity command mapped to geometry_msgs/Twist (REP-103)."""

    linear_x: float = 0.0
    linear_y: float = 0.0
    angular_z: float = 0.0


@dataclass(frozen=True)
class FsmConfig:
    """Configurable parameters for SmartGuardFSM."""

    # Search / rotation scan behavior when no human is detected
    search_angular_speed: float = 0.55
    search_sweep_period_sec: float = 6.0
    search_default_direction: int = 1  # +1 CCW (left), -1 CW (right)
    ir_avoid_angular_speed: float = 0.80

    # Human following velocity modulation
    follow_min_linear_speed: float = 0.12
    follow_max_linear_speed: float = 0.45
    static_approach_linear_speed: float = 0.18
    follow_oscillation_amplitude: float = 0.25
    follow_oscillation_freq_hz: float = 0.50

    # R24BBD1 body_sign thresholds (0.0 - 100.0) for proximity hold and evade
    proximity_body_sign_threshold: float = 55.0
    evade_body_sign_threshold: float = 80.0
    release_hold_body_sign_threshold: float = 40.0
    evade_linear_speed: float = -0.15

    # Verified human vital-sign bounds (R24BBD1)
    vital_hr_min_bpm: int = 40
    vital_hr_max_bpm: int = 180
    vital_br_min_rpm: int = 6
    vital_br_max_rpm: int = 40

    # Safety & alert timers (seconds)
    static_timeout_sec: float = 10.0
    sensor_watchdog_timeout_sec: float = 1.5
    target_lost_timeout_sec: float = 0.0


@dataclass(frozen=True)
class FsmOutput:
    """Result produced by each FSM evaluation or watchdog tick."""

    state: GuardState
    cmd: VelocityCommand
    watchdog_active: bool = False
    static_elapsed_sec: float = 0.0
    alert_active: bool = False
    search_direction: int = 1
    human_detected: bool = False
    vitals_verified: bool = False
    reason: str = ""


def sanitize_reading(reading: RadarReading) -> RadarReading:
    """Clamp and validate raw R24BBD1 radar sensor fields."""
    valid_presence = (
        PRESENCE_NONE,
        PRESENCE_STATIC,
        PRESENCE_MOVING,
        PRESENCE_UNKNOWN,
    )
    presence = (
        int(reading.presence_state)
        if reading.presence_state in valid_presence
        else PRESENCE_UNKNOWN
    )
    trend = (
        int(reading.proximity_trend)
        if reading.proximity_trend
        in (TREND_MOVING_AWAY, TREND_NONE, TREND_APPROACHING)
        else TREND_NONE
    )
    hr = max(0, min(255, int(reading.heart_rate_bpm)))
    br = max(0, min(255, int(reading.breathing_rate_rpm)))
    b_stat = (
        int(reading.breathing_status)
        if reading.breathing_status
        in (BREATH_NONE, BREATH_NORMAL, BREATH_RAPID, BREATH_SLOW, BREATH_UNKNOWN)
        else BREATH_UNKNOWN
    )
    raw_sign = float(reading.body_sign)
    body_sign = (
        0.0 if (math.isnan(raw_sign) or math.isinf(raw_sign)) else max(0.0, min(100.0, raw_sign))
    )
    bed = (
        int(reading.in_out_bed)
        if reading.in_out_bed in (BED_OUT, BED_IN, BED_UNKNOWN)
        else BED_UNKNOWN
    )
    sleep = (
        int(reading.sleep_state)
        if reading.sleep_state
        in (SLEEP_NONE, SLEEP_AWAKE, SLEEP_LIGHT, SLEEP_DEEP, SLEEP_UNKNOWN)
        else SLEEP_UNKNOWN
    )
    return RadarReading(
        presence_state=presence,
        proximity_trend=trend,
        heart_rate_bpm=hr,
        breathing_rate_rpm=br,
        breathing_status=b_stat,
        body_sign=body_sign,
        in_out_bed=bed,
        sleep_state=sleep,
        sensor_online=bool(reading.sensor_online),
        valid_frames=max(0, int(reading.valid_frames)),
        crc_errors=max(0, int(reading.crc_errors)),
        uptime_ms=max(0, int(reading.uptime_ms)),
    )


def sanitize_chassis(status: ChassisStatus) -> ChassisStatus:
    """Validate chassis/motor status fields."""
    mode = (
        int(status.robot_mode)
        if status.robot_mode in (MODE_AUTO, MODE_STANDBY)
        else MODE_AUTO
    )
    return ChassisStatus(
        motors_enabled=bool(status.motors_enabled),
        estop_active=bool(status.estop_active),
        watchdog_tripped=bool(status.watchdog_tripped),
        ir_obstacle=bool(status.ir_obstacle),
        robot_mode=mode,
    )


def has_verified_vitals(reading: RadarReading, config: FsmConfig) -> bool:
    """Return True when both heart rate and breathing rate are in human physiological bounds."""
    return (
        config.vital_hr_min_bpm <= reading.heart_rate_bpm <= config.vital_hr_max_bpm
        and config.vital_br_min_rpm
        <= reading.breathing_rate_rpm
        <= config.vital_br_max_rpm
    )


class SmartGuardFSM:
    """Deterministic finite state machine for PC-side Smart Guard autonomy."""

    def __init__(self, config: Optional[FsmConfig] = None) -> None:
        self._config = config if config is not None else FsmConfig()
        default_dir = 1 if self._config.search_default_direction >= 0 else -1
        self._state = GuardState.SEARCH
        self._locked_at_close_range = False
        self._static_since: Optional[float] = None
        self._target_lost_since: Optional[float] = None
        self._lock_start_time: Optional[float] = None
        self._search_start_time: Optional[float] = None
        self._last_probable_turn_dir: int = default_dir
        self._current_search_dir: int = default_dir
        self._last_reading_time: Optional[float] = None
        self._last_reading: Optional[RadarReading] = None
        self._chassis = ChassisStatus()
        self._last_output = FsmOutput(
            state=GuardState.SEARCH,
            cmd=VelocityCommand(0.0, 0.0, 0.0),
            watchdog_active=True,
            static_elapsed_sec=0.0,
            alert_active=False,
            search_direction=default_dir,
            human_detected=False,
            vitals_verified=False,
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
    def probable_search_direction(self) -> int:
        """Return the remembered most probable turn direction (+1 CCW, -1 CW)."""
        return self._last_probable_turn_dir

    @property
    def last_reading(self) -> Optional[RadarReading]:
        """Return the most recent sanitized radar reading, if any."""
        return self._last_reading

    @property
    def chassis_status(self) -> ChassisStatus:
        """Return the most recent sanitized chassis status."""
        return self._chassis

    @property
    def last_output(self) -> FsmOutput:
        """Return the latest emitted FSM output."""
        return self._last_output

    def reset(self) -> None:
        """Reset all internal FSM timers and return to initial SEARCH state."""
        default_dir = 1 if self._config.search_default_direction >= 0 else -1
        self._state = GuardState.SEARCH
        self._locked_at_close_range = False
        self._static_since = None
        self._target_lost_since = None
        self._lock_start_time = None
        self._search_start_time = None
        self._last_probable_turn_dir = default_dir
        self._current_search_dir = default_dir
        self._last_reading_time = None
        self._last_reading = None
        self._chassis = ChassisStatus()
        self._last_output = FsmOutput(
            state=GuardState.SEARCH,
            cmd=VelocityCommand(0.0, 0.0, 0.0),
            watchdog_active=True,
            static_elapsed_sec=0.0,
            alert_active=False,
            search_direction=default_dir,
            human_detected=False,
            vitals_verified=False,
            reason="awaiting_sensor_data",
        )

    def update_chassis(self, status: ChassisStatus) -> None:
        """Update latest chassis/motor telemetry (IR obstacle, estop, mode)."""
        self._chassis = sanitize_chassis(status)

    def update(
        self,
        reading: RadarReading,
        now_sec: float,
        chassis: Optional[ChassisStatus] = None,
    ) -> FsmOutput:
        """Ingest a new radar reading (and optional chassis status) at `now_sec`."""
        if chassis is not None:
            self._chassis = sanitize_chassis(chassis)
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
                cmd=VelocityCommand(0.0, 0.0, 0.0),
                watchdog_active=True,
                static_elapsed_sec=self._current_static_elapsed(now_sec),
                alert_active=(self._state == GuardState.STATIC_ALERT),
                search_direction=self._current_search_dir,
                human_detected=False,
                vitals_verified=False,
                reason="sensor_watchdog_timeout",
            )
            return self._last_output

        if (now_sec - self._last_reading_time) > self._config.sensor_watchdog_timeout_sec:
            self._last_output = FsmOutput(
                state=self._state,
                cmd=VelocityCommand(0.0, 0.0, 0.0),
                watchdog_active=True,
                static_elapsed_sec=self._current_static_elapsed(now_sec),
                alert_active=(self._state == GuardState.STATIC_ALERT),
                search_direction=self._current_search_dir,
                human_detected=False,
                vitals_verified=False,
                reason="sensor_watchdog_timeout",
            )
            return self._last_output

        self._last_output = self._evaluate(self._last_reading, now_sec)
        return self._last_output

    def _current_static_elapsed(self, now_sec: float) -> float:
        if self._static_since is None:
            return 0.0
        return max(0.0, now_sec - self._static_since)

    def _compute_search_direction(self, now_sec: float) -> int:
        if self._search_start_time is None:
            self._search_start_time = now_sec
        period = self._config.search_sweep_period_sec
        if period <= 0.0:
            self._current_search_dir = self._last_probable_turn_dir
            return self._current_search_dir
        elapsed = max(0.0, now_sec - self._search_start_time)
        phase_idx = int(elapsed // period)
        self._current_search_dir = (
            self._last_probable_turn_dir
            if (phase_idx % 2 == 0)
            else -self._last_probable_turn_dir
        )
        return self._current_search_dir

    def _search_command(self, now_sec: float, ir_obstacle: bool) -> tuple:
        active_dir = self._compute_search_direction(now_sec)
        if ir_obstacle:
            speed = abs(self._config.ir_avoid_angular_speed)
            return (
                VelocityCommand(0.0, 0.0, active_dir * speed),
                active_dir,
                "search_ir_obstacle_rotate",
            )
        speed = abs(self._config.search_angular_speed)
        reason = "search_rotate_ccw" if active_dir > 0 else "search_rotate_cw"
        return (
            VelocityCommand(0.0, 0.0, active_dir * speed),
            active_dir,
            reason,
        )

    def _compute_follow_velocity(
        self,
        body_sign: float,
        trend: int,
        is_moving: bool,
        now_sec: float,
    ) -> VelocityCommand:
        cfg = self._config
        min_spd = max(0.0, cfg.follow_min_linear_speed)
        max_spd = max(min_spd, cfg.follow_max_linear_speed)

        denom = max(1e-3, cfg.proximity_body_sign_threshold)
        norm = min(1.0, max(0.0, body_sign) / denom)
        base = max_spd - norm * (max_spd - min_spd)

        if trend == TREND_MOVING_AWAY:
            linear_x = min(max_spd, base * 1.25)
        elif trend == TREND_APPROACHING:
            linear_x = max(min_spd, base * 0.65)
        else:
            linear_x = base

        if not is_moving:
            static_cap = max(min_spd, cfg.static_approach_linear_speed)
            linear_x = min(linear_x, static_cap)

        linear_x = max(min_spd, min(max_spd, linear_x))

        if cfg.follow_oscillation_amplitude == 0.0:
            angular_z = 0.0
        else:
            lock_origin = (
                now_sec if self._lock_start_time is None else self._lock_start_time
            )
            elapsed = max(0.0, now_sec - lock_origin)
            angular_z = cfg.follow_oscillation_amplitude * math.sin(
                2.0 * math.pi * cfg.follow_oscillation_freq_hz * elapsed
            )
            if abs(angular_z) >= 0.02:
                self._last_probable_turn_dir = 1 if angular_z > 0.0 else -1

        return VelocityCommand(linear_x=linear_x, linear_y=0.0, angular_z=angular_z)

    def _evaluate(self, reading: RadarReading, now_sec: float) -> FsmOutput:
        cfg = self._config
        vitals_ok = has_verified_vitals(reading, cfg)

        # Safety gate 1: radar offline
        if not reading.sensor_online:
            return FsmOutput(
                state=self._state,
                cmd=VelocityCommand(0.0, 0.0, 0.0),
                watchdog_active=True,
                static_elapsed_sec=self._current_static_elapsed(now_sec),
                alert_active=(self._state == GuardState.STATIC_ALERT),
                search_direction=self._current_search_dir,
                human_detected=False,
                vitals_verified=False,
                reason="radar_sensor_offline",
            )

        # Safety gate 2: chassis E-STOP / STANDBY / disabled
        if (
            self._chassis.estop_active
            or not self._chassis.motors_enabled
            or self._chassis.robot_mode == MODE_STANDBY
        ):
            reason = (
                "chassis_estop_active"
                if self._chassis.estop_active
                else (
                    "chassis_standby_mode"
                    if self._chassis.robot_mode == MODE_STANDBY
                    else "chassis_motors_disabled"
                )
            )
            return FsmOutput(
                state=self._state,
                cmd=VelocityCommand(0.0, 0.0, 0.0),
                watchdog_active=False,
                static_elapsed_sec=self._current_static_elapsed(now_sec),
                alert_active=(self._state == GuardState.STATIC_ALERT),
                search_direction=self._current_search_dir,
                human_detected=(
                    reading.presence_state in (PRESENCE_STATIC, PRESENCE_MOVING)
                    or vitals_ok
                ),
                vitals_verified=vitals_ok,
                reason=reason,
            )

        ir_obstacle = self._chassis.ir_obstacle
        is_moving = reading.presence_state == PRESENCE_MOVING
        is_static = reading.presence_state == PRESENCE_STATIC or (
            not is_moving and vitals_ok
        )
        human_detected = is_moving or is_static

        # ---------------------------------------------------------------------
        # NO HUMAN DETECTED -> SEARCH (rotate in place in probable direction)
        # ---------------------------------------------------------------------
        if not human_detected:
            self._static_since = None
            if self._state != GuardState.SEARCH:
                if cfg.target_lost_timeout_sec > 0.0:
                    if self._target_lost_since is None:
                        self._target_lost_since = now_sec
                    if (now_sec - self._target_lost_since) < cfg.target_lost_timeout_sec:
                        return FsmOutput(
                            state=self._state,
                            cmd=VelocityCommand(0.0, 0.0, 0.0),
                            watchdog_active=False,
                            static_elapsed_sec=0.0,
                            alert_active=(self._state == GuardState.STATIC_ALERT),
                            search_direction=self._last_probable_turn_dir,
                            human_detected=False,
                            vitals_verified=False,
                            reason="target_lost_grace_period",
                        )
                self._state = GuardState.SEARCH
                self._locked_at_close_range = False
                self._lock_start_time = None
                self._target_lost_since = None
                self._search_start_time = now_sec

            cmd, active_dir, reason = self._search_command(now_sec, ir_obstacle)
            return FsmOutput(
                state=self._state,
                cmd=cmd,
                watchdog_active=False,
                static_elapsed_sec=0.0,
                alert_active=False,
                search_direction=active_dir,
                human_detected=False,
                vitals_verified=False,
                reason=reason,
            )

        # ---------------------------------------------------------------------
        # HUMAN DETECTED (moving, static, or verified vital signs)
        # ---------------------------------------------------------------------
        # Remember the search direction that just acquired the human
        if self._state == GuardState.SEARCH:
            self._last_probable_turn_dir = self._current_search_dir
            self._search_start_time = None

        self._target_lost_since = None
        body_sign = reading.body_sign
        trend = reading.proximity_trend

        # Check static timer if human is stationary / vitals-only
        static_elapsed = 0.0
        if is_moving:
            self._static_since = None
        else:
            if self._static_since is None:
                self._static_since = now_sec
            static_elapsed = max(0.0, now_sec - self._static_since)

        # Safety priority: EVADE if IR obstacle or very close approaching human
        too_close = ir_obstacle or (
            body_sign >= cfg.evade_body_sign_threshold and trend == TREND_APPROACHING
        )
        if too_close:
            self._state = GuardState.EVADE
            self._locked_at_close_range = True
            reason = (
                "evade_ir_obstacle" if ir_obstacle else "evade_target_too_close"
            )
            return FsmOutput(
                state=self._state,
                cmd=VelocityCommand(cfg.evade_linear_speed, 0.0, 0.0),
                watchdog_active=False,
                static_elapsed_sec=static_elapsed,
                alert_active=False,
                search_direction=self._last_probable_turn_dir,
                human_detected=True,
                vitals_verified=vitals_ok,
                reason=reason,
            )

        # Stationary human exceeded static alert timeout -> STATIC_ALERT
        if not is_moving and static_elapsed >= cfg.static_timeout_sec:
            self._state = GuardState.STATIC_ALERT
            self._locked_at_close_range = True
            return FsmOutput(
                state=self._state,
                cmd=VelocityCommand(0.0, 0.0, 0.0),
                watchdog_active=False,
                static_elapsed_sec=static_elapsed,
                alert_active=True,
                search_direction=self._last_probable_turn_dir,
                human_detected=True,
                vitals_verified=vitals_ok,
                reason="static_alert_timeout",
            )

        was_holding_or_evading = self._state in (
            GuardState.HOLD_DISTANCE,
            GuardState.EVADE,
        )
        at_proximity = (
            body_sign >= cfg.proximity_body_sign_threshold
            and trend != TREND_MOVING_AWAY
        ) or (
            was_holding_or_evading
            and body_sign >= cfg.release_hold_body_sign_threshold
            and trend != TREND_MOVING_AWAY
        )

        # Hold distance if close, or if human stopped while already locked at close range
        if at_proximity or (not is_moving and self._locked_at_close_range):
            self._state = GuardState.HOLD_DISTANCE
            self._locked_at_close_range = True
            reason = "static_monitoring" if not is_moving else "hold_target_distance"
            return FsmOutput(
                state=self._state,
                cmd=VelocityCommand(0.0, 0.0, 0.0),
                watchdog_active=False,
                static_elapsed_sec=static_elapsed,
                alert_active=False,
                search_direction=self._last_probable_turn_dir,
                human_detected=True,
                vitals_verified=vitals_ok,
                reason=reason,
            )

        # Otherwise drive forward and follow the human!
        if self._state != GuardState.TARGET_LOCK:
            self._lock_start_time = now_sec
        self._state = GuardState.TARGET_LOCK
        self._locked_at_close_range = False
        cmd = self._compute_follow_velocity(body_sign, trend, is_moving, now_sec)
        if is_moving:
            reason = "target_lock_follow"
        elif reading.presence_state == PRESENCE_STATIC:
            reason = "target_lock_follow_static"
        else:
            reason = "target_lock_follow_vitals"
        return FsmOutput(
            state=self._state,
            cmd=cmd,
            watchdog_active=False,
            static_elapsed_sec=static_elapsed,
            alert_active=False,
            search_direction=self._last_probable_turn_dir,
            human_detected=True,
            vitals_verified=vitals_ok,
            reason=reason,
        )
