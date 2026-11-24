"""Pure Python scenario generator and CLI command parser for radar_simulator_node."""

from dataclasses import dataclass
from typing import Callable, List, Tuple

from smart_guard_pkg.fsm import (
    DIR_APPROACHING,
    DIR_MOVING_AWAY,
    DIR_NONE,
    PRESENCE_MOVING,
    PRESENCE_NONE,
    PRESENCE_STATIC,
    RadarReading,
)

SCENARIO_DURATION_SEC = 35.0


@dataclass(frozen=True)
class ScenarioPhase:
    """Deterministic time slice of the scripted simulation scenario."""

    start_sec: float
    end_sec: float
    name: str
    expected_fsm: str
    reading_fn: Callable[[float], RadarReading]


def _approach_ramp(t: float) -> RadarReading:
    progress = max(0.0, min(1.0, (t - 8.0) / 6.0))
    energy = int(round(35 + 35 * progress))
    return RadarReading(
        presence_state=PRESENCE_MOVING,
        movement_energy=energy,
        direction=DIR_APPROACHING,
        ir_obstacle=False,
    )


SCRIPTED_PHASES: List[ScenarioPhase] = [
    ScenarioPhase(
        0.0,
        5.0,
        "patrol_clear",
        "PATROL (forward cruise)",
        lambda _t: RadarReading(PRESENCE_NONE, 0, DIR_NONE, False),
    ),
    ScenarioPhase(
        5.0,
        8.0,
        "ir_obstacle",
        "PATROL (IR obstacle rotation)",
        lambda _t: RadarReading(PRESENCE_NONE, 0, DIR_NONE, True),
    ),
    ScenarioPhase(
        8.0,
        14.0,
        "moving_approach",
        "TARGET_LOCK (approaching human)",
        _approach_ramp,
    ),
    ScenarioPhase(
        14.0,
        16.5,
        "proximity_hold",
        "HOLD_DISTANCE (target within proximity)",
        lambda _t: RadarReading(PRESENCE_MOVING, 80, DIR_APPROACHING, False),
    ),
    ScenarioPhase(
        16.5,
        18.0,
        "too_close_evade",
        "EVADE (target too close)",
        lambda _t: RadarReading(PRESENCE_MOVING, 92, DIR_APPROACHING, False),
    ),
    ScenarioPhase(
        18.0,
        30.0,
        "static_to_alert",
        "HOLD_DISTANCE -> STATIC_ALERT (after 10s static)",
        lambda _t: RadarReading(PRESENCE_STATIC, 3, DIR_NONE, False),
    ),
    ScenarioPhase(
        30.0,
        35.0,
        "return_to_patrol",
        "PATROL (target cleared)",
        lambda _t: RadarReading(PRESENCE_NONE, 0, DIR_NONE, False),
    ),
]


def evaluate_scripted_scenario(
    elapsed_sec: float, loop: bool = False
) -> Tuple[RadarReading, str, str, bool]:
    """Return `(reading, phase_name, expected_fsm, completed)` for `elapsed_sec`."""
    t = max(0.0, float(elapsed_sec))
    if loop:
        t = t % SCENARIO_DURATION_SEC
        completed = False
    else:
        completed = t >= SCENARIO_DURATION_SEC
        if completed:
            return (
                RadarReading(PRESENCE_NONE, 0, DIR_NONE, False),
                "return_to_patrol",
                "PATROL (completed)",
                True,
            )

    for phase in SCRIPTED_PHASES:
        if phase.start_sec <= t < phase.end_sec:
            return (phase.reading_fn(t), phase.name, phase.expected_fsm, completed)

    return (
        RadarReading(PRESENCE_NONE, 0, DIR_NONE, False),
        "return_to_patrol",
        "PATROL",
        completed,
    )


def interactive_help_text() -> str:
    """Return CLI usage instructions for interactive mode."""
    return (
        "Commands: '0' (none) | '1' (static) | '2' (moving) | "
        "'e <0-100>' (energy) | 'd <-1|0|1|away|none|approach>' (direction) | "
        "'ir [0|1]' (toggle/set IR) | 'set <p> <e> <d> <ir>' | "
        "'s' (status) | 'h' (help) | 'q' (quit)"
    )


def _parse_bool_token(token: str) -> bool:
    low = token.lower()
    if low in ("1", "true", "on", "yes"):
        return True
    if low in ("0", "false", "off", "no"):
        return False
    raise ValueError(f"Invalid boolean value: {token}")


def _parse_direction_token(token: str) -> int:
    low = token.lower()
    mapping = {
        "-1": DIR_MOVING_AWAY,
        "away": DIR_MOVING_AWAY,
        "moving_away": DIR_MOVING_AWAY,
        "0": DIR_NONE,
        "none": DIR_NONE,
        "1": DIR_APPROACHING,
        "+1": DIR_APPROACHING,
        "approach": DIR_APPROACHING,
        "approaching": DIR_APPROACHING,
    }
    if low not in mapping:
        raise ValueError(f"Invalid direction: {token}")
    return mapping[low]


def _format_status(reading: RadarReading) -> str:
    return (
        f"presence={reading.presence_state}, energy={reading.movement_energy}, "
        f"direction={reading.direction}, ir_obstacle={reading.ir_obstacle}"
    )


def parse_interactive_command(
    line: str, current: RadarReading
) -> Tuple[RadarReading, str, bool]:
    """Parse one CLI line and return `(new_reading, feedback, should_quit)`."""
    tokens = line.strip().split()
    if not tokens:
        return (current, "", False)

    cmd = tokens[0].lower()

    if cmd in ("q", "quit", "exit"):
        return (current, "Stopping interactive radar simulator.", True)

    if cmd in ("h", "help"):
        return (current, interactive_help_text(), False)

    if cmd in ("s", "status"):
        return (current, f"Current state: {_format_status(current)}", False)

    if cmd == "0" and len(tokens) == 1:
        updated = RadarReading(PRESENCE_NONE, 0, DIR_NONE, current.ir_obstacle)
        return (updated, f"Updated -> {_format_status(updated)}", False)

    if cmd == "1" and len(tokens) == 1:
        energy = current.movement_energy if 1 <= current.movement_energy <= 5 else 3
        updated = RadarReading(PRESENCE_STATIC, energy, DIR_NONE, current.ir_obstacle)
        return (updated, f"Updated -> {_format_status(updated)}", False)

    if cmd == "2" and len(tokens) == 1:
        energy = current.movement_energy if current.movement_energy >= 15 else 45
        updated = RadarReading(
            PRESENCE_MOVING, energy, current.direction, current.ir_obstacle
        )
        return (updated, f"Updated -> {_format_status(updated)}", False)

    if cmd == "e" and len(tokens) == 2:
        try:
            energy = int(tokens[1])
        except ValueError:
            return (current, f"Invalid energy '{tokens[1]}' (expected 0-100).", False)
        if not 0 <= energy <= 100:
            return (current, "Energy must be between 0 and 100.", False)
        updated = RadarReading(
            current.presence_state, energy, current.direction, current.ir_obstacle
        )
        return (updated, f"Updated -> {_format_status(updated)}", False)

    if cmd == "d" and len(tokens) == 2:
        try:
            direction = _parse_direction_token(tokens[1])
        except ValueError as exc:
            return (current, str(exc), False)
        updated = RadarReading(
            current.presence_state, current.movement_energy, direction, current.ir_obstacle
        )
        return (updated, f"Updated -> {_format_status(updated)}", False)

    if cmd == "ir" and len(tokens) in (1, 2):
        try:
            ir_val = (
                (not current.ir_obstacle)
                if len(tokens) == 1
                else _parse_bool_token(tokens[1])
            )
        except ValueError as exc:
            return (current, str(exc), False)
        updated = RadarReading(
            current.presence_state, current.movement_energy, current.direction, ir_val
        )
        return (updated, f"Updated -> {_format_status(updated)}", False)

    if cmd == "set" and len(tokens) == 5:
        try:
            presence = int(tokens[1])
            energy = int(tokens[2])
            direction = _parse_direction_token(tokens[3])
            ir_val = _parse_bool_token(tokens[4])
        except ValueError as exc:
            return (current, f"Invalid 'set' arguments: {exc}", False)
        if presence not in (PRESENCE_NONE, PRESENCE_STATIC, PRESENCE_MOVING):
            return (current, "Presence must be 0, 1, or 2.", False)
        if not 0 <= energy <= 100:
            return (current, "Energy must be between 0 and 100.", False)
        updated = RadarReading(presence, energy, direction, ir_val)
        return (updated, f"Updated -> {_format_status(updated)}", False)

    return (
        current,
        f"Unknown or malformed command '{line.strip()}'. Type 'h' for help.",
        False,
    )
