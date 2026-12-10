"""Pure Python scenario generator and CLI command parser for radar_simulator_node."""

from dataclasses import dataclass, replace
from typing import Callable, List, Tuple

from smart_guard_pkg.fsm import (
    BREATH_NONE,
    BREATH_NORMAL,
    ChassisStatus,
    PRESENCE_MOVING,
    PRESENCE_NONE,
    PRESENCE_STATIC,
    RadarReading,
    TREND_APPROACHING,
    TREND_MOVING_AWAY,
    TREND_NONE,
)

SCENARIO_DURATION_SEC = 35.0


@dataclass(frozen=True)
class SimSample:
    """Combined simulated radar + chassis sample."""

    radar: RadarReading = RadarReading()
    chassis: ChassisStatus = ChassisStatus()


@dataclass(frozen=True)
class ScenarioPhase:
    """Deterministic time slice of the scripted simulation scenario."""

    start_sec: float
    end_sec: float
    name: str
    expected_fsm: str
    sample_fn: Callable[[float], SimSample]


def _approach_ramp(t: float) -> SimSample:
    progress = max(0.0, min(1.0, (t - 8.0) / 6.0))
    body_sign = round(15.0 + 33.0 * progress, 2)
    return SimSample(
        radar=RadarReading(
            presence_state=PRESENCE_MOVING,
            proximity_trend=TREND_APPROACHING,
            heart_rate_bpm=76,
            breathing_rate_rpm=16,
            breathing_status=BREATH_NORMAL,
            body_sign=body_sign,
            sensor_online=True,
        ),
        chassis=ChassisStatus(ir_obstacle=False),
    )


SCRIPTED_PHASES: List[ScenarioPhase] = [
    ScenarioPhase(
        0.0,
        5.0,
        "search_scan",
        "SEARCH (rotating in place to scan)",
        lambda _t: SimSample(
            radar=RadarReading(
                presence_state=PRESENCE_NONE,
                proximity_trend=TREND_NONE,
                heart_rate_bpm=0,
                breathing_rate_rpm=0,
                breathing_status=BREATH_NONE,
                body_sign=0.0,
                sensor_online=True,
            ),
            chassis=ChassisStatus(ir_obstacle=False),
        ),
    ),
    ScenarioPhase(
        5.0,
        8.0,
        "ir_obstacle",
        "SEARCH (IR obstacle rotate)",
        lambda _t: SimSample(
            radar=RadarReading(
                presence_state=PRESENCE_NONE,
                proximity_trend=TREND_NONE,
                heart_rate_bpm=0,
                breathing_rate_rpm=0,
                breathing_status=BREATH_NONE,
                body_sign=0.0,
                sensor_online=True,
            ),
            chassis=ChassisStatus(ir_obstacle=True),
        ),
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
        lambda _t: SimSample(
            radar=RadarReading(
                presence_state=PRESENCE_MOVING,
                proximity_trend=TREND_APPROACHING,
                heart_rate_bpm=78,
                breathing_rate_rpm=17,
                breathing_status=BREATH_NORMAL,
                body_sign=62.0,
                sensor_online=True,
            ),
            chassis=ChassisStatus(ir_obstacle=False),
        ),
    ),
    ScenarioPhase(
        16.5,
        18.0,
        "too_close_evade",
        "EVADE (target too close)",
        lambda _t: SimSample(
            radar=RadarReading(
                presence_state=PRESENCE_MOVING,
                proximity_trend=TREND_APPROACHING,
                heart_rate_bpm=82,
                breathing_rate_rpm=18,
                breathing_status=BREATH_NORMAL,
                body_sign=88.0,
                sensor_online=True,
            ),
            chassis=ChassisStatus(ir_obstacle=False),
        ),
    ),
    ScenarioPhase(
        18.0,
        30.0,
        "static_to_alert",
        "HOLD_DISTANCE -> STATIC_ALERT (after 10s static)",
        lambda _t: SimSample(
            radar=RadarReading(
                presence_state=PRESENCE_STATIC,
                proximity_trend=TREND_NONE,
                heart_rate_bpm=68,
                breathing_rate_rpm=14,
                breathing_status=BREATH_NORMAL,
                body_sign=1.5,
                sensor_online=True,
            ),
            chassis=ChassisStatus(ir_obstacle=False),
        ),
    ),
    ScenarioPhase(
        30.0,
        35.0,
        "return_to_search",
        "SEARCH (target cleared, rotating in probable direction)",
        lambda _t: SimSample(
            radar=RadarReading(
                presence_state=PRESENCE_NONE,
                proximity_trend=TREND_NONE,
                heart_rate_bpm=0,
                breathing_rate_rpm=0,
                breathing_status=BREATH_NONE,
                body_sign=0.0,
                sensor_online=True,
            ),
            chassis=ChassisStatus(ir_obstacle=False),
        ),
    ),
]


def evaluate_scripted_scenario(
    elapsed_sec: float, loop: bool = False
) -> Tuple[SimSample, str, str, bool]:
    """Return `(sample, phase_name, expected_fsm, completed)` for `elapsed_sec`."""
    t = max(0.0, float(elapsed_sec))
    if loop:
        t = t % SCENARIO_DURATION_SEC
        completed = False
    else:
        completed = t >= SCENARIO_DURATION_SEC
        if completed:
            return (
                SimSample(
                    radar=RadarReading(presence_state=PRESENCE_NONE, sensor_online=True),
                    chassis=ChassisStatus(ir_obstacle=False),
                ),
                "return_to_search",
                "SEARCH (completed)",
                True,
            )

    for phase in SCRIPTED_PHASES:
        if phase.start_sec <= t < phase.end_sec:
            return (phase.sample_fn(t), phase.name, phase.expected_fsm, completed)

    return (
        SimSample(
            radar=RadarReading(presence_state=PRESENCE_NONE, sensor_online=True),
            chassis=ChassisStatus(ir_obstacle=False),
        ),
        "return_to_search",
        "SEARCH",
        completed,
    )


def interactive_help_text() -> str:
    """Return CLI usage instructions for interactive mode."""
    return (
        "Commands: '0' (none) | '1' (static) | '2' (moving) | "
        "'b <0-100>' (body_sign) | 'd <-1|0|1|away|none|approach>' (proximity_trend) | "
        "'hr <0-220>' (heart_rate) | 'br <0-60>' (breathing_rate) | "
        "'ir [0|1]' (toggle/set IR) | 'online [0|1]' (radar online) | "
        "'set <p> <body_sign> <trend> <hr> <br> <ir>' | 's' (status) | 'h' (help) | 'q' (quit)"
    )


def _parse_bool_token(token: str) -> bool:
    low = token.lower()
    if low in ("1", "true", "on", "yes"):
        return True
    if low in ("0", "false", "off", "no"):
        return False
    raise ValueError(f"Invalid boolean value: {token}")


def _parse_trend_token(token: str) -> int:
    low = token.lower()
    mapping = {
        "-1": TREND_MOVING_AWAY,
        "away": TREND_MOVING_AWAY,
        "moving_away": TREND_MOVING_AWAY,
        "0": TREND_NONE,
        "none": TREND_NONE,
        "1": TREND_APPROACHING,
        "+1": TREND_APPROACHING,
        "approach": TREND_APPROACHING,
        "approaching": TREND_APPROACHING,
    }
    if low not in mapping:
        raise ValueError(f"Invalid proximity trend: {token}")
    return mapping[low]


def _format_status(sample: SimSample) -> str:
    r = sample.radar
    c = sample.chassis
    return (
        f"presence={r.presence_state}, body_sign={r.body_sign:.1f}, "
        f"trend={r.proximity_trend}, hr={r.heart_rate_bpm}, "
        f"br={r.breathing_rate_rpm}, online={r.sensor_online}, "
        f"ir_obstacle={c.ir_obstacle}"
    )


def parse_interactive_command(
    line: str, current: SimSample
) -> Tuple[SimSample, str, bool]:
    """Parse one CLI line and return `(new_sample, feedback, should_quit)`."""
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
        updated = SimSample(
            radar=replace(
                current.radar,
                presence_state=PRESENCE_NONE,
                proximity_trend=TREND_NONE,
                heart_rate_bpm=0,
                breathing_rate_rpm=0,
                breathing_status=BREATH_NONE,
                body_sign=0.0,
            ),
            chassis=current.chassis,
        )
        return (updated, f"Updated -> {_format_status(updated)}", False)

    if cmd == "1" and len(tokens) == 1:
        sign = current.radar.body_sign if 0.5 <= current.radar.body_sign <= 5.0 else 1.5
        hr = current.radar.heart_rate_bpm if current.radar.heart_rate_bpm > 0 else 72
        br = current.radar.breathing_rate_rpm if current.radar.breathing_rate_rpm > 0 else 15
        updated = SimSample(
            radar=replace(
                current.radar,
                presence_state=PRESENCE_STATIC,
                proximity_trend=TREND_NONE,
                heart_rate_bpm=hr,
                breathing_rate_rpm=br,
                breathing_status=BREATH_NORMAL,
                body_sign=sign,
            ),
            chassis=current.chassis,
        )
        return (updated, f"Updated -> {_format_status(updated)}", False)

    if cmd == "2" and len(tokens) == 1:
        sign = current.radar.body_sign if current.radar.body_sign >= 10.0 else 25.0
        hr = current.radar.heart_rate_bpm if current.radar.heart_rate_bpm > 0 else 78
        br = current.radar.breathing_rate_rpm if current.radar.breathing_rate_rpm > 0 else 16
        updated = SimSample(
            radar=replace(
                current.radar,
                presence_state=PRESENCE_MOVING,
                heart_rate_bpm=hr,
                breathing_rate_rpm=br,
                breathing_status=BREATH_NORMAL,
                body_sign=sign,
            ),
            chassis=current.chassis,
        )
        return (updated, f"Updated -> {_format_status(updated)}", False)

    if cmd in ("b", "e") and len(tokens) == 2:
        try:
            sign = float(tokens[1])
        except ValueError:
            return (current, f"Invalid body_sign '{tokens[1]}' (expected 0-100).", False)
        if not 0.0 <= sign <= 100.0:
            return (current, "body_sign must be between 0 and 100.", False)
        updated = SimSample(
            radar=replace(current.radar, body_sign=sign),
            chassis=current.chassis,
        )
        return (updated, f"Updated -> {_format_status(updated)}", False)

    if cmd == "d" and len(tokens) == 2:
        try:
            trend = _parse_trend_token(tokens[1])
        except ValueError as exc:
            return (current, str(exc), False)
        updated = SimSample(
            radar=replace(current.radar, proximity_trend=trend),
            chassis=current.chassis,
        )
        return (updated, f"Updated -> {_format_status(updated)}", False)

    if cmd == "hr" and len(tokens) == 2:
        try:
            hr = int(tokens[1])
        except ValueError:
            return (current, f"Invalid heart_rate '{tokens[1]}' (expected 0-220).", False)
        if not 0 <= hr <= 220:
            return (current, "Heart rate must be between 0 and 220 bpm.", False)
        updated = SimSample(
            radar=replace(current.radar, heart_rate_bpm=hr),
            chassis=current.chassis,
        )
        return (updated, f"Updated -> {_format_status(updated)}", False)

    if cmd == "br" and len(tokens) == 2:
        try:
            br = int(tokens[1])
        except ValueError:
            return (current, f"Invalid breathing_rate '{tokens[1]}' (expected 0-60).", False)
        if not 0 <= br <= 60:
            return (current, "Breathing rate must be between 0 and 60 rpm.", False)
        updated = SimSample(
            radar=replace(current.radar, breathing_rate_rpm=br),
            chassis=current.chassis,
        )
        return (updated, f"Updated -> {_format_status(updated)}", False)

    if cmd == "ir" and len(tokens) in (1, 2):
        try:
            ir_val = (
                (not current.chassis.ir_obstacle)
                if len(tokens) == 1
                else _parse_bool_token(tokens[1])
            )
        except ValueError as exc:
            return (current, str(exc), False)
        updated = SimSample(
            radar=current.radar,
            chassis=replace(current.chassis, ir_obstacle=ir_val),
        )
        return (updated, f"Updated -> {_format_status(updated)}", False)

    if cmd == "online" and len(tokens) in (1, 2):
        try:
            online_val = (
                (not current.radar.sensor_online)
                if len(tokens) == 1
                else _parse_bool_token(tokens[1])
            )
        except ValueError as exc:
            return (current, str(exc), False)
        updated = SimSample(
            radar=replace(current.radar, sensor_online=online_val),
            chassis=current.chassis,
        )
        return (updated, f"Updated -> {_format_status(updated)}", False)

    if cmd == "set" and len(tokens) == 7:
        try:
            presence = int(tokens[1])
            sign = float(tokens[2])
            trend = _parse_trend_token(tokens[3])
            hr = int(tokens[4])
            br = int(tokens[5])
            ir_val = _parse_bool_token(tokens[6])
        except ValueError as exc:
            return (current, f"Invalid 'set' arguments: {exc}", False)
        if presence not in (PRESENCE_NONE, PRESENCE_STATIC, PRESENCE_MOVING):
            return (current, "Presence must be 0, 1, or 2.", False)
        if not 0.0 <= sign <= 100.0:
            return (current, "body_sign must be between 0 and 100.", False)
        if not 0 <= hr <= 220 or not 0 <= br <= 60:
            return (current, "HR must be 0-220 and BR must be 0-60.", False)
        updated = SimSample(
            radar=replace(
                current.radar,
                presence_state=presence,
                proximity_trend=trend,
                heart_rate_bpm=hr,
                breathing_rate_rpm=br,
                breathing_status=BREATH_NORMAL if br > 0 else BREATH_NONE,
                body_sign=sign,
            ),
            chassis=replace(current.chassis, ir_obstacle=ir_val),
        )
        return (updated, f"Updated -> {_format_status(updated)}", False)

    return (
        current,
        f"Unknown or malformed command '{line.strip()}'. Type 'h' for help.",
        False,
    )
