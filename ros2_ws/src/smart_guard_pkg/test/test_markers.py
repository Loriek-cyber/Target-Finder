"""Unit tests for RViz2 MarkerArray generation."""

from builtin_interfaces.msg import Time
from visualization_msgs.msg import Marker

from smart_guard_pkg.fsm import (
    ChassisStatus,
    FsmOutput,
    GuardState,
    PRESENCE_MOVING,
    PRESENCE_NONE,
    PRESENCE_STATIC,
    RadarReading,
    TREND_APPROACHING,
    TREND_NONE,
    VelocityCommand,
)
from smart_guard_pkg.markers import build_guard_markers


def test_markers_static_alert_creates_red_cone_and_beacon():
    output = FsmOutput(
        state=GuardState.STATIC_ALERT,
        cmd=VelocityCommand(0.0, 0.0, 0.0),
        watchdog_active=False,
        static_elapsed_sec=11.0,
        alert_active=True,
        human_detected=True,
        vitals_verified=True,
        reason="static_alert_timeout",
    )
    reading = RadarReading(
        presence_state=PRESENCE_STATIC,
        proximity_trend=TREND_NONE,
        heart_rate_bpm=68,
        breathing_rate_rpm=14,
        body_sign=1.5,
    )
    arr = build_guard_markers(output, reading, Time(sec=10, nanosec=0))

    by_ns = {m.ns: m for m in arr.markers}
    assert set(by_ns.keys()) == {
        "radar_fov",
        "target_indicator",
        "robot_body",
        "status_text",
        "alert_beacon",
    }

    cone = by_ns["radar_fov"]
    assert cone.type == Marker.TRIANGLE_LIST
    assert cone.action == Marker.ADD
    assert len(cone.points) == 18 * 3
    assert all(p.x >= 0.0 for p in cone.points)
    assert cone.color.r > 0.8 and cone.color.g < 0.2

    beacon = by_ns["alert_beacon"]
    assert beacon.action == Marker.ADD
    assert beacon.color.r > 0.8

    target = by_ns["target_indicator"]
    assert target.action == Marker.ADD
    assert "STATIC ALERT" in by_ns["status_text"].text
    assert "HR=68" in by_ns["status_text"].text


def test_markers_search_none_deletes_target_and_beacon():
    output = FsmOutput(
        state=GuardState.SEARCH,
        cmd=VelocityCommand(0.0, 0.0, 0.55),
        watchdog_active=False,
        static_elapsed_sec=0.0,
        alert_active=False,
        search_direction=1,
        human_detected=False,
        reason="search_rotate_ccw",
    )
    reading = RadarReading(presence_state=PRESENCE_NONE)
    arr = build_guard_markers(
        output, reading, Time(sec=1, nanosec=0), chassis=ChassisStatus(ir_obstacle=False)
    )
    by_ns = {m.ns: m for m in arr.markers}

    assert by_ns["target_indicator"].action == Marker.DELETE
    assert by_ns["alert_beacon"].action == Marker.DELETE
    assert "SEARCH [CCW]" in by_ns["status_text"].text


def test_markers_target_distance_scales_with_body_sign():
    output = FsmOutput(
        state=GuardState.TARGET_LOCK,
        cmd=VelocityCommand(0.25, 0.0, 0.1),
        alert_active=False,
        human_detected=True,
    )
    far_arr = build_guard_markers(
        output,
        RadarReading(
            presence_state=PRESENCE_MOVING,
            body_sign=15.0,
            proximity_trend=TREND_APPROACHING,
        ),
        Time(),
    )
    near_arr = build_guard_markers(
        output,
        RadarReading(
            presence_state=PRESENCE_MOVING,
            body_sign=75.0,
            proximity_trend=TREND_APPROACHING,
        ),
        Time(),
    )
    far_x = next(
        m for m in far_arr.markers if m.ns == "target_indicator"
    ).pose.position.x
    near_x = next(
        m for m in near_arr.markers if m.ns == "target_indicator"
    ).pose.position.x
    assert near_x < far_x
