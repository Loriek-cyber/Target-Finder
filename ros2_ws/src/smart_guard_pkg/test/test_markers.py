"""Unit tests for RViz2 MarkerArray generation."""

from builtin_interfaces.msg import Time
from visualization_msgs.msg import Marker

from smart_guard_pkg.fsm import (
    DIR_APPROACHING,
    DIR_NONE,
    FsmOutput,
    GuardState,
    PRESENCE_MOVING,
    PRESENCE_NONE,
    PRESENCE_STATIC,
    RadarReading,
    VelocityCommand,
)
from smart_guard_pkg.markers import build_guard_markers


def test_markers_static_alert_creates_red_cone_and_beacon():
    output = FsmOutput(
        state=GuardState.STATIC_ALERT,
        cmd=VelocityCommand(0.0, 0.0),
        watchdog_active=False,
        static_elapsed_sec=11.0,
        alert_active=True,
        reason="static_alert_timeout",
    )
    reading = RadarReading(PRESENCE_STATIC, 3, DIR_NONE, False)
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


def test_markers_patrol_none_deletes_target_and_beacon():
    output = FsmOutput(
        state=GuardState.PATROL,
        cmd=VelocityCommand(0.2, 0.0),
        watchdog_active=False,
        static_elapsed_sec=0.0,
        alert_active=False,
        reason="patrol_cruising",
    )
    reading = RadarReading(PRESENCE_NONE, 0, DIR_NONE, False)
    arr = build_guard_markers(output, reading, Time(sec=1, nanosec=0))
    by_ns = {m.ns: m for m in arr.markers}

    assert by_ns["target_indicator"].action == Marker.DELETE
    assert by_ns["alert_beacon"].action == Marker.DELETE


def test_markers_target_distance_scales_with_energy():
    output = FsmOutput(
        state=GuardState.TARGET_LOCK,
        cmd=VelocityCommand(0.25, 0.1),
        alert_active=False,
    )
    far_arr = build_guard_markers(
        output, RadarReading(PRESENCE_MOVING, 20, DIR_APPROACHING, False), Time()
    )
    near_arr = build_guard_markers(
        output, RadarReading(PRESENCE_MOVING, 80, DIR_APPROACHING, False), Time()
    )
    far_x = next(m for m in far_arr.markers if m.ns == "target_indicator").pose.position.x
    near_x = next(m for m in near_arr.markers if m.ns == "target_indicator").pose.position.x
    assert near_x < far_x
