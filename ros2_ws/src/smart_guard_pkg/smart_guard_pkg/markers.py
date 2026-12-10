"""RViz2 MarkerArray builders for Smart Guard visualization."""

import math
from typing import Optional, Tuple

from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Point
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

from smart_guard_pkg.fsm import (
    ChassisStatus,
    FsmOutput,
    GuardState,
    RadarReading,
    TREND_APPROACHING,
    TREND_MOVING_AWAY,
)


def _trend_label(trend: int) -> str:
    if trend == TREND_APPROACHING:
        return "APPROACH"
    if trend == TREND_MOVING_AWAY:
        return "AWAY"
    return "NONE"


def _make_color(rgba: Tuple[float, float, float, float]) -> ColorRGBA:
    return ColorRGBA(
        r=float(rgba[0]), g=float(rgba[1]), b=float(rgba[2]), a=float(rgba[3])
    )


def _state_rgba(
    output: FsmOutput, chassis: ChassisStatus
) -> Tuple[float, float, float, float]:
    if output.watchdog_active or chassis.estop_active or not chassis.motors_enabled:
        return (0.55, 0.55, 0.55, 0.35)
    if output.state == GuardState.STATIC_ALERT:
        return (0.95, 0.12, 0.12, 0.55)
    if output.state == GuardState.EVADE or (
        output.state == GuardState.SEARCH and chassis.ir_obstacle
    ):
        return (1.0, 0.50, 0.05, 0.45)
    if output.state == GuardState.HOLD_DISTANCE:
        return (0.95, 0.85, 0.10, 0.45)
    if output.state == GuardState.TARGET_LOCK:
        return (0.10, 0.85, 0.30, 0.40)
    return (0.15, 0.65, 0.95, 0.30)


def _init_marker(
    stamp,
    frame_id: str,
    ns: str,
    marker_id: int,
    marker_type: int,
    action: int = Marker.ADD,
) -> Marker:
    marker = Marker()
    marker.header.frame_id = frame_id
    marker.header.stamp = stamp
    marker.ns = ns
    marker.id = marker_id
    marker.type = marker_type
    marker.action = action
    marker.pose.orientation.w = 1.0
    marker.lifetime = Duration(sec=1, nanosec=0)
    return marker


def build_guard_markers(
    output: FsmOutput,
    reading: RadarReading,
    stamp,
    frame_id: str = "base_link",
    radar_range_m: float = 5.0,
    fov_deg: float = 90.0,
    chassis: Optional[ChassisStatus] = None,
) -> MarkerArray:
    """Build RViz2 markers for the radar cone, target, robot body, status, and alert."""
    chassis_state = chassis if chassis is not None else ChassisStatus()
    rgba = _state_rgba(output, chassis_state)
    markers = MarkerArray()

    # 0. Radar FOV cone on XY plane (z = 0.04 m)
    cone = _init_marker(
        stamp, frame_id, "radar_fov", 0, Marker.TRIANGLE_LIST, Marker.ADD
    )
    cone.scale.x = 1.0
    cone.scale.y = 1.0
    cone.scale.z = 1.0
    cone.color = _make_color(rgba)

    segments = 18
    half_fov_rad = math.radians(max(5.0, fov_deg)) * 0.5
    origin = Point(x=0.0, y=0.0, z=0.04)
    for idx in range(segments):
        a0 = -half_fov_rad + (2.0 * half_fov_rad) * (idx / segments)
        a1 = -half_fov_rad + (2.0 * half_fov_rad) * ((idx + 1) / segments)
        p0 = Point(
            x=radar_range_m * math.cos(a0), y=radar_range_m * math.sin(a0), z=0.04
        )
        p1 = Point(
            x=radar_range_m * math.cos(a1), y=radar_range_m * math.sin(a1), z=0.04
        )
        cone.points.extend([origin, p0, p1])
    markers.markers.append(cone)

    # 1. Target indicator sphere along +X axis (distance inversely mapped from body_sign)
    if output.human_detected:
        target = _init_marker(
            stamp, frame_id, "target_indicator", 1, Marker.SPHERE, Marker.ADD
        )
        norm_sign = max(0.0, min(1.0, reading.body_sign / 100.0))
        est_distance = max(0.5, radar_range_m * (1.0 - 0.8 * norm_sign))
        target.pose.position.x = est_distance
        target.pose.position.y = 0.0
        target.pose.position.z = 0.45
        target.scale.x = 0.35
        target.scale.y = 0.35
        target.scale.z = 0.35
        target.color = _make_color((rgba[0], rgba[1], rgba[2], 0.95))
    else:
        target = _init_marker(
            stamp, frame_id, "target_indicator", 1, Marker.SPHERE, Marker.DELETE
        )
    markers.markers.append(target)

    # 2. Robot body chassis reference cube
    body = _init_marker(stamp, frame_id, "robot_body", 2, Marker.CUBE, Marker.ADD)
    body.pose.position.z = 0.08
    body.scale.x = 0.28
    body.scale.y = 0.22
    body.scale.z = 0.12
    body.color = _make_color((0.20, 0.25, 0.35, 0.95))
    markers.markers.append(body)

    # 3. Status overlay text above the robot
    label = _init_marker(
        stamp, frame_id, "status_text", 3, Marker.TEXT_VIEW_FACING, Marker.ADD
    )
    label.pose.position.z = 0.65
    label.scale.z = 0.20
    text_color = (
        (1.0, 0.20, 0.20, 1.0) if output.alert_active else (0.95, 0.95, 0.95, 1.0)
    )
    label.color = _make_color(text_color)
    status_line = f"{output.state.value}"
    if output.alert_active:
        status_line += " [STATIC ALERT!]"
    elif output.watchdog_active:
        status_line += " [WATCHDOG STOP]"
    elif chassis_state.estop_active:
        status_line += " [E-STOP]"
    elif output.state == GuardState.SEARCH:
        dir_txt = "CCW" if output.search_direction > 0 else "CW"
        status_line += f" [{dir_txt}]"
    label.text = (
        f"{status_line}\n"
        f"P={reading.presence_state} S={reading.body_sign:.1f} "
        f"T={_trend_label(reading.proximity_trend)} "
        f"HR={reading.heart_rate_bpm} BR={reading.breathing_rate_rpm} "
        f"IR={int(chassis_state.ir_obstacle)}\n"
        f"v=({output.cmd.linear_x:.2f}, {output.cmd.linear_y:.2f}, {output.cmd.angular_z:.2f})"
    )
    markers.markers.append(label)

    # 4. Red alert beacon above robot when STATIC_ALERT is active
    if output.alert_active:
        beacon = _init_marker(
            stamp, frame_id, "alert_beacon", 4, Marker.SPHERE, Marker.ADD
        )
        beacon.pose.position.z = 1.05
        beacon.scale.x = 0.28
        beacon.scale.y = 0.28
        beacon.scale.z = 0.28
        beacon.color = _make_color((1.0, 0.05, 0.05, 0.95))
    else:
        beacon = _init_marker(
            stamp, frame_id, "alert_beacon", 4, Marker.SPHERE, Marker.DELETE
        )
    markers.markers.append(beacon)

    return markers
