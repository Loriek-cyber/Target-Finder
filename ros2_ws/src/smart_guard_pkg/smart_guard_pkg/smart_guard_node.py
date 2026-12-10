"""ROS 2 PC-side node wrapping SmartGuardFSM, /cmd_vel control, RViz2 markers, and ESP32 services."""

from typing import Optional

from geometry_msgs.msg import Twist
from guard_interfaces.msg import HumanRadarState, MotorStatus
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
from visualization_msgs.msg import MarkerArray

from smart_guard_pkg.fsm import (
    ChassisStatus,
    FsmConfig,
    FsmOutput,
    GuardState,
    RadarReading,
    SmartGuardFSM,
)
from smart_guard_pkg.markers import build_guard_markers


class SmartGuardNode(Node):
    """Main Smart Guard ROS 2 decision, telemetry, visualization, and service-orchestration node."""

    def __init__(self) -> None:
        super().__init__("smart_guard_node")

        config = self._load_fsm_config()
        self._control_rate_hz = max(
            1.0, float(self.declare_parameter("control_rate_hz", 10.0).value)
        )
        self._frame_id = str(self.declare_parameter("frame_id", "base_link").value)
        self._radar_range_m = float(self.declare_parameter("radar_range_m", 5.0).value)
        self._radar_fov_deg = float(self.declare_parameter("radar_fov_deg", 90.0).value)

        self._fsm = SmartGuardFSM(config)
        self._last_logged_state: Optional[GuardState] = None
        self._last_logged_reason = ""
        self._motor_status_received = False

        # Publishers (default RELIABLE / VOLATILE QoS matching micro-ROS)
        self._cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self._state_pub = self.create_publisher(String, "/guard/fsm_state", 10)
        self._marker_pub = self.create_publisher(MarkerArray, "/guard/markers", 10)

        # Subscriptions from ESP32 #2 (sensor) and ESP32 #1 (motor)
        self._radar_sub = self.create_subscription(
            HumanRadarState,
            "/mmwave/state",
            self._on_radar_state,
            10,
        )
        self._motor_sub = self.create_subscription(
            MotorStatus,
            "/motor/status",
            self._on_motor_status,
            10,
        )

        # Service clients for ESP32 #1 (motor) and ESP32 #2 (sensor) micro-ROS services
        self._motor_estop_client = self.create_client(Trigger, "/motor/emergency_stop")
        self._motor_enable_client = self.create_client(SetBool, "/motor/set_enabled")
        self._sensor_status_client = self.create_client(Trigger, "/sensor/get_status")
        self._sensor_reset_client = self.create_client(Trigger, "/sensor/reset_stats")

        # PC-side orchestration services (non-blocking forwarding + local FSM safety sync)
        self._guard_estop_srv = self.create_service(
            Trigger, "/guard/emergency_stop", self._handle_guard_estop
        )
        self._guard_enable_srv = self.create_service(
            SetBool, "/guard/set_motors_enabled", self._handle_guard_set_enabled
        )
        self._guard_sensor_status_srv = self.create_service(
            Trigger, "/guard/get_sensor_status", self._handle_guard_sensor_status
        )
        self._guard_sensor_reset_srv = self.create_service(
            Trigger, "/guard/reset_sensor", self._handle_guard_sensor_reset
        )

        self._timer = self.create_timer(
            1.0 / self._control_rate_hz, self._on_control_timer
        )

        self.get_logger().info(
            "smart_guard_node started (rate=%.1f Hz, search_wz=%.2f rad/s, "
            "static_timeout=%.1fs, watchdog=%.1fs)"
            % (
                self._control_rate_hz,
                config.search_angular_speed,
                config.static_timeout_sec,
                config.sensor_watchdog_timeout_sec,
            )
        )

    def _load_fsm_config(self) -> FsmConfig:
        return FsmConfig(
            search_angular_speed=float(
                self.declare_parameter("search_angular_speed", 0.55).value
            ),
            search_sweep_period_sec=float(
                self.declare_parameter("search_sweep_period_sec", 6.0).value
            ),
            search_default_direction=int(
                self.declare_parameter("search_default_direction", 1).value
            ),
            ir_avoid_angular_speed=float(
                self.declare_parameter("ir_avoid_angular_speed", 0.80).value
            ),
            follow_min_linear_speed=float(
                self.declare_parameter("follow_min_linear_speed", 0.12).value
            ),
            follow_max_linear_speed=float(
                self.declare_parameter("follow_max_linear_speed", 0.45).value
            ),
            static_approach_linear_speed=float(
                self.declare_parameter("static_approach_linear_speed", 0.18).value
            ),
            follow_oscillation_amplitude=float(
                self.declare_parameter("follow_oscillation_amplitude", 0.25).value
            ),
            follow_oscillation_freq_hz=float(
                self.declare_parameter("follow_oscillation_freq_hz", 0.50).value
            ),
            proximity_body_sign_threshold=float(
                self.declare_parameter("proximity_body_sign_threshold", 55.0).value
            ),
            evade_body_sign_threshold=float(
                self.declare_parameter("evade_body_sign_threshold", 80.0).value
            ),
            release_hold_body_sign_threshold=float(
                self.declare_parameter("release_hold_body_sign_threshold", 40.0).value
            ),
            evade_linear_speed=float(
                self.declare_parameter("evade_linear_speed", -0.15).value
            ),
            vital_hr_min_bpm=int(
                self.declare_parameter("vital_hr_min_bpm", 40).value
            ),
            vital_hr_max_bpm=int(
                self.declare_parameter("vital_hr_max_bpm", 180).value
            ),
            vital_br_min_rpm=int(
                self.declare_parameter("vital_br_min_rpm", 6).value
            ),
            vital_br_max_rpm=int(
                self.declare_parameter("vital_br_max_rpm", 40).value
            ),
            static_timeout_sec=float(
                self.declare_parameter("static_timeout_sec", 10.0).value
            ),
            sensor_watchdog_timeout_sec=float(
                self.declare_parameter("sensor_watchdog_timeout_sec", 1.5).value
            ),
            target_lost_timeout_sec=float(
                self.declare_parameter("target_lost_timeout_sec", 0.0).value
            ),
        )

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    # -------------------------------------------------------------------------
    # Topic callbacks
    # -------------------------------------------------------------------------
    def _on_radar_state(self, msg: HumanRadarState) -> None:
        reading = RadarReading(
            presence_state=int(msg.presence_state),
            proximity_trend=int(msg.proximity_trend),
            heart_rate_bpm=int(msg.heart_rate_bpm),
            breathing_rate_rpm=int(msg.breathing_rate_rpm),
            breathing_status=int(msg.breathing_status),
            body_sign=float(msg.body_sign),
            in_out_bed=int(msg.in_out_bed),
            sleep_state=int(msg.sleep_state),
            sensor_online=bool(msg.sensor_online),
            valid_frames=int(msg.valid_frames),
            crc_errors=int(msg.crc_errors),
            uptime_ms=int(msg.uptime_ms),
        )
        output = self._fsm.update(reading, self._now_sec())
        self._log_transition_if_changed(output)

    def _on_motor_status(self, msg: MotorStatus) -> None:
        self._motor_status_received = True
        chassis = ChassisStatus(
            motors_enabled=bool(msg.motors_enabled),
            estop_active=bool(msg.estop_active),
            watchdog_tripped=bool(msg.watchdog_tripped),
            ir_obstacle=bool(msg.ir_obstacle),
            robot_mode=int(msg.robot_mode),
        )
        self._fsm.update_chassis(chassis)

    def _on_control_timer(self) -> None:
        output = self._fsm.tick(self._now_sec())
        self._log_transition_if_changed(output)
        self._publish_outputs(output)

    # -------------------------------------------------------------------------
    # Async ESP32 micro-ROS service client helpers
    # -------------------------------------------------------------------------
    def _log_future_result(self, service_name: str, future) -> None:
        try:
            res = future.result()
            self.get_logger().info(
                f"Service {service_name} -> success={res.success} msg='{res.message}'"
            )
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn(f"Service {service_name} call failed: {exc}")

    def request_motor_estop(self) -> bool:
        """Asynchronously trigger /motor/emergency_stop on ESP32 #1."""
        if not self._motor_estop_client.service_is_ready():
            return False
        future = self._motor_estop_client.call_async(Trigger.Request())
        future.add_done_callback(
            lambda f: self._log_future_result("/motor/emergency_stop", f)
        )
        return True

    def request_motor_set_enabled(self, enabled: bool) -> bool:
        """Asynchronously call /motor/set_enabled on ESP32 #1."""
        if not self._motor_enable_client.service_is_ready():
            return False
        req = SetBool.Request()
        req.data = bool(enabled)
        future = self._motor_enable_client.call_async(req)
        future.add_done_callback(
            lambda f: self._log_future_result("/motor/set_enabled", f)
        )
        return True

    def request_sensor_status(self) -> bool:
        """Asynchronously query /sensor/get_status on ESP32 #2."""
        if not self._sensor_status_client.service_is_ready():
            return False
        future = self._sensor_status_client.call_async(Trigger.Request())
        future.add_done_callback(
            lambda f: self._log_future_result("/sensor/get_status", f)
        )
        return True

    def request_sensor_reset_stats(self) -> bool:
        """Asynchronously call /sensor/reset_stats on ESP32 #2."""
        if not self._sensor_reset_client.service_is_ready():
            return False
        future = self._sensor_reset_client.call_async(Trigger.Request())
        future.add_done_callback(
            lambda f: self._log_future_result("/sensor/reset_stats", f)
        )
        return True

    # -------------------------------------------------------------------------
    # PC-side service server handlers
    # -------------------------------------------------------------------------
    def _handle_guard_estop(self, _request, response):
        cur = self._fsm.chassis_status
        self._fsm.update_chassis(
            ChassisStatus(
                motors_enabled=False,
                estop_active=True,
                watchdog_tripped=cur.watchdog_tripped,
                ir_obstacle=cur.ir_obstacle,
                robot_mode=cur.robot_mode,
            )
        )
        self._cmd_pub.publish(Twist())
        forwarded = self.request_motor_estop()
        response.success = True
        response.message = (
            "E-STOP applied locally and forwarded to /motor/emergency_stop"
            if forwarded
            else "E-STOP applied locally (/motor/emergency_stop not ready)"
        )
        return response

    def _handle_guard_set_enabled(self, request, response):
        enabled = bool(request.data)
        cur = self._fsm.chassis_status
        self._fsm.update_chassis(
            ChassisStatus(
                motors_enabled=enabled,
                estop_active=(False if enabled else cur.estop_active),
                watchdog_tripped=cur.watchdog_tripped,
                ir_obstacle=cur.ir_obstacle,
                robot_mode=cur.robot_mode,
            )
        )
        if not enabled:
            self._cmd_pub.publish(Twist())
        forwarded = self.request_motor_set_enabled(enabled)
        state_txt = "enabled" if enabled else "disabled"
        response.success = True
        response.message = (
            f"Motors {state_txt} locally and forwarded to /motor/set_enabled"
            if forwarded
            else f"Motors {state_txt} locally (/motor/set_enabled not ready)"
        )
        return response

    def _handle_guard_sensor_status(self, _request, response):
        self.request_sensor_status()
        r = self._fsm.last_reading
        if r is None:
            response.success = False
            response.message = "No /mmwave/state received yet"
            return response
        response.success = r.sensor_online
        response.message = (
            f"online={int(r.sensor_online)} presence={r.presence_state} "
            f"body_sign={r.body_sign:.1f} trend={r.proximity_trend} "
            f"hr={r.heart_rate_bpm} br={r.breathing_rate_rpm} "
            f"frames={r.valid_frames} crc_err={r.crc_errors}"
        )
        return response

    def _handle_guard_sensor_reset(self, _request, response):
        forwarded = self.request_sensor_reset_stats()
        response.success = forwarded
        response.message = (
            "Forwarded /sensor/reset_stats to ESP32 #2"
            if forwarded
            else "/sensor/reset_stats service not available"
        )
        return response

    # -------------------------------------------------------------------------
    # Logging & publishing
    # -------------------------------------------------------------------------
    def _log_transition_if_changed(self, output: FsmOutput) -> None:
        if (
            output.state != self._last_logged_state
            or output.reason != self._last_logged_reason
        ):
            msg = (
                f"FSM -> {output.state.value} ({output.reason}) | "
                f"cmd=({output.cmd.linear_x:.2f}, {output.cmd.linear_y:.2f}, "
                f"{output.cmd.angular_z:.2f})"
            )
            if output.state == GuardState.STATIC_ALERT or output.watchdog_active:
                self.get_logger().warn(msg)
            else:
                self.get_logger().info(msg)
            self._last_logged_state = output.state
            self._last_logged_reason = output.reason

    def _publish_outputs(self, output: FsmOutput) -> None:
        twist = Twist()
        twist.linear.x = float(output.cmd.linear_x)
        twist.linear.y = float(output.cmd.linear_y)
        twist.angular.z = float(output.cmd.angular_z)
        self._cmd_pub.publish(twist)

        state_msg = String()
        state_msg.data = output.state.value
        self._state_pub.publish(state_msg)

        reading = self._fsm.last_reading or RadarReading()
        markers = build_guard_markers(
            output=output,
            reading=reading,
            stamp=self.get_clock().now().to_msg(),
            frame_id=self._frame_id,
            radar_range_m=self._radar_range_m,
            fov_deg=self._radar_fov_deg,
            chassis=self._fsm.chassis_status,
        )
        self._marker_pub.publish(markers)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SmartGuardNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
