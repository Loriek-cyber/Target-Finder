"""ROS 2 node wrapping SmartGuardFSM, /cmd_vel control, and RViz2 markers."""

from geometry_msgs.msg import Twist
from guard_interfaces.msg import HumanRadarState
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from visualization_msgs.msg import MarkerArray

from smart_guard_pkg.fsm import FsmConfig, FsmOutput, GuardState, RadarReading, SmartGuardFSM
from smart_guard_pkg.markers import build_guard_markers


class SmartGuardNode(Node):
    """Main Smart Guard ROS 2 decision and visualization node."""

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
        self._last_logged_state = None
        self._last_logged_reason = ""

        self._cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self._state_pub = self.create_publisher(String, "/guard/fsm_state", 10)
        self._marker_pub = self.create_publisher(MarkerArray, "/guard/markers", 10)

        self._radar_sub = self.create_subscription(
            HumanRadarState,
            "/mmwave/state",
            self._on_radar_state,
            10,
        )

        self._timer = self.create_timer(1.0 / self._control_rate_hz, self._on_control_timer)

        self.get_logger().info(
            "smart_guard_node started (rate=%.1f Hz, static_timeout=%.1fs, watchdog=%.1fs)"
            % (
                self._control_rate_hz,
                config.static_timeout_sec,
                config.sensor_watchdog_timeout_sec,
            )
        )

    def _load_fsm_config(self) -> FsmConfig:
        return FsmConfig(
            patrol_linear_speed=float(
                self.declare_parameter("patrol_linear_speed", 0.20).value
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
            follow_oscillation_amplitude=float(
                self.declare_parameter("follow_oscillation_amplitude", 0.25).value
            ),
            follow_oscillation_freq_hz=float(
                self.declare_parameter("follow_oscillation_freq_hz", 0.50).value
            ),
            proximity_energy_threshold=int(
                self.declare_parameter("proximity_energy_threshold", 75).value
            ),
            evade_energy_threshold=int(
                self.declare_parameter("evade_energy_threshold", 88).value
            ),
            release_hold_energy_threshold=int(
                self.declare_parameter("release_hold_energy_threshold", 60).value
            ),
            evade_linear_speed=float(
                self.declare_parameter("evade_linear_speed", -0.15).value
            ),
            static_timeout_sec=float(
                self.declare_parameter("static_timeout_sec", 10.0).value
            ),
            sensor_watchdog_timeout_sec=float(
                self.declare_parameter("sensor_watchdog_timeout_sec", 1.0).value
            ),
            target_lost_timeout_sec=float(
                self.declare_parameter("target_lost_timeout_sec", 0.0).value
            ),
        )

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_radar_state(self, msg: HumanRadarState) -> None:
        reading = RadarReading(
            presence_state=int(msg.presence_state),
            movement_energy=int(msg.movement_energy),
            direction=int(msg.direction),
            ir_obstacle=bool(msg.ir_obstacle),
        )
        output = self._fsm.update(reading, self._now_sec())
        self._log_transition_if_changed(output)

    def _on_control_timer(self) -> None:
        output = self._fsm.tick(self._now_sec())
        self._log_transition_if_changed(output)
        self._publish_outputs(output)

    def _log_transition_if_changed(self, output: FsmOutput) -> None:
        if (
            output.state != self._last_logged_state
            or output.reason != self._last_logged_reason
        ):
            msg = (
                f"FSM -> {output.state.value} ({output.reason}) | "
                f"cmd=({output.cmd.linear_x:.2f}, {output.cmd.angular_z:.2f})"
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
