"""ROS 2 R24BBD1 radar + chassis telemetry simulator publishing without hardware."""

import sys
import threading

from geometry_msgs.msg import Twist
from guard_interfaces.msg import HumanRadarState, MotorStatus
import rclpy
from rclpy.node import Node

from smart_guard_pkg.simulator_logic import (
    SimSample,
    evaluate_scripted_scenario,
    interactive_help_text,
    parse_interactive_command,
)


class RadarSimulatorNode(Node):
    """Simulates ESP32 #2 (/mmwave/state) and optionally ESP32 #1 (/motor/status)."""

    def __init__(self) -> None:
        super().__init__("radar_simulator_node")

        self._mode = (
            str(self.declare_parameter("mode", "scripted").value).strip().lower()
        )
        if self._mode not in ("scripted", "interactive"):
            self.get_logger().warn(
                f"Unknown mode '{self._mode}', falling back to 'scripted'."
            )
            self._mode = "scripted"

        self._rate_hz = max(
            1.0, float(self.declare_parameter("publish_rate_hz", 10.0).value)
        )
        self._loop_script = bool(self.declare_parameter("loop_script", False).value)
        self._publish_motor_status = bool(
            self.declare_parameter("publish_motor_status", True).value
        )

        self._radar_pub = self.create_publisher(HumanRadarState, "/mmwave/state", 10)
        self._motor_pub = (
            self.create_publisher(MotorStatus, "/motor/status", 10)
            if self._publish_motor_status
            else None
        )
        self._cmd_sub = self.create_subscription(
            Twist, "/cmd_vel", self._on_cmd_vel, 10
        )

        self._start_time_sec = self._now_sec()
        self._last_phase = None
        self._completed_logged = False
        self._valid_frames = 0
        self._cmd_vel_count = 0
        self._last_cmd = (0.0, 0.0, 0.0)
        self._lock = threading.Lock()
        self._interactive_sample = SimSample()
        self._quit_requested = False

        if self._mode == "interactive":
            self.get_logger().info("radar_simulator_node in INTERACTIVE mode.")
            self.get_logger().info(interactive_help_text())
            self._input_thread = threading.Thread(
                target=self._stdin_loop, daemon=True
            )
            self._input_thread.start()
        else:
            self.get_logger().info(
                f"radar_simulator_node in SCRIPTED mode (loop={self._loop_script}, "
                f"rate={self._rate_hz:.1f} Hz, motor_status={self._publish_motor_status})"
            )

        self._timer = self.create_timer(1.0 / self._rate_hz, self._on_timer)

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_cmd_vel(self, msg: Twist) -> None:
        with self._lock:
            self._last_cmd = (
                float(msg.linear.x),
                float(msg.linear.y),
                float(msg.angular.z),
            )
            self._cmd_vel_count += 1

    def _stdin_loop(self) -> None:
        while rclpy.ok():
            try:
                sys.stdout.write("radar> ")
                sys.stdout.flush()
                line = sys.stdin.readline()
            except (EOFError, OSError):
                break
            if line == "":
                break
            with self._lock:
                updated, feedback, should_quit = parse_interactive_command(
                    line, self._interactive_sample
                )
                self._interactive_sample = updated
                if should_quit:
                    self._quit_requested = True
            if feedback:
                self.get_logger().info(feedback)
            if should_quit:
                break

    @property
    def quit_requested(self) -> bool:
        with self._lock:
            return self._quit_requested

    def _on_timer(self) -> None:
        elapsed = max(0.0, self._now_sec() - self._start_time_sec)
        if self._mode == "interactive":
            with self._lock:
                sample = self._interactive_sample
                quit_now = self._quit_requested
            if quit_now:
                return
        else:
            sample, phase_name, expected_fsm, completed = evaluate_scripted_scenario(
                elapsed, loop=self._loop_script
            )
            if phase_name != self._last_phase:
                self._last_phase = phase_name
                r = sample.radar
                c = sample.chassis
                self.get_logger().info(
                    f"[t={elapsed:5.1f}s] Phase '{phase_name}' -> expected FSM: {expected_fsm} | "
                    f"data=(P={r.presence_state}, S={r.body_sign:.1f}, "
                    f"T={r.proximity_trend}, HR={r.heart_rate_bpm}, "
                    f"BR={r.breathing_rate_rpm}, IR={c.ir_obstacle})"
                )
            if completed and not self._completed_logged:
                self._completed_logged = True
                self.get_logger().info(
                    "Scripted scenario completed. Continuing to publish SEARCH state."
                )

        if sample.radar.sensor_online:
            self._valid_frames += 1

        uptime_ms = int(elapsed * 1000.0)
        r = sample.radar
        radar_msg = HumanRadarState()
        radar_msg.presence_state = int(r.presence_state)
        radar_msg.proximity_trend = int(r.proximity_trend)
        radar_msg.heart_rate_bpm = int(r.heart_rate_bpm)
        radar_msg.breathing_rate_rpm = int(r.breathing_rate_rpm)
        radar_msg.breathing_status = int(r.breathing_status)
        radar_msg.body_sign = float(r.body_sign)
        radar_msg.in_out_bed = int(r.in_out_bed)
        radar_msg.sleep_state = int(r.sleep_state)
        radar_msg.sensor_online = bool(r.sensor_online)
        radar_msg.valid_frames = int(self._valid_frames)
        radar_msg.crc_errors = int(r.crc_errors)
        radar_msg.uptime_ms = uptime_ms
        self._radar_pub.publish(radar_msg)

        if self._motor_pub is not None:
            with self._lock:
                vx, vy, wz = self._last_cmd
                cmd_count = self._cmd_vel_count
            c = sample.chassis
            motor_msg = MotorStatus()
            motor_msg.motors_enabled = bool(c.motors_enabled)
            motor_msg.estop_active = bool(c.estop_active)
            motor_msg.watchdog_tripped = bool(c.watchdog_tripped)
            motor_msg.ir_obstacle = bool(c.ir_obstacle)
            motor_msg.robot_mode = int(c.robot_mode)
            motor_msg.cmd_linear_x = vx
            motor_msg.cmd_linear_y = vy
            motor_msg.cmd_angular_z = wz
            motor_msg.wheel_fl = 0.0
            motor_msg.wheel_fr = 0.0
            motor_msg.wheel_rl = 0.0
            motor_msg.wheel_rr = 0.0
            motor_msg.temperature_c = 0.0
            motor_msg.humidity_pct = 0.0
            motor_msg.dht_valid = False
            motor_msg.cmd_vel_count = int(cmd_count)
            motor_msg.uptime_ms = uptime_ms
            self._motor_pub.publish(motor_msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = RadarSimulatorNode()
    try:
        while rclpy.ok() and not node.quit_requested:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
