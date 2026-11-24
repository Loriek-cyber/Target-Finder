"""ROS 2 radar & IR simulator node publishing /mmwave/state without hardware."""

import sys
import threading

from guard_interfaces.msg import HumanRadarState
import rclpy
from rclpy.node import Node

from smart_guard_pkg.fsm import RadarReading
from smart_guard_pkg.simulator_logic import (
    evaluate_scripted_scenario,
    interactive_help_text,
    parse_interactive_command,
)


class RadarSimulatorNode(Node):
    """Simulates MR24HPC1 mmWave radar and digital IR obstacle sensor on /mmwave/state."""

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

        self._pub = self.create_publisher(HumanRadarState, "/mmwave/state", 10)
        self._start_time_sec = self._now_sec()
        self._last_phase = None
        self._completed_logged = False
        self._lock = threading.Lock()
        self._interactive_reading = RadarReading()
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
                f"rate={self._rate_hz:.1f} Hz)"
            )

        self._timer = self.create_timer(1.0 / self._rate_hz, self._on_timer)

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _stdin_loop(self) -> None:
        while rclpy.ok():
            try:
                sys.stdout.write("radar> ")
                sys.stdout.flush()
                line = sys.stdin.readline()
            except (EOFError, OSError):
                break
            if line == "":
                # EOF reached (e.g. non-interactive stdin); keep publishing last state.
                break
            with self._lock:
                updated, feedback, should_quit = parse_interactive_command(
                    line, self._interactive_reading
                )
                self._interactive_reading = updated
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
        if self._mode == "interactive":
            with self._lock:
                reading = self._interactive_reading
                quit_now = self._quit_requested
            if quit_now:
                return
        else:
            elapsed = self._now_sec() - self._start_time_sec
            reading, phase_name, expected_fsm, completed = evaluate_scripted_scenario(
                elapsed, loop=self._loop_script
            )
            if phase_name != self._last_phase:
                self._last_phase = phase_name
                self.get_logger().info(
                    f"[t={elapsed:5.1f}s] Phase '{phase_name}' -> expected FSM: {expected_fsm} | "
                    f"data=(P={reading.presence_state}, E={reading.movement_energy}, "
                    f"D={reading.direction}, IR={reading.ir_obstacle})"
                )
            if completed and not self._completed_logged:
                self._completed_logged = True
                self.get_logger().info(
                    "Scripted scenario completed. Continuing to publish PATROL idle state."
                )

        msg = HumanRadarState()
        msg.presence_state = int(reading.presence_state)
        msg.movement_energy = int(reading.movement_energy)
        msg.direction = int(reading.direction)
        msg.ir_obstacle = bool(reading.ir_obstacle)
        self._pub.publish(msg)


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
