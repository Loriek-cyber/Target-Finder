#pragma once

#include <cstdint>

namespace smart_guard {

/**
 * Pure C++ configuration for 4-wheel X-configuration Mecanum kinematics
 * and safety watchdog (no Arduino/ESP32 dependencies, host-testable).
 */
struct MecanumConfig {
  float max_linear_x_mps = 0.50f;
  float max_linear_y_mps = 0.50f;
  float max_angular_z_radps = 1.50f;
  float deadzone = 0.08f;
  uint32_t watchdog_ms = 500;
  bool invert_left = false;
  bool invert_right = false;
};

struct WheelCommands {
  float fl = 0.0f;
  float fr = 0.0f;
  float rl = 0.0f;
  float rr = 0.0f;

  bool anyActive() const {
    return fl != 0.0f || fr != 0.0f || rl != 0.0f || rr != 0.0f;
  }
};

/**
 * Converts a ROS 2 REP-103 Twist command:
 *   - linear_x  > 0 : forward
 *   - linear_y  > 0 : strafe left
 *   - angular_z > 0 : rotate counter-clockwise (left)
 * into normalized [-1.0, 1.0] wheel commands for an X-configuration Mecanum
 * chassis, preserving proportionality when saturating and applying deadzone.
 */
WheelCommands mixMecanumTwist(float linear_x, float linear_y, float angular_z,
                              const MecanumConfig& cfg);

/**
 * Maps a normalized wheel speed [-1.0, 1.0] into an unsigned PWM duty cycle.
 * Returns 0 if |speed| < deadzone or speed is non-finite.
 */
uint8_t wheelSpeedToPwmDuty(float normalized_speed, float deadzone,
                            uint8_t max_duty = 255);

/**
 * Hardware-independent motor safety state machine handling:
 * - ROS 2 Twist -> Mecanum wheel mixing
 * - 500 ms command watchdog timeout (unsigned wrap-around safe)
 * - Software enable/disable (/motor/set_enabled)
 * - Latched emergency stop (/motor/emergency_stop)
 */
class MecanumSafetyCore {
 public:
  explicit MecanumSafetyCore(const MecanumConfig& cfg = MecanumConfig{});

  // Applies a Twist command if motors are enabled and estop is not latched.
  // Returns the resulting wheel commands (all zero if inhibited).
  WheelCommands applyTwist(float linear_x, float linear_y, float angular_z,
                           uint32_t now_ms);

  // Checks if the command watchdog has expired. Returns true if it just tripped.
  bool updateWatchdog(uint32_t now_ms);

  // Immediately stops all wheels and zeroes commands (non-latching; used on
  // watchdog timeout, agent disconnect, or local standby override).
  void emergencyStop();

  // Immediately stops all wheels AND latches estop_active=true, motors_enabled=false.
  void latchEmergencyStop();

  // Handles /motor/set_enabled:
  //   true  -> clears estop_active and enables motors (wheels stay stopped until next Twist)
  //   false -> disables motors and stops all wheels immediately
  void setEnabled(bool enabled);

  bool motorsEnabled() const { return motors_enabled_; }
  bool estopActive() const { return estop_active_; }
  bool isWatchdogTripped() const { return watchdog_tripped_; }

  float lastLinearX() const { return last_linear_x_; }
  float lastLinearY() const { return last_linear_y_; }
  float lastAngularZ() const { return last_angular_z_; }
  const WheelCommands& wheels() const { return wheels_; }
  const MecanumConfig& config() const { return cfg_; }

 private:
  void zeroOutputs();

  MecanumConfig cfg_;
  bool motors_enabled_ = true;
  bool estop_active_ = false;
  bool watchdog_tripped_ = true;
  uint32_t last_cmd_ms_ = 0;

  float last_linear_x_ = 0.0f;
  float last_linear_y_ = 0.0f;
  float last_angular_z_ = 0.0f;
  WheelCommands wheels_{};
};

}  // namespace smart_guard
