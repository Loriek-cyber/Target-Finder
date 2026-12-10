#pragma once

#include <cstdint>

#include "config.h"
#include "mecanum_kinematics.h"

namespace smart_guard {

/**
 * 4-wheel Mecanum motor controller for ESP32-S (8 LEDC PWM channels) wrapping
 * MecanumSafetyCore for REP-103 Twist mixing, deadzone handling, 500 ms safety
 * watchdog, enable/disable, and latched emergency stop.
 */
class MotorController {
 public:
  explicit MotorController(
      const WheelPins& fl = WHEEL_FL, const WheelPins& fr = WHEEL_FR,
      const WheelPins& rl = WHEEL_RL, const WheelPins& rr = WHEEL_RR,
      const MecanumConfig& cfg = defaultConfig());

  static MecanumConfig defaultConfig();

  void begin();
  void setTwist(float linear_x, float linear_y, float angular_z, uint32_t now_ms);
  void updateWatchdog(uint32_t now_ms);

  // Immediately stops all 4 wheels (non-latching: watchdog, disconnect, standby).
  void emergencyStop();

  // Immediately stops all 4 wheels AND latches estop_active=true, motors_enabled=false.
  void latchEmergencyStop();

  // Clears estop and enables motors (true), or disables and stops motors (false).
  void setEnabled(bool enabled);

  bool motorsEnabled() const { return core_.motorsEnabled(); }
  bool estopActive() const { return core_.estopActive(); }
  bool isWatchdogTripped() const { return core_.isWatchdogTripped(); }
  float lastLinearX() const { return core_.lastLinearX(); }
  float lastLinearY() const { return core_.lastLinearY(); }
  float lastAngularZ() const { return core_.lastAngularZ(); }
  const WheelCommands& wheels() const { return core_.wheels(); }

 private:
  void initWheel(const WheelPins& wheel);
  void applyWheelOutputs(const WheelCommands& cmds);
  void setWheelSpeed(const WheelPins& wheel, float normalized_speed);
  void attachPwmPin(uint8_t pin, uint8_t channel);
  void writePwmPin(uint8_t pin, uint8_t channel, uint8_t duty);

  WheelPins fl_;
  WheelPins fr_;
  WheelPins rl_;
  WheelPins rr_;
  MecanumSafetyCore core_;
};

}  // namespace smart_guard
