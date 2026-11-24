#pragma once

#include <cstdint>
#include "config.h"

namespace smart_guard {

/**
 * 8-pin differential motor controller with PWM speed control and
 * safety watchdog (automatically stops motors if /cmd_vel exceeds
 * CMD_VEL_WATCHDOG_MS without refresh).
 */
class MotorController {
 public:
  explicit MotorController(const MotorPinMap& pins = MOTOR_PINS);

  void begin();
  void setTwist(float linear_x, float angular_z, uint32_t now_ms);
  void updateWatchdog(uint32_t now_ms);
  void emergencyStop();

  bool isWatchdogTripped() const { return watchdog_tripped_; }
  float lastLinearX() const { return last_linear_x_; }
  float lastAngularZ() const { return last_angular_z_; }

 private:
  void writeWheelPair(uint8_t in1_pin, uint8_t in2_pin, uint8_t ch1, uint8_t ch2,
                      float normalized_speed);
  void attachPwmPin(uint8_t pin, uint8_t channel);
  void writePwmPin(uint8_t pin, uint8_t channel, uint8_t duty);

  MotorPinMap pins_;
  uint32_t last_cmd_ms_ = 0;
  bool watchdog_tripped_ = true;
  float last_linear_x_ = 0.0f;
  float last_angular_z_ = 0.0f;
};

}  // namespace smart_guard
