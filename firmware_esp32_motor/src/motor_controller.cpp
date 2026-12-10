#include "motor_controller.h"

#include <Arduino.h>
#include <algorithm>
#include <cmath>

namespace smart_guard {

namespace {
float clampUnit(float value) {
  return std::max(-1.0f, std::min(1.0f, value));
}
}  // namespace

MotorController::MotorController(const MotorPinMap& pins) : pins_(pins) {}

void MotorController::attachPwmPin(uint8_t pin, uint8_t channel) {
#if defined(ESP_ARDUINO_VERSION) && ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
  (void)channel;
  ledcAttach(pin, MOTOR_PWM_FREQ_HZ, MOTOR_PWM_RES_BITS);
#else
  ledcSetup(channel, MOTOR_PWM_FREQ_HZ, MOTOR_PWM_RES_BITS);
  ledcAttachPin(pin, channel);
#endif
}

void MotorController::writePwmPin(uint8_t pin, uint8_t channel, uint8_t duty) {
#if defined(ESP_ARDUINO_VERSION) && ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
  (void)channel;
  ledcWrite(pin, duty);
#else
  (void)pin;
  ledcWrite(channel, duty);
#endif
}

void MotorController::begin() {
  attachPwmPin(pins_.fl_in1, 0);
  attachPwmPin(pins_.fl_in2, 1);
  attachPwmPin(pins_.rl_in1, 2);
  attachPwmPin(pins_.rl_in2, 3);
  attachPwmPin(pins_.fr_in1, 4);
  attachPwmPin(pins_.fr_in2, 5);
  attachPwmPin(pins_.rr_in1, 6);
  attachPwmPin(pins_.rr_in2, 7);
  emergencyStop();
}

void MotorController::setTwist(float linear_x, float angular_z, uint32_t now_ms) {
  last_cmd_ms_ = now_ms;
  watchdog_tripped_ = false;
  last_linear_x_ = linear_x;
  last_angular_z_ = angular_z;

  const float lin_norm = clampUnit(linear_x / MAX_LINEAR_SPEED_MPS);
  const float ang_norm = clampUnit(angular_z / MAX_ANGULAR_SPEED_RADPS);

  // Differential mixing: positive angular_z turns CCW (left slower, right faster)
  float left = clampUnit(lin_norm - ang_norm);
  float right = clampUnit(lin_norm + ang_norm);

  if (pins_.invert_left) {
    left = -left;
  }
  if (pins_.invert_right) {
    right = -right;
  }

  writeWheelPair(pins_.fl_in1, pins_.fl_in2, 0, 1, left);
  writeWheelPair(pins_.rl_in1, pins_.rl_in2, 2, 3, left);
  writeWheelPair(pins_.fr_in1, pins_.fr_in2, 4, 5, right);
  writeWheelPair(pins_.rr_in1, pins_.rr_in2, 6, 7, right);
}

void MotorController::updateWatchdog(uint32_t now_ms) {
  if (!watchdog_tripped_ && (now_ms - last_cmd_ms_) > CMD_VEL_WATCHDOG_MS) {
    emergencyStop();
  }
}

void MotorController::emergencyStop() {
  watchdog_tripped_ = true;
  last_linear_x_ = 0.0f;
  last_angular_z_ = 0.0f;
  writeWheelPair(pins_.fl_in1, pins_.fl_in2, 0, 1, 0.0f);
  writeWheelPair(pins_.rl_in1, pins_.rl_in2, 2, 3, 0.0f);
  writeWheelPair(pins_.fr_in1, pins_.fr_in2, 4, 5, 0.0f);
  writeWheelPair(pins_.rr_in1, pins_.rr_in2, 6, 7, 0.0f);
}

void MotorController::writeWheelPair(uint8_t in1_pin, uint8_t in2_pin, uint8_t ch1,
                                     uint8_t ch2, float normalized_speed) {
  const float magnitude = std::fabs(clampUnit(normalized_speed));
  const uint8_t duty = static_cast<uint8_t>(magnitude * MOTOR_PWM_MAX_DUTY);

  if (duty == 0) {
    writePwmPin(in1_pin, ch1, 0);
    writePwmPin(in2_pin, ch2, 0);
  } else if (normalized_speed > 0.0f) {
    writePwmPin(in1_pin, ch1, duty);
    writePwmPin(in2_pin, ch2, 0);
  } else {
    writePwmPin(in1_pin, ch1, 0);
    writePwmPin(in2_pin, ch2, duty);
  }
}

}  // namespace smart_guard
