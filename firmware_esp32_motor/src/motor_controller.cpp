#include "motor_controller.h"

#include <Arduino.h>

namespace smart_guard {

MecanumConfig MotorController::defaultConfig() {
  MecanumConfig cfg;
  cfg.max_linear_x_mps = MAX_LINEAR_X_MPS;
  cfg.max_linear_y_mps = MAX_LINEAR_Y_MPS;
  cfg.max_angular_z_radps = MAX_ANGULAR_Z_RADPS;
  cfg.deadzone = MOTOR_DEADZONE;
  cfg.watchdog_ms = CMD_VEL_WATCHDOG_MS;
  cfg.invert_left = MOTOR_INVERT_LEFT;
  cfg.invert_right = MOTOR_INVERT_RIGHT;
  return cfg;
}

MotorController::MotorController(const WheelPins& fl, const WheelPins& fr,
                                 const WheelPins& rl, const WheelPins& rr,
                                 const MecanumConfig& cfg)
    : fl_(fl), fr_(fr), rl_(rl), rr_(rr), core_(cfg) {}

void MotorController::attachPwmPin(uint8_t pin, uint8_t channel) {
#if defined(ESP_ARDUINO_VERSION) && \
    ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
  (void)channel;
  ledcAttach(pin, MOTOR_PWM_FREQ_HZ, MOTOR_PWM_RES_BITS);
#else
  ledcSetup(channel, MOTOR_PWM_FREQ_HZ, MOTOR_PWM_RES_BITS);
  ledcAttachPin(pin, channel);
#endif
}

void MotorController::writePwmPin(uint8_t pin, uint8_t channel, uint8_t duty) {
#if defined(ESP_ARDUINO_VERSION) && \
    ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
  (void)channel;
  ledcWrite(pin, duty);
#else
  (void)pin;
  ledcWrite(channel, duty);
#endif
}

void MotorController::initWheel(const WheelPins& wheel) {
  attachPwmPin(wheel.fwd, wheel.ch_fwd);
  attachPwmPin(wheel.rev, wheel.ch_rev);
  writePwmPin(wheel.fwd, wheel.ch_fwd, 0);
  writePwmPin(wheel.rev, wheel.ch_rev, 0);
}

void MotorController::begin() {
  initWheel(fl_);
  initWheel(fr_);
  initWheel(rl_);
  initWheel(rr_);
  emergencyStop();
}

void MotorController::setTwist(float linear_x, float linear_y, float angular_z,
                               uint32_t now_ms) {
  const WheelCommands cmds =
      core_.applyTwist(linear_x, linear_y, angular_z, now_ms);
  applyWheelOutputs(cmds);
}

void MotorController::updateWatchdog(uint32_t now_ms) {
  if (core_.updateWatchdog(now_ms)) {
    applyWheelOutputs(core_.wheels());
  }
}

void MotorController::emergencyStop() {
  core_.emergencyStop();
  applyWheelOutputs(core_.wheels());
}

void MotorController::latchEmergencyStop() {
  core_.latchEmergencyStop();
  applyWheelOutputs(core_.wheels());
}

void MotorController::setEnabled(bool enabled) {
  core_.setEnabled(enabled);
  applyWheelOutputs(core_.wheels());
}

void MotorController::applyWheelOutputs(const WheelCommands& cmds) {
  setWheelSpeed(fl_, cmds.fl);
  setWheelSpeed(fr_, cmds.fr);
  setWheelSpeed(rl_, cmds.rl);
  setWheelSpeed(rr_, cmds.rr);
}

void MotorController::setWheelSpeed(const WheelPins& wheel,
                                    float normalized_speed) {
  const uint8_t duty = wheelSpeedToPwmDuty(
      normalized_speed, core_.config().deadzone, MOTOR_PWM_MAX_DUTY);

  if (duty == 0) {
    writePwmPin(wheel.fwd, wheel.ch_fwd, 0);
    writePwmPin(wheel.rev, wheel.ch_rev, 0);
  } else if (normalized_speed > 0.0f) {
    writePwmPin(wheel.fwd, wheel.ch_fwd, duty);
    writePwmPin(wheel.rev, wheel.ch_rev, 0);
  } else {
    writePwmPin(wheel.fwd, wheel.ch_fwd, 0);
    writePwmPin(wheel.rev, wheel.ch_rev, duty);
  }
}

}  // namespace smart_guard
