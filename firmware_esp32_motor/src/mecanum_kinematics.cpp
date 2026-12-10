#include "mecanum_kinematics.h"

#include <algorithm>
#include <cmath>

namespace smart_guard {

namespace {

float sanitizeFinite(float value) {
  return std::isfinite(value) ? value : 0.0f;
}

float clampUnit(float value) {
  return std::max(-1.0f, std::min(1.0f, sanitizeFinite(value)));
}

float normalizeAxis(float value, float max_abs) {
  const float clean = sanitizeFinite(value);
  if (!std::isfinite(max_abs) || max_abs <= 0.0f) {
    return 0.0f;
  }
  return clampUnit(clean / max_abs);
}

float applyDeadzone(float speed, float deadzone) {
  const float clean = clampUnit(speed);
  const float dz = std::max(0.0f, sanitizeFinite(deadzone));
  return (std::fabs(clean) < dz) ? 0.0f : clean;
}

}  // namespace

WheelCommands mixMecanumTwist(float linear_x, float linear_y, float angular_z,
                              const MecanumConfig& cfg) {
  // Normalize REP-103 Twist inputs to [-1, 1]
  //   vx: +1 forward
  //   vy: +1 strafe left
  //   wz: +1 rotate CCW (left)
  const float vx = normalizeAxis(linear_x, cfg.max_linear_x_mps);
  const float vy = normalizeAxis(linear_y, cfg.max_linear_y_mps);
  const float wz = normalizeAxis(angular_z, cfg.max_angular_z_radps);

  // X-configuration Mecanum inverse kinematics matching verified hardware wiring:
  //   Forward (+vx):     FL+, FR+, RL+, RR+
  //   Strafe left (+vy): FL-, FR+, RL+, RR-
  //   Rotate CCW (+wz):  FL-, FR+, RL-, RR+
  float fl = vx - vy - wz;
  float fr = vx + vy + wz;
  float rl = vx + vy - wz;
  float rr = vx - vy + wz;

  const float max_mag = std::max(
      {1.0f, std::fabs(fl), std::fabs(fr), std::fabs(rl), std::fabs(rr)});
  fl /= max_mag;
  fr /= max_mag;
  rl /= max_mag;
  rr /= max_mag;

  fl = applyDeadzone(fl, cfg.deadzone);
  fr = applyDeadzone(fr, cfg.deadzone);
  rl = applyDeadzone(rl, cfg.deadzone);
  rr = applyDeadzone(rr, cfg.deadzone);

  if (cfg.invert_left) {
    fl = -fl;
    rl = -rl;
  }
  if (cfg.invert_right) {
    fr = -fr;
    rr = -rr;
  }

  WheelCommands cmd{};
  cmd.fl = fl;
  cmd.fr = fr;
  cmd.rl = rl;
  cmd.rr = rr;
  return cmd;
}

uint8_t wheelSpeedToPwmDuty(float normalized_speed, float deadzone,
                            uint8_t max_duty) {
  const float active = applyDeadzone(normalized_speed, deadzone);
  if (active == 0.0f) {
    return 0;
  }
  const float duty = std::fabs(active) * static_cast<float>(max_duty);
  const long rounded = std::lround(duty);
  if (rounded <= 0) {
    return 0;
  }
  if (rounded >= static_cast<long>(max_duty)) {
    return max_duty;
  }
  return static_cast<uint8_t>(rounded);
}

MecanumSafetyCore::MecanumSafetyCore(const MecanumConfig& cfg) : cfg_(cfg) {}

void MecanumSafetyCore::zeroOutputs() {
  last_linear_x_ = 0.0f;
  last_linear_y_ = 0.0f;
  last_angular_z_ = 0.0f;
  wheels_ = WheelCommands{};
}

WheelCommands MecanumSafetyCore::applyTwist(float linear_x, float linear_y,
                                            float angular_z, uint32_t now_ms) {
  if (!motors_enabled_ || estop_active_) {
    zeroOutputs();
    return wheels_;
  }

  last_cmd_ms_ = now_ms;
  watchdog_tripped_ = false;
  last_linear_x_ = sanitizeFinite(linear_x);
  last_linear_y_ = sanitizeFinite(linear_y);
  last_angular_z_ = sanitizeFinite(angular_z);
  wheels_ = mixMecanumTwist(last_linear_x_, last_linear_y_, last_angular_z_, cfg_);
  return wheels_;
}

bool MecanumSafetyCore::updateWatchdog(uint32_t now_ms) {
  if (!watchdog_tripped_ &&
      static_cast<uint32_t>(now_ms - last_cmd_ms_) > cfg_.watchdog_ms) {
    emergencyStop();
    return true;
  }
  return false;
}

void MecanumSafetyCore::emergencyStop() {
  watchdog_tripped_ = true;
  zeroOutputs();
}

void MecanumSafetyCore::latchEmergencyStop() {
  estop_active_ = true;
  motors_enabled_ = false;
  emergencyStop();
}

void MecanumSafetyCore::setEnabled(bool enabled) {
  if (enabled) {
    estop_active_ = false;
    motors_enabled_ = true;
    // Keep wheels stopped until a fresh /cmd_vel arrives.
    zeroOutputs();
    watchdog_tripped_ = true;
  } else {
    motors_enabled_ = false;
    emergencyStop();
  }
}

}  // namespace smart_guard
