#include "ui_peripherals.h"

#include <Adafruit_GFX.h>
#include <Arduino.h>
#include <Wire.h>
#include <cstring>

namespace smart_guard {

UiPeripherals::UiPeripherals()
    : display_(OLED_WIDTH, OLED_HEIGHT, &Wire, -1) {}

void UiPeripherals::begin() {
  pinMode(PIN_IR_OBSTACLE, INPUT);
  pinMode(PIN_MODE_BUTTON, INPUT_PULLUP);
  pinMode(PIN_STATUS_LED, OUTPUT);
  pinMode(PIN_BUZZER, OUTPUT);

  digitalWrite(PIN_STATUS_LED, LOW);
  digitalWrite(PIN_BUZZER, LOW);

  Wire.begin(PIN_OLED_SDA, PIN_OLED_SCL);
  oled_ready_ = display_.begin(SSD1306_SWITCHCAPVCC, OLED_I2C_ADDR);
  if (oled_ready_) {
    display_.clearDisplay();
    display_.setTextSize(1);
    display_.setTextColor(SSD1306_WHITE);
    display_.setCursor(0, 0);
    display_.println(F("SMART GUARD ESP32"));
    display_.println(F("Booting micro-ROS..."));
    display_.display();
  }
}

bool UiPeripherals::readIrObstacle() const {
  return digitalRead(PIN_IR_OBSTACLE) == IR_OBSTACLE_ACTIVE_LEVEL;
}

bool UiPeripherals::pollModeButton(uint32_t now_ms) {
  const int raw = digitalRead(PIN_MODE_BUTTON);
  if (raw != last_raw_btn_) {
    last_debounce_ms_ = now_ms;
    last_raw_btn_ = raw;
  }

  bool toggled = false;
  if ((now_ms - last_debounce_ms_) >= BUTTON_DEBOUNCE_MS && raw != stable_btn_) {
    stable_btn_ = raw;
    if (stable_btn_ == LOW) {
      mode_ = (mode_ == RobotMode::AUTO_GUARD) ? RobotMode::STANDBY_SAFE
                                               : RobotMode::AUTO_GUARD;
      toggled = true;
    }
  }
  return toggled;
}

void UiPeripherals::update(uint32_t now_ms, const char* fsm_state,
                           const RadarStateData& radar, bool ir_obstacle,
                           bool agent_connected, bool watchdog_tripped) {
  updateLedAndBuzzer(now_ms, fsm_state, agent_connected);
  updateOled(now_ms, fsm_state, radar, ir_obstacle, agent_connected, watchdog_tripped);
}

void UiPeripherals::updateLedAndBuzzer(uint32_t now_ms, const char* fsm_state,
                                       bool agent_connected) {
  bool led_on = false;
  bool buzzer_on = false;

  if (!agent_connected) {
    led_on = ((now_ms / 500) % 2) == 0;  // 1 Hz waiting blink
  } else if (mode_ == RobotMode::STANDBY_SAFE) {
    led_on = (now_ms % 1500) < 120;  // Short safe-standby pulse
  } else if (std::strcmp(fsm_state, "STATIC_ALERT") == 0) {
    led_on = ((now_ms / 100) % 2) == 0;     // Rapid 5 Hz alarm flash
    buzzer_on = ((now_ms / 200) % 2) == 0;  // Intermittent alert tone
  } else if (std::strcmp(fsm_state, "TARGET_LOCK") == 0) {
    led_on = ((now_ms / 200) % 2) == 0;     // 2.5 Hz tracking blink
  } else {
    led_on = true;
  }

  digitalWrite(PIN_STATUS_LED, led_on ? HIGH : LOW);
  digitalWrite(PIN_BUZZER, buzzer_on ? HIGH : LOW);
}

void UiPeripherals::updateOled(uint32_t now_ms, const char* fsm_state,
                               const RadarStateData& radar, bool ir_obstacle,
                               bool agent_connected, bool watchdog_tripped) {
  if (!oled_ready_ || (now_ms - last_oled_ms_) < UI_REFRESH_PERIOD_MS) {
    return;
  }
  last_oled_ms_ = now_ms;

  const char* mode_label =
      (mode_ == RobotMode::AUTO_GUARD) ? "AUTO" : "SAFE";
  const char* dir_label =
      (radar.direction > 0) ? "APP" : ((radar.direction < 0) ? "AWY" : "---");

  display_.clearDisplay();
  display_.setCursor(0, 0);
  display_.print(F("GUARD ["));
  display_.print(mode_label);
  display_.print(F("] "));
  display_.println(agent_connected ? F("ROS") : F("OFF"));

  display_.print(F("FSM: "));
  display_.println(fsm_state);

  display_.print(F("P:"));
  display_.print(radar.presence_state);
  display_.print(F(" E:"));
  display_.print(radar.movement_energy);
  display_.print(F(" D:"));
  display_.println(dir_label);

  display_.print(F("IR:"));
  display_.print(ir_obstacle ? F("OBS") : F("CLR"));
  display_.print(F(" WD:"));
  display_.println(watchdog_tripped ? F("STOP") : F("OK"));

  display_.display();
}

}  // namespace smart_guard
