#include "ui_peripherals.h"

#include <Adafruit_GFX.h>
#include <Arduino.h>
#include <Wire.h>
#include <cmath>
#include <cstdio>

namespace smart_guard {

UiPeripherals::UiPeripherals()
    : display_(OLED_WIDTH, OLED_HEIGHT, &Wire, -1),
      dht_(PIN_DHT11 >= 0 ? static_cast<uint8_t>(PIN_DHT11) : 255, DHT11) {}

void UiPeripherals::begin() {
  if (PIN_IR_OBSTACLE >= 0) {
    pinMode(PIN_IR_OBSTACLE, INPUT);
  }
  if (PIN_MODE_BUTTON >= 0) {
    pinMode(PIN_MODE_BUTTON, INPUT_PULLUP);
  }
  if (PIN_STATUS_LED >= 0) {
    pinMode(PIN_STATUS_LED, OUTPUT);
    digitalWrite(PIN_STATUS_LED, LOW);
  }
  if (PIN_BUZZER >= 0) {
    pinMode(PIN_BUZZER, OUTPUT);
    digitalWrite(PIN_BUZZER, LOW);
  }
  if (PIN_DHT11 >= 0) {
    dht_.begin();
  }

  Wire.begin(PIN_OLED_SDA, PIN_OLED_SCL);
  oled_ready_ = display_.begin(SSD1306_SWITCHCAPVCC, OLED_I2C_ADDR);
  if (oled_ready_) {
    display_.clearDisplay();
    display_.setTextSize(1);
    display_.setTextColor(SSD1306_WHITE);
    display_.setCursor(0, 0);
    display_.println(F("SMART GUARD MOTOR"));
    display_.println(F("micro-ROS Wi-Fi UDP"));
    display_.println(F("Connecting..."));
    display_.display();
  }
}

bool UiPeripherals::readIrObstacle() const {
  if (PIN_IR_OBSTACLE < 0) {
    return false;
  }
  return digitalRead(PIN_IR_OBSTACLE) == IR_OBSTACLE_ACTIVE_LEVEL;
}

bool UiPeripherals::pollModeButton(uint32_t now_ms) {
  if (PIN_MODE_BUTTON < 0) {
    return false;
  }

  const int raw = digitalRead(PIN_MODE_BUTTON);
  if (raw != last_raw_btn_) {
    last_debounce_ms_ = now_ms;
    last_raw_btn_ = raw;
  }

  bool toggled = false;
  if (static_cast<uint32_t>(now_ms - last_debounce_ms_) >= BUTTON_DEBOUNCE_MS &&
      raw != stable_btn_) {
    stable_btn_ = raw;
    if (stable_btn_ == LOW) {
      mode_ = (mode_ == RobotMode::AUTO_GUARD) ? RobotMode::STANDBY_SAFE
                                               : RobotMode::AUTO_GUARD;
      toggled = true;
    }
  }
  return toggled;
}

void UiPeripherals::update(uint32_t now_ms, const UiStatusSnapshot& status) {
  updateDht(now_ms);
  updateLedAndBuzzer(now_ms, status);
  updateOled(now_ms, status);
}

void UiPeripherals::updateDht(uint32_t now_ms) {
  if (PIN_DHT11 < 0) {
    dht_valid_ = false;
    return;
  }
  if (static_cast<uint32_t>(now_ms - last_dht_ms_) < DHT_READ_PERIOD_MS) {
    return;
  }
  last_dht_ms_ = now_ms;

  const float temp = dht_.readTemperature();
  const float hum = dht_.readHumidity();
  if (!std::isnan(temp) && !std::isnan(hum)) {
    temperature_c_ = temp;
    humidity_pct_ = hum;
    dht_valid_ = true;
  } else {
    temperature_c_ = 0.0f;
    humidity_pct_ = 0.0f;
    dht_valid_ = false;
  }
}

void UiPeripherals::updateLedAndBuzzer(uint32_t now_ms,
                                       const UiStatusSnapshot& status) {
  bool led_on = false;
  bool buzzer_on = false;

  if (status.estop_active || mode_ == RobotMode::STANDBY_SAFE) {
    led_on = (now_ms % 1500) < 120;
  } else if (status.ir_obstacle) {
    led_on = ((now_ms / 100) % 2) == 0;
    buzzer_on = ((now_ms / 200) % 2) == 0;
  } else if (!status.agent_connected) {
    led_on = ((now_ms / 500) % 2) == 0;
  } else {
    led_on = true;
  }

  if (PIN_STATUS_LED >= 0) {
    digitalWrite(PIN_STATUS_LED, led_on ? HIGH : LOW);
  }
  if (PIN_BUZZER >= 0) {
    digitalWrite(PIN_BUZZER, buzzer_on ? HIGH : LOW);
  }
}

void UiPeripherals::updateOled(uint32_t now_ms,
                               const UiStatusSnapshot& status) {
  if (!oled_ready_ ||
      static_cast<uint32_t>(now_ms - last_oled_ms_) < UI_REFRESH_PERIOD_MS) {
    return;
  }
  last_oled_ms_ = now_ms;

  const char* mode_label =
      (mode_ == RobotMode::AUTO_GUARD) ? "AUTO" : "SAFE";
  const char* motor_label =
      status.estop_active ? "ESTP" : (status.motors_enabled ? "ON" : "OFF");

  display_.clearDisplay();
  display_.setTextSize(1);
  display_.setTextColor(SSD1306_WHITE);

  display_.setCursor(0, 0);
  display_.print(F("MOTOR ["));
  display_.print(mode_label);
  display_.print(F("] "));
  display_.println(status.agent_connected ? F("ROS:OK") : F("ROS:--"));

  display_.setCursor(0, 10);
  display_.print(F("M:"));
  display_.print(motor_label);
  display_.print(F(" WD:"));
  display_.print(status.watchdog_tripped ? F("TRIP") : F("OK"));
  display_.print(F(" IR:"));
  display_.println(status.ir_obstacle ? F("OBS") : F("CLR"));

  display_.setCursor(0, 20);
  display_.print(F("FSM: "));
  display_.println(status.fsm_state != nullptr ? status.fsm_state : "---");

  display_.drawFastHLine(0, 31, OLED_WIDTH, SSD1306_WHITE);

  display_.setCursor(0, 36);
  display_.print(F("IP: "));
  display_.println(status.ip_address != nullptr ? status.ip_address : "0.0.0.0");

  display_.setCursor(0, 48);
  if (dht_valid_) {
    char env_buf[24];
    std::snprintf(env_buf, sizeof(env_buf), "T:%.1fC  H:%.0f%%",
                  temperature_c_, humidity_pct_);
    display_.println(env_buf);
  } else {
    display_.println(F("DHT11: --.-C / --%"));
  }

  display_.display();
}

}  // namespace smart_guard
