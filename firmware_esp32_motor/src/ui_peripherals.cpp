#include "ui_peripherals.h"

#include <Adafruit_GFX.h>
#include <Arduino.h>
#include <Wire.h>
#include <cstdio>

namespace smart_guard {

UiPeripherals::UiPeripherals()
    : display_(OLED_WIDTH, OLED_HEIGHT, &Wire, -1),
      dht_(PIN_DHT11, DHT11) {}

void UiPeripherals::begin() {
  pinMode(PIN_IR_OBSTACLE, INPUT);
  pinMode(PIN_MODE_BUTTON, INPUT_PULLUP);
  if (PIN_STATUS_LED >= 0) {
    pinMode(PIN_STATUS_LED, OUTPUT);
    digitalWrite(PIN_STATUS_LED, LOW);
  }
  if (PIN_BUZZER >= 0) {
    pinMode(PIN_BUZZER, OUTPUT);
    digitalWrite(PIN_BUZZER, LOW);
  }

  dht_.begin();

  Wire.begin(PIN_OLED_SDA, PIN_OLED_SCL);
  oled_ready_ = display_.begin(SSD1306_SWITCHCAPVCC, OLED_I2C_ADDR);
  if (oled_ready_) {
    display_.clearDisplay();
    display_.setTextSize(1);
    display_.setTextColor(SSD1306_WHITE);
    display_.setCursor(0, 0);
    display_.println(F("SMART GUARD ESP32"));
    display_.println(F("Standalone mode"));
    display_.println(F("Lettura DHT11..."));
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

void UiPeripherals::update(uint32_t now_ms, const char* status_label,
                           const RadarStateData& radar, bool ir_obstacle) {
  updateDht(now_ms);
  updateLedAndBuzzer(now_ms, radar, ir_obstacle);
  updateOled(now_ms, status_label, radar, ir_obstacle);
}

void UiPeripherals::updateDht(uint32_t now_ms) {
  if ((now_ms - last_dht_ms_) < DHT_READ_PERIOD_MS) {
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
    dht_valid_ = false;
  }
}

void UiPeripherals::updateLedAndBuzzer(uint32_t now_ms, const RadarStateData& radar,
                                       bool ir_obstacle) {
  bool led_on = false;
  bool buzzer_on = false;

  if (mode_ == RobotMode::STANDBY_SAFE) {
    led_on = (now_ms % 1500) < 120;  // Impulso breve in modalita' sicura
  } else if (ir_obstacle) {
    led_on = ((now_ms / 100) % 2) == 0;     // Lampeggio rapido ostacolo
    buzzer_on = ((now_ms / 200) % 2) == 0;  // Tono intermittente
  } else if (radar.presence_state > 0) {
    led_on = ((now_ms / 250) % 2) == 0;     // Lampeggio presenza rilevata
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

void UiPeripherals::updateOled(uint32_t now_ms, const char* status_label,
                               const RadarStateData& radar, bool ir_obstacle) {
  if (!oled_ready_ || (now_ms - last_oled_ms_) < UI_REFRESH_PERIOD_MS) {
    return;
  }
  last_oled_ms_ = now_ms;

  const char* mode_label =
      (mode_ == RobotMode::AUTO_GUARD) ? "AUTO" : "SAFE";
  const char* dir_label =
      (radar.direction > 0) ? "APP" : ((radar.direction < 0) ? "AWY" : "---");

  display_.clearDisplay();
  display_.setTextSize(1);
  display_.setTextColor(SSD1306_WHITE);

  display_.setCursor(0, 0);
  display_.print(F("SMART GUARD ["));
  display_.print(mode_label);
  display_.println(F("]"));

  display_.setCursor(0, 9);
  display_.print(F("P:"));
  display_.print(radar.presence_state);
  display_.print(F(" E:"));
  display_.print(radar.movement_energy);
  display_.print(F(" D:"));
  display_.print(dir_label);
  display_.print(F(" IR:"));
  display_.println(ir_obstacle ? F("OBS") : F("CLR"));

  display_.setCursor(0, 18);
  display_.print(F("ST: "));
  display_.println(status_label);

  display_.drawFastHLine(0, 28, OLED_WIDTH, SSD1306_WHITE);

  display_.setTextSize(2);
  display_.setCursor(0, 33);
  if (dht_valid_) {
    char temp_buf[16];
    std::snprintf(temp_buf, sizeof(temp_buf), "T: %.1f C", temperature_c_);
    display_.print(temp_buf);

    display_.setTextSize(1);
    display_.setCursor(0, 54);
    char hum_buf[20];
    std::snprintf(hum_buf, sizeof(hum_buf), "Umidita': %.0f%%", humidity_pct_);
    display_.print(hum_buf);
  } else {
    display_.print(F("T: --.- C"));
    display_.setTextSize(1);
    display_.setCursor(0, 54);
    display_.print(F("Umidita': --% (DHT)"));
  }

  display_.display();
}

}  // namespace smart_guard
