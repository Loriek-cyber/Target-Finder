#pragma once

#include <Adafruit_SSD1306.h>
#include <DHT.h>
#include <cmath>
#include <cstdint>
#include "config.h"
#include "mr24hpc1_parser.h"

namespace smart_guard {

enum class RobotMode : uint8_t {
  AUTO_GUARD = 0,
  STANDBY_SAFE = 1,
};

/**
 * Manages ESP32 peripherals: digital IR sensor (D34), OLED SSD1306 (D21/D22),
 * DHT11 temperature/humidity sensor (D5), status LED (D32), alarm buzzer (D33),
 * and debounced mode button (D4).
 */
class UiPeripherals {
 public:
  UiPeripherals();

  void begin();
  bool readIrObstacle() const;
  bool pollModeButton(uint32_t now_ms);

  void update(uint32_t now_ms, const char* status_label, const RadarStateData& radar,
              bool ir_obstacle);

  RobotMode mode() const { return mode_; }
  void setMode(RobotMode mode) { mode_ = mode; }

  bool isOledReady() const { return oled_ready_; }
  bool hasDhtReading() const { return dht_valid_; }
  float temperatureC() const { return temperature_c_; }
  float humidityPct() const { return humidity_pct_; }

 private:
  void updateDht(uint32_t now_ms);
  void updateLedAndBuzzer(uint32_t now_ms, const RadarStateData& radar, bool ir_obstacle);
  void updateOled(uint32_t now_ms, const char* status_label, const RadarStateData& radar,
                  bool ir_obstacle);

  Adafruit_SSD1306 display_;
  DHT dht_;
  bool oled_ready_ = false;
  RobotMode mode_ = RobotMode::AUTO_GUARD;

  int last_raw_btn_ = HIGH;
  int stable_btn_ = HIGH;
  uint32_t last_debounce_ms_ = 0;

  uint32_t last_oled_ms_ = 0;
  uint32_t last_dht_ms_ = 0;
  float temperature_c_ = NAN;
  float humidity_pct_ = NAN;
  bool dht_valid_ = false;
};

}  // namespace smart_guard
