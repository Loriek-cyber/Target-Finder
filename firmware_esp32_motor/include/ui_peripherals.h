#pragma once

#include <Adafruit_SSD1306.h>
#include <DHT.h>
#include <cstdint>

#include "config.h"

namespace smart_guard {

enum class RobotMode : uint8_t {
  AUTO_GUARD = 0,
  STANDBY_SAFE = 1,
};

struct UiStatusSnapshot {
  const char* fsm_state = "INIT";
  const char* ip_address = "0.0.0.0";
  bool agent_connected = false;
  bool motors_enabled = true;
  bool estop_active = false;
  bool watchdog_tripped = true;
  bool ir_obstacle = false;
};

/**
 * Thin I/O manager for local ESP32-S chassis peripherals:
 * - Digital IR obstacle sensor (GPIO34)
 * - Debounced local mode button (GPIO4)
 * - Optional DHT11 sensor (GPIO23, disabled if < 0)
 * - I2C SSD1306 OLED display (GPIO21/GPIO22)
 * - Optional status LED / buzzer (disabled when < 0)
 */
class UiPeripherals {
 public:
  UiPeripherals();

  void begin();
  bool readIrObstacle() const;
  bool pollModeButton(uint32_t now_ms);
  void update(uint32_t now_ms, const UiStatusSnapshot& status);

  RobotMode mode() const { return mode_; }
  void setMode(RobotMode mode) { mode_ = mode; }

  bool isOledReady() const { return oled_ready_; }
  bool hasDhtReading() const { return dht_valid_; }
  float temperatureC() const { return dht_valid_ ? temperature_c_ : 0.0f; }
  float humidityPct() const { return dht_valid_ ? humidity_pct_ : 0.0f; }

 private:
  void updateDht(uint32_t now_ms);
  void updateLedAndBuzzer(uint32_t now_ms, const UiStatusSnapshot& status);
  void updateOled(uint32_t now_ms, const UiStatusSnapshot& status);

  Adafruit_SSD1306 display_;
  DHT dht_;
  bool oled_ready_ = false;
  RobotMode mode_ = RobotMode::AUTO_GUARD;

  int last_raw_btn_ = HIGH;
  int stable_btn_ = HIGH;
  uint32_t last_debounce_ms_ = 0;

  uint32_t last_oled_ms_ = 0;
  uint32_t last_dht_ms_ = 0;
  float temperature_c_ = 0.0f;
  float humidity_pct_ = 0.0f;
  bool dht_valid_ = false;
};

}  // namespace smart_guard
