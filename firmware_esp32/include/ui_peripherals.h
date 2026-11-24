#pragma once

#include <Adafruit_SSD1306.h>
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
 * status LED (D32), alarm buzzer (D33), and debounced mode button (D4).
 */
class UiPeripherals {
 public:
  UiPeripherals();

  void begin();
  bool readIrObstacle() const;
  bool pollModeButton(uint32_t now_ms);

  void update(uint32_t now_ms, const char* fsm_state, const RadarStateData& radar,
              bool ir_obstacle, bool agent_connected, bool watchdog_tripped);

  RobotMode mode() const { return mode_; }
  void setMode(RobotMode mode) { mode_ = mode; }

 private:
  void updateLedAndBuzzer(uint32_t now_ms, const char* fsm_state, bool agent_connected);
  void updateOled(uint32_t now_ms, const char* fsm_state, const RadarStateData& radar,
                  bool ir_obstacle, bool agent_connected, bool watchdog_tripped);

  Adafruit_SSD1306 display_;
  bool oled_ready_ = false;
  RobotMode mode_ = RobotMode::AUTO_GUARD;

  int last_raw_btn_ = HIGH;
  int stable_btn_ = HIGH;
  uint32_t last_debounce_ms_ = 0;

  uint32_t last_oled_ms_ = 0;
};

}  // namespace smart_guard
