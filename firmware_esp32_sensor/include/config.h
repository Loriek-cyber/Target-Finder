#pragma once

#include <cstdint>

namespace r24bbd1 {

// -----------------------------------------------------------------------------
// Seeed Studio XIAO ESP32-C3 Pinout (R24BBD1 Heart Rate Reader)
// -----------------------------------------------------------------------------
// UART1 collegata al radar R24BBD1 / MR24BSD1 @ 9600 bps (8N1)
// XIAO ESP32-C3: D6 = GPIO21 (TX -> Radar RX), D7 = GPIO20 (RX -> Radar TX)
constexpr int SENSOR_TX_PIN = 21;
constexpr int SENSOR_RX_PIN = 20;
constexpr uint32_t SENSOR_BAUD_RATE = 9600;

// Velocita' monitor seriale USB CDC
constexpr uint32_t USB_MONITOR_BAUD = 115200;

}  // namespace r24bbd1
