#pragma once

#include <cstddef>
#include <cstdint>

namespace r24bbd1 {

// -----------------------------------------------------------------------------
// Seeed Studio XIAO ESP32-C3 Pinout (R24BBD1 / MR24BSD1 24 GHz Radar)
// -----------------------------------------------------------------------------
// UART1 connected to R24BBD1 / MR24BSD1 @ 9600 bps (8N1)
// XIAO ESP32-C3: D6 = GPIO21 (TX -> Radar RX), D7 = GPIO20 (RX -> Radar TX)
constexpr int SENSOR_TX_PIN = 21;
constexpr int SENSOR_RX_PIN = 20;
constexpr uint32_t SENSOR_BAUD_RATE = 9600;

// Optional digital status pins from R24BBD1 (read-only)
// XIAO ESP32-C3: D9 = GPIO9 (S1), D8 = GPIO8 (S2)
constexpr int SENSOR_S1_PIN = 9;
constexpr int SENSOR_S2_PIN = 8;

// USB CDC serial monitor baud rate
constexpr uint32_t USB_MONITOR_BAUD = 115200;

// -----------------------------------------------------------------------------
// Wi-Fi & micro-ROS Agent Configuration (UDP)
// Shared credentials with firmware_esp32_motor; update AGENT_IP to your PC's IP
// -----------------------------------------------------------------------------
constexpr char WIFI_SSID[] = "S23 di Arjel";
constexpr char WIFI_PASS[] = "123456789";
constexpr char AGENT_IP[] = "10.108.108.201";
constexpr uint16_t AGENT_PORT = 8888;

// -----------------------------------------------------------------------------
// ROS 2 / micro-ROS Interface Names (matches guard_interfaces contract)
// -----------------------------------------------------------------------------
constexpr char NODE_NAME[] = "esp32_sensor_node";
constexpr char TOPIC_RADAR_STATE[] = "/mmwave/state";
constexpr char SRV_GET_STATUS[] = "/sensor/get_status";
constexpr char SRV_RESET_STATS[] = "/sensor/reset_stats";

// -----------------------------------------------------------------------------
// Timing & Executor Constants
// -----------------------------------------------------------------------------
constexpr uint32_t PUBLISH_PERIOD_MS = 100;           // 10 Hz /mmwave/state
constexpr uint32_t SENSOR_ONLINE_TIMEOUT_MS = 5000;   // Valid frame within 5 s
constexpr uint32_t AGENT_PING_INTERVAL_MS = 500;
constexpr int AGENT_PING_TIMEOUT_MS = 100;
constexpr uint8_t AGENT_PING_ATTEMPTS = 1;
constexpr uint32_t EXECUTOR_SPIN_TIMEOUT_MS = 10;
constexpr uint32_t SERIAL_LOG_PERIOD_MS = 2000;

// Exact handle count: 0 subscriptions + 2 services + 1 timer = 3
constexpr size_t EXECUTOR_HANDLES = 3;

}  // namespace r24bbd1
