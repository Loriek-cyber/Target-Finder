#pragma once

#include <Arduino.h>
#include <cstdint>

namespace smart_guard {

// -----------------------------------------------------------------------------
// Wi-Fi & micro-ROS Agent Configuration (UDP)
// -----------------------------------------------------------------------------
constexpr char WIFI_SSID[] = "S23 di Arjel";
constexpr char WIFI_PASS[] = "123456789";

// IP address of the PC running micro_ros_agent (udp4 --port 8888)
constexpr uint8_t AGENT_IP_0 = 10;
constexpr uint8_t AGENT_IP_1 = 108;
constexpr uint8_t AGENT_IP_2 = 108;
constexpr uint8_t AGENT_IP_3 = 201;
constexpr uint16_t AGENT_PORT = 8888;

// micro-ROS node, topics & services (matching ros2_ws/src/guard_interfaces contract)
constexpr char NODE_NAME[] = "esp32_motor_node";
constexpr char TOPIC_CMD_VEL[] = "/cmd_vel";
constexpr char TOPIC_FSM_STATE[] = "/guard/fsm_state";
constexpr char TOPIC_MOTOR_STATUS[] = "/motor/status";
constexpr char SRV_EMERGENCY_STOP[] = "/motor/emergency_stop";
constexpr char SRV_SET_ENABLED[] = "/motor/set_enabled";

// -----------------------------------------------------------------------------
// Verified 4-Wheel Mecanum Pinout (ESP32-S 38-pin)
// First pin = FORWARD, second pin = REVERSE, followed by LEDC PWM channels.
// Reserved motor GPIOs: {5, 14, 17, 18, 19, 25, 26, 27}
// -----------------------------------------------------------------------------
struct WheelPins {
  uint8_t fwd;
  uint8_t rev;
  uint8_t ch_fwd;
  uint8_t ch_rev;
};

constexpr WheelPins WHEEL_FL = {5, 17, 0, 1};   // Front-Left:  D5 fwd, TX2 (GPIO17) rev
constexpr WheelPins WHEEL_FR = {14, 27, 2, 3};  // Front-Right: D14 fwd, D27 rev
constexpr WheelPins WHEEL_RL = {18, 19, 4, 5};  // Rear-Left:   D18 fwd, D19 rev
constexpr WheelPins WHEEL_RR = {25, 26, 6, 7};  // Rear-Right:  D25 fwd, D26 rev

constexpr bool MOTOR_INVERT_LEFT = false;
constexpr bool MOTOR_INVERT_RIGHT = false;

// Verified PWM & Mecanum safety parameters
constexpr uint32_t MOTOR_PWM_FREQ_HZ = 2000;  // 2 kHz: compatible with DC motor drivers
constexpr uint8_t MOTOR_PWM_RES_BITS = 8;     // 0..255
constexpr uint8_t MOTOR_PWM_MAX_DUTY = 255;
constexpr float MOTOR_DEADZONE = 0.08f;

constexpr float MAX_LINEAR_X_MPS = 0.50f;
constexpr float MAX_LINEAR_Y_MPS = 0.50f;
constexpr float MAX_ANGULAR_Z_RADPS = 1.50f;
constexpr uint32_t CMD_VEL_WATCHDOG_MS = 500;

// -----------------------------------------------------------------------------
// Peripherals Pinout (ZERO overlap with motor pins {5,14,17,18,19,25,26,27})
// Set any optional peripheral pin to -1 to disable it.
// -----------------------------------------------------------------------------
// Digital IR obstacle sensor (GPIO34 is input-only without internal pull-up; active LOW)
constexpr int8_t PIN_IR_OBSTACLE = 34;
constexpr uint8_t IR_OBSTACLE_ACTIVE_LEVEL = LOW;

// SSD1306 0.96" I2C OLED display (128x64)
constexpr uint8_t PIN_OLED_SDA = 21;  // D21
constexpr uint8_t PIN_OLED_SCL = 22;  // D22
constexpr uint8_t OLED_I2C_ADDR = 0x3C;
constexpr uint8_t OLED_WIDTH = 128;
constexpr uint8_t OLED_HEIGHT = 64;

// Local physical standby/auto mode button (D4, INPUT_PULLUP, active LOW)
constexpr int8_t PIN_MODE_BUTTON = 4;
constexpr uint32_t BUTTON_DEBOUNCE_MS = 50;

// DHT11 temperature/humidity sensor (moved from D4 to D23 to avoid conflict with mode button)
constexpr int8_t PIN_DHT11 = 23;
constexpr uint32_t DHT_READ_PERIOD_MS = 2000;

// Optional status LED & buzzer (disabled by default; GPIO32/GPIO33 are free if wired)
constexpr int8_t PIN_STATUS_LED = -1;
constexpr int8_t PIN_BUZZER = -1;

// -----------------------------------------------------------------------------
// Timing Periods (ms)
// -----------------------------------------------------------------------------
constexpr uint32_t STATUS_PUBLISH_PERIOD_MS = 100;   // 10 Hz /motor/status
constexpr uint32_t UI_REFRESH_PERIOD_MS = 200;       // 5 Hz OLED/LED/Buzzer
constexpr uint32_t AGENT_PING_WAIT_MS = 500;         // Ping interval while waiting for agent
constexpr uint32_t AGENT_PING_CONNECTED_MS = 2000;   // Keepalive ping interval when connected

}  // namespace smart_guard
