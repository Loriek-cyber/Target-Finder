#pragma once

#include <Arduino.h>
#include <IPAddress.h>
#include <cstdint>

namespace smart_guard {

// -----------------------------------------------------------------------------
// Wi-Fi & micro-ROS Agent Network Settings
// TODO: Aggiornare SSID, password e IP del PC dove gira `micro_ros_agent`.
// -----------------------------------------------------------------------------
constexpr char WIFI_SSID[] = "YOUR_WIFI_SSID";
constexpr char WIFI_PASSWORD[] = "YOUR_WIFI_PASSWORD";
inline const IPAddress AGENT_IP(192, 168, 1, 100);
constexpr size_t AGENT_PORT = 8888;
constexpr char ROS_NODE_NAME[] = "esp32_smart_guard";

// -----------------------------------------------------------------------------
// Peripherals Pinout (ESP32-S 38-pin LAFVIN)
// -----------------------------------------------------------------------------
// Sensore ostacoli IR digitale (D34, attivo LOW; GPIO34 e' input-only senza pull-up interno)
constexpr uint8_t PIN_IR_OBSTACLE = 34;
constexpr uint8_t IR_OBSTACLE_ACTIVE_LEVEL = LOW;

// Display OLED I2C 0.96" SSD1306 (128x64)
constexpr uint8_t PIN_OLED_SDA = 21;  // D21
constexpr uint8_t PIN_OLED_SCL = 22;  // D22
constexpr uint8_t OLED_I2C_ADDR = 0x3C;
constexpr uint8_t OLED_WIDTH = 128;
constexpr uint8_t OLED_HEIGHT = 64;

// Indicatori e controllo locale
constexpr uint8_t PIN_STATUS_LED = 32;   // D32
constexpr uint8_t PIN_BUZZER = 33;       // D33
constexpr uint8_t PIN_MODE_BUTTON = 4;   // D4 (INPUT_PULLUP, attivo LOW)
constexpr uint32_t BUTTON_DEBOUNCE_MS = 50;

// -----------------------------------------------------------------------------
// Radar UART2 (Seeed Studio MR24HPC1 @ 115200 bps)
// TODO: Verificare i pin RX/TX in base al cablaggio definitivo ESP32 <-> MR24HPC1
// (MR24HPC1 TX -> ESP32 RADAR_RX_PIN, MR24HPC1 RX -> ESP32 RADAR_TX_PIN).
// Nota: MR24HPC1 richiede alimentazione a 5V; verificare compatibilita' livelli UART (3.3V).
// -----------------------------------------------------------------------------
constexpr uint8_t RADAR_RX_PIN = 16;  // UART2 RX (GPIO16 / RX2)
constexpr uint8_t RADAR_TX_PIN = 17;  // UART2 TX (GPIO17 / TX2)
constexpr uint32_t RADAR_BAUDRATE = 115200;

// -----------------------------------------------------------------------------
// Motor Control 8-Pin Parametric Abstraction
// TODO: Sostituire i GPIO segnaposto qui sotto con la mappatura esatta degli 8 pin
// della scheda driver/macchinina mobile una volta completato il cablaggio.
// I default seguenti evitano i pin di boot critici (0, 2, 12, 15), flash (6..11),
// input-only (34..39) e le periferiche gia' assegnate (4, 16, 17, 21, 22, 32, 33).
// -----------------------------------------------------------------------------
struct MotorPinMap {
  // Lato sinistro: coppia di pin per ruota anteriore sinistra (FL) e posteriore sinistra (RL)
  uint8_t fl_in1;
  uint8_t fl_in2;
  uint8_t rl_in1;
  uint8_t rl_in2;

  // Lato destro: coppia di pin per ruota anteriore destra (FR) e posteriore destra (RR)
  uint8_t fr_in1;
  uint8_t fr_in2;
  uint8_t rr_in1;
  uint8_t rr_in2;

  // Flag inversione polarita' lato sinistro/destro (utile se un motore gira al contrario)
  bool invert_left;
  bool invert_right;
};

constexpr MotorPinMap MOTOR_PINS = {
    /* fl_in1 */ 25,
    /* fl_in2 */ 26,
    /* rl_in1 */ 27,
    /* rl_in2 */ 14,
    /* fr_in1 */ 13,
    /* fr_in2 */ 18,
    /* rr_in1 */ 19,
    /* rr_in2 */ 23,
    /* invert_left  */ false,
    /* invert_right */ false,
};

// Parametri PWM & cinematica differenziale + Watchdog di sicurezza
constexpr uint32_t MOTOR_PWM_FREQ_HZ = 20000;
constexpr uint8_t MOTOR_PWM_RES_BITS = 8;
constexpr uint8_t MOTOR_PWM_MAX_DUTY = 255;

constexpr float MAX_LINEAR_SPEED_MPS = 0.50f;
constexpr float MAX_ANGULAR_SPEED_RADPS = 1.50f;
constexpr uint32_t CMD_VEL_WATCHDOG_MS = 500;

// Frequenze loop & pubblicazione telemetria
constexpr uint32_t RADAR_PUBLISH_PERIOD_MS = 100;  // 10 Hz
constexpr uint32_t UI_REFRESH_PERIOD_MS = 150;     // ~6.6 Hz OLED/LED/Buzzer

}  // namespace smart_guard
