#pragma once

#include <Arduino.h>
#include <cstdint>

namespace smart_guard {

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

// Sensore temperatura/umidita' DHT11 (modulo 3-pin con pull-up integrata)
constexpr uint8_t PIN_DHT11 = 4;                // D4 (libero con i motori su TX2/D5/D18/D19)
constexpr uint32_t DHT_READ_PERIOD_MS = 2000;   // Intervallo minimo di campionamento DHT11

// Indicatori e controllo locale
// Nota: disabilitati (-1) perche' GPIO32 e GPIO33 sono attualmente cablati sui motori.
constexpr int8_t PIN_STATUS_LED = -1;
constexpr int8_t PIN_BUZZER = -1;
constexpr uint8_t PIN_MODE_BUTTON = 4;   // D4 (INPUT_PULLUP, attivo LOW)
constexpr uint32_t BUTTON_DEBOUNCE_MS = 50;

// Test singolo motorino (coppia D18/D19: nessun conflitto con OLED D21/D22 o DHT11 D5)
constexpr uint8_t TEST_MOTOR_PIN_FWD = 18;    // D18 - impulso avanti
constexpr uint8_t TEST_MOTOR_PIN_REV = 19;    // D19 - impulso indietro
constexpr uint32_t TEST_MOTOR_PULSE_MS = 1500; // Durata impulso / pausa (ms)

// -----------------------------------------------------------------------------
// Radar UART2 (Seeed Studio MR24HPC1 @ 115200 bps)
// (MR24HPC1 TX -> ESP32 RADAR_RX_PIN, MR24HPC1 RX -> ESP32 RADAR_TX_PIN)
// -----------------------------------------------------------------------------
constexpr uint8_t RADAR_RX_PIN = 16;  // UART2 RX (GPIO16 / RX2)
constexpr uint8_t RADAR_TX_PIN = 17;  // UART2 TX (GPIO17 / TX2)
constexpr uint32_t RADAR_BAUDRATE = 115200;

// -----------------------------------------------------------------------------
// Motor Control 8-Pin Parametric Abstraction
// I default seguenti evitano i pin di boot critici (0, 2, 12, 15), flash (6..11),
// input-only (34..39) e le periferiche gia' assegnate (4, 5, 16, 17, 21, 22, 32, 33).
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
    /* fl_in1 */ 5,   // D5  - Anteriore Sinistra Avanti
    /* fl_in2 */ 17,  // TX2 - Anteriore Sinistra Indietro
    /* rl_in1 */ 18,  // D18 - Posteriore Sinistra Avanti
    /* rl_in2 */ 19,  // D19 - Posteriore Sinistra Indietro
    /* fr_in1 */ 14,  // D14 - Anteriore Destra Avanti
    /* fr_in2 */ 27,  // D27 - Anteriore Destra Indietro
    /* rr_in1 */ 25,  // D25 - Posteriore Destra Avanti
    /* rr_in2 */ 26,  // D26 - Posteriore Destra Indietro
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

// Frequenze loop & telemetria seriale
constexpr uint32_t UI_REFRESH_PERIOD_MS = 200;     // 5 Hz OLED/LED/Buzzer
constexpr uint32_t SERIAL_LOG_PERIOD_MS = 2000;    // Log seriale ogni 2 s

}  // namespace smart_guard
