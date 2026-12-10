#include <Arduino.h>
#include <HardwareSerial.h>

#include "config.h"
#include "r24bbd1_parser.h"

namespace {

HardwareSerial RadarSerial(1);
r24bbd1::R24bbd1Parser g_parser;

}  // namespace

void setup() {
  Serial.begin(r24bbd1::USB_MONITOR_BAUD);
  // Brief wait for USB CDC serial on XIAO ESP32-C3 (non-blocking if unplugged)
  const uint32_t t0 = millis();
  while (!Serial && (millis() - t0) < 2000) {
    delay(10);
  }

  RadarSerial.begin(r24bbd1::SENSOR_BAUD_RATE, SERIAL_8N1,
                    r24bbd1::SENSOR_RX_PIN, r24bbd1::SENSOR_TX_PIN);
  g_parser.reset();

  Serial.println("R24BBD1 reader ready (heart rate, breathing, presence, proximity)");
}

void loop() {
  while (RadarSerial.available() > 0) {
    const int raw_byte = RadarSerial.read();
    if (raw_byte < 0) {
      break;
    }

    r24bbd1::R24bbd1Frame frame{};
    const auto res = g_parser.feedByte(static_cast<uint8_t>(raw_byte), &frame);
    if (res != r24bbd1::ParseResult::FRAME_VALID) {
      continue;
    }

    const auto& st = g_parser.state();
    switch (r24bbd1::R24bbd1Parser::classifyFrame(frame)) {
      case r24bbd1::FrameKind::HEART_RATE:
        Serial.printf("[heart rate] %u bpm\n", st.heart_rate_bpm);
        break;
      case r24bbd1::FrameKind::BREATHING_RATE:
        Serial.printf("[breathing] %u rpm\n", st.breathing_rate_rpm);
        break;
      case r24bbd1::FrameKind::PRESENCE:
        Serial.printf("[presence] %s\n",
                      r24bbd1::R24bbd1Parser::presenceStr(st.presence));
        break;
      case r24bbd1::FrameKind::PROXIMITY_TREND:
        Serial.printf("[proximity] %s\n",
                      r24bbd1::R24bbd1Parser::proximityStr(st.proximity));
        break;
      case r24bbd1::FrameKind::BODY_SIGN:
        Serial.printf("[body sign] %.2f\n", st.body_sign);
        break;
      case r24bbd1::FrameKind::OTHER:
        break;
    }
  }
}
