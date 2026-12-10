#pragma once

#include <cstddef>
#include <cstdint>

namespace r24bbd1 {

enum class ParseResult : uint8_t {
  IN_PROGRESS = 0,
  FRAME_VALID,
  CRC_MISMATCH,
};

enum class FrameKind : uint8_t {
  OTHER = 0,
  HEART_RATE,
  BREATHING_RATE,
  BREATHING_STATUS,
  PRESENCE,
  PROXIMITY_TREND,
  BODY_SIGN,
  IN_OUT_BED,
  SLEEP_STATE,
};

// Matches guard_interfaces/msg/HumanRadarState PRESENCE_* constants
enum class PresenceState : uint8_t {
  UNOCCUPIED = 0,
  STATIONARY = 1,
  MOVING = 2,
  UNKNOWN = 255,
};

// Matches guard_interfaces/msg/HumanRadarState TREND_* constants
enum class ProximityTrend : int8_t {
  MOVING_AWAY = -1,
  NONE = 0,
  APPROACHING = 1,
};

// Matches guard_interfaces/msg/HumanRadarState BREATH_* constants
enum class BreathingStatus : uint8_t {
  NONE = 0,
  NORMAL = 1,
  RAPID = 2,
  SLOW = 3,
  UNKNOWN = 255,
};

// Matches guard_interfaces/msg/HumanRadarState BED_* constants
enum class BedState : uint8_t {
  OUT_OF_BED = 0,
  IN_BED = 1,
  UNKNOWN = 255,
};

// Matches guard_interfaces/msg/HumanRadarState SLEEP_* constants
enum class SleepState : uint8_t {
  NONE = 0,
  AWAKE = 1,
  LIGHT_SLEEP = 2,
  DEEP_SLEEP = 3,
  UNKNOWN = 255,
};

struct R24bbd1Frame {
  uint8_t raw[64] = {};
  size_t length = 0;
  uint8_t func = 0;
  uint8_t addr1 = 0;
  uint8_t addr2 = 0;
  size_t data_len = 0;
  uint16_t received_crc = 0;
  uint16_t computed_crc = 0;

  const uint8_t* data() const { return &raw[6]; }
};

struct R24bbd1State {
  PresenceState presence = PresenceState::UNKNOWN;
  ProximityTrend proximity = ProximityTrend::NONE;
  uint8_t heart_rate_bpm = 0;
  uint8_t breathing_rate_rpm = 0;
  BreathingStatus breathing_status = BreathingStatus::UNKNOWN;
  float body_sign = 0.0f;
  BedState in_out_bed = BedState::UNKNOWN;
  SleepState sleep_state = SleepState::UNKNOWN;
};

/**
 * Pure C++ non-blocking byte-by-byte UART parser for R24BBD1 / MR24BSD1.
 * Zero Arduino dependencies so it can be unit-tested on the host with g++.
 *
 * Frame format: 0x55 | LEN_L LEN_H | FUNC | ADDR1 | ADDR2 | DATA... | CRC_L CRC_H
 * Total frame length = 1 (start) + LEN, with CRC-16 (poly 0xA001).
 */
class R24bbd1Parser {
 public:
  static constexpr uint8_t kFrameStart = 0x55;
  static constexpr size_t kFrameMaxLen = 64;
  static constexpr size_t kFrameMinLen = 8;

  R24bbd1Parser() = default;

  void reset();
  ParseResult feedByte(uint8_t byte, R24bbd1Frame* out_frame = nullptr);

  static uint16_t calcCrc16(const uint8_t* data, size_t len);
  static FrameKind classifyFrame(const R24bbd1Frame& frame);
  static const char* presenceStr(PresenceState state);
  static const char* proximityStr(ProximityTrend trend);
  static const char* breathingStatusStr(BreathingStatus status);
  static const char* bedStateStr(BedState state);
  static const char* sleepStateStr(SleepState state);

  const R24bbd1State& state() const { return state_; }
  uint32_t validFrames() const { return valid_frames_; }
  uint32_t crcErrors() const { return crc_errors_; }

 private:
  void applyFrame(const R24bbd1Frame& frame);

  uint8_t buf_[kFrameMaxLen] = {};
  size_t idx_ = 0;
  size_t expected_len_ = 0;

  R24bbd1State state_{};
  uint32_t valid_frames_ = 0;
  uint32_t crc_errors_ = 0;
};

}  // namespace r24bbd1
