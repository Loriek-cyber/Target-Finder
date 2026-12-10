#pragma once

#include <cstddef>
#include <cstdint>

namespace smart_guard {

struct RadarStateData {
  uint8_t presence_state = 0;   // 0 = none, 1 = static, 2 = moving
  uint8_t movement_energy = 0;  // 0 .. 100
  int8_t direction = 0;         // -1 = moving_away, 0 = none, +1 = approaching
  uint32_t last_frame_ms = 0;
};

/**
 * Non-blocking byte-by-byte UART parser for the Seeed Studio MR24HPC1
 * 24 GHz Human Static Presence Module Lite (115200 bps, header 0x53 0x59, tail 0x54 0x43).
 *
 * Pure C++ (no Arduino dependencies) so it can be unit-tested on the host.
 */
class Mr24hpc1Parser {
 public:
  static constexpr uint8_t kHead1 = 0x53;
  static constexpr uint8_t kHead2 = 0x59;
  static constexpr uint8_t kTail1 = 0x54;
  static constexpr uint8_t kTail2 = 0x43;
  static constexpr size_t kMaxPayloadLen = 64;

  Mr24hpc1Parser() = default;

  void reset();

  /**
   * Feed one byte from UART. Returns true when a complete, checksum-valid
   * frame has been parsed.
   */
  bool feedByte(uint8_t byte, uint32_t now_ms);

  const RadarStateData& state() const { return state_; }
  uint32_t validFrames() const { return valid_frames_; }
  uint32_t checksumErrors() const { return checksum_errors_; }
  uint32_t malformedFrames() const { return malformed_frames_; }

 private:
  enum class ParseState : uint8_t {
    WAIT_HEAD1 = 0,
    WAIT_HEAD2,
    READ_CTRL,
    READ_CMD,
    READ_LEN_H,
    READ_LEN_L,
    READ_PAYLOAD,
    READ_CHECKSUM,
    WAIT_END1,
    WAIT_END2,
  };

  void resetFrame();
  void applyFrame(uint32_t now_ms);

  ParseState parse_state_ = ParseState::WAIT_HEAD1;
  uint8_t ctrl_ = 0;
  uint8_t cmd_ = 0;
  uint16_t payload_len_ = 0;
  uint16_t payload_idx_ = 0;
  uint8_t payload_[kMaxPayloadLen] = {};
  uint8_t running_sum_ = 0;
  uint8_t expected_checksum_ = 0;

  RadarStateData state_{};
  uint32_t valid_frames_ = 0;
  uint32_t checksum_errors_ = 0;
  uint32_t malformed_frames_ = 0;
};

}  // namespace smart_guard
