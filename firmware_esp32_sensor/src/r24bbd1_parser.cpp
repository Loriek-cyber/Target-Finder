#include "r24bbd1_parser.h"

#include <cstring>

namespace r24bbd1 {

namespace {

PresenceState decodePresencePattern(const uint8_t* d) {
  // MR24BSD1 manual: Nobody 00 FF FF, Static 01 00 FF, Movement 01 01 01
  if (d[0] == 0x00 && d[1] == 0xFF && d[2] == 0xFF) return PresenceState::UNOCCUPIED;
  if (d[0] == 0x01 && d[1] == 0x00 && d[2] == 0xFF) return PresenceState::STATIONARY;
  if (d[0] == 0x01 && d[1] == 0x01 && d[2] == 0x01) return PresenceState::MOVING;
  return PresenceState::UNKNOWN;
}

ProximityTrend decodeProximityPattern(const uint8_t* d) {
  // MR24BSD1 manual (func=0x04, addr1=0x03, addr2=0x07):
  // 01 01 01 = none, 01 01 02 = approaching, 01 01 03 = moving away
  if (d[0] != 0x01 || d[1] != 0x01) {
    return ProximityTrend::UNKNOWN;
  }
  switch (d[2]) {
    case 0x01:
      return ProximityTrend::NONE;
    case 0x02:
      return ProximityTrend::APPROACHING;
    case 0x03:
      return ProximityTrend::MOVING_AWAY;
    default:
      return ProximityTrend::UNKNOWN;
  }
}

}  // namespace

void R24bbd1Parser::reset() {
  idx_ = 0;
  expected_len_ = 0;
  state_ = R24bbd1State{};
  valid_frames_ = 0;
  crc_errors_ = 0;
}

uint16_t R24bbd1Parser::calcCrc16(const uint8_t* data, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; ++i) {
    crc ^= data[i];
    for (int b = 0; b < 8; ++b) {
      if (crc & 0x0001) {
        crc = static_cast<uint16_t>((crc >> 1) ^ 0xA001);
      } else {
        crc >>= 1;
      }
    }
  }
  return crc;
}

FrameKind R24bbd1Parser::classifyFrame(const R24bbd1Frame& frame) {
  // Heart rate: addr1=0x06, addr2=0x01 (1 byte bpm)
  if (frame.addr1 == 0x06 && frame.addr2 == 0x01 && frame.data_len >= 1) {
    return FrameKind::HEART_RATE;
  }
  // Breathing rate: addr1=0x01, addr2=0x01 (1 byte rpm)
  if (frame.addr1 == 0x01 && frame.addr2 == 0x01 && frame.data_len >= 1) {
    return FrameKind::BREATHING_RATE;
  }
  // Human presence: environment status (0x05,0x05 or 0x03,0x05) or heartbeat pack (0x05,0x01)
  if (frame.data_len >= 3 &&
      ((frame.addr1 == 0x05 && frame.addr2 == 0x05) ||
       (frame.addr1 == 0x03 && frame.addr2 == 0x05) ||
       (frame.addr1 == 0x05 && frame.addr2 == 0x01)) &&
      decodePresencePattern(frame.data()) != PresenceState::UNKNOWN) {
    return FrameKind::PRESENCE;
  }
  // Approaching / moving away trend: func=0x04, addr1=0x03, addr2=0x07 (3 bytes: 01 01 XX)
  if (frame.func == 0x04 && frame.addr1 == 0x03 && frame.addr2 == 0x07 &&
      frame.data_len >= 3 &&
      decodeProximityPattern(frame.data()) != ProximityTrend::UNKNOWN) {
    return FrameKind::PROXIMITY_TREND;
  }
  // Body movement amplitude (motor signs): addr1=0x03, addr2=0x06 (4-byte IEEE-754 float)
  if (frame.addr1 == 0x03 && frame.addr2 == 0x06 && frame.data_len >= 4) {
    return FrameKind::BODY_SIGN;
  }
  return FrameKind::OTHER;
}

const char* R24bbd1Parser::presenceStr(PresenceState state) {
  switch (state) {
    case PresenceState::UNOCCUPIED:
      return "unoccupied";
    case PresenceState::STATIONARY:
      return "someone stationary";
    case PresenceState::MOVING:
      return "someone moving";
    default:
      return "unknown";
  }
}

const char* R24bbd1Parser::proximityStr(ProximityTrend trend) {
  switch (trend) {
    case ProximityTrend::NONE:
      return "none";
    case ProximityTrend::APPROACHING:
      return "approaching";
    case ProximityTrend::MOVING_AWAY:
      return "moving away";
    default:
      return "unknown";
  }
}

ParseResult R24bbd1Parser::feedByte(uint8_t byte, R24bbd1Frame* out_frame) {
  if (idx_ == 0) {
    if (byte == kFrameStart) {
      buf_[idx_++] = byte;
    }
    return ParseResult::IN_PROGRESS;
  }

  if (idx_ < kFrameMaxLen) {
    buf_[idx_++] = byte;
  }

  if (idx_ == 3) {
    // LEN counts every byte after start byte, including LEN_L/LEN_H themselves.
    const uint16_t len_field =
        static_cast<uint16_t>(buf_[1] | (static_cast<uint16_t>(buf_[2]) << 8));
    expected_len_ = 1u + len_field;
    if (expected_len_ > kFrameMaxLen || expected_len_ < kFrameMinLen) {
      idx_ = 0;
      expected_len_ = 0;
      return ParseResult::IN_PROGRESS;
    }
  }

  if (expected_len_ > 0 && idx_ >= expected_len_) {
    const size_t total_len = idx_;
    const uint16_t received_crc = static_cast<uint16_t>(
        buf_[total_len - 2] | (static_cast<uint16_t>(buf_[total_len - 1]) << 8));
    const uint16_t computed_crc = calcCrc16(buf_, total_len - 2);

    R24bbd1Frame frame{};
    std::memcpy(frame.raw, buf_, total_len);
    frame.length = total_len;
    frame.func = buf_[3];
    frame.addr1 = buf_[4];
    frame.addr2 = buf_[5];
    frame.data_len = total_len - 8;
    frame.received_crc = received_crc;
    frame.computed_crc = computed_crc;

    idx_ = 0;
    expected_len_ = 0;

    if (out_frame != nullptr) {
      *out_frame = frame;
    }

    if (received_crc == computed_crc) {
      ++valid_frames_;
      applyFrame(frame);
      return ParseResult::FRAME_VALID;
    }

    ++crc_errors_;
    return ParseResult::CRC_MISMATCH;
  }

  return ParseResult::IN_PROGRESS;
}

void R24bbd1Parser::applyFrame(const R24bbd1Frame& frame) {
  const uint8_t* data = frame.data();
  switch (classifyFrame(frame)) {
    case FrameKind::HEART_RATE:
      state_.heart_rate_bpm = data[0];
      break;
    case FrameKind::BREATHING_RATE:
      state_.breathing_rate_rpm = data[0];
      break;
    case FrameKind::PRESENCE:
      state_.presence = decodePresencePattern(data);
      if (state_.presence == PresenceState::UNOCCUPIED) {
        state_.proximity = ProximityTrend::NONE;
      }
      break;
    case FrameKind::PROXIMITY_TREND:
      state_.proximity = decodeProximityPattern(data);
      break;
    case FrameKind::BODY_SIGN: {
      float val = 0.0f;
      std::memcpy(&val, data, sizeof(float));
      state_.body_sign = val;
      break;
    }
    case FrameKind::OTHER:
      break;
  }
}

}  // namespace r24bbd1
