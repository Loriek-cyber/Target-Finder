#include "mr24hpc1_parser.h"

namespace smart_guard {

namespace {
constexpr uint8_t kCtrlHumanStatus = 0x80;
constexpr uint8_t kCmdHumanExist = 0x01;
constexpr uint8_t kCmdHumanMove = 0x02;
constexpr uint8_t kCmdHumanSign = 0x03;
constexpr uint8_t kCmdHumanDirect = 0x0B;

constexpr uint8_t kCtrlDetailStatus = 0x08;
constexpr uint8_t kCmdDetailDirect = 0x06;
constexpr uint8_t kCmdDetailSign = 0x07;

int8_t decodeDirection(uint8_t raw) {
  if (raw == 0x01) {
    return 1;  // CA_CLOSE -> approaching
  }
  if (raw == 0x02) {
    return -1;  // CA_AWAY -> moving_away
  }
  return 0;
}
}  // namespace

void Mr24hpc1Parser::reset() {
  resetFrame();
  state_ = RadarStateData{};
  valid_frames_ = 0;
  checksum_errors_ = 0;
  malformed_frames_ = 0;
}

void Mr24hpc1Parser::resetFrame() {
  parse_state_ = ParseState::WAIT_HEAD1;
  ctrl_ = 0;
  cmd_ = 0;
  payload_len_ = 0;
  payload_idx_ = 0;
  running_sum_ = 0;
  expected_checksum_ = 0;
}

bool Mr24hpc1Parser::feedByte(uint8_t byte, uint32_t now_ms) {
  switch (parse_state_) {
    case ParseState::WAIT_HEAD1:
      if (byte == kHead1) {
        running_sum_ = byte;
        parse_state_ = ParseState::WAIT_HEAD2;
      }
      return false;

    case ParseState::WAIT_HEAD2:
      if (byte == kHead2) {
        running_sum_ = static_cast<uint8_t>(running_sum_ + byte);
        parse_state_ = ParseState::READ_CTRL;
      } else if (byte == kHead1) {
        running_sum_ = byte;
      } else {
        resetFrame();
      }
      return false;

    case ParseState::READ_CTRL:
      ctrl_ = byte;
      running_sum_ = static_cast<uint8_t>(running_sum_ + byte);
      parse_state_ = ParseState::READ_CMD;
      return false;

    case ParseState::READ_CMD:
      cmd_ = byte;
      running_sum_ = static_cast<uint8_t>(running_sum_ + byte);
      parse_state_ = ParseState::READ_LEN_H;
      return false;

    case ParseState::READ_LEN_H:
      payload_len_ = static_cast<uint16_t>(byte) << 8;
      running_sum_ = static_cast<uint8_t>(running_sum_ + byte);
      parse_state_ = ParseState::READ_LEN_L;
      return false;

    case ParseState::READ_LEN_L:
      payload_len_ |= static_cast<uint16_t>(byte);
      running_sum_ = static_cast<uint8_t>(running_sum_ + byte);
      if (payload_len_ > kMaxPayloadLen) {
        ++malformed_frames_;
        resetFrame();
        return false;
      }
      payload_idx_ = 0;
      parse_state_ = (payload_len_ == 0) ? ParseState::READ_CHECKSUM
                                         : ParseState::READ_PAYLOAD;
      return false;

    case ParseState::READ_PAYLOAD:
      payload_[payload_idx_++] = byte;
      running_sum_ = static_cast<uint8_t>(running_sum_ + byte);
      if (payload_idx_ >= payload_len_) {
        parse_state_ = ParseState::READ_CHECKSUM;
      }
      return false;

    case ParseState::READ_CHECKSUM:
      expected_checksum_ = byte;
      parse_state_ = ParseState::WAIT_END1;
      return false;

    case ParseState::WAIT_END1:
      if (byte == kTail1) {
        parse_state_ = ParseState::WAIT_END2;
      } else {
        ++malformed_frames_;
        resetFrame();
      }
      return false;

    case ParseState::WAIT_END2:
      if (byte == kTail2) {
        if (running_sum_ == expected_checksum_) {
          ++valid_frames_;
          applyFrame(now_ms);
          resetFrame();
          return true;
        }
        ++checksum_errors_;
      } else {
        ++malformed_frames_;
      }
      resetFrame();
      return false;
  }

  resetFrame();
  return false;
}

void Mr24hpc1Parser::applyFrame(uint32_t now_ms) {
  state_.last_frame_ms = now_ms;

  if (ctrl_ == kCtrlHumanStatus && payload_len_ >= 1) {
    switch (cmd_) {
      case kCmdHumanExist:
        if (payload_[0] == 0x00) {
          state_.presence_state = 0;
          state_.movement_energy = 0;
          state_.direction = 0;
        } else if (payload_[0] == 0x01 && state_.presence_state == 0) {
          state_.presence_state = 1;
        }
        break;

      case kCmdHumanMove:
        if (payload_[0] == 0x00) {
          state_.presence_state = 0;
          state_.movement_energy = 0;
          state_.direction = 0;
        } else if (payload_[0] == 0x01) {
          state_.presence_state = 1;
          state_.direction = 0;
        } else if (payload_[0] == 0x02) {
          state_.presence_state = 2;
        }
        break;

      case kCmdHumanSign:
        state_.movement_energy = (payload_[0] > 100) ? 100 : payload_[0];
        break;

      case kCmdHumanDirect:
        state_.direction = decodeDirection(payload_[0]);
        break;

      default:
        break;
    }
    return;
  }

  if (ctrl_ == kCtrlDetailStatus && payload_len_ >= 1) {
    if (cmd_ == kCmdDetailDirect) {
      state_.direction = decodeDirection(payload_[0]);
    } else if (cmd_ == kCmdDetailSign) {
      state_.movement_energy = (payload_[0] > 100) ? 100 : payload_[0];
    }
  }
}

}  // namespace smart_guard
