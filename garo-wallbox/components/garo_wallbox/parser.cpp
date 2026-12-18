#include "parser.h"

#include <cstring>

namespace garo {
namespace {

constexpr char kBootloaderReady[] = "bootloader_ready";  // 16 chars
constexpr char kSlavebootReady[] = "slaveboot_ready";    // 15 chars
constexpr char kBootloaderSlave[] = "bootloader_slave";  // 16 chars

uint8_t advance_match(uint8_t pos, uint8_t byte, const char *target,
                      uint8_t target_len) {
  if (pos < target_len && byte == static_cast<uint8_t>(target[pos])) {
    return static_cast<uint8_t>(pos + 1);
  }
  if (byte == static_cast<uint8_t>(target[0])) {
    return 1;
  }
  return 0;
}

}  // namespace

void StreamParser::reset() {
  state_ = State::kWaitStart;
  boot_match_a_ = 0;
  boot_match_b_ = 0;
  boot_match_c_ = 0;
  bootloader_seen_ = false;
  bootloader_text_ = "none";
  len_hi_ = 0;
  payload_len_ = 0;
  body_needed_ = 0;
  body_pos_ = 0;
  stats_ = Stats{};
  ready_.clear();
}

std::vector<Frame> StreamParser::feed(const uint8_t *data, size_t len) {
  ready_.clear();
  for (size_t i = 0; i < len; ++i) {
    const uint8_t byte = data[i];
    switch (state_) {
      case State::kWaitStart:
        step_wait_start(byte);
        break;
      case State::kHeader:
        if (body_pos_ == 0) {
          len_hi_ = byte;
          body_pos_ = 1;
        } else {
          payload_len_ = static_cast<uint16_t>((len_hi_ << 8) | byte);
          body_pos_ = 0;
          if (payload_len_ > kMaxPayloadLength) {
            // Implausible length: count and resync.
            stats_.length_errors++;
            state_ = State::kWaitStart;
            boot_match_a_ = 0;
            boot_match_b_ = 0;
            boot_match_c_ = 0;
          } else {
            body_needed_ = static_cast<size_t>(payload_len_) + 4;
            state_ = State::kBody;
          }
        }
        break;
      case State::kBody:
        body_[body_pos_++] = byte;
        if (body_pos_ >= body_needed_) {
          finish_body();
          state_ = State::kWaitStart;
          body_pos_ = 0;
          boot_match_a_ = 0;
          boot_match_b_ = 0;
          boot_match_c_ = 0;
        }
        break;
    }
  }
  return ready_;
}

void StreamParser::step_wait_start(uint8_t byte) {
  // Unframed bootloader text is detected before the 0x02 scan.
  boot_match_a_ = advance_match(boot_match_a_, byte, kBootloaderReady,
                                sizeof(kBootloaderReady) - 1);
  boot_match_b_ = advance_match(boot_match_b_, byte, kSlavebootReady,
                                sizeof(kSlavebootReady) - 1);
  boot_match_c_ = advance_match(boot_match_c_, byte, kBootloaderSlave,
                                sizeof(kBootloaderSlave) - 1);
  if (boot_match_a_ == sizeof(kBootloaderReady) - 1) {
    bootloader_seen_ = true;
    bootloader_text_ = "bootloader_ready";
    stats_.bootloader_texts++;
    boot_match_a_ = 0;
    boot_match_b_ = 0;
    boot_match_c_ = 0;
    return;
  }
  if (boot_match_c_ == sizeof(kBootloaderSlave) - 1) {
    bootloader_seen_ = true;
    bootloader_text_ = "bootloader_slave";
    stats_.bootloader_texts++;
    boot_match_a_ = 0;
    boot_match_b_ = 0;
    boot_match_c_ = 0;
    return;
  }
  if (boot_match_b_ == sizeof(kSlavebootReady) - 1) {
    bootloader_seen_ = true;
    bootloader_text_ = "slaveboot_ready";
    stats_.bootloader_texts++;
    boot_match_a_ = 0;
    boot_match_b_ = 0;
    boot_match_c_ = 0;
    return;
  }
  if (byte == kStartMarker) {
    state_ = State::kHeader;
    body_pos_ = 0;
    boot_match_a_ = 0;
    boot_match_b_ = 0;
    boot_match_c_ = 0;
    return;
  }
  stats_.garbage_bytes++;
}

void StreamParser::finish_body() {
  const uint8_t type = body_[0];
  const uint16_t command_id = static_cast<uint16_t>((body_[1] << 8) | body_[2]);
  const size_t total = static_cast<size_t>(payload_len_) + kBaseFrameLength;

  if (type != kTypeResponse && type != kTypeEvent) {
    stats_.type_errors++;
    return;
  }

  // XOR over frame bytes 1..n-2 (byte 0 excluded).
  uint8_t crc = len_hi_;
  crc ^= static_cast<uint8_t>(payload_len_ & 0xFF);
  const size_t xor_len = body_needed_ - 1;  // type..last payload byte
  for (size_t i = 0; i < xor_len; ++i) {
    crc ^= body_[i];
  }
  if (crc != body_[body_needed_ - 1]) {
    stats_.xor_errors++;
    return;
  }

  if (!is_known_command(command_id)) {
    stats_.unknown_commands++;
    return;
  }
  if (total < strict_min_reply_length(command_id)) {
    stats_.min_length_errors++;
    return;
  }

  Frame frame;
  frame.type = type;
  frame.command = static_cast<Command>(command_id);
  frame.payload.assign(body_.begin() + 3, body_.begin() + 3 + payload_len_);
  ready_.push_back(std::move(frame));
  stats_.frames_ok++;
}

}  // namespace garo
