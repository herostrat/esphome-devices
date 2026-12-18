#pragma once

// Non-blocking AVR -> Pi stream parser.
//
// Length-driven state machine: garbage before a 0x02 start marker is
// discarded and counted; body bytes are never rescanned (payloads may
// contain 0x02). Strict validation: length <= 512, type 'A'/'I', XOR, and
// per-command minimum length. Command matching is the transaction
// manager's job.
//
// Unframed bootloader text ("bootloader_ready", "bootloader_slave",
// "slaveboot_ready") is detected and surfaced; there is no firmware-update
// path. Tolerates arbitrary chunking, including one byte at a time.

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "frame.h"

namespace garo {

class StreamParser {
 public:
  struct Stats {
    uint32_t frames_ok = 0;
    uint32_t xor_errors = 0;
    uint32_t length_errors = 0;      // declared length > kMaxPayloadLength
    uint32_t type_errors = 0;        // 'D' or unknown type byte
    uint32_t min_length_errors = 0;  // below strict per-command minimum
    uint32_t unknown_commands = 0;   // valid XOR but unknown command ID
    uint32_t garbage_bytes = 0;      // resync discards in WAIT_START
    uint32_t bootloader_texts = 0;
  };

  // Feed a chunk; returns every frame completed by it (possibly empty).
  std::vector<Frame> feed(const uint8_t *data, size_t len);

  const Stats &stats() const { return stats_; }
  bool bootloader_seen() const { return bootloader_seen_; }
  const char *bootloader_text() const { return bootloader_text_; }
  void reset();

 private:
  enum class State : uint8_t { kWaitStart, kHeader, kBody };

  void step_wait_start(uint8_t byte);
  void finish_body();

  State state_ = State::kWaitStart;
  // Prefix-match state for "bootloader_ready" (16), "bootloader_slave"
  // (16) and "slaveboot_ready" (15).
  uint8_t boot_match_a_ = 0;
  uint8_t boot_match_b_ = 0;
  uint8_t boot_match_c_ = 0;
  bool bootloader_seen_ = false;
  const char *bootloader_text_ = "none";

  uint8_t len_hi_ = 0;
  uint16_t payload_len_ = 0;
  size_t body_needed_ = 0;
  size_t body_pos_ = 0;
  // body = type(1) + cmd(2) + payload(<=512) + xor(1)
  std::array<uint8_t, kMaxPayloadLength + 4> body_{};

  Stats stats_{};
  std::vector<Frame> ready_;
};

}  // namespace garo
