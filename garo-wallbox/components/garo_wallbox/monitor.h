#pragma once

// Link/staleness monitor: pure logic over an injected millisecond clock.
// Tracks last valid frame and per-group staleness; the hub does all publishing.

#include <array>
#include <cstddef>
#include <cstdint>

#include "scheduler.h"  // elapsed_at_least / reached helpers

namespace garo {

class LinkMonitor {
 public:
  static constexpr size_t kMaxGroups = 16;

  enum class LinkState : uint8_t {
    kUnknown,
    kUp,
    kDegraded,
    kDown,
    kBootloader
  };

  struct Config {
    uint32_t rc_interval_ms = 5000;  // degraded after 3x this without a frame
    uint32_t down_after_ms = 30000;  // down after this without a frame
  };

  void set_config(const Config &config) { config_ = config; }
  const Config &config() const { return config_; }

  // Any validated frame from the parser (response, event, ack-ack).
  void note_valid_frame(uint32_t now_ms) {
    has_valid_frame_ = true;
    last_valid_frame_ms_ = now_ms;
  }
  bool has_valid_frame() const { return has_valid_frame_; }
  uint32_t last_valid_frame_ms() const { return last_valid_frame_ms_; }
  uint32_t last_frame_age_ms(uint32_t now_ms) const {
    return has_valid_frame_ ? now_ms - last_valid_frame_ms_ : 0;
  }

  LinkState link_state(uint32_t now_ms, bool bootloader_active) const {
    if (bootloader_active) return LinkState::kBootloader;
    if (!has_valid_frame_) return LinkState::kUnknown;
    const uint32_t age = now_ms - last_valid_frame_ms_;
    if (age > config_.down_after_ms) return LinkState::kDown;
    if (age > 3 * config_.rc_interval_ms) return LinkState::kDegraded;
    return LinkState::kUp;
  }

  static const char *link_state_name(LinkState state) {
    switch (state) {
      case LinkState::kUnknown:
        return "unknown";
      case LinkState::kUp:
        return "up";
      case LinkState::kDegraded:
        return "degraded";
      case LinkState::kDown:
        return "down";
      case LinkState::kBootloader:
        return "bootloader";
    }
    return "unknown";
  }

  // Per-group validity tracking.  `group` must be < kMaxGroups.
  void note_group_valid(size_t group, uint32_t now_ms) {
    if (group >= kMaxGroups) return;
    group_last_valid_[group] = now_ms;
    group_seen_[group] = true;
    group_stale_published_[group] = false;
  }
  bool group_seen(size_t group) const {
    return group < kMaxGroups && group_seen_[group];
  }
  uint32_t group_last_valid(size_t group) const {
    return group < kMaxGroups ? group_last_valid_[group] : 0;
  }
  bool group_stale_published(size_t group) const {
    return group < kMaxGroups && group_stale_published_[group];
  }
  void set_group_stale_published(size_t group, bool published) {
    if (group < kMaxGroups) group_stale_published_[group] = published;
  }
  // True exactly once per stale episode: value seen before, a non-zero
  // threshold configured, threshold elapsed, and not yet reported.
  bool group_is_stale(size_t group, uint32_t now_ms,
                      uint32_t threshold_ms) const {
    if (group >= kMaxGroups || !group_seen_[group] ||
        group_stale_published_[group] || threshold_ms == 0) {
      return false;
    }
    return elapsed_at_least(now_ms, group_last_valid_[group], threshold_ms);
  }

  void reset() {
    has_valid_frame_ = false;
    last_valid_frame_ms_ = 0;
    group_last_valid_.fill(0);
    group_seen_.fill(false);
    group_stale_published_.fill(false);
  }

 private:
  Config config_{};
  bool has_valid_frame_ = false;
  uint32_t last_valid_frame_ms_ = 0;
  std::array<uint32_t, kMaxGroups> group_last_valid_{};
  std::array<bool, kMaxGroups> group_seen_{};
  std::array<bool, kMaxGroups> group_stale_published_{};
};

}  // namespace garo
