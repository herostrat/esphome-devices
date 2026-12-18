#include "scheduler.h"

#include <cstring>

namespace garo {

Command poll_command_id(PollCommand cmd) {
  switch (cmd) {
    case PollCommand::kRc:
      return Command::kChargingState;
    case PollCommand::kRs:
      return Command::kSystemStatus;
    case PollCommand::kRe:
      return Command::kEnergyMeter;
    case PollCommand::kRa:
      return Command::kChargeLimits;
    case PollCommand::kId:
      return Command::kId;
    case PollCommand::kBm:
      return Command::kFirmwareVersion;
    case PollCommand::kHy:
      return Command::kRfidReaderPresent;
    case PollCommand::kConfig:
      return Command::kConfig;
    case PollCommand::kRt:
      return Command::kRtc;
    case PollCommand::kEc:
      return Command::kLoadBalance101;
    case PollCommand::kRl:
      return Command::kLoadBalanceConfig;
    case PollCommand::kWq:
      return Command::kMinChargeLimits;
  }
  return Command::kSystemStatus;
}

uint32_t PollScheduler::interval_for(PollCommand cmd) const {
  switch (cmd) {
    case PollCommand::kRc:
      return intervals_.rc_ms;
    case PollCommand::kRs:
      return intervals_.rs_ms;
    case PollCommand::kRe:
      return re_interval_ms();
    case PollCommand::kRa:
      return intervals_.ra_ms;
    case PollCommand::kId:
      return intervals_.id_ms;
    case PollCommand::kHy:
      return intervals_.hy_ms;
    case PollCommand::kConfig:
      return intervals_.config_ms;
    case PollCommand::kEc:
      return intervals_.ec_ms;
    case PollCommand::kRl:
      return intervals_.rl_ms;
    case PollCommand::kBm:
    case PollCommand::kRt:
    case PollCommand::kWq:
      return 0;  // boot-only commands
  }
  return 0;
}

bool PollScheduler::gate_allows_boot(PollCommand cmd) const {
  // wq needs the firmware version, rl needs the master-mode verdict.
  switch (cmd) {
    case PollCommand::kBm:
      return serial_known_;
    case PollCommand::kRl:
      return serial_known_ && master_known_ && rl_applicable();
    case PollCommand::kWq:
      return serial_known_ && firmware_known_ && wq_applicable();
    case PollCommand::kEc:
      return firmware_known_ && ec_applicable();
    default:
      return true;
  }
}

bool PollScheduler::gate_definitively_closed(PollCommand cmd) const {
  // Closed once the dependency is known-negative or was parked after
  // repeated failures; otherwise it stays pending.
  switch (cmd) {
    case PollCommand::kEc:
      return (firmware_known_ && !ec_applicable()) ||
             (!firmware_known_ &&
              boot_failures_[kSlot(PollCommand::kId)] >= kMaxBootFailures);
    case PollCommand::kWq:
      return (firmware_known_ && !wq_applicable()) ||
             (!firmware_known_ &&
              boot_failures_[kSlot(PollCommand::kId)] >= kMaxBootFailures);
    case PollCommand::kRl:
      return (master_known_ && !rl_applicable()) ||
             (!master_known_ &&
              boot_failures_[kSlot(PollCommand::kConfig)] >= kMaxBootFailures);
    case PollCommand::kBm:
      return false;  // serial_known is guaranteed by boot-ident completion
    default:
      return false;
  }
}

void PollScheduler::note_first_seen(uint32_t now_ms) {
  if (!has_first_seen_) {
    first_seen_ms_ = now_ms;
    has_first_seen_ = true;
  }
}

bool PollScheduler::boot_deadline_expired(uint32_t now_ms) const {
  return has_first_seen_ &&
         elapsed_at_least(now_ms, first_seen_ms_, boot_deadline_ms_);
}

void PollScheduler::record_failure(PollCommand cmd, uint32_t now_ms) {
  const size_t slot = kSlot(cmd);
  if (fail_count_[slot] < 250) fail_count_[slot]++;
  // Backoff: 1x, 2x, 4x, capped at 8x; boot-only uses a 60 s base.
  const uint32_t base = interval_for(cmd) != 0 ? interval_for(cmd) : 60000;
  const uint8_t shift = fail_count_[slot] - 1 > 3 ? 3 : fail_count_[slot] - 1;
  not_before_[slot] = now_ms + base * (1u << shift);
}

bool PollScheduler::boot_info_settled() const {
  for (bool pending : boot_pending_) {
    if (pending) return false;
  }
  return true;
}

void PollScheduler::enter_boot_info() {
  phase_ = Phase::kBootInfo;
  boot_pending_.fill(false);
  boot_retry_after_.fill(0);
  boot_failures_.fill(0);
  // One-shot boot-info set; gated commands wait for their dependency.
  const PollCommand kBootInfo[] = {PollCommand::kConfig, PollCommand::kId,
                                   PollCommand::kBm,     PollCommand::kRa,
                                   PollCommand::kRe,     PollCommand::kHy,
                                   PollCommand::kRt,     PollCommand::kWq,
                                   PollCommand::kEc,     PollCommand::kRl};
  for (PollCommand cmd : kBootInfo) {
    boot_pending_[kSlot(cmd)] = true;
  }
}

void PollScheduler::enter_steady(uint32_t now_ms) {
  phase_ = Phase::kSteady;
  // Unissued commands start their steady clock now.
  for (size_t i = 0; i < kCount; ++i) {
    if (!has_last_[i]) {
      last_issued_[i] = now_ms;
      has_last_[i] = true;
    }
  }
}

std::optional<PollCommand> PollScheduler::next_due(uint32_t now_ms) {
  note_first_seen(now_ms);
  // On boot deadline, fall back to steady polling; pending boot-only
  // commands are skipped until reboot.
  if (phase_ != Phase::kSteady && boot_deadline_expired(now_ms)) {
    enter_steady(now_ms);
  }

  if (phase_ == Phase::kBootIdent) {
    const size_t slot = kSlot(PollCommand::kRs);
    if (!has_last_[slot]) return PollCommand::kRs;
    // Faster rs retries at first, then back off to the steady interval.
    const uint32_t retry_ms = boot_rs_attempts_ < 10 ? 3000 : intervals_.rs_ms;
    if (elapsed_at_least(now_ms, last_issued_[slot], retry_ms)) {
      return PollCommand::kRs;
    }
    return std::nullopt;
  }

  if (phase_ == Phase::kBootInfo) {
    // Dependencies come before gated commands: () -> rl, id -> ec/wq.
    const PollCommand kOrder[] = {PollCommand::kConfig, PollCommand::kId,
                                  PollCommand::kBm,     PollCommand::kRa,
                                  PollCommand::kRe,     PollCommand::kHy,
                                  PollCommand::kRt,     PollCommand::kWq,
                                  PollCommand::kEc,     PollCommand::kRl};
    for (PollCommand cmd : kOrder) {
      const size_t slot = kSlot(cmd);
      if (!boot_pending_[slot]) continue;
      if (gate_definitively_closed(cmd)) {
        boot_pending_[slot] = false;  // decided: never poll at boot
        continue;
      }
      if (!gate_allows_boot(cmd)) continue;
      if (reached(now_ms, boot_retry_after_[slot])) return cmd;
    }
    if (boot_info_settled()) {
      enter_steady(now_ms);
      return next_due(now_ms);
    }
    return std::nullopt;
  }

  // Pick the most overdue due command (never-issued first), ties by
  // priority, so one failing command cannot starve the others.
  const PollCommand kOrder[] = {
      PollCommand::kRc,     PollCommand::kRs, PollCommand::kRe,
      PollCommand::kRa,     PollCommand::kId, PollCommand::kHy,
      PollCommand::kConfig, PollCommand::kEc, PollCommand::kRl};
  std::optional<PollCommand> best;
  uint32_t best_age = 0;
  bool best_never_issued = false;
  for (PollCommand cmd : kOrder) {
    if (cmd == PollCommand::kEc && !ec_applicable()) continue;
    if (cmd == PollCommand::kRl && !rl_applicable()) continue;
    const size_t slot = kSlot(cmd);
    if (not_before_[slot] != 0 && !reached(now_ms, not_before_[slot])) {
      continue;  // failure backoff still running
    }
    const bool never_issued = !has_last_[slot];
    if (!never_issued &&
        !elapsed_at_least(now_ms, last_issued_[slot], interval_for(cmd))) {
      continue;
    }
    const uint32_t age =
        never_issued ? 0xFFFFFFFFu : now_ms - last_issued_[slot];
    if (!best.has_value() || (never_issued && !best_never_issued) ||
        (never_issued == best_never_issued && age > best_age)) {
      best = cmd;
      best_age = age;
      best_never_issued = never_issued;
    }
  }
  return best;
}

void PollScheduler::mark_issued(PollCommand cmd, uint32_t now_ms) {
  note_first_seen(now_ms);
  const size_t slot = kSlot(cmd);
  last_issued_[slot] = now_ms;
  has_last_[slot] = true;
  if (phase_ == Phase::kBootInfo) {
    boot_pending_[slot] = false;
  }
}

void PollScheduler::note_result(PollCommand cmd, bool success, bool data_ok,
                                bool rs_boot_valid, uint32_t now_ms) {
  const size_t slot = kSlot(cmd);
  const bool effective_success = success && data_ok;

  if (phase_ == Phase::kBootIdent && cmd == PollCommand::kRs) {
    if (effective_success && rs_boot_valid) {
      fail_count_[slot] = 0;
      not_before_[slot] = 0;
      enter_boot_info();
    } else {
      if (boot_rs_attempts_ < 1000000) boot_rs_attempts_++;
    }
    return;
  }

  if (effective_success) {
    fail_count_[slot] = 0;
    not_before_[slot] = 0;
  } else {
    record_failure(cmd, now_ms);
  }

  if (phase_ == Phase::kBootInfo) {
    if (!effective_success) {
      // Re-queue with short backoff, then park so boot cannot hang.
      if (++boot_failures_[slot] >= kMaxBootFailures) {
        boot_pending_[slot] = false;
      } else {
        boot_pending_[slot] = true;
        boot_retry_after_[slot] = now_ms + 5000;
      }
    }
    if (boot_info_settled()) {
      enter_steady(now_ms);
    }
  }
}

// -------------------------------------------------------------------------

bool TransactionManager::try_start(PollCommand cmd, uint32_t serial,
                                   bool serial_known, uint32_t now_ms) {
  uint8_t frame[kMaxFrameLength];
  size_t frame_len = 0;
  if (!build_readonly_request(poll_command_id(cmd), serial, serial_known, frame,
                              sizeof(frame), &frame_len)) {
    return false;
  }
  if (!start_common(frame, frame_len,
                    static_cast<uint16_t>(poll_command_id(cmd)), 0,
                    config_.max_attempts, now_ms)) {
    return false;
  }
  current_ = cmd;
  return true;
}

bool TransactionManager::try_start_frame(const TxRequest &request,
                                         uint32_t now_ms) {
  return start_common(request.frame.data(), request.frame_len,
                      request.command_id, request.tag, request.max_attempts,
                      now_ms);
}

bool TransactionManager::start_common(const uint8_t *frame, size_t frame_len,
                                      uint16_t command_id, uint32_t tag,
                                      uint8_t max_attempts, uint32_t now_ms) {
  if (busy()) return false;
  if (frame_len == 0 || frame_len > sizeof(request_)) return false;
  if (has_last_send_ &&
      !elapsed_at_least(now_ms, last_send_ms_, config_.min_gap_ms)) {
    return false;
  }
  std::memcpy(request_.data(), frame, frame_len);
  request_len_ = frame_len;
  current_tag_ = tag;
  expected_command_id_ = command_id;
  current_max_attempts_ =
      max_attempts != 0 ? max_attempts : config_.max_attempts;
  attempts_sent_ = 0;
  pre_deadline_ = now_ms + config_.pre_tx_delay_ms;
  state_ = State::kPreTx;
  return true;
}

void TransactionManager::update(uint32_t now_ms) {
  switch (state_) {
    case State::kIdle:
      return;
    case State::kPreTx:
      if (!reached(now_ms, pre_deadline_)) return;
      // Send-time veto (initial send and every retry).
      if (send_veto_ && !send_veto_(current_tag_, expected_command_id_)) {
        stats_.vetoed++;
        finish(false, nullptr, true);
        return;
      }
      if (send_) send_(request_.data(), request_len_);
      stats_.tx_frames++;
      attempts_sent_++;
      last_send_ms_ = now_ms;
      has_last_send_ = true;
      send_time_ = now_ms;
      deadline_ = now_ms + config_.response_timeout_ms;
      state_ = State::kWait;
      return;
    case State::kWait:
      if (reached(now_ms, deadline_)) {
        grace_deadline_ = now_ms + config_.grace_ms;
        state_ = State::kGrace;
      }
      return;
    case State::kGrace:
      if (!reached(now_ms, grace_deadline_)) return;
      stats_.timeouts++;
      if (attempts_sent_ < current_max_attempts_) {
        stats_.retries++;
        retry_deadline_ = now_ms + config_.retry_delay_ms;
        state_ = State::kRetryDelay;
      } else {
        finish(false, nullptr);
      }
      return;
    case State::kRetryDelay:
      if (reached(now_ms, retry_deadline_)) {
        pre_deadline_ = now_ms + config_.pre_tx_delay_ms;
        state_ = State::kPreTx;
      }
      return;
  }
}

void TransactionManager::abort() {
  if (!busy()) return;
  stats_.aborted++;
  finish(false, nullptr);
}

void TransactionManager::on_frame(const Frame &frame, uint32_t now_ms) {
  if (frame.type == kTypeEvent) {
    // Only 'ge' is an event; other 'I' frames are dropped and counted.
    if (frame.command != Command::kEvent) {
      stats_.non_ge_events++;
      return;
    }
    // Events are dispatched inline; the outstanding deadline is unchanged.
    if (event_) event_(frame);
    return;
  }
  if (frame.type != kTypeResponse || !busy() ||
      (state_ != State::kWait && state_ != State::kGrace)) {
    stats_.stray_responses++;
    return;
  }
  // Both command bytes must match (vendor accepts one).
  const uint16_t expected =
      current_tag_ != 0 ? expected_command_id_
                        : static_cast<uint16_t>(poll_command_id(current_));
  if (frame.command_id() != expected) {
    stats_.stray_responses++;
    return;
  }
  stats_.last_latency_ms = now_ms - send_time_;
  finish(true, &frame);
}

void TransactionManager::finish(bool success, const Frame *frame, bool vetoed) {
  const PollCommand cmd = current_;
  const uint32_t tag = current_tag_;
  const uint32_t attempts = attempts_sent_;
  state_ = State::kIdle;
  current_tag_ = 0;
  if (success) {
    stats_.completed++;
  } else {
    stats_.failed++;
  }
  if (tag != 0) {
    if (done_request_) done_request_(tag, success, frame, attempts, vetoed);
  } else if (done_) {
    done_(cmd, success, frame);
  }
}

}  // namespace garo
