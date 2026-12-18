#include "control.h"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace garo {
namespace {

bool build_pi_frame(Command cmd, const uint8_t *payload, size_t payload_len,
                    uint8_t *out, size_t out_cap, size_t *out_len) {
  const size_t total = payload_len + kBaseFrameLength;
  if (payload_len > kMaxTxPayloadLength || out_cap < total) return false;
  uint8_t buf[300];
  buf[0] = kStartMarker;
  buf[1] = 0x00;
  buf[2] = static_cast<uint8_t>(total - 5);
  buf[3] = kTypeRequest;
  buf[4] = static_cast<uint8_t>(static_cast<uint16_t>(cmd) >> 8);
  buf[5] = static_cast<uint8_t>(cmd);
  if (payload_len > 0) std::memcpy(buf + 6, payload, payload_len);
  buf[6 + payload_len] = 0;
  buf[6 + payload_len] = xor_checksum(buf + 1, total - 2);  // bytes 1..n-2
  std::memcpy(out, buf, total);
  *out_len = total;
  return true;
}

TxRequest make_tx(Command cmd, const uint8_t *frame, size_t len, uint32_t tag,
                  uint8_t attempts) {
  TxRequest tx;
  tx.command_id = static_cast<uint16_t>(cmd);
  std::memcpy(tx.frame.data(), frame, len);
  tx.frame_len = len;
  tx.tag = tag;
  tx.max_attempts = attempts;
  return tx;
}

bool is_precheck_state(ControlState state) {
  return state == ControlState::kPrecheckRc ||
         state == ControlState::kPrecheckRs ||
         state == ControlState::kPrecheckRa;
}

}  // namespace

bool build_control_request(Command cmd, uint8_t value, uint8_t *out,
                           size_t out_cap, size_t *out_len) {
  // Only st and sl (wire 0/1); range validation is the sequencer's job.
  switch (cmd) {
    case Command::kChangeChargeLimit:
      return build_pi_frame(cmd, &value, 1, out, out_cap, out_len);
    case Command::kPowerToggle: {
      if (value != static_cast<uint8_t>(PowerWire::kOff) &&
          value != static_cast<uint8_t>(PowerWire::kOn)) {
        return false;
      }
      return build_pi_frame(cmd, &value, 1, out, out_cap, out_len);
    }
    default:
      return false;
  }
}

bool bound_sane(uint8_t value) { return value >= 1 && value <= 64; }

LatchLoadState classify_latch_load(bool load_ok, uint8_t value) {
  if (!load_ok)
    return LatchLoadState::kCorrupt;  // absent vs error indistinguishable:
                                      // fail-safe
  if (value == 0) return LatchLoadState::kClear;
  if (value == 1) return LatchLoadState::kLatched;
  return LatchLoadState::kCorrupt;
}

std::optional<uint8_t> allowed_upper(const LimitBounds &bounds) {
  if (!bounds.hard_known || !bound_sane(bounds.hard)) return std::nullopt;
  if (!bounds.factory_known || !bound_sane(bounds.factory)) return std::nullopt;
  if (!bounds.switch_known || !bound_sane(bounds.switch_limit)) {
    return std::nullopt;
  }
  uint8_t upper = bounds.hard;
  upper = std::min(upper, bounds.factory);
  upper = std::min(upper, bounds.switch_limit);
  if (bounds.has_firmware_limit && bounds.firmware_limit != 0 &&
      bound_sane(bounds.firmware_limit)) {
    upper = std::min(upper, bounds.firmware_limit);
  }
  upper = std::min(upper, bounds.deployment_max);
  upper = std::min<uint8_t>(upper, 32);
  return upper;
}

int effective_trip_c(uint8_t warning_c, uint8_t cutoff_c) {
  const int warning = warning_c == 0 ? 59 : warning_c;
  const int cutoff = cutoff_c == 0 ? 64 : cutoff_c;
  return std::min(warning, cutoff);
}

const char *reason_code_name(ReasonCode code) {
  switch (code) {
    case ReasonCode::kAccepted:
      return "accepted";
    case ReasonCode::kRejectedDisarmed:
      return "rejected_disarmed";
    case ReasonCode::kRejectedInhibited:
      return "rejected_inhibited";
    case ReasonCode::kRejectedPowerToggleDisabled:
      return "rejected_power_toggle_disabled";
    case ReasonCode::kRejectedBusySt:
      return "rejected_busy_st";
    case ReasonCode::kRejectedBusySl:
      return "rejected_busy_sl";
    case ReasonCode::kRejectedStaleRc:
      return "rejected_stale_rc";
    case ReasonCode::kRejectedStaleRs:
      return "rejected_stale_rs";
    case ReasonCode::kRejectedStaleRa:
      return "rejected_stale_ra";
    case ReasonCode::kRejectedStaleId:
      return "rejected_stale_id";
    case ReasonCode::kRejectedStaleConfig:
      return "rejected_stale_config";
    case ReasonCode::kRejectedUnknownBoundHard:
      return "rejected_unknown_bound_hard";
    case ReasonCode::kRejectedUnknownBoundFactory:
      return "rejected_unknown_bound_factory";
    case ReasonCode::kRejectedUnknownBoundSwitch:
      return "rejected_unknown_bound_switch";
    case ReasonCode::kRejectedNoValidRange:
      return "rejected_no_valid_range";
    case ReasonCode::kRejectedOutOfRange:
      return "rejected_out_of_range";
    case ReasonCode::kRejectedNotInteger:
      return "rejected_not_integer";
    case ReasonCode::kRejectedFaultState:
      return "rejected_fault_state";
    case ReasonCode::kRejectedStateNotAllowed:
      return "rejected_state_not_allowed";
    case ReasonCode::kRejectedChargingGate:
      return "rejected_charging_gate";
    case ReasonCode::kRejectedOverheat:
      return "rejected_overheat";
    case ReasonCode::kRejectedOverheatEventLatched:
      return "rejected_overheat_event_latched";
    case ReasonCode::kRejectedPendingReset:
      return "rejected_pending_reset";
    case ReasonCode::kRejectedUnsupportedTopology:
      return "rejected_unsupported_topology";
    case ReasonCode::kRejectedLoadbalanceActive:
      return "rejected_loadbalance_active";
    case ReasonCode::kRejectedRateLimited:
      return "rejected_rate_limited";
    case ReasonCode::kRejectedLinkDown:
      return "rejected_link_down";
    case ReasonCode::kRejectedBootloader:
      return "rejected_bootloader";
    case ReasonCode::kSuccessStVerified:
      return "success_st_verified";
    case ReasonCode::kSuccessNoopAlreadyAtLimit:
      return "success_noop_already_at_limit";
    case ReasonCode::kSuccessSlVerified:
      return "success_sl_verified";
    case ReasonCode::kSuccessNoopAlreadySet:
      return "success_noop_already_set";
    case ReasonCode::kFailedLimitStatus:
      return "failed_limit_status";
    case ReasonCode::kFailedEchoMismatch:
      return "failed_echo_mismatch";
    case ReasonCode::kFailedReplyTimeout:
      return "failed_reply_timeout";
    case ReasonCode::kFailedVerifyMismatch:
      return "failed_verify_mismatch";
    case ReasonCode::kFailedVerifyTimeout:
      return "failed_verify_timeout";
    case ReasonCode::kFailedRolledBack:
      return "failed_rolled_back";
    case ReasonCode::kFailedRollbackSkipped:
      return "failed_rollback_skipped";
    case ReasonCode::kFailedRollbackFailed:
      return "failed_rollback_failed";
    case ReasonCode::kFailedPowerStatus:
      return "failed_power_status";
    case ReasonCode::kFailedAbortedDisarmed:
      return "failed_aborted_disarmed";
    case ReasonCode::kFailedPrecheckTimeout:
      return "failed_precheck_timeout";
    case ReasonCode::kInhibitedLatchRecovered:
      return "inhibited_latch_recovered";
    case ReasonCode::kInhibitedLatchCorrupt:
      return "inhibited_latch_corrupt";
    case ReasonCode::kArmExpired:
      return "arm_expired";
  }
  return "unknown";
}

bool reason_is_failure(ReasonCode code) {
  switch (code) {
    case ReasonCode::kFailedLimitStatus:
    case ReasonCode::kFailedEchoMismatch:
    case ReasonCode::kFailedReplyTimeout:
    case ReasonCode::kFailedVerifyMismatch:
    case ReasonCode::kFailedVerifyTimeout:
    case ReasonCode::kFailedRolledBack:
    case ReasonCode::kFailedRollbackSkipped:
    case ReasonCode::kFailedRollbackFailed:
    case ReasonCode::kFailedPowerStatus:
    case ReasonCode::kFailedAbortedDisarmed:
    case ReasonCode::kFailedPrecheckTimeout:
      return true;
    default:
      return false;
  }
}

bool reason_is_reject(ReasonCode code) {
  return static_cast<uint8_t>(code) >=
             static_cast<uint8_t>(ReasonCode::kRejectedDisarmed) &&
         static_cast<uint8_t>(code) <=
             static_cast<uint8_t>(ReasonCode::kRejectedBootloader);
}

// ---------------------------------------------------------------------------

void ControlSequencer::emit(const ControlEvent &event) {
  if (event_fn_) event_fn_(event);
}

ReasonCode ControlSequencer::reject(ReasonCode code, ControlOp op,
                                    uint8_t requested, bool desired) {
  stats_.rejects++;
  ControlEvent event;
  event.type = ControlEvent::Type::kRejected;
  event.code = code;
  event.op = op;
  event.requested = requested;
  event.desired_power = desired;
  event.latched = inhibited_;
  emit(event);
  return code;
}

void ControlSequencer::latch() {
  if (inhibited_) return;
  inhibited_ = true;
  ControlEvent event;
  event.type = ControlEvent::Type::kLatchChanged;
  event.op = op_.kind;
  event.latched = true;
  emit(event);
}

void ControlSequencer::complete(ReasonCode code, uint32_t now_ms,
                                const ControlSnapshot &snap) {
  (void)snap;
  ControlEvent event;
  event.type = ControlEvent::Type::kCompleted;
  event.code = code;
  event.op = op_.kind;
  event.requested = op_.requested;
  event.desired_power = op_.desired_power;
  event.has_verified_soft = op_.has_readback_soft;
  event.verified_soft = op_.readback_soft;
  event.has_power = op_.has_readback_power;
  event.power_activated = op_.readback_power;
  event.has_avr_status = op_.has_avr_status;
  event.avr_status = op_.avr_status;
  event.has_echo = op_.has_echo;
  event.echo = op_.echo;
  event.latched = inhibited_;
  if (reason_is_failure(code)) {
    stats_.failures++;
  } else if (reason_is_reject(code)) {
    stats_.rejects++;
  } else {
    stats_.successes++;
  }
  if (op_.kind == ControlOp::kSt) {
    last_st_done_ms_ = now_ms;
    has_st_done_ = true;
  } else if (op_.kind == ControlOp::kSl) {
    last_sl_done_ms_ = now_ms;
    has_sl_done_ = true;
  }
  emit(event);
  state_ = ControlState::kIdle;
  op_ = Op{};
}

bool ControlSequencer::rate_limited(ControlOp op, uint32_t now_ms) const {
  if (op == ControlOp::kSt && has_st_done_) {
    return !elapsed_at_least(now_ms, last_st_done_ms_,
                             config_.st_rate_limit_ms);
  }
  if (op == ControlOp::kSl && has_sl_done_) {
    return !elapsed_at_least(now_ms, last_sl_done_ms_,
                             config_.sl_rate_limit_ms);
  }
  return false;
}

std::optional<ReasonCode> ControlSequencer::check_bounds_and_range(
    const LimitBounds &bounds, uint8_t requested,
    std::optional<uint8_t> *upper_out) const {
  if (!bounds.hard_known || !bound_sane(bounds.hard)) {
    return ReasonCode::kRejectedUnknownBoundHard;
  }
  if (!bounds.factory_known || !bound_sane(bounds.factory)) {
    return ReasonCode::kRejectedUnknownBoundFactory;
  }
  if (!bounds.switch_known || !bound_sane(bounds.switch_limit)) {
    return ReasonCode::kRejectedUnknownBoundSwitch;
  }
  const auto upper = allowed_upper(bounds);
  if (upper_out != nullptr) *upper_out = upper;
  if (upper.has_value() && *upper < 6) {
    return ReasonCode::kRejectedNoValidRange;
  }
  if (requested < 6 || !upper.has_value() || requested > *upper) {
    return ReasonCode::kRejectedOutOfRange;
  }
  return std::nullopt;
}

uint8_t ControlSequencer::ramp_next_target(uint8_t current,
                                           const ControlSnapshot &snap) const {
  constexpr uint8_t kFloorA = 6;
  if (current <= kFloorA) return kFloorA;
  const uint8_t step = config_.ramp_step_a == 0 ? 1 : config_.ramp_step_a;
  const uint8_t span = static_cast<uint8_t>(current - kFloorA);
  uint8_t target = static_cast<uint8_t>(current - (step < span ? step : span));
  const Effective eff = effective_from(snap);
  if (const auto upper = allowed_upper(eff.bounds);
      upper.has_value() && *upper >= kFloorA && target > *upper) {
    target = *upper;
  }
  return target < kFloorA ? kFloorA : target;
}

ControlSequencer::Effective ControlSequencer::effective_from(
    const ControlSnapshot &snap) const {
  Effective eff;
  // Snapshot wins when known; captured pre-reads fill gaps.
  if (snap.rc_known) {
    eff.rc_known = true;
    eff.rc_status = snap.rc_status;
    eff.rc_power = snap.rc_power_activated;
  } else if (op_.pre_rc_seen) {
    eff.rc_known = true;
    eff.rc_status = op_.pre_rc.charging_status;
    eff.rc_power = op_.pre_rc.power_activated;
  }
  if (snap.rs_known) {
    eff.temperature = snap.temperature;
    eff.warning = snap.warning_temperature;
    eff.cutoff = snap.cutoff_temperature;
    eff.rs_captured = false;
  } else if (op_.pre_rs_seen) {
    eff.temperature = op_.pre_rs.temperature;
    eff.warning = op_.pre_rs.warning_temperature;
    eff.cutoff = op_.pre_rs.cutoff_temperature;
    eff.rs_captured = true;
  }
  eff.bounds.hard_known = snap.ra_known || op_.pre_ra_seen;
  eff.bounds.hard = snap.ra_known
                        ? snap.ra_hard
                        : (op_.pre_ra_seen ? op_.pre_ra.hard_limit : 0);
  eff.bounds.factory_known = snap.factory_known || op_.pre_rs_seen;
  eff.bounds.factory = snap.factory_known
                           ? snap.factory_limit
                           : (op_.pre_rs_seen ? op_.pre_rs.factory_limit : 0);
  eff.bounds.switch_known = snap.switch_known || op_.pre_rs_seen;
  eff.bounds.switch_limit =
      snap.switch_known ? snap.switch_limit
                        : (op_.pre_rs_seen ? op_.pre_rs.switch_limit : 0);
  eff.bounds.has_firmware_limit =
      snap.config_known && snap.firmware_limit_known;
  eff.bounds.firmware_limit = snap.firmware_limit;
  eff.bounds.deployment_max = config_.deployment_max;
  return eff;
}

bool ControlSequencer::rc_safe_for_thermal(const Effective &eff) const {
  return eff.rc_known && !charging_status_is_fault(eff.rc_status) &&
         eff.rc_status != 112 && eff.rc_status != 128;
}

std::optional<ReasonCode> ControlSequencer::validate(
    const Effective &eff, const ControlSnapshot &snap, bool pre_tx,
    bool st_rules) {
  auto stale_reject = [](bool known, uint32_t age_ms, uint32_t threshold,
                         ReasonCode code) -> std::optional<ReasonCode> {
    if (!known || age_ms >= threshold) return code;
    return std::nullopt;
  };
  // At pre-TX, only id/config ages are re-evaluated (rc/rs/ra just read).
  if (!pre_tx) {
    if (auto c =
            stale_reject(snap.rc_known, snap.rc_age_ms, config_.rc_stale_ms,
                         ReasonCode::kRejectedStaleRc))
      return c;
    if (auto c =
            stale_reject(snap.rs_known, snap.rs_age_ms, config_.rs_stale_ms,
                         ReasonCode::kRejectedStaleRs))
      return c;
    if (auto c =
            stale_reject(snap.ra_known, snap.ra_age_ms, config_.ra_stale_ms,
                         ReasonCode::kRejectedStaleRa))
      return c;
  }
  if (auto c = stale_reject(snap.id_known, snap.id_age_ms, config_.id_stale_ms,
                            ReasonCode::kRejectedStaleId))
    return c;
  if (auto c = stale_reject(snap.config_known, snap.config_age_ms,
                            config_.config_stale_ms,
                            ReasonCode::kRejectedStaleConfig))
    return c;

  // Bounds/range apply to st only (including ramp-off st steps).
  if (st_rules) {
    if (auto c = check_bounds_and_range(eff.bounds, op_.requested, nullptr))
      return c;
  }

  if (!snap.link_up) return ReasonCode::kRejectedLinkDown;
  if (snap.bootloader_seen) return ReasonCode::kRejectedBootloader;
  if (!snap.master_known || !snap.master || snap.twin_present) {
    return ReasonCode::kRejectedUnsupportedTopology;
  }
  if (!snap.boot_complete || !snap.serial_known || snap.serial == 0xFFFFFFFFu ||
      !snap.switch_seen_nonzero) {
    return ReasonCode::kRejectedStateNotAllowed;
  }
  if (snap.id_known && snap.pending_reset == 1) {
    return ReasonCode::kRejectedPendingReset;
  }
  if (!eff.rc_known) return ReasonCode::kRejectedStaleRc;
  if (charging_status_is_fault(eff.rc_status)) {
    return ReasonCode::kRejectedFaultState;
  }

  if (st_rules) {
    if (eff.rc_status == 64 || eff.rc_status == 66) {
      if (!config_.allow_st_while_charging) {
        return ReasonCode::kRejectedChargingGate;
      }
    } else if (eff.rc_status != 0 && eff.rc_status != 16 &&
               eff.rc_status != 48 && eff.rc_status != 80 &&
               eff.rc_status != 96) {
      return ReasonCode::kRejectedStateNotAllowed;
    }
  } else if (op_.kind == ControlOp::kSl) {
    const bool charging = eff.rc_status == 64 || eff.rc_status == 66;
    const bool allowed_off =
        !op_.desired_power &&
        (eff.rc_status == 0 || eff.rc_status == 16 || eff.rc_status == 48 ||
         (charging && config_.allow_st_while_charging &&
          (!pre_tx || op_.ramp_ready_for_off)) ||
         ((eff.rc_status == 80 || eff.rc_status == 96) && !eff.rc_power));
    const bool allowed_on =
        op_.desired_power && (eff.rc_status == 0 || eff.rc_status == 48);
    if (!allowed_off && !allowed_on) {
      return ReasonCode::kRejectedStateNotAllowed;
    }
  }

  // Thermal gate; the latch is cleared only on pre-TX/housekeeping/clear.
  const int trip = effective_trip_c(eff.warning, eff.cutoff);
  if (thermal_.latched()) return ReasonCode::kRejectedOverheatEventLatched;
  if (eff.temperature >= trip) return ReasonCode::kRejectedOverheat;

  if (snap.lb_known && snap.lb_active) {
    return ReasonCode::kRejectedLoadbalanceActive;
  }
  return std::nullopt;
}

bool ControlSequencer::clear_inhibit(const ControlSnapshot &snap,
                                     uint32_t now_ms) {
  (void)now_ms;
  if (!inhibited_) return false;
  if (!snap.rc_known || snap.rc_age_ms >= config_.rc_stale_ms) return false;
  if (!snap.ra_known || snap.ra_age_ms >= config_.ra_stale_ms) return false;
  if (!snap.link_up || snap.bootloader_seen) return false;
  if (charging_status_is_fault(snap.rc_status) || snap.rc_status == 112 ||
      snap.rc_status == 128) {
    return false;
  }
  // A stale rs must not clear the thermal latch.
  if (!snap.rs_known || snap.rs_age_ms >= config_.rs_stale_ms) return false;
  const int trip =
      effective_trip_c(snap.warning_temperature, snap.cutoff_temperature);
  const bool rc_safe = !charging_status_is_fault(snap.rc_status) &&
                       snap.rc_status != 112 && snap.rc_status != 128;
  thermal_.try_clear(rc_safe, snap.temperature, trip);
  if (thermal_.latched()) return false;
  inhibited_ = false;
  armed_ = false;  // clearing disarms
  ControlEvent event;
  event.type = ControlEvent::Type::kLatchChanged;
  event.op = ControlOp::kNone;
  event.latched = false;
  emit(event);
  return true;
}

void ControlSequencer::expire_arm_if_needed(uint32_t now_ms) {
  if (!armed_ || !arm_stamp_valid_ || config_.arm_timeout_ms == 0) return;
  if (!elapsed_at_least(now_ms, arm_since_ms_, config_.arm_timeout_ms)) return;
  armed_ = false;
  arm_stamp_valid_ = false;
  stats_.arm_expiries++;
  ControlEvent event;
  event.type = ControlEvent::Type::kArmExpired;
  event.code = ReasonCode::kArmExpired;
  event.op = op_.kind;
  event.latched = inhibited_;
  emit(event);
}

void ControlSequencer::housekeeping(const ControlSnapshot &snap,
                                    uint32_t now_ms) {
  expire_arm_if_needed(now_ms);
  if (!thermal_.latched()) return;
  if (!snap.rc_known || snap.rc_age_ms >= config_.rc_stale_ms) return;
  if (!snap.rs_known || snap.rs_age_ms >= config_.rs_stale_ms) return;
  const int trip =
      effective_trip_c(snap.warning_temperature, snap.cutoff_temperature);
  const bool rc_safe = !charging_status_is_fault(snap.rc_status) &&
                       snap.rc_status != 112 && snap.rc_status != 128;
  thermal_.try_clear(rc_safe, snap.temperature, trip);
}

ReasonCode ControlSequencer::request_limit(float value_a,
                                           const ControlSnapshot &snap,
                                           uint32_t now_ms) {
  expire_arm_if_needed(now_ms);
  const bool integral =
      std::isfinite(value_a) && std::floor(value_a) == value_a;
  const uint8_t display_req = (integral && value_a >= 0.0f && value_a <= 255.0f)
                                  ? static_cast<uint8_t>(value_a)
                                  : 0;
  if (!armed_) {
    return reject(ReasonCode::kRejectedDisarmed, ControlOp::kSt, display_req,
                  false);
  }
  if (inhibited_) {
    return reject(ReasonCode::kRejectedInhibited, ControlOp::kSt, display_req,
                  false);
  }
  if (busy()) {
    if (in_precheck() && op_.kind == ControlOp::kSt) {
      // Supersede pending value; re-validated again at pre-TX.
      if (!integral) {
        return reject(ReasonCode::kRejectedNotInteger, ControlOp::kSt, 0,
                      false);
      }
      if (value_a < 0.0f || value_a > 255.0f) {
        return reject(ReasonCode::kRejectedOutOfRange, ControlOp::kSt, 0,
                      false);
      }
      const uint8_t req = static_cast<uint8_t>(value_a);
      const uint8_t saved = op_.requested;
      op_.requested = req;
      const Effective eff = effective_from(snap);
      auto code = validate(eff, snap, false, true);
      if (!code && rate_limited(ControlOp::kSt, now_ms)) {
        code = ReasonCode::kRejectedRateLimited;
      }
      if (code) {
        op_.requested = saved;
        return reject(*code, ControlOp::kSt, req, false);
      }
      return ReasonCode::kAccepted;
    }
    return reject(ReasonCode::kRejectedBusySt, ControlOp::kSt, display_req,
                  false);
  }
  if (!integral) {
    return reject(ReasonCode::kRejectedNotInteger, ControlOp::kSt, 0, false);
  }
  if (value_a < 0.0f || value_a > 255.0f) {
    return reject(ReasonCode::kRejectedOutOfRange, ControlOp::kSt, 0, false);
  }
  const uint8_t req = static_cast<uint8_t>(value_a);
  op_ = Op{};
  op_.kind = ControlOp::kSt;
  op_.requested = req;
  const Effective eff = effective_from(snap);
  if (auto code = validate(eff, snap, false, true)) {
    const ReasonCode result = *code;
    op_ = Op{};
    return reject(result, ControlOp::kSt, req, false);
  }
  if (rate_limited(ControlOp::kSt, now_ms)) {
    op_ = Op{};
    return reject(ReasonCode::kRejectedRateLimited, ControlOp::kSt, req, false);
  }
  state_ = ControlState::kPrecheckRc;
  return ReasonCode::kAccepted;
}

ReasonCode ControlSequencer::request_power(bool on, const ControlSnapshot &snap,
                                           uint32_t now_ms) {
  expire_arm_if_needed(now_ms);
  if (!armed_) {
    return reject(ReasonCode::kRejectedDisarmed, ControlOp::kSl, 0, on);
  }
  if (inhibited_) {
    return reject(ReasonCode::kRejectedInhibited, ControlOp::kSl, 0, on);
  }
  if (busy()) {
    return reject(ReasonCode::kRejectedBusySl, ControlOp::kSl, 0, on);
  }
  if (!config_.allow_power_toggle) {
    return reject(ReasonCode::kRejectedPowerToggleDisabled, ControlOp::kSl, 0,
                  on);
  }
  op_ = Op{};
  op_.kind = ControlOp::kSl;
  op_.desired_power = on;
  const Effective eff = effective_from(snap);
  if (auto code = validate(eff, snap, false)) {
    const ReasonCode result = *code;
    op_ = Op{};
    return reject(result, ControlOp::kSl, 0, on);
  }
  if (rate_limited(ControlOp::kSl, now_ms)) {
    op_ = Op{};
    return reject(ReasonCode::kRejectedRateLimited, ControlOp::kSl, 0, on);
  }
  state_ = ControlState::kPrecheckRc;
  return ReasonCode::kAccepted;
}

std::optional<TxRequest> ControlSequencer::next_transaction(
    uint32_t now_ms, const ControlSnapshot &snap) {
  if (state_ == ControlState::kIdle) return std::nullopt;
  expire_arm_if_needed(now_ms);

  // Bootloader text stops all transactions; past the write point, latch.
  if (snap.bootloader_seen) {
    if (state_ == ControlState::kWriteSt || state_ == ControlState::kWriteSl ||
        state_ == ControlState::kVerifyRa ||
        state_ == ControlState::kVerifyRc ||
        state_ == ControlState::kRollbackSt ||
        state_ == ControlState::kVerify2Ra ||
        state_ == ControlState::kRampWriteSt ||
        state_ == ControlState::kRampVerifyRa ||
        state_ == ControlState::kRampWait) {
      latch();
    }
    complete(ReasonCode::kRejectedBootloader, now_ms, snap);
    return std::nullopt;
  }

  if (is_precheck_state(state_)) {
    // Arm-off before write: abort.
    if (!armed_) {
      if (snap.ra_known) {
        op_.has_readback_soft = true;
        op_.readback_soft = snap.ra_soft;
      }
      complete(ReasonCode::kFailedAbortedDisarmed, now_ms, snap);
      return std::nullopt;
    }
    Command cmd = Command::kChargingState;
    uint32_t tag = kTagPrecheckRc;
    if (state_ == ControlState::kPrecheckRs) {
      cmd = Command::kSystemStatus;
      tag = kTagPrecheckRs;
    } else if (state_ == ControlState::kPrecheckRa) {
      cmd = Command::kChargeLimits;
      tag = kTagPrecheckRa;
    }
    uint8_t buf[64];
    size_t len = 0;
    if (!build_readonly_request(cmd, 0, false, buf, sizeof(buf), &len)) {
      return std::nullopt;  // unreachable for bare reads
    }
    return make_tx(cmd, buf, len, tag, 3);
  }

  if (state_ == ControlState::kRampWait) {
    if (!armed_) {
      if (snap.ra_known) {
        op_.has_readback_soft = true;
        op_.readback_soft = snap.ra_soft;
      }
      complete(ReasonCode::kFailedAbortedDisarmed, now_ms, snap);
      return std::nullopt;
    }
    if (!reached(now_ms, op_.ramp_wait_until_ms)) return std::nullopt;
    if (op_.ramp_current > 6) {
      op_.pre_write_soft = op_.ramp_current;
      op_.requested = ramp_next_target(op_.ramp_current, snap);
      state_ = ControlState::kRampWriteSt;
    } else {
      op_.ramp_ready_for_off = true;
      state_ = ControlState::kWriteSl;
    }
    return std::nullopt;
  }

  if (state_ == ControlState::kWriteSt ||
      state_ == ControlState::kRampWriteSt ||
      state_ == ControlState::kWriteSl) {
    // Re-check arm at the write TX boundary.
    if (!armed_) {
      complete(ReasonCode::kFailedAbortedDisarmed, now_ms, snap);
      return std::nullopt;
    }
    const bool st_write = state_ != ControlState::kWriteSl;
    // Pre-TX revalidation; thermal latch may clear here.
    const Effective eff = effective_from(snap);
    thermal_.try_clear(rc_safe_for_thermal(eff), eff.temperature,
                       effective_trip_c(eff.warning, eff.cutoff));
    if (auto code = validate(eff, snap, true, st_write)) {
      complete(*code, now_ms, snap);
      return std::nullopt;
    }
    uint8_t buf[64];
    size_t len = 0;
    if (st_write) {
      // Ramp steps are paced by kRampWait, not the manual st rate limit.
      if (state_ == ControlState::kWriteSt &&
          rate_limited(ControlOp::kSt, now_ms)) {
        complete(ReasonCode::kRejectedRateLimited, now_ms, snap);
        return std::nullopt;
      }
      // No-op detection (no write TX).
      if (state_ == ControlState::kWriteSt && op_.pre_ra_seen &&
          op_.pre_ra.soft_limit == op_.requested) {
        op_.has_readback_soft = true;
        op_.readback_soft = op_.pre_ra.soft_limit;
        complete(ReasonCode::kSuccessNoopAlreadyAtLimit, now_ms, snap);
        return std::nullopt;
      }
      if (!build_control_request(Command::kChangeChargeLimit, op_.requested,
                                 buf, sizeof(buf), &len)) {
        return std::nullopt;  // unreachable: builder accepts st always
      }
      return make_tx(Command::kChangeChargeLimit, buf, len, kTagWrite, 3);
    }
    if (rate_limited(ControlOp::kSl, now_ms)) {
      complete(ReasonCode::kRejectedRateLimited, now_ms, snap);
      return std::nullopt;
    }
    if (op_.pre_rc_seen && op_.pre_rc.power_activated == op_.desired_power) {
      op_.has_readback_power = true;
      op_.readback_power = op_.pre_rc.power_activated;
      complete(ReasonCode::kSuccessNoopAlreadySet, now_ms, snap);
      return std::nullopt;
    }
    const uint8_t wire = op_.desired_power
                             ? static_cast<uint8_t>(PowerWire::kOn)
                             : static_cast<uint8_t>(PowerWire::kOff);
    if (!build_control_request(Command::kPowerToggle, wire, buf, sizeof(buf),
                               &len)) {
      return std::nullopt;  // unreachable: wire is 0/1 by construction
    }
    return make_tx(Command::kPowerToggle, buf, len, kTagWrite, 1);
  }

  if (state_ == ControlState::kVerifyRa ||
      state_ == ControlState::kRampVerifyRa ||
      state_ == ControlState::kVerify2Ra) {
    uint8_t buf[64];
    size_t len = 0;
    if (!build_readonly_request(Command::kChargeLimits, 0, false, buf,
                                sizeof(buf), &len)) {
      return std::nullopt;
    }
    const uint32_t tag =
        state_ == ControlState::kVerify2Ra ? kTagVerify2 : kTagVerify;
    return make_tx(Command::kChargeLimits, buf, len, tag, 3);
  }

  if (state_ == ControlState::kVerifyRc) {
    uint8_t buf[64];
    size_t len = 0;
    if (!build_readonly_request(Command::kChargingState, 0, false, buf,
                                sizeof(buf), &len)) {
      return std::nullopt;
    }
    return make_tx(Command::kChargingState, buf, len, kTagVerify, 3);
  }

  if (state_ == ControlState::kRollbackSt) {
    // Rollback TX boundary: arm must still be on.
    if (!armed_) {
      latch();
      complete(ReasonCode::kFailedRollbackSkipped, now_ms, snap);
      return std::nullopt;
    }
    uint8_t buf[64];
    size_t len = 0;
    if (!build_control_request(Command::kChangeChargeLimit, op_.pre_write_soft,
                               buf, sizeof(buf), &len)) {
      latch();
      complete(ReasonCode::kFailedRollbackSkipped, now_ms, snap);
      return std::nullopt;
    }
    return make_tx(Command::kChangeChargeLimit, buf, len, kTagRollback, 1);
  }

  return std::nullopt;
}

void ControlSequencer::on_txn_result(uint32_t tag, bool transport_ok,
                                     const Frame *reply, uint32_t now_ms,
                                     const ControlSnapshot &snap,
                                     uint32_t attempts_sent, bool vetoed) {
  if (state_ == ControlState::kIdle) return;
  // Each state awaits one tag; anything else is stray.
  uint32_t expected = 0;
  switch (state_) {
    case ControlState::kPrecheckRc:
      expected = kTagPrecheckRc;
      break;
    case ControlState::kPrecheckRs:
      expected = kTagPrecheckRs;
      break;
    case ControlState::kPrecheckRa:
      expected = kTagPrecheckRa;
      break;
    case ControlState::kWriteSt:
    case ControlState::kRampWriteSt:
    case ControlState::kWriteSl:
      expected = kTagWrite;
      break;
    case ControlState::kVerifyRa:
    case ControlState::kRampVerifyRa:
    case ControlState::kVerifyRc:
      expected = kTagVerify;
      break;
    case ControlState::kRollbackSt:
      expected = kTagRollback;
      break;
    case ControlState::kVerify2Ra:
      expected = kTagVerify2;
      break;
    case ControlState::kRampWait:
    case ControlState::kIdle:
      break;
  }
  if (tag != expected) return;

  // Count frames actually transmitted (vetoed writes sent zero).
  if (state_ == ControlState::kWriteSt ||
      state_ == ControlState::kRampWriteSt ||
      state_ == ControlState::kWriteSl || state_ == ControlState::kRollbackSt) {
    stats_.write_tx += attempts_sent;
  }

  // Send-vetoed write never hit the wire: resolve without more TX.
  // A vetoed rollback latches (state unknown).
  if (vetoed && (state_ == ControlState::kWriteSt ||
                 state_ == ControlState::kRampWriteSt ||
                 state_ == ControlState::kWriteSl)) {
    complete(thermal_.latched() ? ReasonCode::kRejectedOverheatEventLatched
                                : ReasonCode::kFailedAbortedDisarmed,
             now_ms, snap);
    return;
  }
  if (vetoed && state_ == ControlState::kRollbackSt) {
    latch();
    complete(ReasonCode::kFailedRollbackSkipped, now_ms, snap);
    return;
  }

  switch (state_) {
    case ControlState::kPrecheckRc: {
      RcReply rc;
      if (!transport_ok || reply == nullptr || !decode_rc(*reply, &rc)) {
        complete(ReasonCode::kFailedPrecheckTimeout, now_ms, snap);
        return;
      }
      op_.pre_rc = rc;
      op_.pre_rc_seen = true;
      state_ = ControlState::kPrecheckRs;
      return;
    }
    case ControlState::kPrecheckRs: {
      RsReply rs;
      if (!transport_ok || reply == nullptr || !decode_rs(*reply, &rs)) {
        complete(ReasonCode::kFailedPrecheckTimeout, now_ms, snap);
        return;
      }
      op_.pre_rs = rs;
      op_.pre_rs_seen = true;
      state_ = ControlState::kPrecheckRa;
      return;
    }
    case ControlState::kPrecheckRa: {
      RaReply ra;
      if (!transport_ok || reply == nullptr || !decode_ra(*reply, &ra)) {
        complete(ReasonCode::kFailedPrecheckTimeout, now_ms, snap);
        return;
      }
      op_.pre_ra = ra;
      op_.pre_ra_seen = true;
      if (op_.kind == ControlOp::kSl) {
        const bool charging =
            op_.pre_rc_seen && (op_.pre_rc.charging_status == 64 ||
                                op_.pre_rc.charging_status == 66);
        if (!op_.desired_power && charging && config_.allow_st_while_charging) {
          op_.ramp_current = ra.soft_limit;
          if (ra.soft_limit > 6) {
            op_.pre_write_soft = ra.soft_limit;
            op_.requested = ramp_next_target(ra.soft_limit, snap);
            state_ = ControlState::kRampWriteSt;
          } else {
            op_.ramp_wait_until_ms = now_ms + config_.ramp_interval_ms;
            state_ = ControlState::kRampWait;
          }
        } else {
          state_ = ControlState::kWriteSl;
        }
      } else {
        op_.pre_write_soft = ra.soft_limit;
        state_ = ControlState::kWriteSt;
      }
      return;
    }
    case ControlState::kWriteSt:
    case ControlState::kRampWriteSt: {
      const bool ramp_step = state_ == ControlState::kRampWriteSt;
      op_.reply_kind = ReplyKind::kNoReply;
      op_.has_avr_status = false;
      op_.has_echo = false;
      if (transport_ok && reply != nullptr) {
        StReply st;
        if (decode_st_reply(*reply, &st)) {
          op_.has_avr_status = true;
          op_.avr_status = st.limit_status;
          op_.has_echo = true;
          op_.echo = st.echo;
          op_.reply_kind = st.limit_status != 0       ? ReplyKind::kLimitStatus
                           : st.echo != op_.requested ? ReplyKind::kEchoMismatch
                                                      : ReplyKind::kOkEcho;
        }
      }
      state_ =
          ramp_step ? ControlState::kRampVerifyRa : ControlState::kVerifyRa;
      return;
    }
    case ControlState::kWriteSl: {
      op_.reply_kind = ReplyKind::kNoReply;
      op_.has_avr_status = false;
      if (transport_ok && reply != nullptr) {
        SlReply sl;
        if (decode_sl_reply(*reply, &sl)) {
          op_.has_avr_status = true;
          op_.avr_status = sl.status;
          op_.reply_kind =
              sl.status != 0 ? ReplyKind::kPowerStatus : ReplyKind::kOkEcho;
        }
      }
      state_ = ControlState::kVerifyRc;
      return;
    }
    case ControlState::kVerifyRa: {
      RaReply ra;
      if (!transport_ok || reply == nullptr || !decode_ra(*reply, &ra)) {
        latch();
        complete(ReasonCode::kFailedVerifyTimeout, now_ms, snap);
        return;
      }
      op_.has_readback_soft = true;
      op_.readback_soft = ra.soft_limit;
      const uint8_t pre = op_.pre_write_soft;
      auto by_reply_kind = [&]() -> ReasonCode {
        switch (op_.reply_kind) {
          case ReplyKind::kEchoMismatch:
            return ReasonCode::kFailedEchoMismatch;
          case ReplyKind::kLimitStatus:
            return ReasonCode::kFailedLimitStatus;
          case ReplyKind::kNoReply:
            return ReasonCode::kFailedReplyTimeout;
          default:
            return ReasonCode::kFailedVerifyMismatch;
        }
      };
      if (op_.reply_kind == ReplyKind::kOkEcho &&
          ra.soft_limit == op_.requested) {
        complete(ReasonCode::kSuccessStVerified, now_ms, snap);
        return;
      }
      if (ra.soft_limit == op_.requested || ra.soft_limit == pre) {
        // Known state: no rollback/latch; keep reply-kind code.
        complete(by_reply_kind(), now_ms, snap);
        return;
      }
      // Rollback decision: validate with the PRE-WRITE value, not the
      // requested one.
      const Effective eff = effective_from(snap);
      const auto upper = allowed_upper(eff.bounds);
      bool can_rollback = armed_ && upper.has_value() && pre <= *upper;
      if (can_rollback) {
        const uint8_t saved_req = op_.requested;
        op_.requested = pre;
        can_rollback = !validate(eff, snap, true, true).has_value();
        op_.requested = saved_req;
      }
      if (!can_rollback) {
        latch();
        complete(ReasonCode::kFailedRollbackSkipped, now_ms, snap);
        return;
      }
      state_ = ControlState::kRollbackSt;
      return;
    }
    case ControlState::kRampVerifyRa: {
      RaReply ra;
      if (!transport_ok || reply == nullptr || !decode_ra(*reply, &ra)) {
        latch();
        complete(ReasonCode::kFailedVerifyTimeout, now_ms, snap);
        return;
      }
      op_.has_readback_soft = true;
      op_.readback_soft = ra.soft_limit;
      const uint8_t pre = op_.pre_write_soft;
      auto by_reply_kind = [&]() -> ReasonCode {
        switch (op_.reply_kind) {
          case ReplyKind::kEchoMismatch:
            return ReasonCode::kFailedEchoMismatch;
          case ReplyKind::kLimitStatus:
            return ReasonCode::kFailedLimitStatus;
          case ReplyKind::kNoReply:
            return ReasonCode::kFailedReplyTimeout;
          default:
            return ReasonCode::kFailedVerifyMismatch;
        }
      };
      if (op_.reply_kind == ReplyKind::kOkEcho &&
          ra.soft_limit == op_.requested) {
        op_.ramp_current = ra.soft_limit;
        last_st_done_ms_ = now_ms;
        has_st_done_ = true;
        op_.ramp_wait_until_ms = now_ms + config_.ramp_interval_ms;
        state_ = ControlState::kRampWait;
        return;
      }
      if (ra.soft_limit == op_.requested || ra.soft_limit == pre) {
        complete(by_reply_kind(), now_ms, snap);
        return;
      }
      const Effective eff = effective_from(snap);
      const auto upper = allowed_upper(eff.bounds);
      bool can_rollback = armed_ && upper.has_value() && pre <= *upper;
      if (can_rollback) {
        const uint8_t saved_req = op_.requested;
        op_.requested = pre;
        can_rollback = !validate(eff, snap, true, true).has_value();
        op_.requested = saved_req;
      }
      if (!can_rollback) {
        latch();
        complete(ReasonCode::kFailedRollbackSkipped, now_ms, snap);
        return;
      }
      state_ = ControlState::kRollbackSt;
      return;
    }
    case ControlState::kRollbackSt: {
      // Rollback reply anomalies are audit-only; VERIFY2 decides.
      if (transport_ok && reply != nullptr) {
        StReply st;
        if (decode_st_reply(*reply, &st)) {
          op_.has_avr_status = true;
          op_.avr_status = st.limit_status;
          op_.has_echo = true;
          op_.echo = st.echo;
        }
      }
      state_ = ControlState::kVerify2Ra;
      return;
    }
    case ControlState::kVerify2Ra: {
      RaReply ra;
      if (!transport_ok || reply == nullptr || !decode_ra(*reply, &ra)) {
        latch();
        complete(ReasonCode::kFailedRollbackFailed, now_ms, snap);
        return;
      }
      op_.has_readback_soft = true;
      op_.readback_soft = ra.soft_limit;
      if (ra.soft_limit == op_.pre_write_soft) {
        complete(ReasonCode::kFailedRolledBack, now_ms, snap);
      } else {
        latch();
        complete(ReasonCode::kFailedRollbackFailed, now_ms, snap);
      }
      return;
    }
    case ControlState::kVerifyRc: {
      RcReply rc;
      if (!transport_ok || reply == nullptr || !decode_rc(*reply, &rc)) {
        latch();
        complete(ReasonCode::kFailedVerifyTimeout, now_ms, snap);
        return;
      }
      op_.has_readback_power = true;
      op_.readback_power = rc.power_activated;
      const bool desired = op_.desired_power;
      const bool actual = rc.power_activated;
      if (op_.reply_kind == ReplyKind::kOkEcho) {
        if (actual == desired) {
          complete(ReasonCode::kSuccessSlVerified, now_ms, snap);
        } else {
          latch();
          complete(ReasonCode::kFailedVerifyMismatch, now_ms, snap);
        }
        return;
      }
      const ReasonCode code = op_.reply_kind == ReplyKind::kPowerStatus
                                  ? ReasonCode::kFailedPowerStatus
                                  : ReasonCode::kFailedReplyTimeout;
      if (actual != desired) latch();
      complete(code, now_ms, snap);
      return;
    }
    case ControlState::kRampWait:
    case ControlState::kIdle:
      return;
  }
}

void ControlSequencer::abort_for_bootloader(uint32_t now_ms,
                                            const ControlSnapshot &snap) {
  if (state_ == ControlState::kIdle) return;
  if (state_ == ControlState::kWriteSt || state_ == ControlState::kWriteSl ||
      state_ == ControlState::kVerifyRa || state_ == ControlState::kVerifyRc ||
      state_ == ControlState::kRollbackSt ||
      state_ == ControlState::kVerify2Ra ||
      state_ == ControlState::kRampWriteSt ||
      state_ == ControlState::kRampVerifyRa ||
      state_ == ControlState::kRampWait) {
    latch();
  }
  complete(ReasonCode::kRejectedBootloader, now_ms, snap);
}

const char *ControlSequencer::state_name() const {
  if (inhibited_) return "inhibited";
  switch (state_) {
    case ControlState::kIdle:
      return armed_ ? "idle" : "disarmed";
    case ControlState::kPrecheckRc:
    case ControlState::kPrecheckRs:
    case ControlState::kPrecheckRa:
      return "precheck";
    case ControlState::kWriteSt:
      return "writing_st";
    case ControlState::kRampWriteSt:
      return "ramping_st";
    case ControlState::kRampWait:
      return "ramping_wait";
    case ControlState::kWriteSl:
      return "writing_sl";
    case ControlState::kVerifyRa:
    case ControlState::kRampVerifyRa:
    case ControlState::kVerifyRc:
    case ControlState::kVerify2Ra:
      return "verifying";
    case ControlState::kRollbackSt:
      return "rollback";
  }
  return "idle";
}

std::optional<uint8_t> ControlSequencer::current_upper(
    const ControlSnapshot &snap) const {
  // Never present a stale bound as a valid ceiling.
  if (!snap.rs_known || snap.rs_age_ms >= config_.rs_stale_ms) {
    return std::nullopt;
  }
  if (!snap.ra_known || snap.ra_age_ms >= config_.ra_stale_ms) {
    return std::nullopt;
  }
  if (snap.config_known && snap.config_age_ms >= config_.config_stale_ms &&
      snap.firmware_limit_known && snap.firmware_limit != 0 &&
      bound_sane(snap.firmware_limit)) {
    return std::nullopt;  // a known firmware ceiling went stale: hide upper
  }
  const Effective eff = effective_from(snap);
  const auto upper = allowed_upper(eff.bounds);
  if (!upper.has_value() || *upper < 6) return std::nullopt;
  return upper;
}

std::optional<int> ControlSequencer::effective_warning_c(
    const ControlSnapshot &snap) const {
  if (!snap.rs_known || snap.rs_age_ms >= config_.rs_stale_ms) {
    return std::nullopt;
  }
  return snap.warning_temperature == 0 ? 59 : snap.warning_temperature;
}

}  // namespace garo
