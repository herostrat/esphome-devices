#pragma once

// Bounded write/control core: pure logic (no ESPHome/Arduino), clock-injected.
//
// The sequencer owns bounds, interlocks, st/sl state machines, rollback,
// latching and reason codes. `ru` is never a write confirmation: st needs
// limitStatus==0 + echo match + forced ra readback; sl needs status==0 +
// forced rc readback.

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>

#include "frame.h"
#include "scheduler.h"

namespace garo {

// Explicit wire values for `sl`; never derive these from enum ordinals
// (vendor enum has ON=0, OFF=1).
enum class PowerWire : uint8_t { kOff = 0, kOn = 1 };
static_assert(static_cast<uint8_t>(PowerWire::kOff) == 0,
              "sl wire OFF must be 0");
static_assert(static_cast<uint8_t>(PowerWire::kOn) == 1,
              "sl wire ON must be 1");

// Builds a write frame for st (0x7374, u8 amps) or sl (0x736C, 0/1 only);
// all other commands return false.
bool build_control_request(Command cmd, uint8_t value, uint8_t *out,
                           size_t out_cap, size_t *out_len);

// --- Bounds ---

struct LimitBounds {
  bool hard_known = false;
  uint8_t hard = 0;  // ra.hardChargeLimit (A)
  bool factory_known = false;
  uint8_t factory = 0;  // rs.factoryLimit (A)
  bool switch_known = false;
  uint8_t switch_limit = 0;         // rs.switchLimit (A, DIP)
  bool has_firmware_limit = false;  // () firmwareChargeLimit present
  uint8_t firmware_limit = 0;       // ignored when unknown or zero
  uint8_t deployment_max = 32;      // YAML max_current_limit (6..32)
};

// Bounds outside 1..64 A are treated as unknown.
bool bound_sane(uint8_t value);

// Min of known bounds; nullopt if a required bound is unknown/insane.
// May return < 6 (callers then reject as out of range).
std::optional<uint8_t> allowed_upper(const LimitBounds &bounds);

// --- Thermal interlock ---

// Zero fields fall back to warning 59 / cutoff 64; trip = min(warning, cutoff).
int effective_trip_c(uint8_t warning_c, uint8_t cutoff_c);

// Set by a complete local ge event with OVERHEAT (0x04) or
// CRITICAL_TEMPERATURE (0x80); cleared only with fresh safe rc and
// fresh temperature below trip.
class ThermalLatch {
 public:
  void on_ge_event(uint8_t eventcode, bool complete_local) {
    if (complete_local && (eventcode & 0x04) != 0) latched_ = true;
    if (complete_local && (eventcode & 0x80) != 0) latched_ = true;
  }
  // Returns the latch state after the attempted clear.
  bool try_clear(bool rc_safe, int16_t temperature_c, int trip_c) {
    if (latched_ && rc_safe && temperature_c < trip_c) {
      latched_ = false;
    }
    return latched_;
  }
  bool latched() const { return latched_; }

 private:
  bool latched_ = false;
};

// --- Reason codes (stable strings) ---

enum class ReasonCode : uint8_t {
  kAccepted,  // internal sentinel, never published
  kRejectedDisarmed,
  kRejectedInhibited,
  kRejectedPowerToggleDisabled,
  kRejectedBusySt,
  kRejectedBusySl,
  kRejectedStaleRc,
  kRejectedStaleRs,
  kRejectedStaleRa,
  kRejectedStaleId,
  kRejectedStaleConfig,
  kRejectedUnknownBoundHard,
  kRejectedUnknownBoundFactory,
  kRejectedUnknownBoundSwitch,
  kRejectedNoValidRange,  // upper < 6
  kRejectedOutOfRange,
  kRejectedNotInteger,
  kRejectedFaultState,
  kRejectedStateNotAllowed,
  kRejectedChargingGate,
  kRejectedOverheat,
  kRejectedOverheatEventLatched,
  kRejectedPendingReset,
  kRejectedUnsupportedTopology,
  kRejectedLoadbalanceActive,
  kRejectedRateLimited,
  kRejectedLinkDown,
  kRejectedBootloader,
  kSuccessStVerified,
  kSuccessNoopAlreadyAtLimit,
  kSuccessSlVerified,
  kSuccessNoopAlreadySet,
  kFailedLimitStatus,
  kFailedEchoMismatch,
  kFailedReplyTimeout,
  kFailedVerifyMismatch,
  kFailedVerifyTimeout,
  kFailedRolledBack,
  kFailedRollbackSkipped,
  kFailedRollbackFailed,
  kFailedPowerStatus,
  kFailedAbortedDisarmed,
  kFailedPrecheckTimeout,  // extension: forced pre-read transport failure
  kInhibitedLatchRecovered,
  kInhibitedLatchCorrupt,  // persisted latch unreadable/corrupt: fail-safe
                           // latched
  kArmExpired,             // runtime arm lifetime elapsed (auto-disarm)
};

// ESPHome preferences load() only returns bool, so load failure and any
// value other than 0/1 map to kCorrupt (fail-safe latched).
enum class LatchLoadState : uint8_t { kClear, kLatched, kCorrupt };
LatchLoadState classify_latch_load(bool load_ok, uint8_t value);
const char *reason_code_name(ReasonCode code);
bool reason_is_failure(ReasonCode code);
bool reason_is_reject(ReasonCode code);

// --- Snapshot (hub-maintained last-known telemetry) ---

struct ControlSnapshot {
  // rc (charging state / power)
  bool rc_known = false;
  uint32_t rc_age_ms = 0xFFFFFFFFu;
  uint8_t rc_status = 0;
  bool rc_power_activated = false;
  // rs (identity/bounds/temperature)
  bool rs_known = false;
  uint32_t rs_age_ms = 0xFFFFFFFFu;
  uint32_t serial = 0;
  bool serial_known = false;
  uint8_t factory_limit = 0;
  bool factory_known = false;
  uint8_t switch_limit = 0;
  bool switch_known = false;
  bool switch_seen_nonzero = false;  // boot identification saw switchLimit != 0
  int16_t temperature = 0;           // signed deg C (sign byte + magnitude)
  uint8_t warning_temperature = 0;
  uint8_t cutoff_temperature = 0;
  bool twin_present = false;
  // ra (charge limits)
  bool ra_known = false;
  uint32_t ra_age_ms = 0xFFFFFFFFu;
  uint8_t ra_soft = 0;
  uint8_t ra_hard = 0;
  // id (pending reset / firmware)
  bool id_known = false;
  uint32_t id_age_ms = 0xFFFFFFFFu;
  uint8_t pending_reset = 0;
  // () factory config (master mode / firmware charge limit)
  bool config_known = false;
  uint32_t config_age_ms = 0xFFFFFFFFu;
  bool firmware_limit_known = false;
  uint8_t firmware_limit = 0;
  bool master_known = false;
  bool master = false;
  // Load balancing (known-active blocks writes)
  bool lb_known = false;
  bool lb_active = false;
  // Link / phase
  bool link_up = false;
  bool bootloader_seen = false;
  bool boot_complete = false;
};

struct ControlConfig {
  bool allow_power_toggle = false;  // C2 only
  bool allow_st_while_charging = false;
  // Ramp the charge current down to 6 A before sl OFF during charging.
  uint8_t ramp_step_a = 1;
  uint32_t ramp_interval_ms = 2000;
  uint8_t deployment_max = 16;  // YAML max_current_limit
  uint32_t st_rate_limit_ms = 5000;
  uint32_t sl_rate_limit_ms = 10000;
  // Arm auto-disarms after this long; 0 = never expires.
  uint32_t arm_timeout_ms = 300000;
  // Freshness thresholds (3x poll intervals at the defaults).
  uint32_t rc_stale_ms = 15000;
  uint32_t rs_stale_ms = 90000;
  uint32_t ra_stale_ms = 180000;
  uint32_t id_stale_ms = 180000;
  uint32_t config_stale_ms = 900000;
};

enum class ControlOp : uint8_t { kNone, kSt, kSl };
enum class ControlState : uint8_t {
  kIdle,
  kPrecheckRc,
  kPrecheckRs,
  kPrecheckRa,
  kWriteSt,
  kVerifyRa,
  kRollbackSt,
  kVerify2Ra,
  kRampWriteSt,
  kRampVerifyRa,
  kRampWait,
  kWriteSl,
  kVerifyRc,
};

struct ControlEvent {
  enum class Type : uint8_t {
    kCompleted,
    kRejected,
    kLatchChanged,
    kArmExpired,
  } type{};
  ReasonCode code = ReasonCode::kAccepted;
  ControlOp op = ControlOp::kNone;
  uint8_t requested = 0;       // st: requested A; sl: unused
  bool desired_power = false;  // sl: desired output state
  bool has_verified_soft = false;
  uint8_t verified_soft = 0;  // st: readback truth (ra.soft)
  bool has_power = false;
  bool power_activated = false;  // sl: readback truth (rc.powerActivated)
  bool has_avr_status = false;
  uint8_t avr_status = 0;
  bool has_echo = false;
  uint8_t echo = 0;
  bool latched = false;  // kLatchChanged: new inhibit state
};

// Transaction tags routing manager completions into the sequencer.
constexpr uint32_t kTagPrecheckRc = 1;
constexpr uint32_t kTagPrecheckRs = 2;
constexpr uint32_t kTagPrecheckRa = 3;
constexpr uint32_t kTagWrite = 4;
constexpr uint32_t kTagVerify = 5;
constexpr uint32_t kTagRollback = 6;
constexpr uint32_t kTagVerify2 = 7;

class ControlSequencer {
 public:
  using EventFn = std::function<void(const ControlEvent &)>;

  struct Stats {
    uint32_t write_tx = 0;  // frames actually transmitted (st/sl/rollback)
    uint32_t rejects = 0;
    uint32_t failures = 0;
    uint32_t successes = 0;
    uint32_t arm_expiries = 0;
  };

  void set_event_callback(EventFn fn) { event_fn_ = std::move(fn); }
  void configure(const ControlConfig &config) { config_ = config; }
  const ControlConfig &config() const { return config_; }

  // Unstamped arm never expires; the hub uses set_armed_at().
  void set_armed(bool armed) {
    armed_ = armed;
    arm_stamp_valid_ = false;
  }
  // (Re)starts the arm lifetime when turning on.
  void set_armed_at(bool armed, uint32_t now_ms) {
    armed_ = armed;
    arm_stamp_valid_ = armed;
    arm_since_ms_ = now_ms;
  }
  bool armed() const { return armed_; }
  bool inhibited() const { return inhibited_; }
  // Boot restore of persisted latch (no event, no store).
  void set_inhibited_loaded(bool v) { inhibited_ = v; }

  const ThermalLatch &thermal() const { return thermal_; }
  bool thermal_latched() const { return thermal_.latched(); }
  void on_ge_event(uint8_t eventcode, bool complete_local) {
    thermal_.on_ge_event(eventcode, complete_local);
  }
  // Periodic thermal-latch clear attempt and arm-expiry enforcement.
  void housekeeping(const ControlSnapshot &snap, uint32_t now_ms);
  // Enforce arm expiry at `now_ms`.
  void expire_arm_if_needed(uint32_t now_ms);

  // Enqueue a request; returns kAccepted or the rejection reason.
  ReasonCode request_limit(float value_a, const ControlSnapshot &snap,
                           uint32_t now_ms);
  ReasonCode request_power(bool on, const ControlSnapshot &snap,
                           uint32_t now_ms);
  // Clear latch; emits kLatchChanged on transition.
  bool clear_inhibit(const ControlSnapshot &snap, uint32_t now_ms);

  // Next transaction to run, or nullopt; may complete the op directly.
  std::optional<TxRequest> next_transaction(uint32_t now_ms,
                                            const ControlSnapshot &snap);
  // Completion of a sequencer transaction; `reply` valid only during call.
  void on_txn_result(uint32_t tag, bool transport_ok, const Frame *reply,
                     uint32_t now_ms, const ControlSnapshot &snap,
                     uint32_t attempts_sent = 1, bool vetoed = false);
  // Abort active op: pre-write phases reject without latching;
  // verify/rollback phases latch (state may be unknown).
  void abort_for_bootloader(uint32_t now_ms, const ControlSnapshot &snap);

  bool busy() const { return state_ != ControlState::kIdle; }
  ControlState state() const { return state_; }
  // Published control_state text.
  const char *state_name() const;
  const Stats &stats() const { return stats_; }
  // Live allowed upper bound for diagnostics (nullopt = unknown/stale).
  std::optional<uint8_t> current_upper(const ControlSnapshot &snap) const;
  // Effective warning temperature, or nullopt when rs is unknown/stale.
  std::optional<int> effective_warning_c(const ControlSnapshot &snap) const;

 private:
  enum class ReplyKind : uint8_t {
    kNone,
    kOkEcho,        // st: status 0 + echo match / sl: status 0
    kEchoMismatch,  // st only
    kLimitStatus,   // st: limitStatus != 0
    kPowerStatus,   // sl: status != 0
    kNoReply,       // timeout / undecodable
  };

  struct Op {
    ControlOp kind = ControlOp::kNone;
    uint8_t requested = 0;       // st
    bool desired_power = false;  // sl
    bool ramp_ready_for_off = false;
    uint8_t ramp_current = 0;
    uint8_t pre_write_soft = 0;
    uint32_t ramp_wait_until_ms = 0;
    RcReply pre_rc{};
    RsReply pre_rs{};
    RaReply pre_ra{};
    bool pre_rc_seen = false;
    bool pre_rs_seen = false;
    bool pre_ra_seen = false;
    ReplyKind reply_kind = ReplyKind::kNone;
    uint8_t avr_status = 0;
    bool has_avr_status = false;
    uint8_t echo = 0;
    bool has_echo = false;
    // Readback truth from VERIFY handlers / no-op paths.
    bool has_readback_soft = false;
    uint8_t readback_soft = 0;
    bool has_readback_power = false;
    bool readback_power = false;
  };

  ReasonCode reject(ReasonCode code, ControlOp op, uint8_t requested,
                    bool desired);
  void complete(ReasonCode code, uint32_t now_ms, const ControlSnapshot &snap);
  void latch();
  bool in_precheck() const {
    return state_ == ControlState::kPrecheckRc ||
           state_ == ControlState::kPrecheckRs ||
           state_ == ControlState::kPrecheckRa;
  }
  // Merged view for validation: captured pre-reads win over snapshot.
  struct Effective {
    bool rc_known = false;
    uint8_t rc_status = 0;
    bool rc_power = false;
    int16_t temperature = 0;
    uint8_t warning = 0;
    uint8_t cutoff = 0;
    bool rs_captured = false;
    LimitBounds bounds;
  };
  Effective effective_from(const ControlSnapshot &snap) const;
  // Interlock/bounds validation. At pre_tx, rc/rs/ra freshness comes from
  // the forced pre-reads and only id/config ages are re-checked. `st_rules`
  // applies st bounds/state rules (also used by ramp-off st steps).
  std::optional<ReasonCode> validate(const Effective &eff,
                                     const ControlSnapshot &snap, bool pre_tx,
                                     bool st_rules = false);
  std::optional<ReasonCode> check_bounds_and_range(
      const LimitBounds &bounds, uint8_t requested,
      std::optional<uint8_t> *upper_out) const;
  uint8_t ramp_next_target(uint8_t current, const ControlSnapshot &snap) const;
  bool rate_limited(ControlOp op, uint32_t now_ms) const;
  bool rc_safe_for_thermal(const Effective &eff) const;
  void emit(const ControlEvent &event);

  ControlConfig config_{};
  EventFn event_fn_{};
  ControlState state_ = ControlState::kIdle;
  Op op_{};
  bool armed_ = false;
  uint32_t arm_since_ms_ = 0;
  bool arm_stamp_valid_ = false;
  bool inhibited_ = false;
  ThermalLatch thermal_{};
  uint32_t last_st_done_ms_ = 0;
  uint32_t last_sl_done_ms_ = 0;
  bool has_st_done_ = false;
  bool has_sl_done_ = false;
  Stats stats_{};
};

}  // namespace garo
