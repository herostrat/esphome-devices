#pragma once

// Poll scheduler and non-blocking transaction manager.
// Pure logic with an injected wrap-safe millisecond clock (no ESPHome/Arduino).
//
// PollScheduler runs the boot sequence then the steady-state cadence.
// TransactionManager enforces timing, retries and response matching;
// events are dispatched inline while awaiting a response.

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>

#include "frame.h"

namespace garo {

enum class PollCommand : uint8_t {
  kRc,
  kRs,
  kRe,
  kRa,
  kId,
  kBm,
  kHy,
  kConfig,  // "()"
  kRt,
  kEc,
  kRl,
  kWq,
};

Command poll_command_id(PollCommand cmd);

// Wrap-safe elapsed check for uint32 millisecond clocks.
inline bool elapsed_at_least(uint32_t now_ms, uint32_t since_ms,
                             uint32_t interval_ms) {
  return static_cast<uint32_t>(now_ms - since_ms) >= interval_ms;
}
inline bool reached(uint32_t now_ms, uint32_t deadline_ms) {
  return static_cast<int32_t>(now_ms - deadline_ms) >= 0;
}

class PollScheduler {
 public:
  struct Intervals {
    uint32_t rc_ms = 5000;
    uint32_t rs_ms = 30000;
    uint32_t re_charging_ms = 30000;
    uint32_t re_idle_ms = 600000;
    uint32_t ra_ms = 60000;
    uint32_t id_ms = 60000;
    uint32_t hy_ms = 300000;
    uint32_t config_ms = 300000;
    uint32_t ec_ms = 600000;
    uint32_t rl_ms = 600000;
  };

  void set_intervals(const Intervals &intervals) { intervals_ = intervals; }
  Intervals &intervals() { return intervals_; }
  const Intervals &intervals() const { return intervals_; }
  uint32_t re_interval_ms() const {
    return charging_ ? intervals_.re_charging_ms : intervals_.re_idle_ms;
  }
  uint32_t interval_for(PollCommand cmd) const;

  void set_charging(bool charging) { charging_ = charging; }
  void set_serial_known(bool known) { serial_known_ = known; }
  void set_master(bool is_master) {
    master_known_ = true;
    master_ = is_master;
  }
  void set_firmware(uint8_t version, uint8_t revision) {
    firmware_known_ = true;
    firmware_version_ = version;
    firmware_revision_ = revision;
  }

  bool boot_complete() const { return phase_ == Phase::kSteady; }
  bool ec_applicable() const {
    return firmware_known_ && firmware_version_ >= 6 && firmware_revision_ >= 1;
  }
  bool wq_applicable() const {
    // Firmware rule only (no Castra identification source).
    return firmware_known_ &&
           (firmware_version_ > 7 ||
            (firmware_version_ == 7 && firmware_revision_ >= 5));
  }
  bool rl_applicable() const { return master_known_ && master_; }

  // Next command that should be issued now, if any.  Issuing it is the
  // caller's job via mark_issued() once the transaction actually starts.
  std::optional<PollCommand> next_due(uint32_t now_ms);
  void mark_issued(PollCommand cmd, uint32_t now_ms);
  // `data_ok` is the semantic verdict (decoded + command checks); a
  // transport success with data_ok == false counts as a failure.
  // rs_boot_valid (kRs only): serial < 0xFFFFFFFF and switchLimit != 0.
  void note_result(PollCommand cmd, bool success, bool data_ok,
                   bool rs_boot_valid, uint32_t now_ms);

  // Failed boot commands are parked; boot falls back to steady after deadline.
  static constexpr uint8_t kMaxBootFailures = 3;
  static constexpr uint32_t kDefaultBootDeadlineMs = 600000;  // 10 min
  void set_boot_deadline_ms(uint32_t ms) { boot_deadline_ms_ = ms; }
  uint32_t boot_deadline_ms() const { return boot_deadline_ms_; }

 private:
  enum class Phase : uint8_t { kBootIdent, kBootInfo, kSteady };
  static constexpr size_t kSlot(PollCommand cmd) {
    return static_cast<size_t>(cmd);
  }
  static constexpr size_t kCount = 12;

  bool gate_allows_boot(PollCommand cmd) const;
  bool gate_definitively_closed(PollCommand cmd) const;
  void enter_boot_info();
  void enter_steady(uint32_t now_ms);
  void note_first_seen(uint32_t now_ms);
  bool boot_deadline_expired(uint32_t now_ms) const;
  void record_failure(PollCommand cmd, uint32_t now_ms);
  bool boot_info_settled() const;

  Intervals intervals_{};
  Phase phase_ = Phase::kBootIdent;
  std::array<uint32_t, kCount> last_issued_{};
  std::array<bool, kCount> has_last_{};
  std::array<bool, kCount> boot_pending_{};
  std::array<uint32_t, kCount> boot_retry_after_{};
  std::array<uint8_t, kCount> boot_failures_{};
  // Per-command failure backoff.
  std::array<uint8_t, kCount> fail_count_{};
  std::array<uint32_t, kCount> not_before_{};
  uint32_t boot_rs_attempts_ = 0;
  uint32_t first_seen_ms_ = 0;
  bool has_first_seen_ = false;
  uint32_t boot_deadline_ms_ = kDefaultBootDeadlineMs;

  bool charging_ = false;
  bool serial_known_ = false;
  bool master_known_ = false;
  bool master_ = false;
  bool firmware_known_ = false;
  uint8_t firmware_version_ = 0;
  uint8_t firmware_revision_ = 0;
};

// Tagged request; tag 0 is reserved for poll transactions.
struct TxRequest {
  uint16_t command_id = 0;
  std::array<uint8_t, kMaxFrameLength> frame{};
  size_t frame_len = 0;
  uint32_t tag = 0;
  uint8_t max_attempts = 5;
};

class TransactionManager {
 public:
  // Called synchronously from update() when it is time to transmit.
  using SendFn = std::function<void(const uint8_t *data, size_t len)>;
  // Called for every 'I' (ge) frame, whether or not a request is pending.
  using EventFn = std::function<void(const Frame &frame)>;
  // Called exactly once per started poll transaction.  `frame` is
  // non-null only on success and is valid only during the call.
  using DoneFn =
      std::function<void(PollCommand cmd, bool success, const Frame *frame)>;
  // Tagged (sequencer) completion; vetoed marks a send-veto abort.
  using DoneRequestFn =
      std::function<void(uint32_t tag, bool success, const Frame *frame,
                         uint32_t attempts_sent, bool vetoed)>;
  // Checked immediately before every send/retry; false suppresses TX.
  using SendVetoFn = std::function<bool(uint32_t tag, uint16_t command_id)>;

  struct Config {
    uint32_t pre_tx_delay_ms = 100;
    uint32_t response_timeout_ms = 4000;
    uint32_t grace_ms = 100;  // late-response catch after timeout
    uint32_t retry_delay_ms = 500;
    uint32_t min_gap_ms = 250;  // between successive requests
    uint8_t max_attempts = 5;
  };

  struct Stats {
    uint32_t tx_frames = 0;
    uint32_t completed = 0;
    uint32_t failed = 0;
    uint32_t timeouts = 0;
    uint32_t retries = 0;
    uint32_t stray_responses = 0;
    uint32_t non_ge_events = 0;    // 'I' frames whose command is not ge
    uint32_t aborted = 0;          // transactions aborted via abort()
    uint32_t vetoed = 0;           // sends suppressed by the send veto
    uint32_t last_latency_ms = 0;  // send -> matching response
  };

  void set_callbacks(SendFn send, EventFn event, DoneFn done) {
    send_ = std::move(send);
    event_ = std::move(event);
    done_ = std::move(done);
  }
  void set_request_done_callback(DoneRequestFn done) {
    done_request_ = std::move(done);
  }
  void set_send_veto_callback(SendVetoFn veto) { send_veto_ = std::move(veto); }
  void set_config(const Config &config) { config_ = config; }

  // Returns false without sending if busy, gap not elapsed, or request invalid.
  bool try_start(PollCommand cmd, uint32_t serial, bool serial_known,
                 uint32_t now_ms);

  // Start a tagged frame; manager handles timing/matching.
  bool try_start_frame(const TxRequest &request, uint32_t now_ms);
  // Tag of the outstanding transaction (0 = legacy poll), for logging.
  uint32_t current_tag() const { return current_tag_; }

  // Advance the state machine; call every loop iteration.
  void update(uint32_t now_ms);

  // Feed a validated frame from the stream parser.
  void on_frame(const Frame &frame, uint32_t now_ms);

  // Abort outstanding transaction; callback fires once with success == false.
  void abort();

  bool busy() const { return state_ != State::kIdle; }
  std::optional<PollCommand> current() const {
    if (!busy()) return std::nullopt;
    return current_;
  }
  const Stats &stats() const { return stats_; }
  void reset() {
    state_ = State::kIdle;
    has_last_send_ = false;
    stats_ = Stats{};
  }

 private:
  enum class State : uint8_t { kIdle, kPreTx, kWait, kGrace, kRetryDelay };

  void finish(bool success, const Frame *frame, bool vetoed = false);

  bool start_common(const uint8_t *frame, size_t frame_len, uint16_t command_id,
                    uint32_t tag, uint8_t max_attempts, uint32_t now_ms);

  Config config_{};
  SendFn send_;
  EventFn event_;
  DoneFn done_;
  DoneRequestFn done_request_;
  SendVetoFn send_veto_;

  State state_ = State::kIdle;
  PollCommand current_ = PollCommand::kRs;
  // current_tag_ != 0 routes completion to done_request_.
  uint32_t current_tag_ = 0;
  uint16_t expected_command_id_ = 0;
  uint8_t current_max_attempts_ = 0;
  std::array<uint8_t, kMaxFrameLength> request_{};
  size_t request_len_ = 0;
  uint8_t attempts_sent_ = 0;
  uint32_t pre_deadline_ = 0;
  uint32_t send_time_ = 0;
  uint32_t deadline_ = 0;
  uint32_t grace_deadline_ = 0;
  uint32_t retry_deadline_ = 0;
  uint32_t last_send_ms_ = 0;
  bool has_last_send_ = false;
  Stats stats_{};
};

}  // namespace garo
