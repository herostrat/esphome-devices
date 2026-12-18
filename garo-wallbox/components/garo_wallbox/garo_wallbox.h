#pragma once

// ESPHome hub for the GARO GLB wallbox AVR link.
//
// Owns the pure protocol core, pumps the UART non-blocking in loop(), and
// publishes telemetry to registered entities.
//
// Polling sends only allowlisted queries from build_readonly_request();
// the sequencer may send bounded st/sl frames while armed.

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "esphome/components/binary_sensor/binary_sensor.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/components/text_sensor/text_sensor.h"

// number/switch/button headers are only included in the hub .cpp.
#include "control.h"
#include "esphome/components/uart/uart.h"
#include "esphome/core/component.h"
#include "frame.h"
#include "monitor.h"
#include "parser.h"
#include "scheduler.h"

namespace esphome {
namespace number {
class Number;
}
namespace switch_ {
class Switch;
}
namespace button {
class Button;
}
namespace garo_wallbox {

// Kinds shared with the Python platform mappings.
enum class GaroSensorKind : uint8_t {
  CHARGING_POWER,  // scaled instPower (W, inferred unit)
  INST_POWER_RAW,  // unscaled instPower diagnostic
  CURRENT_L1,      // scaled, mA (inferred)
  CURRENT_L2,
  CURRENT_L3,
  CURRENT_L1_RAW,
  CURRENT_L2_RAW,
  CURRENT_L3_RAW,
  PHASE_POWER_L1_RAW,
  PHASE_POWER_L2_RAW,
  PHASE_POWER_L3_RAW,
  ENERGY_COUNTER_RAW,  // unit unknown; published raw
  EVENT_ENERGY_RAW,    // ge energyMeter, raw
  PP_LEVEL,            // rc ppLevel
  CHARGING_STATUS_CODE,
  TEMPERATURE,
  WARNING_TEMPERATURE,
  CUTOFF_TEMPERATURE,
  FACTORY_LIMIT,
  SWITCH_LIMIT,
  SOFT_LIMIT,
  HARD_LIMIT,
  EVENTCODE,
  EVENT_METER_STATUS,
  EVENT_COUNT,
  METER_TYPE_CODE,
  PRODUCT_ID_CODE,
  RFID_STATUS_CODE,
  FIRMWARE_CHARGE_LIMIT,
  PP_LEVEL_CONFIG,
  CP_LEVEL_HIGH,
  CP_LEVEL_LOW,
  SW1_VALUE,
  SW2_VALUE,
  MASTER_MODE_CODE,
  LB_PHASE_CONFIG,
  EC_MAX_PHASE_CURRENT,
  EC_MAX_PHASE_POWER_KW,
  EC_PHASE,
  RL_MAX_PHASE_CURRENT,
  RL_MAX_PHASE_POWER_KW,
  RL_PHASE,
  WQ_LEFT_MIN,
  WQ_RIGHT_MIN,
  TWIN_SWITCH_LIMIT,
  LAST_FRAME_AGE_S,
  FRAME_COUNT,
  XOR_ERROR_COUNT,
  LENGTH_ERROR_COUNT,
  TIMEOUT_COUNT,
  RETRY_COUNT,
  TX_COUNT,
  COMMAND_LATENCY_MS,
  // Control diagnostics.
  CURRENT_LIMIT_MAX_ALLOWED,
  CONTROL_WRITES,
  CONTROL_REJECTS,
  CONTROL_FAILURES,
  EFFECTIVE_WARNING_TEMPERATURE,
};

enum class GaroTextKind : uint8_t {
  CHARGING_STATE,
  FAULT_STATE,
  FIRMWARE_VERSION,
  PRODUCT_ID,
  SERIAL_NUMBER,
  CPU_TYPE,
  METER_TYPE,
  METER_SERIAL,
  GRID_NET_TYPE,
  RFID_READER_STATUS,
  LINK_STATE,
  BOOTLOADER_TEXT,
  LAST_EVENT,
  RFID_TAG,
  EVENT_SERIAL,
  RTC_TIME,
  MASTER_ROLE,    // from "()": master / non-master
  TWIN_TOPOLOGY,  // from rs twin fields: "single" / "twin_present"
  TWIN_SERIAL,
  DIP_SUMMARY,
  CONTROL_STATE,
  LAST_CONTROL_RESULT,
};

enum class GaroBinaryKind : uint8_t {
  POWER_ACTIVATED,
  IS_CHARGING,
  IS_FAULT,
  OVERHEAT_ALARM,
  RFID_READER_PRESENT,
  PENDING_RESET,
  RFID_REQUEST,
  METER_READ_OK,
  EC_ACTIVE_LB,  // from ec only
  RL_ACTIVE_LB,  // from rl only
  LINK_OK,
  CONTROL_INHIBITED,
  CONTROL_ARMED,
  THERMAL_ALARM_LATCHED,
};

// Leaf-platform kinds (number/switch/button).
enum class GaroNumberKind : uint8_t { CURRENT_LIMIT };
enum class GaroSwitchKind : uint8_t { CONTROL_ENABLED, CHARGE_ENABLE };
enum class GaroButtonKind : uint8_t { CLEAR_INHIBIT };

class GaroWallboxHub : public Component, public uart::UARTDevice {
 public:
  void setup() override;
  void loop() override;
  void dump_config() override;

  void register_sensor(GaroSensorKind kind, sensor::Sensor *sensor);
  void register_text_sensor(GaroTextKind kind,
                            text_sensor::TextSensor *text_sensor);
  void register_binary_sensor(GaroBinaryKind kind,
                              binary_sensor::BinarySensor *binary_sensor);

  // Poll interval overrides (ms).
  void set_poll_interval_rc(uint32_t ms) { scheduler_.intervals().rc_ms = ms; }
  void set_poll_interval_rs(uint32_t ms) { scheduler_.intervals().rs_ms = ms; }
  void set_poll_interval_re_charging(uint32_t ms) {
    scheduler_.intervals().re_charging_ms = ms;
  }
  void set_poll_interval_re_idle(uint32_t ms) {
    scheduler_.intervals().re_idle_ms = ms;
  }
  void set_poll_interval_ra(uint32_t ms) { scheduler_.intervals().ra_ms = ms; }
  void set_poll_interval_id(uint32_t ms) { scheduler_.intervals().id_ms = ms; }
  void set_poll_interval_hy(uint32_t ms) { scheduler_.intervals().hy_ms = ms; }
  void set_poll_interval_config(uint32_t ms) {
    scheduler_.intervals().config_ms = ms;
  }
  void set_poll_interval_ec(uint32_t ms) { scheduler_.intervals().ec_ms = ms; }
  void set_poll_interval_rl(uint32_t ms) { scheduler_.intervals().rl_ms = ms; }
  void set_diagnostic_interval_ms(uint32_t ms) { diagnostic_interval_ms_ = ms; }

  void register_number(GaroNumberKind kind, number::Number *number);
  void register_switch(GaroSwitchKind kind, switch_::Switch *switch_);
  void register_button(GaroButtonKind kind, button::Button *button);

  // Build-time control configuration.
  void set_max_current_limit(uint8_t limit_a) { max_current_limit_ = limit_a; }
  void set_allow_power_toggle(bool allow) { allow_power_toggle_ = allow; }
  void set_allow_st_while_charging(bool allow) {
    allow_st_while_charging_ = allow;
  }
  void set_arm_timeout_ms(uint32_t ms) { arm_timeout_ms_ = ms; }

  // Control entry points.
  bool request_current_limit(float value_a);
  bool request_charge_enable(bool on);
  void set_control_armed(bool armed);
  void request_clear_inhibit();

 private:
  struct SensorBinding {
    GaroSensorKind kind;
    sensor::Sensor *sensor;
    float last = 0.0f;
    bool has_last = false;
  };
  struct TextBinding {
    GaroTextKind kind;
    text_sensor::TextSensor *sensor;
    std::string last;
    bool has_last = false;
  };
  struct BinaryBinding {
    GaroBinaryKind kind;
    binary_sensor::BinarySensor *sensor;
    bool last = false;
    bool has_last = false;
  };
  struct NumberBinding {
    GaroNumberKind kind;
    number::Number *number;
    float last = 0.0f;
    bool has_last = false;
  };
  struct SwitchBinding {
    GaroSwitchKind kind;
    switch_::Switch *switch_;
    bool last = false;
    bool has_last = false;
  };
  struct ButtonBinding {
    GaroButtonKind kind;
    button::Button *button;
  };

  enum class Group : uint8_t {
    kRc,
    kRs,
    kRe,
    kRa,
    kId,
    kBm,
    kConfig,
    kHy,
    kRt,
    kEc,
    kRl,
    kWq,
    kGe,
    kCount,
  };

  // Semantic verdict on a transported reply.
  struct ResponseOutcome {
    bool data_ok = false;
    bool rs_boot_valid = false;  // only meaningful for kRs
  };

  void on_uart_send(const uint8_t *data, size_t len);
  void on_event_frame(const garo::Frame &frame);
  void on_transaction_done(garo::PollCommand cmd, bool success,
                           const garo::Frame *frame);
  ResponseOutcome handle_response(garo::PollCommand cmd,
                                  const garo::Frame &frame, uint32_t now_ms);
  void handle_event(const garo::Frame &frame, uint32_t now_ms);
  void resume_from_bootloader(uint32_t now_ms, const char *reason);

  void publish_sensor(GaroSensorKind kind, float value);
  void publish_sensor_unknown(GaroSensorKind kind);
  void publish_text(GaroTextKind kind, const std::string &value);
  void publish_text_unavailable(GaroTextKind kind);
  void publish_binary(GaroBinaryKind kind, bool value);
  void publish_number(GaroNumberKind kind, float value);
  void publish_switch(GaroSwitchKind kind, bool value);
  // ESPHome binary sensors cannot represent "unknown"; publish false and
  // let LINK_STATE mark data invalid.
  void publish_binary_unknown(GaroBinaryKind kind);

  void mark_group_valid(Group group, uint32_t now_ms);
  uint32_t group_stale_threshold_ms(Group group) const;
  void publish_group_unknown(Group group);
  void check_housekeeping(uint32_t now_ms);
  void publish_diagnostics(uint32_t now_ms);
  void publish_link_state(uint32_t now_ms, bool force);

  garo::StreamParser parser_{};
  garo::PollScheduler scheduler_{};
  garo::TransactionManager tx_manager_{};
  garo::LinkMonitor monitor_{};

  std::vector<SensorBinding> sensor_bindings_{};
  std::vector<TextBinding> text_bindings_{};
  std::vector<BinaryBinding> binary_bindings_{};

  // Identity / scaling state learned from rs/id replies.
  uint32_t serial_ = 0;
  bool serial_known_ = false;
  uint32_t bm_request_serial_ = 0;
  bool multiplier_known_ = false;
  uint32_t current_multiplier_ = 1;
  uint8_t last_charging_status_ = 0;
  bool has_charging_status_ = false;

  // Link/staleness bookkeeping lives in monitor_.
  bool bootloader_reported_ = false;
  uint32_t bootloader_texts_seen_ = 0;
  uint32_t bootloader_stop_until_ms_ = 0;
  // Polling pause after bootloader text; a valid frame resumes early.
  static constexpr uint32_t kBootloaderStopMs = 5 * 60 * 1000;
  std::string last_link_state_{"unknown"};
  uint32_t last_housekeeping_ms_ = 0;
  uint32_t last_diagnostic_ms_ = 0;
  uint32_t diagnostic_interval_ms_ = 5000;
  uint32_t event_count_ = 0;
  bool initial_published_ = false;

  // Control configuration.
  uint8_t max_current_limit_ = 16;
  bool allow_power_toggle_ = false;
  bool allow_st_while_charging_ = false;
  uint32_t arm_timeout_ms_ = 300000;  // 5 min finite arm lifetime (0 = never)
  std::vector<NumberBinding> number_bindings_{};
  std::vector<SwitchBinding> switch_bindings_{};
  std::vector<ButtonBinding> button_bindings_{};

  void on_control_event(const garo::ControlEvent &event);
  void on_sequencer_txn_done(uint32_t tag, bool success,
                             const garo::Frame *frame, uint32_t attempts_sent,
                             bool vetoed);
  garo::ControlSnapshot build_control_snapshot(uint32_t now_ms) const;
  void publish_control_diagnostics(uint32_t now_ms);
  // Send-time veto for the transaction manager (retries included).
  bool control_send_allowed(uint32_t tag, uint16_t command_id);
  garo::LatchLoadState load_inhibit_latch();
  bool store_inhibit_latch(bool inhibited);
  void note_latch_recovered_at_boot();

  garo::ControlSequencer sequencer_{};
  // Last decoded telemetry feeding ControlSnapshot.
  std::optional<garo::RsReply> last_rs_{};
  std::optional<garo::RaReply> last_ra_{};
  std::optional<garo::IdReply> last_id_{};
  std::optional<garo::ConfigReply> last_config_{};
  std::optional<garo::EcReply> last_ec_{};
  std::optional<garo::RlReply> last_rl_{};
  bool last_rc_power_ = false;
  bool latch_recovered_pending_ = false;
  bool latch_corrupt_pending_ = false;
};

}  // namespace garo_wallbox
}  // namespace esphome
