#include "garo_wallbox.h"

#include <cmath>
#include <cstdio>

#include "esphome/components/button/button.h"
#include "esphome/components/number/number.h"
#include "esphome/components/switch/switch.h"
#include "esphome/core/log.h"
#include "esphome/core/preferences.h"

namespace esphome {
namespace garo_wallbox {
namespace {

const char *TAG = "garo_wallbox";

std::string format_version(uint8_t version, uint8_t revision) {
  char buf[16];
  std::snprintf(buf, sizeof(buf), "%u.%u", static_cast<unsigned>(version),
                static_cast<unsigned>(revision));
  return buf;
}

std::string format_rtc(const garo::RtReply &rtc) {
  char buf[32];
  std::snprintf(buf, sizeof(buf), "%04u-%02u-%02u %02u:%02u:%02u",
                static_cast<unsigned>(2000 + rtc.year_minus_2000),
                static_cast<unsigned>(rtc.month),
                static_cast<unsigned>(rtc.day), static_cast<unsigned>(rtc.hour),
                static_cast<unsigned>(rtc.minute),
                static_cast<unsigned>(rtc.second));
  return buf;
}

}  // namespace

void GaroWallboxHub::setup() {
  parser_.reset();
  monitor_.reset();
  tx_manager_.reset();
  tx_manager_.set_callbacks(
      [this](const uint8_t *data, size_t len) {
        this->on_uart_send(data, len);
      },
      [this](const garo::Frame &frame) { this->on_event_frame(frame); },
      [this](garo::PollCommand cmd, bool success, const garo::Frame *frame) {
        this->on_transaction_done(cmd, success, frame);
      });
  {
    garo::ControlConfig config;
    config.allow_power_toggle = allow_power_toggle_;
    config.allow_st_while_charging = allow_st_while_charging_;
    config.deployment_max = max_current_limit_;
    config.arm_timeout_ms = arm_timeout_ms_;
    config.rc_stale_ms = 3 * scheduler_.intervals().rc_ms;
    config.rs_stale_ms = 3 * scheduler_.intervals().rs_ms;
    config.ra_stale_ms = 3 * scheduler_.intervals().ra_ms;
    config.id_stale_ms = 3 * scheduler_.intervals().id_ms;
    config.config_stale_ms = 3 * scheduler_.intervals().config_ms;
    sequencer_.configure(config);
    sequencer_.set_event_callback([this](const garo::ControlEvent &event) {
      this->on_control_event(event);
    });
    tx_manager_.set_request_done_callback([this](uint32_t tag, bool success,
                                                 const garo::Frame *frame,
                                                 uint32_t attempts_sent,
                                                 bool vetoed) {
      this->on_sequencer_txn_done(tag, success, frame, attempts_sent, vetoed);
    });
    // Send-time veto, re-checked before initial send and every retry.
    tx_manager_.set_send_veto_callback(
        [this](uint32_t tag, uint16_t command_id) {
          return this->control_send_allowed(tag, command_id);
        });
    // Always disarmed at boot. A persisted inhibit latch is restored and
    // never cleared by boot.
    sequencer_.set_armed(false);
    switch (load_inhibit_latch()) {
      case garo::LatchLoadState::kLatched:
        sequencer_.set_inhibited_loaded(true);
        latch_recovered_pending_ = true;
        ESP_LOGW(TAG, "persisted control inhibit latch recovered at boot");
        break;
      case garo::LatchLoadState::kCorrupt:
        // Corrupt latch storage fails safe to latched.
        sequencer_.set_inhibited_loaded(true);
        latch_corrupt_pending_ = true;
        ESP_LOGE(TAG,
                 "persisted inhibit latch unreadable/corrupt; "
                 "failing safe to INHIBITED (clear via button flow)");
        break;
      case garo::LatchLoadState::kClear:
        break;
    }
    ESP_LOGW(TAG,
             "deployment cap %u A MUST be <= SW1 upstream fuse / site "
             "breaker rating",
             static_cast<unsigned>(max_current_limit_));
  }
  ESP_LOGI(TAG, "GARO wallbox hub ready (telemetry + bounded control)");
}

void GaroWallboxHub::dump_config() {
  ESP_LOGCONFIG(TAG, "GARO wallbox hub (telemetry + bounded control):");
  ESP_LOGCONFIG(TAG,
                "  cap=%uA allow_power_toggle=%s allow_st_while_charging=%s",
                static_cast<unsigned>(max_current_limit_),
                allow_power_toggle_ ? "true" : "false",
                allow_st_while_charging_ ? "true" : "false");
  ESP_LOGCONFIG(TAG, "  arm_timeout=%ums (0=never expires)",
                static_cast<unsigned>(arm_timeout_ms_));
  ESP_LOGCONFIG(TAG, "  armed=%s inhibited=%s thermal_latched=%s",
                sequencer_.armed() ? "true" : "false",
                sequencer_.inhibited() ? "true" : "false",
                sequencer_.thermal_latched() ? "true" : "false");
  ESP_LOGCONFIG(TAG, "  poll rc=%ums rs=%ums re_idle=%ums",
                static_cast<unsigned>(scheduler_.intervals().rc_ms),
                static_cast<unsigned>(scheduler_.intervals().rs_ms),
                static_cast<unsigned>(scheduler_.intervals().re_idle_ms));
}

void GaroWallboxHub::register_sensor(GaroSensorKind kind,
                                     sensor::Sensor *sensor) {
  sensor_bindings_.push_back(SensorBinding{kind, sensor, 0.0f, false});
}

void GaroWallboxHub::register_text_sensor(
    GaroTextKind kind, text_sensor::TextSensor *text_sensor) {
  text_bindings_.push_back(TextBinding{kind, text_sensor, "", false});
}

void GaroWallboxHub::register_binary_sensor(
    GaroBinaryKind kind, binary_sensor::BinarySensor *binary_sensor) {
  binary_bindings_.push_back(BinaryBinding{kind, binary_sensor, false, false});
}

void GaroWallboxHub::loop() {
  const uint32_t now = millis();

  // 1) Drain RX first (events dispatched before any new TX).
  uint8_t byte = 0;
  while (this->available() && this->read_byte(&byte)) {
    for (auto &frame : parser_.feed(&byte, 1)) {
      monitor_.note_valid_frame(now);
      tx_manager_.on_frame(frame, now);
      // A valid frame after bootloader text means normal firmware: resume.
      if (bootloader_reported_) {
        resume_from_bootloader(now, "valid frame received");
      }
    }
  }

  // 2) Bootloader text: abort transaction, pause polling for a bounded
  //    window, report it. No firmware-update path. Repeat texts extend.
  if (parser_.stats().bootloader_texts != bootloader_texts_seen_) {
    bootloader_texts_seen_ = parser_.stats().bootloader_texts;
    bootloader_stop_until_ms_ = now + kBootloaderStopMs;
    if (!bootloader_reported_) {
      bootloader_reported_ = true;
      // Abort control op and force disarm; re-arm required after recovery.
      sequencer_.abort_for_bootloader(now, build_control_snapshot(now));
      set_control_armed(false);
      tx_manager_.abort();
      publish_text(GaroTextKind::BOOTLOADER_TEXT, parser_.bootloader_text());
      ESP_LOGE(
          TAG,
          "bootloader text '%s' seen; transaction aborted, polling stopped "
          "for up to %us (firmware update out of scope)",
          parser_.bootloader_text(),
          static_cast<unsigned>(kBootloaderStopMs / 1000));
    }
  }
  if (bootloader_reported_ && garo::reached(now, bootloader_stop_until_ms_)) {
    resume_from_bootloader(now, "bootloader stop window expired");
  }

  // 3) Advance the transaction state machine.
  tx_manager_.update(now);

  // 4) While a control operation is active it owns the bus.
  if (!bootloader_reported_ && sequencer_.busy() && !tx_manager_.busy()) {
    if (auto tx = sequencer_.next_transaction(now, build_control_snapshot(now));
        tx.has_value()) {
      tx_manager_.try_start_frame(*tx, now);
    }
  }
  // 5) Start the next due poll when the bus is idle.
  bool control_busy = false;
  control_busy = sequencer_.busy();
  if (!bootloader_reported_ && !control_busy && !tx_manager_.busy()) {
    if (auto due = scheduler_.next_due(now); due.has_value()) {
      if (tx_manager_.try_start(*due, serial_, serial_known_, now)) {
        scheduler_.mark_issued(*due, now);
        if (*due == garo::PollCommand::kBm) {
          bm_request_serial_ = serial_;
        }
      }
    }
  }

  // 6) Throttled housekeeping: link state, staleness, diagnostics.
  if (!initial_published_) {
    initial_published_ = true;
    publish_text(GaroTextKind::BOOTLOADER_TEXT, "none");
    publish_link_state(now, true);
    last_housekeeping_ms_ = now;
    last_diagnostic_ms_ = now;
  } else if (now - last_housekeeping_ms_ >= 1000) {
    last_housekeeping_ms_ = now;
    check_housekeeping(now);
  }
  if (now - last_diagnostic_ms_ >= diagnostic_interval_ms_) {
    last_diagnostic_ms_ = now;
    publish_diagnostics(now);
  }
}

void GaroWallboxHub::resume_from_bootloader(uint32_t now_ms,
                                            const char *reason) {
  (void)now_ms;
  bootloader_reported_ = false;
  publish_text(GaroTextKind::BOOTLOADER_TEXT, "none");
  publish_link_state(millis(), true);
  ESP_LOGW(TAG, "resuming polling after bootloader text (%s)", reason);
}

void GaroWallboxHub::on_uart_send(const uint8_t *data, size_t len) {
  // Sole write site.
  this->write_array(data, len);
  const uint32_t tag = tx_manager_.current_tag();
  if (tag != 0) {
    if (len <= 64) {
      std::string hex;
      hex.reserve(len * 2);
      const char *digits = "0123456789abcdef";
      for (size_t i = 0; i < len; ++i) {
        hex.push_back(digits[(data[i] >> 4) & 0xF]);
        hex.push_back(digits[data[i] & 0xF]);
      }
      ESP_LOGD("garo.control", "TX tag=%u len=%zu hex=%s",
               static_cast<unsigned>(tag), len, hex.c_str());
    } else {
      ESP_LOGD("garo.control", "TX tag=%u len=%zu", static_cast<unsigned>(tag),
               len);
    }
    return;
  }
  ESP_LOGD(TAG, "TX %zu bytes (poll query)", len);
}

void GaroWallboxHub::on_event_frame(const garo::Frame &frame) {
  handle_event(frame, millis());
}

void GaroWallboxHub::on_transaction_done(garo::PollCommand cmd, bool success,
                                         const garo::Frame *frame) {
  ResponseOutcome outcome;
  if (success && frame != nullptr) {
    outcome = handle_response(cmd, *frame, millis());
    if (!outcome.data_ok) {
      ESP_LOGW(TAG,
               "reply to command 0x%04X rejected semantically "
               "(decode/boot-echo/meter check); counted as failure",
               static_cast<unsigned>(garo::poll_command_id(cmd)));
    }
  } else {
    ESP_LOGW(TAG, "transaction for command 0x%04X failed after retries",
             static_cast<unsigned>(garo::poll_command_id(cmd)));
  }
  scheduler_.note_result(cmd, success, outcome.data_ok, outcome.rs_boot_valid,
                         millis());
}

// data_ok: decoded and passed command checks; rs_boot_valid: boot gate.
GaroWallboxHub::ResponseOutcome GaroWallboxHub::handle_response(
    garo::PollCommand cmd, const garo::Frame &frame, uint32_t now_ms) {
  ResponseOutcome outcome;
  using Kind = GaroSensorKind;
  using Text = GaroTextKind;
  using Bin = GaroBinaryKind;
  switch (cmd) {
    case garo::PollCommand::kRc: {
      garo::RcReply rc;
      if (!garo::decode_rc(frame, &rc)) return outcome;
      last_charging_status_ = rc.charging_status;
      has_charging_status_ = true;
      last_rc_power_ = rc.power_activated;
      publish_switch(GaroSwitchKind::CHARGE_ENABLE, rc.power_activated);
      publish_text(Text::CHARGING_STATE,
                   garo::charging_status_name(rc.charging_status));
      publish_sensor(Kind::CHARGING_STATUS_CODE,
                     static_cast<float>(rc.charging_status));
      publish_binary(Bin::POWER_ACTIVATED, rc.power_activated);
      publish_sensor(Kind::PP_LEVEL, static_cast<float>(rc.pp_level));
      publish_binary(Bin::IS_CHARGING,
                     garo::charging_status_is_charging(rc.charging_status));
      const bool fault = garo::charging_status_is_fault(rc.charging_status);
      publish_binary(Bin::IS_FAULT, fault);
      publish_text(
          Text::FAULT_STATE,
          fault ? garo::charging_status_name(rc.charging_status) : "NONE");
      publish_binary(Bin::OVERHEAT_ALARM,
                     rc.charging_status == 112 || rc.charging_status == 128);
      scheduler_.set_charging(
          garo::charging_status_is_active_session(rc.charging_status));
      mark_group_valid(Group::kRc, now_ms);
      outcome.data_ok = true;
      return outcome;
    }
    case garo::PollCommand::kRs: {
      garo::RsReply rs;
      if (!garo::decode_rs(frame, &rs)) return outcome;
      last_rs_ = rs;
      publish_text(Text::FIRMWARE_VERSION,
                   format_version(rs.firmware_version, rs.firmware_revision));
      publish_sensor(Kind::PRODUCT_ID_CODE, static_cast<float>(rs.product_id));
      publish_text(Text::PRODUCT_ID, garo::product_id_name(rs.product_id));
      publish_sensor(Kind::FACTORY_LIMIT, static_cast<float>(rs.factory_limit));
      publish_sensor(Kind::SWITCH_LIMIT, static_cast<float>(rs.switch_limit));
      publish_sensor(Kind::RFID_STATUS_CODE,
                     static_cast<float>(rs.rfid_status));
      publish_sensor(Kind::TEMPERATURE, static_cast<float>(rs.temperature));
      publish_sensor(Kind::WARNING_TEMPERATURE,
                     static_cast<float>(rs.warning_temperature));
      publish_sensor(Kind::CUTOFF_TEMPERATURE,
                     static_cast<float>(rs.cutoff_temperature));
      const bool serial_valid = rs.serial != 0xFFFFFFFFu;
      if (serial_valid) {
        serial_ = rs.serial;
        serial_known_ = true;
        scheduler_.set_serial_known(true);
        publish_text(Text::SERIAL_NUMBER, std::to_string(rs.serial));
      }
      if (rs.has_twin) {
        if (rs.has_twin_switch_limit) {
          publish_sensor(Kind::TWIN_SWITCH_LIMIT,
                         static_cast<float>(rs.twin_switch_limit));
        } else {
          publish_sensor_unknown(Kind::TWIN_SWITCH_LIMIT);
        }
        if (rs.twin_serial != 0 && rs.twin_serial != 0xFFFFFFFFu) {
          publish_text(Text::TWIN_SERIAL, std::to_string(rs.twin_serial));
          publish_text(Text::TWIN_TOPOLOGY, "twin_present");
        } else {
          publish_text(Text::TWIN_SERIAL, "none");
          publish_text(Text::TWIN_TOPOLOGY, "single");
        }
      }
      mark_group_valid(Group::kRs, now_ms);
      outcome.data_ok = true;
      outcome.rs_boot_valid = serial_valid && rs.switch_limit != 0;
      return outcome;
    }
    case garo::PollCommand::kRe: {
      garo::ReReply re;
      if (!garo::decode_re(frame, &re)) return outcome;
      if (re.success != 0) {
        // Meter error: keep last good values; staleness handling takes over.
        publish_binary(Bin::METER_READ_OK, false);
        ESP_LOGW(TAG, "re reply success=%u (meter error); values not updated",
                 static_cast<unsigned>(re.success));
        return outcome;
      }
      publish_binary(Bin::METER_READ_OK, true);
      publish_sensor(Kind::METER_TYPE_CODE, static_cast<float>(re.meter_type));
      publish_text(Text::METER_TYPE, garo::meter_type_name(re.meter_type));
      publish_sensor(Kind::ENERGY_COUNTER_RAW,
                     static_cast<float>(re.acc_energy));
      publish_sensor(Kind::INST_POWER_RAW,
                     static_cast<float>(re.inst_power_raw));
      publish_text(Text::METER_SERIAL, re.meter_serial);
      publish_text(Text::GRID_NET_TYPE,
                   re.has_grid_net_type ? (re.grid_net_type == 0 ? "TN" : "IT")
                                        : "unknown");
      const Kind kRawCurrent[] = {Kind::CURRENT_L1_RAW, Kind::CURRENT_L2_RAW,
                                  Kind::CURRENT_L3_RAW};
      const Kind kScaledCurrent[] = {Kind::CURRENT_L1, Kind::CURRENT_L2,
                                     Kind::CURRENT_L3};
      const Kind kPhasePower[] = {Kind::PHASE_POWER_L1_RAW,
                                  Kind::PHASE_POWER_L2_RAW,
                                  Kind::PHASE_POWER_L3_RAW};
      for (size_t i = 0; i < 3; ++i) {
        publish_sensor(kRawCurrent[i],
                       static_cast<float>(re.phase_current_raw[i]));
        publish_sensor(kPhasePower[i],
                       static_cast<float>(re.phase_power_raw[i]));
        if (multiplier_known_) {
          publish_sensor(kScaledCurrent[i],
                         static_cast<float>(re.phase_current_raw[i]) *
                             static_cast<float>(current_multiplier_));
        } else {
          publish_sensor_unknown(kScaledCurrent[i]);
        }
      }
      if (multiplier_known_) {
        publish_sensor(Kind::CHARGING_POWER,
                       static_cast<float>(re.inst_power_raw) *
                           static_cast<float>(current_multiplier_));
      } else {
        publish_sensor_unknown(Kind::CHARGING_POWER);
      }
      mark_group_valid(Group::kRe, now_ms);
      outcome.data_ok = true;
      return outcome;
    }
    case garo::PollCommand::kRa: {
      garo::RaReply ra;
      if (!garo::decode_ra(frame, &ra)) return outcome;
      publish_sensor(Kind::SOFT_LIMIT, static_cast<float>(ra.soft_limit));
      publish_sensor(Kind::HARD_LIMIT, static_cast<float>(ra.hard_limit));
      last_ra_ = ra;
      publish_number(GaroNumberKind::CURRENT_LIMIT,
                     static_cast<float>(ra.soft_limit));
      mark_group_valid(Group::kRa, now_ms);
      outcome.data_ok = true;
      return outcome;
    }
    case garo::PollCommand::kId: {
      garo::IdReply id;
      if (!garo::decode_id(frame, &id)) return outcome;
      last_id_ = id;
      publish_sensor(Kind::PRODUCT_ID_CODE, static_cast<float>(id.product_id));
      publish_text(Text::PRODUCT_ID, garo::product_id_name(id.product_id));
      publish_text(Text::FIRMWARE_VERSION,
                   format_version(id.firmware_version, id.firmware_revision));
      publish_binary(Bin::PENDING_RESET, id.pending_reset != 0);
      scheduler_.set_firmware(id.firmware_version, id.firmware_revision);
      current_multiplier_ =
          garo::current_multiplier(id.firmware_version, id.firmware_revision);
      multiplier_known_ = true;
      mark_group_valid(Group::kId, now_ms);
      outcome.data_ok = true;
      return outcome;
    }
    case garo::PollCommand::kBm: {
      garo::BmReply bm;
      if (!garo::decode_bm(frame, &bm)) return outcome;
      if (bm.serial != bm_request_serial_) {
        // bm reply must echo the request serial.
        ESP_LOGW(TAG, "bm reply serial %u does not echo request %u; ignored",
                 static_cast<unsigned>(bm.serial),
                 static_cast<unsigned>(bm_request_serial_));
        return outcome;
      }
      publish_text(Text::FIRMWARE_VERSION,
                   format_version(bm.firmware_version, bm.firmware_revision));
      publish_text(Text::CPU_TYPE, garo::cpu_type_name(bm.cpu_type));
      if (bm.has_twin) {
        publish_text(Text::TWIN_SERIAL, bm.twin_serial != 0
                                            ? std::to_string(bm.twin_serial)
                                            : "none");
      }
      mark_group_valid(Group::kBm, now_ms);
      outcome.data_ok = true;
      return outcome;
    }
    case garo::PollCommand::kHy: {
      garo::HyReply hy;
      if (!garo::decode_hy(frame, &hy)) return outcome;
      publish_binary(Bin::RFID_READER_PRESENT, hy.reader_present);
      publish_text(Text::RFID_READER_STATUS,
                   hy.reader_present ? "present" : "absent");
      mark_group_valid(Group::kHy, now_ms);
      outcome.data_ok = true;
      return outcome;
    }
    case garo::PollCommand::kConfig: {
      garo::ConfigReply cfg;
      if (!garo::decode_config(frame, &cfg)) return outcome;
      last_config_ = cfg;
      publish_sensor(Kind::PRODUCT_ID_CODE,
                     static_cast<float>(cfg.product_code));
      publish_text(Text::PRODUCT_ID, garo::product_id_name(cfg.product_code));
      if (cfg.serial != 0xFFFFFFFFu) {
        publish_text(Text::SERIAL_NUMBER, std::to_string(cfg.serial));
      }
      publish_sensor(Kind::FIRMWARE_CHARGE_LIMIT,
                     static_cast<float>(cfg.firmware_charge_limit));
      publish_sensor(Kind::PP_LEVEL_CONFIG, static_cast<float>(cfg.pp_level));
      publish_sensor(Kind::CP_LEVEL_HIGH,
                     static_cast<float>(cfg.cp_level_high));
      publish_sensor(Kind::CP_LEVEL_LOW, static_cast<float>(cfg.cp_level_low));
      publish_sensor(Kind::SW1_VALUE, static_cast<float>(cfg.sw1_value));
      publish_sensor(Kind::SW2_VALUE, static_cast<float>(cfg.sw2_value));
      publish_sensor(Kind::MASTER_MODE_CODE,
                     static_cast<float>(cfg.master_mode));
      publish_sensor(Kind::LB_PHASE_CONFIG,
                     static_cast<float>(cfg.load_balance_phase));
      const bool is_master = cfg.master_mode == 0;
      scheduler_.set_master(is_master);
      publish_text(Text::MASTER_ROLE, is_master ? "master" : "non-master");
      {
        char buf[160];
        std::snprintf(buf, sizeof(buf),
                      "SW1=%u SW2=%u masterMode=%u lbPhase=%u remote=%u "
                      "relayCheck=%u rccb=%u autoRCCB=%u",
                      static_cast<unsigned>(cfg.sw1_value),
                      static_cast<unsigned>(cfg.sw2_value),
                      static_cast<unsigned>(cfg.master_mode),
                      static_cast<unsigned>(cfg.load_balance_phase),
                      static_cast<unsigned>(cfg.remote_control),
                      static_cast<unsigned>(cfg.relay_check),
                      static_cast<unsigned>(cfg.rccb_mounted),
                      static_cast<unsigned>(cfg.auto_rccb));
        publish_text(Text::DIP_SUMMARY, buf);
      }
      mark_group_valid(Group::kConfig, now_ms);
      outcome.data_ok = true;
      return outcome;
    }
    case garo::PollCommand::kRt: {
      garo::RtReply rt;
      if (!garo::decode_rt(frame, &rt)) return outcome;
      publish_text(Text::RTC_TIME, format_rtc(rt));
      mark_group_valid(Group::kRt, now_ms);
      outcome.data_ok = true;
      return outcome;
    }
    case garo::PollCommand::kEc: {
      garo::EcReply ec;
      if (!garo::decode_ec(frame, &ec)) return outcome;
      last_ec_ = ec;
      publish_binary(Bin::EC_ACTIVE_LB, ec.active_lb);
      publish_sensor(Kind::EC_MAX_PHASE_CURRENT,
                     static_cast<float>(ec.max_phase_current));
      publish_sensor(Kind::EC_MAX_PHASE_POWER_KW,
                     static_cast<float>(ec.max_phase_power_kw));
      publish_sensor(Kind::EC_PHASE, static_cast<float>(ec.phase & 0x0F));
      mark_group_valid(Group::kEc, now_ms);
      outcome.data_ok = true;
      return outcome;
    }
    case garo::PollCommand::kRl: {
      garo::RlReply rl;
      if (!garo::decode_rl(frame, &rl)) return outcome;
      last_rl_ = rl;
      publish_binary(Bin::RL_ACTIVE_LB, rl.active_lb);
      publish_sensor(Kind::RL_MAX_PHASE_CURRENT,
                     static_cast<float>(rl.max_phase_current));
      publish_sensor(Kind::RL_MAX_PHASE_POWER_KW,
                     static_cast<float>(rl.max_phase_power_kw));
      publish_sensor(Kind::RL_PHASE, static_cast<float>(rl.phase_code));
      mark_group_valid(Group::kRl, now_ms);
      outcome.data_ok = true;
      return outcome;
    }
    case garo::PollCommand::kWq: {
      garo::WqReply wq;
      if (!garo::decode_wq(frame, &wq)) return outcome;
      publish_sensor(Kind::WQ_LEFT_MIN,
                     static_cast<float>(wq.left_min_current));
      publish_sensor(Kind::WQ_RIGHT_MIN,
                     static_cast<float>(wq.right_min_current));
      mark_group_valid(Group::kWq, now_ms);
      outcome.data_ok = true;
      return outcome;
    }
  }
  return outcome;
}

void GaroWallboxHub::handle_event(const garo::Frame &frame, uint32_t now_ms) {
  // Only 'ge' frames are valid events.
  if (frame.type != garo::kTypeEvent ||
      frame.command != garo::Command::kEvent) {
    ESP_LOGW(TAG, "non-ge 'I' frame dropped (type=0x%02X cmd=0x%04X)",
             static_cast<unsigned>(frame.type),
             static_cast<unsigned>(frame.command_id()));
    return;
  }
  event_count_++;
  garo::GeEvent event;
  if (!garo::decode_ge(frame, &event)) {
    ESP_LOGW(TAG, "undecodable ge event dropped");
    return;
  }
  mark_group_valid(Group::kGe, now_ms);
  sequencer_.on_ge_event(event.eventcode, event.complete && !event.is_slave);
  if (event.is_slave) {
    // TWIN/slave events are not supported: publish a marker only.
    publish_text(GaroTextKind::LAST_EVENT, "SLAVE_EVENT_IGNORED");
    ESP_LOGD(TAG,
             "slave ge event ignored (TWIN out of scope), eventcode=0x%02X",
             static_cast<unsigned>(event.eventcode));
    return;
  }
  publish_text(GaroTextKind::LAST_EVENT,
               garo::describe_eventcode(event.eventcode));
  publish_sensor(GaroSensorKind::EVENTCODE,
                 static_cast<float>(event.eventcode));
  publish_sensor(GaroSensorKind::EVENT_METER_STATUS,
                 static_cast<float>(event.meter_status));
  publish_sensor(GaroSensorKind::EVENT_ENERGY_RAW,
                 static_cast<float>(event.energy_meter));
  publish_text(GaroTextKind::RFID_TAG, event.rfid_tag_hex);
  publish_text(GaroTextKind::EVENT_SERIAL, std::to_string(event.serial));
  publish_binary(GaroBinaryKind::RFID_REQUEST, event.eventcode == 0x02);
  const bool alarm =
      (event.eventcode & 0x04) != 0 || (event.eventcode & 0x80) != 0 ||
      (has_charging_status_ &&
       (last_charging_status_ == 112 || last_charging_status_ == 128));
  publish_binary(GaroBinaryKind::OVERHEAT_ALARM, alarm);
  ESP_LOGD(TAG, "ge eventcode=0x%02X (%s) tag=%s",
           static_cast<unsigned>(event.eventcode),
           garo::describe_eventcode(event.eventcode).c_str(),
           event.rfid_tag_hex.c_str());
  // No `ru` reply: RFID events are observed passively.
}

void GaroWallboxHub::publish_sensor(GaroSensorKind kind, float value) {
  for (auto &binding : sensor_bindings_) {
    if (binding.kind != kind) continue;
    if (binding.has_last && binding.last == value) continue;
    binding.sensor->publish_state(value);
    binding.last = value;
    binding.has_last = true;
  }
}

void GaroWallboxHub::publish_sensor_unknown(GaroSensorKind kind) {
  for (auto &binding : sensor_bindings_) {
    if (binding.kind != kind || !binding.has_last) continue;
    binding.sensor->publish_state(NAN);
    binding.has_last = false;
  }
}

void GaroWallboxHub::publish_text(GaroTextKind kind, const std::string &value) {
  for (auto &binding : text_bindings_) {
    if (binding.kind != kind) continue;
    if (binding.has_last && binding.last == value) continue;
    binding.sensor->publish_state(value);
    binding.last = value;
    binding.has_last = true;
  }
}

void GaroWallboxHub::publish_text_unavailable(GaroTextKind kind) {
  publish_text(kind, "unavailable");
}

void GaroWallboxHub::publish_binary(GaroBinaryKind kind, bool value) {
  for (auto &binding : binary_bindings_) {
    if (binding.kind != kind) continue;
    if (binding.has_last && binding.last == value) continue;
    binding.sensor->publish_state(value);
    binding.last = value;
    binding.has_last = true;
  }
}

void GaroWallboxHub::publish_binary_unknown(GaroBinaryKind kind) {
  // Binary sensors cannot publish unknown; publish false and rely on
  // LINK_STATE.
  publish_binary(kind, false);
}

void GaroWallboxHub::mark_group_valid(Group group, uint32_t now_ms) {
  monitor_.note_group_valid(static_cast<size_t>(group), now_ms);
}

uint32_t GaroWallboxHub::group_stale_threshold_ms(Group group) const {
  const auto &iv = scheduler_.intervals();
  // Stale after 3x poll interval; boot-only/event values never expire.
  switch (group) {
    case Group::kRc:
      return 3 * iv.rc_ms;
    case Group::kRs:
      return 3 * iv.rs_ms;
    case Group::kRe:
      return 3 * scheduler_.re_interval_ms();
    case Group::kRa:
      return 3 * iv.ra_ms;
    case Group::kId:
      return 3 * iv.id_ms;
    case Group::kHy:
      return 3 * iv.hy_ms;
    case Group::kConfig:
      return 3 * iv.config_ms;
    case Group::kEc:
      return 3 * iv.ec_ms;
    case Group::kRl:
      return 3 * iv.rl_ms;
    case Group::kBm:
    case Group::kRt:
    case Group::kWq:
    case Group::kGe:
    case Group::kCount:
      return 0;  // never stale by time
  }
  return 0;
}

void GaroWallboxHub::publish_group_unknown(Group group) {
  using Kind = GaroSensorKind;
  using Text = GaroTextKind;
  using Bin = GaroBinaryKind;
  // Shared kinds (firmware version / product id from rs and id) are not
  // expired per group; LINK_STATE marks the whole link invalid instead.
  switch (group) {
    case Group::kRc:
      publish_text_unavailable(Text::CHARGING_STATE);
      publish_text_unavailable(Text::FAULT_STATE);
      publish_sensor_unknown(Kind::CHARGING_STATUS_CODE);
      publish_sensor_unknown(Kind::PP_LEVEL);
      publish_binary_unknown(Bin::POWER_ACTIVATED);
      publish_binary_unknown(Bin::IS_CHARGING);
      publish_binary_unknown(Bin::IS_FAULT);
      publish_binary_unknown(Bin::OVERHEAT_ALARM);
      break;
    case Group::kRs:
      publish_sensor_unknown(Kind::FACTORY_LIMIT);
      publish_sensor_unknown(Kind::SWITCH_LIMIT);
      publish_sensor_unknown(Kind::RFID_STATUS_CODE);
      publish_sensor_unknown(Kind::TEMPERATURE);
      publish_sensor_unknown(Kind::WARNING_TEMPERATURE);
      publish_sensor_unknown(Kind::CUTOFF_TEMPERATURE);
      publish_sensor_unknown(Kind::TWIN_SWITCH_LIMIT);
      publish_text_unavailable(Text::TWIN_SERIAL);
      publish_text_unavailable(Text::TWIN_TOPOLOGY);
      break;
    case Group::kRe:
      publish_sensor_unknown(Kind::CHARGING_POWER);
      publish_sensor_unknown(Kind::INST_POWER_RAW);
      publish_sensor_unknown(Kind::CURRENT_L1);
      publish_sensor_unknown(Kind::CURRENT_L2);
      publish_sensor_unknown(Kind::CURRENT_L3);
      publish_sensor_unknown(Kind::CURRENT_L1_RAW);
      publish_sensor_unknown(Kind::CURRENT_L2_RAW);
      publish_sensor_unknown(Kind::CURRENT_L3_RAW);
      publish_sensor_unknown(Kind::PHASE_POWER_L1_RAW);
      publish_sensor_unknown(Kind::PHASE_POWER_L2_RAW);
      publish_sensor_unknown(Kind::PHASE_POWER_L3_RAW);
      publish_sensor_unknown(Kind::ENERGY_COUNTER_RAW);
      publish_sensor_unknown(Kind::METER_TYPE_CODE);
      publish_text_unavailable(Text::METER_TYPE);
      publish_text_unavailable(Text::METER_SERIAL);
      publish_text_unavailable(Text::GRID_NET_TYPE);
      publish_binary_unknown(Bin::METER_READ_OK);
      break;
    case Group::kRa:
      publish_sensor_unknown(Kind::SOFT_LIMIT);
      publish_sensor_unknown(Kind::HARD_LIMIT);
      break;
    case Group::kId:
      publish_binary_unknown(Bin::PENDING_RESET);
      break;
    case Group::kHy:
      publish_binary_unknown(Bin::RFID_READER_PRESENT);
      publish_text_unavailable(Text::RFID_READER_STATUS);
      break;
    case Group::kConfig:
      publish_sensor_unknown(Kind::FIRMWARE_CHARGE_LIMIT);
      publish_sensor_unknown(Kind::PP_LEVEL_CONFIG);
      publish_sensor_unknown(Kind::CP_LEVEL_HIGH);
      publish_sensor_unknown(Kind::CP_LEVEL_LOW);
      publish_sensor_unknown(Kind::SW1_VALUE);
      publish_sensor_unknown(Kind::SW2_VALUE);
      publish_sensor_unknown(Kind::MASTER_MODE_CODE);
      publish_sensor_unknown(Kind::LB_PHASE_CONFIG);
      publish_text_unavailable(Text::DIP_SUMMARY);
      publish_text_unavailable(Text::MASTER_ROLE);
      break;
    case Group::kEc:
      publish_sensor_unknown(Kind::EC_MAX_PHASE_CURRENT);
      publish_sensor_unknown(Kind::EC_MAX_PHASE_POWER_KW);
      publish_sensor_unknown(Kind::EC_PHASE);
      publish_binary_unknown(Bin::EC_ACTIVE_LB);
      break;
    case Group::kRl:
      publish_sensor_unknown(Kind::RL_MAX_PHASE_CURRENT);
      publish_sensor_unknown(Kind::RL_MAX_PHASE_POWER_KW);
      publish_sensor_unknown(Kind::RL_PHASE);
      publish_binary_unknown(Bin::RL_ACTIVE_LB);
      break;
    default:
      break;  // boot-only / event groups never expire
  }
}

void GaroWallboxHub::check_housekeeping(uint32_t now_ms) {
  sequencer_.housekeeping(build_control_snapshot(now_ms), now_ms);
  if (latch_recovered_pending_) {
    latch_recovered_pending_ = false;
    publish_text(
        GaroTextKind::LAST_CONTROL_RESULT,
        garo::reason_code_name(garo::ReasonCode::kInhibitedLatchRecovered));
  }
  if (latch_corrupt_pending_) {
    latch_corrupt_pending_ = false;
    publish_text(
        GaroTextKind::LAST_CONTROL_RESULT,
        garo::reason_code_name(garo::ReasonCode::kInhibitedLatchCorrupt));
  }
  publish_link_state(now_ms, false);
  for (size_t i = 0; i < static_cast<size_t>(Group::kCount); ++i) {
    const uint32_t threshold = group_stale_threshold_ms(static_cast<Group>(i));
    if (monitor_.group_is_stale(i, now_ms, threshold)) {
      publish_group_unknown(static_cast<Group>(i));
      monitor_.set_group_stale_published(i, true);
      ESP_LOGW(TAG,
               "field group %u stale (>3x poll interval); published unknown",
               static_cast<unsigned>(i));
    }
  }
}

void GaroWallboxHub::publish_link_state(uint32_t now_ms, bool force) {
  garo::LinkMonitor::Config monitor_config;
  monitor_config.rc_interval_ms = scheduler_.intervals().rc_ms;
  monitor_.set_config(monitor_config);
  const garo::LinkMonitor::LinkState link =
      monitor_.link_state(now_ms, bootloader_reported_);
  const std::string state = garo::LinkMonitor::link_state_name(link);
  publish_binary(GaroBinaryKind::LINK_OK,
                 link == garo::LinkMonitor::LinkState::kUp ||
                     link == garo::LinkMonitor::LinkState::kDegraded);
  if (force || state != last_link_state_) {
    const bool became_down = state == "down" && last_link_state_ != "down";
    last_link_state_ = state;
    publish_text(GaroTextKind::LINK_STATE, state);
    ESP_LOGI(TAG, "link state: %s", state.c_str());
    if (became_down) {
      // Link loss forces disarm; requires deliberate re-arm.
      set_control_armed(false);
    }
  }
}

void GaroWallboxHub::publish_diagnostics(uint32_t now_ms) {
  const auto &ps = parser_.stats();
  const auto &ts = tx_manager_.stats();
  if (monitor_.has_valid_frame()) {
    publish_sensor(
        GaroSensorKind::LAST_FRAME_AGE_S,
        static_cast<float>(monitor_.last_frame_age_ms(now_ms)) / 1000.0f);
  } else {
    publish_sensor_unknown(GaroSensorKind::LAST_FRAME_AGE_S);
  }
  publish_sensor(GaroSensorKind::FRAME_COUNT, static_cast<float>(ps.frames_ok));
  publish_sensor(GaroSensorKind::XOR_ERROR_COUNT,
                 static_cast<float>(ps.xor_errors));
  publish_sensor(GaroSensorKind::LENGTH_ERROR_COUNT,
                 static_cast<float>(ps.length_errors + ps.min_length_errors +
                                    ps.type_errors + ps.unknown_commands +
                                    ts.non_ge_events));
  publish_sensor(GaroSensorKind::TIMEOUT_COUNT,
                 static_cast<float>(ts.timeouts));
  publish_sensor(GaroSensorKind::RETRY_COUNT, static_cast<float>(ts.retries));
  publish_sensor(GaroSensorKind::TX_COUNT, static_cast<float>(ts.tx_frames));
  publish_sensor(GaroSensorKind::COMMAND_LATENCY_MS,
                 static_cast<float>(ts.last_latency_ms));
  publish_sensor(GaroSensorKind::EVENT_COUNT, static_cast<float>(event_count_));
  publish_control_diagnostics(now_ms);
}

// --- Control leaf registration + publishing ---

void GaroWallboxHub::register_number(GaroNumberKind kind,
                                     number::Number *number) {
  number_bindings_.push_back(NumberBinding{kind, number, 0.0f, false});
}

void GaroWallboxHub::register_switch(GaroSwitchKind kind,
                                     switch_::Switch *switch_) {
  switch_bindings_.push_back(SwitchBinding{kind, switch_, false, false});
}

void GaroWallboxHub::register_button(GaroButtonKind kind,
                                     button::Button *button) {
  button_bindings_.push_back(ButtonBinding{kind, button});
}

void GaroWallboxHub::publish_number(GaroNumberKind kind, float value) {
  for (auto &binding : number_bindings_) {
    if (binding.kind != kind) continue;
    if (binding.has_last && binding.last == value) continue;
    binding.number->publish_state(value);
    binding.last = value;
    binding.has_last = true;
  }
}

void GaroWallboxHub::publish_switch(GaroSwitchKind kind, bool value) {
  for (auto &binding : switch_bindings_) {
    if (binding.kind != kind) continue;
    if (binding.has_last && binding.last == value) continue;
    binding.switch_->publish_state(value);
    binding.last = value;
    binding.has_last = true;
  }
}

bool GaroWallboxHub::request_current_limit(float value_a) {
  const auto code = sequencer_.request_limit(
      value_a, build_control_snapshot(millis()), millis());
  return code == garo::ReasonCode::kAccepted;
}

bool GaroWallboxHub::request_charge_enable(bool on) {
  const auto code =
      sequencer_.request_power(on, build_control_snapshot(millis()), millis());
  return code == garo::ReasonCode::kAccepted;
}

void GaroWallboxHub::set_control_armed(bool armed) {
  sequencer_.set_armed_at(armed, millis());
  publish_switch(GaroSwitchKind::CONTROL_ENABLED, armed);
  publish_binary(GaroBinaryKind::CONTROL_ARMED,
                 armed && !sequencer_.inhibited());
  ESP_LOGI("garo.control", "control arm -> %s", armed ? "ON" : "OFF");
}

void GaroWallboxHub::request_clear_inhibit() {
  const bool cleared =
      sequencer_.clear_inhibit(build_control_snapshot(millis()), millis());
  ESP_LOGI("garo.control", "clear-inhibit request -> %s",
           cleared ? "CLEARED" : "REFUSED (preconditions unmet)");
  publish_binary(GaroBinaryKind::CONTROL_INHIBITED, sequencer_.inhibited());
  publish_binary(GaroBinaryKind::CONTROL_ARMED,
                 sequencer_.armed() && !sequencer_.inhibited());
}

void GaroWallboxHub::on_control_event(const garo::ControlEvent &event) {
  ESP_LOGI("garo.control",
           "event=%s op=%d code=%s req=%u power=%d verified_soft=%d/%u "
           "power_readback=%d/%d avr_status=%d/%u echo=%d/%u latched=%d",
           event.type == garo::ControlEvent::Type::kLatchChanged ? "latch"
           : event.type == garo::ControlEvent::Type::kArmExpired ? "arm_expired"
           : event.type == garo::ControlEvent::Type::kRejected   ? "rejected"
                                                                 : "completed",
           static_cast<int>(event.op), garo::reason_code_name(event.code),
           static_cast<unsigned>(event.requested), event.desired_power ? 1 : 0,
           event.has_verified_soft ? 1 : 0,
           static_cast<unsigned>(event.verified_soft), event.has_power ? 1 : 0,
           event.power_activated ? 1 : 0, event.has_avr_status ? 1 : 0,
           static_cast<unsigned>(event.avr_status), event.has_echo ? 1 : 0,
           static_cast<unsigned>(event.echo), event.latched ? 1 : 0);
  if (event.type == garo::ControlEvent::Type::kArmExpired) {
    publish_text(GaroTextKind::LAST_CONTROL_RESULT,
                 garo::reason_code_name(event.code));
    publish_switch(GaroSwitchKind::CONTROL_ENABLED, false);
    publish_binary(GaroBinaryKind::CONTROL_ARMED, false);
    ESP_LOGW("garo.control",
             "arm expired after %u ms; disarmed (no write sent)",
             static_cast<unsigned>(arm_timeout_ms_));
  } else if (event.type == garo::ControlEvent::Type::kLatchChanged) {
    publish_binary(GaroBinaryKind::CONTROL_INHIBITED, event.latched);
    publish_binary(GaroBinaryKind::CONTROL_ARMED,
                   sequencer_.armed() && !event.latched);
    // A successful clear disarms; re-arm is explicit.
    publish_switch(GaroSwitchKind::CONTROL_ENABLED, sequencer_.armed());
    if (!store_inhibit_latch(event.latched)) {
      ESP_LOGE("garo.control",
               "inhibit latch store FAILED (latched=%d); RAM latch kept",
               event.latched ? 1 : 0);
      if (!event.latched) {
        // Failed store during clear: restore RAM latch so state matches
        // storage.
        sequencer_.set_inhibited_loaded(true);
        publish_binary(GaroBinaryKind::CONTROL_INHIBITED, true);
        publish_binary(GaroBinaryKind::CONTROL_ARMED, false);
        ESP_LOGE(
            "garo.control",
            "clear aborted: persisted latch unchanged, RAM latch restored");
      }
    }
  } else {
    publish_text(GaroTextKind::LAST_CONTROL_RESULT,
                 garo::reason_code_name(event.code));
    if (event.has_verified_soft) {
      publish_number(GaroNumberKind::CURRENT_LIMIT,
                     static_cast<float>(event.verified_soft));
    }
    if (event.has_power) {
      publish_switch(GaroSwitchKind::CHARGE_ENABLE, event.power_activated);
    }
  }
  publish_text(GaroTextKind::CONTROL_STATE, sequencer_.state_name());
}

void GaroWallboxHub::on_sequencer_txn_done(uint32_t tag, bool success,
                                           const garo::Frame *frame,
                                           uint32_t attempts_sent,
                                           bool vetoed) {
  const uint32_t now = millis();
  if (success && frame != nullptr) {
    // Forced reads update telemetry stores/groups/entities before sequencer.
    std::optional<garo::PollCommand> poll;
    switch (frame->command) {
      case garo::Command::kChargingState:
        poll = garo::PollCommand::kRc;
        break;
      case garo::Command::kSystemStatus:
        poll = garo::PollCommand::kRs;
        break;
      case garo::Command::kChargeLimits:
        poll = garo::PollCommand::kRa;
        break;
      default:
        break;
    }
    if (poll.has_value()) {
      (void)handle_response(*poll, *frame, now);
    }
  }
  sequencer_.on_txn_result(tag, success, frame, now,
                           build_control_snapshot(now), attempts_sent, vetoed);
  publish_text(GaroTextKind::CONTROL_STATE, sequencer_.state_name());
}

garo::ControlSnapshot GaroWallboxHub::build_control_snapshot(
    uint32_t now_ms) const {
  garo::ControlSnapshot snap;
  auto age_and_seen = [&](Group group, bool *seen, uint32_t *age) {
    const size_t slot = static_cast<size_t>(group);
    *seen = monitor_.group_seen(slot);
    *age = *seen ? now_ms - monitor_.group_last_valid(slot) : 0xFFFFFFFFu;
  };
  bool seen = false;
  uint32_t age = 0xFFFFFFFFu;

  age_and_seen(Group::kRc, &seen, &age);
  snap.rc_known = seen;
  snap.rc_age_ms = age;
  snap.rc_status = has_charging_status_ ? last_charging_status_ : 0;
  snap.rc_power_activated = last_rc_power_;

  age_and_seen(Group::kRs, &seen, &age);
  snap.rs_known = seen;
  snap.rs_age_ms = age;
  if (last_rs_.has_value()) {
    snap.serial = last_rs_->serial;
    snap.serial_known = last_rs_->serial != 0xFFFFFFFFu;
    snap.factory_limit = last_rs_->factory_limit;
    snap.factory_known = true;
    snap.switch_limit = last_rs_->switch_limit;
    snap.switch_known = true;
    snap.temperature = last_rs_->temperature;
    snap.warning_temperature = last_rs_->warning_temperature;
    snap.cutoff_temperature = last_rs_->cutoff_temperature;
    snap.twin_present = last_rs_->has_twin && last_rs_->twin_serial != 0 &&
                        last_rs_->twin_serial != 0xFFFFFFFFu;
  }
  snap.switch_seen_nonzero = scheduler_.boot_complete() &&
                             last_rs_.has_value() &&
                             last_rs_->switch_limit != 0;

  age_and_seen(Group::kRa, &seen, &age);
  snap.ra_known = seen;
  snap.ra_age_ms = age;
  if (last_ra_.has_value()) {
    snap.ra_soft = last_ra_->soft_limit;
    snap.ra_hard = last_ra_->hard_limit;
  }

  age_and_seen(Group::kId, &seen, &age);
  snap.id_known = seen;
  snap.id_age_ms = age;
  if (last_id_.has_value()) snap.pending_reset = last_id_->pending_reset;

  age_and_seen(Group::kConfig, &seen, &age);
  snap.config_known = seen;
  snap.config_age_ms = age;
  if (last_config_.has_value()) {
    snap.master_known = true;
    snap.master = last_config_->master_mode == 0;
    snap.firmware_limit_known = true;
    snap.firmware_limit = last_config_->firmware_charge_limit;
  }

  snap.lb_known = last_ec_.has_value() || last_rl_.has_value();
  snap.lb_active = (last_ec_.has_value() && last_ec_->active_lb) ||
                   (last_rl_.has_value() && last_rl_->active_lb);
  snap.link_up = monitor_.link_state(now_ms, bootloader_reported_) ==
                 garo::LinkMonitor::LinkState::kUp;
  snap.bootloader_seen = bootloader_reported_;
  snap.boot_complete = scheduler_.boot_complete();
  return snap;
}

void GaroWallboxHub::publish_control_diagnostics(uint32_t now_ms) {
  const garo::ControlSnapshot snap = build_control_snapshot(now_ms);
  if (const auto upper = sequencer_.current_upper(snap); upper.has_value()) {
    publish_sensor(GaroSensorKind::CURRENT_LIMIT_MAX_ALLOWED,
                   static_cast<float>(*upper));
  } else {
    publish_sensor_unknown(GaroSensorKind::CURRENT_LIMIT_MAX_ALLOWED);
  }
  const auto &stats = sequencer_.stats();
  publish_sensor(GaroSensorKind::CONTROL_WRITES,
                 static_cast<float>(stats.write_tx));
  publish_sensor(GaroSensorKind::CONTROL_REJECTS,
                 static_cast<float>(stats.rejects));
  publish_sensor(GaroSensorKind::CONTROL_FAILURES,
                 static_cast<float>(stats.failures));
  if (const auto warning = sequencer_.effective_warning_c(snap);
      warning.has_value()) {
    publish_sensor(GaroSensorKind::EFFECTIVE_WARNING_TEMPERATURE,
                   static_cast<float>(*warning));
  } else {
    publish_sensor_unknown(GaroSensorKind::EFFECTIVE_WARNING_TEMPERATURE);
  }
  publish_switch(GaroSwitchKind::CONTROL_ENABLED, sequencer_.armed());
  publish_binary(GaroBinaryKind::CONTROL_INHIBITED, sequencer_.inhibited());
  publish_binary(GaroBinaryKind::CONTROL_ARMED,
                 sequencer_.armed() && !sequencer_.inhibited());
  publish_binary(GaroBinaryKind::THERMAL_ALARM_LATCHED,
                 sequencer_.thermal_latched());
  publish_text(GaroTextKind::CONTROL_STATE, sequencer_.state_name());
}

namespace {
// 'GLIB' -- preference key for the persisted inhibit latch byte.
constexpr uint32_t kInhibitPrefKey = 0x474C4942u;
}  // namespace

bool GaroWallboxHub::control_send_allowed(uint32_t tag, uint16_t command_id) {
  (void)command_id;
  // Enforce arm expiry at the TX boundary itself.
  sequencer_.expire_arm_if_needed(millis());
  if (bootloader_reported_) return false;
  if (tag != garo::kTagWrite && tag != garo::kTagRollback) {
    // Reads/verification are not arm-gated here.
    return true;
  }
  return sequencer_.armed() && !sequencer_.inhibited() &&
         !sequencer_.thermal_latched();
}

garo::LatchLoadState GaroWallboxHub::load_inhibit_latch() {
  auto pref = global_preferences->make_preference<uint8_t>(kInhibitPrefKey);
  uint8_t value = 0;
  const bool ok = pref.load(&value);
  return garo::classify_latch_load(ok, value);
}

bool GaroWallboxHub::store_inhibit_latch(bool inhibited) {
  uint8_t value = inhibited ? 1 : 0;
  auto pref = global_preferences->make_preference<uint8_t>(kInhibitPrefKey);
  // Checked save+sync with retry; callers abort a clear on failure.
  for (int attempt = 1; attempt <= 3; ++attempt) {
    if (pref.save(&value) && global_preferences->sync()) {
      ESP_LOGI("garo.control", "inhibit latch persisted (attempt %d): %s",
               attempt, inhibited ? "SET" : "CLEARED");
      return true;
    }
    ESP_LOGW("garo.control", "inhibit latch store attempt %d failed", attempt);
  }
  ESP_LOGE("garo.control", "inhibit latch store failed after 3 attempts");
  return false;
}

}  // namespace garo_wallbox
}  // namespace esphome
