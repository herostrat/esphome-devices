#include "frame.h"

#include <cstdio>
#include <cstring>

namespace garo {
namespace {

struct CommandInfo {
  Command command;
  uint16_t strict_min_reply_length;
};

// Strict minima are total frame lengths; rs 22 (not 21) and ec 12 (not 11)
// because the vendor minima read the XOR byte as data.
const CommandInfo kCommandInfos[] = {
    {Command::kConfig, 27},           {Command::kFirmwareVersion, 16},
    {Command::kLoadBalance101, 12},   {Command::kEvent, 24},
    {Command::kRfidReaderPresent, 8}, {Command::kId, 11},
    {Command::kChargeLimits, 9},      {Command::kChargingState, 10},
    {Command::kEnergyMeter, 37},      {Command::kLoadBalanceConfig, 11},
    {Command::kSystemStatus, 22},     {Command::kRtc, 14},
    {Command::kEventResponse, 8},     {Command::kMinChargeLimits, 9},
    {Command::kChangeChargeLimit, 9}, {Command::kPowerToggle, 22},
};

const CommandInfo *find_info(uint16_t command_id) {
  for (const auto &info : kCommandInfos) {
    if (info.command == static_cast<Command>(command_id)) {
      return &info;
    }
  }
  return nullptr;
}

void store_xor(std::vector<uint8_t> *frame_bytes) {
  uint8_t crc = 0;
  for (size_t i = 1; i + 1 < frame_bytes->size(); ++i) {
    crc ^= (*frame_bytes)[i];
  }
  (*frame_bytes)[frame_bytes->size() - 1] = crc;
}

}  // namespace

uint8_t xor_checksum(const uint8_t *data, size_t len) {
  uint8_t crc = 0;
  for (size_t i = 0; i < len; ++i) {
    crc ^= data[i];
  }
  return crc;
}

bool checksum_valid(const uint8_t *frame, size_t len) {
  if (frame == nullptr || len < kBaseFrameLength) {
    return false;
  }
  uint8_t crc = 0;
  for (size_t i = 1; i + 1 < len; ++i) {
    crc ^= frame[i];
  }
  return crc == frame[len - 1];
}

bool payload_u8(const std::vector<uint8_t> &p, size_t off, uint8_t *out) {
  if (off >= p.size()) return false;
  *out = p[off];
  return true;
}

bool payload_u16be(const std::vector<uint8_t> &p, size_t off, uint16_t *out) {
  if (off + 2 > p.size()) return false;
  *out = static_cast<uint16_t>((p[off] << 8) | p[off + 1]);
  return true;
}

bool payload_i16be(const std::vector<uint8_t> &p, size_t off, int16_t *out) {
  uint16_t raw = 0;
  if (!payload_u16be(p, off, &raw)) return false;
  std::memcpy(out, &raw, sizeof(raw));
  return true;
}

bool payload_u24be(const std::vector<uint8_t> &p, size_t off, uint32_t *out) {
  if (off + 3 > p.size()) return false;
  *out = (static_cast<uint32_t>(p[off]) << 16) |
         (static_cast<uint32_t>(p[off + 1]) << 8) | p[off + 2];
  return true;
}

bool payload_u32be(const std::vector<uint8_t> &p, size_t off, uint32_t *out) {
  if (off + 4 > p.size()) return false;
  *out = (static_cast<uint32_t>(p[off]) << 24) |
         (static_cast<uint32_t>(p[off + 1]) << 16) |
         (static_cast<uint32_t>(p[off + 2]) << 8) | p[off + 3];
  return true;
}

bool payload_i32be(const std::vector<uint8_t> &p, size_t off, int32_t *out) {
  uint32_t raw = 0;
  if (!payload_u32be(p, off, &raw)) return false;
  std::memcpy(out, &raw, sizeof(raw));
  return true;
}

bool payload_bytes(const std::vector<uint8_t> &p, size_t off, size_t len,
                   const uint8_t **out) {
  if (off + len > p.size()) return false;
  *out = p.data() + off;
  return true;
}

uint16_t strict_min_reply_length(uint16_t command_id) {
  const CommandInfo *info = find_info(command_id);
  return info == nullptr ? 0 : info->strict_min_reply_length;
}

bool is_known_command(uint16_t command_id) {
  return find_info(command_id) != nullptr;
}

bool build_readonly_request(Command cmd, uint32_t serial, bool serial_known,
                            uint8_t *out, size_t out_cap, size_t *out_len) {
  // Closed allowlist; ge, ru and all write commands are rejected.
  std::vector<uint8_t> payload;
  switch (cmd) {
    case Command::kConfig:             // ()
    case Command::kLoadBalance101:     // ec
    case Command::kRfidReaderPresent:  // hy
    case Command::kId:                 // id
    case Command::kChargeLimits:       // ra
    case Command::kChargingState:      // rc
    case Command::kSystemStatus:       // rs
    case Command::kRtc:                // rt
      break;                           // bare base frame, no payload
    case Command::kEnergyMeter:        // re: wire type 1 = INTERNAL
      payload = {1};
      break;
    case Command::kFirmwareVersion:  // bm: serial + command 0 (NOBLINK read)
      if (!serial_known || serial == 0xFFFFFFFFu) return false;
      payload = {static_cast<uint8_t>(serial >> 24),
                 static_cast<uint8_t>(serial >> 16),
                 static_cast<uint8_t>(serial >> 8),
                 static_cast<uint8_t>(serial), 0};
      break;
    case Command::kLoadBalanceConfig:  // rl: serial
    case Command::kMinChargeLimits:    // wq: serial
      if (!serial_known || serial == 0xFFFFFFFFu) return false;
      payload = {static_cast<uint8_t>(serial >> 24),
                 static_cast<uint8_t>(serial >> 16),
                 static_cast<uint8_t>(serial >> 8),
                 static_cast<uint8_t>(serial)};
      break;
    default:
      return false;  // ge, ru and anything unknown: never transmitted
  }

  const size_t total = payload.size() + kBaseFrameLength;
  if (payload.size() > kMaxTxPayloadLength || out_cap < total) {
    return false;
  }
  std::vector<uint8_t> frame;
  frame.reserve(total);
  frame.push_back(kStartMarker);
  frame.push_back(0x00);
  frame.push_back(static_cast<uint8_t>(total - 5));  // Pi length convention
  frame.push_back(kTypeRequest);
  frame.push_back(static_cast<uint8_t>(static_cast<uint16_t>(cmd) >> 8));
  frame.push_back(static_cast<uint8_t>(static_cast<uint16_t>(cmd)));
  frame.insert(frame.end(), payload.begin(), payload.end());
  frame.push_back(0);
  store_xor(&frame);
  std::memcpy(out, frame.data(), total);
  *out_len = total;
  return true;
}

bool decode_rc(const Frame &f, RcReply *out) {
  if (f.payload.size() < 3) return false;
  if (!payload_u8(f.payload, 0, &out->charging_status)) return false;
  uint8_t power = 0;
  if (!payload_u8(f.payload, 1, &power)) return false;
  out->power_activated = (power != 0);
  return payload_u8(f.payload, 2, &out->pp_level);
}

bool decode_rs(const Frame &f, RsReply *out) {
  // Needs 22 bytes (payload 15); vendor's 21 reads XOR as cutoff temp.
  if (f.payload.size() < 15) return false;
  if (!payload_u8(f.payload, 0, &out->firmware_version)) return false;
  if (!payload_u8(f.payload, 1, &out->firmware_revision)) return false;
  if (!payload_u8(f.payload, 2, &out->product_id)) return false;
  if (!payload_u8(f.payload, 3, &out->state)) return false;
  if (!payload_u32be(f.payload, 4, &out->serial)) return false;
  if (!payload_u8(f.payload, 8, &out->factory_limit)) return false;
  if (!payload_u8(f.payload, 9, &out->switch_limit)) return false;
  if (!payload_u8(f.payload, 10, &out->rfid_status)) return false;
  uint8_t sign = 0;
  uint8_t magnitude = 0;
  if (!payload_u8(f.payload, 11, &sign)) return false;
  if (!payload_u8(f.payload, 12, &magnitude)) return false;
  out->temperature = sign != 0
                         ? static_cast<int16_t>(-static_cast<int>(magnitude))
                         : static_cast<int16_t>(magnitude);
  if (!payload_u8(f.payload, 13, &out->warning_temperature)) return false;
  if (!payload_u8(f.payload, 14, &out->cutoff_temperature)) return false;
  // Tiered: twinSerial needs payload >= 19, twinSwitchLimit >= 20.
  out->has_twin = false;
  out->twin_serial = 0;
  out->has_twin_switch_limit = false;
  out->twin_switch_limit = 0;
  uint32_t twin_serial = 0;
  if (payload_u32be(f.payload, 15, &twin_serial)) {
    out->has_twin = true;
    out->twin_serial = twin_serial;
    uint8_t twin_limit = 0;
    if (payload_u8(f.payload, 19, &twin_limit)) {
      out->has_twin_switch_limit = true;
      out->twin_switch_limit = twin_limit;
    }
  }
  return true;
}

bool decode_re(const Frame &f, ReReply *out) {
  if (f.payload.size() < 30) return false;  // 37-byte frame without grid byte
  if (!payload_u8(f.payload, 0, &out->success)) return false;
  if (!payload_u16be(f.payload, 1, &out->meter_type)) return false;
  if (!payload_i32be(f.payload, 3, &out->acc_energy)) return false;
  if (!payload_i16be(f.payload, 7, &out->phase_current_raw[0])) return false;
  if (!payload_i16be(f.payload, 9, &out->phase_current_raw[1])) return false;
  if (!payload_i16be(f.payload, 11, &out->phase_current_raw[2])) return false;
  if (!payload_i16be(f.payload, 13, &out->phase_power_raw[0])) return false;
  if (!payload_i16be(f.payload, 15, &out->phase_power_raw[1])) return false;
  if (!payload_i16be(f.payload, 17, &out->phase_power_raw[2])) return false;
  if (!payload_i32be(f.payload, 19, &out->inst_power_raw)) return false;
  const uint8_t *serial = nullptr;
  if (!payload_bytes(f.payload, 23, 7, &serial)) return false;
  out->meter_serial = printable_ascii(serial, 7);
  out->has_grid_net_type = false;
  out->grid_net_type = 0;
  uint8_t grid = 0;
  if (payload_u8(f.payload, 30, &grid)) {  // frame length > 37
    out->has_grid_net_type = true;
    out->grid_net_type = grid;
  }
  return true;
}

bool decode_ra(const Frame &f, RaReply *out) {
  return payload_u8(f.payload, 0, &out->soft_limit) &&
         payload_u8(f.payload, 1, &out->hard_limit);
}

bool decode_id(const Frame &f, IdReply *out) {
  return payload_u8(f.payload, 0, &out->product_id) &&
         payload_u8(f.payload, 1, &out->firmware_version) &&
         payload_u8(f.payload, 2, &out->firmware_revision) &&
         payload_u8(f.payload, 3, &out->pending_reset);
}

bool decode_bm(const Frame &f, BmReply *out) {
  if (f.payload.size() < 9) return false;  // 16-byte frame
  if (!payload_u32be(f.payload, 0, &out->serial)) return false;
  if (!payload_u8(f.payload, 4, &out->firmware_version)) return false;
  if (!payload_u8(f.payload, 5, &out->firmware_revision)) return false;
  if (!payload_u24be(f.payload, 6, &out->cpu_type)) return false;
  out->has_twin = false;
  out->twin_serial = 0;
  out->twin_version = 0;
  out->twin_revision = 0;
  uint32_t twin_serial = 0;
  uint8_t twin_ver = 0;
  uint8_t twin_rev = 0;
  if (payload_u32be(f.payload, 9, &twin_serial) &&
      payload_u8(f.payload, 13, &twin_ver) &&
      payload_u8(f.payload, 14, &twin_rev)) {  // total frame >= 22
    out->has_twin = true;
    out->twin_serial = twin_serial;
    out->twin_version = twin_ver;
    out->twin_revision = twin_rev;
  }
  return true;
}

bool decode_hy(const Frame &f, HyReply *out) {
  uint8_t value = 0;
  if (!payload_u8(f.payload, 0, &value)) return false;
  out->reader_present = (value == 1);
  return true;
}

bool decode_config(const Frame &f, ConfigReply *out) {
  if (f.payload.size() < 20) return false;  // 27-byte frame
  return payload_u8(f.payload, 0, &out->product_code) &&
         payload_u32be(f.payload, 1, &out->serial) &&
         payload_u8(f.payload, 5, &out->relay_check) &&
         payload_u8(f.payload, 6, &out->rccb_mounted) &&
         payload_u8(f.payload, 7, &out->auto_rccb) &&
         payload_u8(f.payload, 8, &out->firmware_charge_limit) &&
         payload_u16be(f.payload, 9, &out->pp_level) &&
         payload_u16be(f.payload, 11, &out->cp_level_high) &&
         payload_u16be(f.payload, 13, &out->cp_level_low) &&
         payload_u8(f.payload, 15, &out->sw1_value) &&
         payload_u8(f.payload, 16, &out->sw2_value) &&
         payload_u8(f.payload, 17, &out->master_mode) &&
         payload_u8(f.payload, 18, &out->remote_control) &&
         payload_u8(f.payload, 19, &out->load_balance_phase);
}

bool decode_rt(const Frame &f, RtReply *out) {
  if (f.payload.size() < 7) return false;  // 14-byte frame
  return payload_u8(f.payload, 0, &out->year_minus_2000) &&
         payload_u8(f.payload, 1, &out->month) &&
         payload_u8(f.payload, 2, &out->day) &&
         payload_u8(f.payload, 3, &out->weekday_skipped) &&
         payload_u8(f.payload, 4, &out->hour) &&
         payload_u8(f.payload, 5, &out->minute) &&
         payload_u8(f.payload, 6, &out->second);
}

bool decode_ec(const Frame &f, EcReply *out) {
  // Needs 12 bytes (payload 5); an 11-byte frame reads XOR as phase.
  if (f.payload.size() < 5) return false;
  uint8_t active = 0;
  uint8_t phase = 0;
  if (!payload_u8(f.payload, 0, &active)) return false;
  if (!payload_u16be(f.payload, 1, &out->max_phase_current)) return false;
  if (!payload_u8(f.payload, 3, &out->max_phase_power_kw)) return false;
  if (!payload_u8(f.payload, 4, &phase)) return false;
  out->active_lb = (active != 0);
  out->phase = phase;
  return true;
}

bool decode_rl(const Frame &f, RlReply *out) {
  if (f.payload.size() < 4) return false;  // 11-byte frame
  uint8_t packed = 0;
  uint8_t current_lo = 0;
  uint8_t phase = 0;
  if (!payload_u8(f.payload, 0, &packed)) return false;
  if (!payload_u8(f.payload, 1, &current_lo)) return false;
  if (!payload_u8(f.payload, 2, &out->max_phase_power_kw)) return false;
  if (!payload_u8(f.payload, 3, &phase)) return false;
  out->active_lb = (packed & 0x0F) != 0;
  // 12-bit current: high nibble travelled in bits 4..7 of `packed`.
  out->max_phase_current =
      static_cast<uint16_t>(((packed & 0xF0) << 4) | current_lo);
  out->phase_code = static_cast<uint8_t>(phase & 0x0F);
  return true;
}

bool decode_wq(const Frame &f, WqReply *out) {
  uint8_t left = 0;
  uint8_t right = 0;
  if (!payload_u8(f.payload, 0, &left)) return false;
  if (!payload_u8(f.payload, 1, &right)) return false;
  // Signed Java byte semantics: values > 127 surface as negative.
  out->left_min_current = static_cast<int8_t>(left);
  out->right_min_current = static_cast<int8_t>(right);
  return true;
}

bool decode_st_reply(const Frame &f, StReply *out) {
  // Minimum: 9-byte frame (payload 2).
  if (f.payload.size() < 2) return false;
  return payload_u8(f.payload, 0, &out->limit_status) &&
         payload_u8(f.payload, 1, &out->echo);
}

bool decode_sl_reply(const Frame &f, SlReply *out) {
  // Minimum: 22-byte frame (payload 15).
  if (f.payload.size() < 15) return false;
  if (!payload_u8(f.payload, 0, &out->status)) return false;
  out->rest.assign(f.payload.begin() + 1, f.payload.end());
  return true;
}

bool decode_ge(const Frame &f, GeEvent *out) {
  if (f.payload.empty()) return false;
  if (!payload_u8(f.payload, 0, &out->eventcode)) return false;
  out->is_slave = (out->eventcode & 0x08) != 0;
  out->rfid_tag_hex.clear();
  out->meter_serial.clear();
  if (out->is_slave) {
    // Slave layout minimum: 29-byte frame (payload 22).
    out->complete = f.payload.size() >= 22;
    payload_u8(f.payload, 1, &out->slave_counter);
    payload_u8(f.payload, 2, &out->product_id);
    payload_u32be(f.payload, 3, &out->serial);
    payload_u8(f.payload, 12, &out->charge_status);
    payload_u8(f.payload, 13, &out->phase);
    uint8_t load_balanced = 0;
    if (payload_u8(f.payload, 14, &load_balanced)) {
      out->is_load_balanced = (load_balanced == 1);
    }
    const uint8_t *serial = nullptr;
    if (payload_bytes(f.payload, 15, 7, &serial)) {
      out->meter_serial = printable_ascii(serial, 7);
    }
    return true;
  }
  // Local layout minimum: 24-byte frame (payload 17).
  out->complete = f.payload.size() >= 17;
  payload_u8(f.payload, 1, &out->meter_status);
  payload_i32be(f.payload, 2, &out->energy_meter);
  const uint8_t *tag = nullptr;
  if (payload_bytes(f.payload, 6, 7, &tag)) {
    out->rfid_tag_hex = hex_upper(tag, 7);
  }
  payload_u32be(f.payload, 13, &out->serial);
  return true;
}

const char *charging_status_name(uint8_t charging_status) {
  switch (charging_status) {
    case 0:
      return "NOT_CONNECTED";
    case 16:
      return "SEARCH_COMM";
    case 48:
      return "CONNECTED";
    case 64:
      return "CHARGING";
    case 66:
      return "CHARGING_PAUSED";
    case 80:
      return "CHARGING_FINISHED";
    case 96:
      return "CHARGING_CANCELLED";
    case 112:
      return "OVERHEAT";
    case 128:
      return "CRITICAL_TEMPERATURE";
    case 144:
      return "UNAVAILABLE";
    case 145:
      return "RESERVED";
    case 149:
      return "DC_ERROR";
    case 150:
      return "DC_HARDWARE";
    case 154:
      return "CP_FAULT";
    case 155:
      return "CP_SHORTED";
    case 156:
      return "REMOTE_DISABLED";
    case 157:
      return "DLM_FAULT";
    case 160:
      return "CABLE_FAULT";
    case 161:
    case 162:
      return "LOCK_FAULT";
    case 163:
    case 164:
      return "CONTACTOR_FAULT";
    case 168:
      return "RCD_FAULT";
    case 240:
      return "INITIALIZATION";
    case 241:
      return "VENT_FAULT";
    default:
      return "GENERAL_FAULT";
  }
}

bool charging_status_is_fault(uint8_t charging_status) {
  switch (charging_status) {
    case 112:  // OVERHEAT
    case 128:  // CRITICAL_TEMPERATURE
    case 149:  // DC_ERROR
    case 150:  // DC_HARDWARE
    case 154:  // CP_FAULT
    case 155:  // CP_SHORTED
    case 157:  // DLM_FAULT
    case 160:  // CABLE_FAULT
    case 161:  // LOCK_FAULT
    case 162:  // LOCK_FAULT
    case 163:  // CONTACTOR_FAULT
    case 164:  // CONTACTOR_FAULT
    case 168:  // RCD_FAULT
    case 241:  // VENT_FAULT
      return true;
    default:
      // Codes outside the table map to GENERAL_FAULT.
      switch (charging_status) {
        case 0:
        case 16:
        case 48:
        case 64:
        case 66:
        case 80:
        case 96:
        case 144:
        case 145:
        case 156:
        case 240:
          return false;
        default:
          return true;
      }
  }
}

bool charging_status_is_charging(uint8_t charging_status) {
  return charging_status == 64;
}

bool charging_status_is_active_session(uint8_t charging_status) {
  return charging_status == 64 || charging_status == 66;
}

std::string product_id_name(uint8_t product_id) {
  switch (product_id) {
    case 81:
      return "GLBPDC-T222FC";
    case 76:
      return "GLBPDC-T222FC-A";
    case 77:
      return "GLBPDCM-T222FC";
    case 71:
      return "GLBDC-T222FC";
    default: {
      char buf[32];
      std::snprintf(buf, sizeof(buf), "GARO GLB (code %u)",
                    static_cast<unsigned>(product_id));
      return buf;
    }
  }
}

std::string meter_type_name(uint16_t meter_type) {
  switch (meter_type) {
    case 57:
      return "GM3T-RS485";
    case 103:
      return "GNM1D-RS485";
    case 104:
      return "GNM1D-100-RS485";
    case 341:
      return "GNM3D-RS485";
    default: {
      char buf[32];
      std::snprintf(buf, sizeof(buf), "UNKNOWN (code %u)",
                    static_cast<unsigned>(meter_type));
      return buf;
    }
  }
}

std::string cpu_type_name(uint32_t cpu_type) {
  char buf[40];
  const char *chip = nullptr;
  switch (cpu_type) {
    case 0x1E9608:
      chip = "ATmega640";
      break;
    case 0x1E9703:
      chip = "ATmega1280";
      break;
    case 0x1E9801:
      chip = "ATmega2560";
      break;
    default:
      chip = "unknown";
      break;
  }
  std::snprintf(buf, sizeof(buf), "0x%06X %s", static_cast<unsigned>(cpu_type),
                chip);
  return buf;
}

uint32_t current_multiplier(uint8_t firmware_version,
                            uint8_t firmware_revision) {
  // Castra variant omitted: no identification source.
  if (firmware_version > 6 ||
      (firmware_version == 6 && firmware_revision >= 4) ||
      (firmware_version == 2 && firmware_revision >= 13)) {
    return 100;
  }
  if (firmware_version >= 6 && firmware_revision >= 1) {
    return 1000;  // lbVersion2 window left open by the rule above
  }
  return 1;
}

std::string describe_eventcode(uint8_t eventcode) {
  if (eventcode == 0) return "NONE";
  std::string out;
  auto add = [&out](const char *name) {
    if (!out.empty()) out += "|";
    out += name;
  };
  if (eventcode & 0x01) add("SESSION_START");
  if (eventcode == 0x02) {
    add("RFID_REQUEST");
  } else if (eventcode & 0x02) {
    add("RFID_REQUEST_BIT");
  }
  if (eventcode & 0x04) add("OVERHEAT");
  if (eventcode & 0x08) add("SLAVE_EVENT");
  if (eventcode & 0x10) add("RFID_READER_CHANGE");
  if (eventcode & 0x80) add("CRITICAL_TEMPERATURE");
  const uint8_t known = 0x01 | 0x02 | 0x04 | 0x08 | 0x10 | 0x80;
  if ((eventcode & ~known) != 0) {
    char buf[16];
    std::snprintf(buf, sizeof(buf), "UNKNOWN_0x%02X", eventcode);
    add(buf);
  }
  return out;
}

std::string hex_upper(const uint8_t *data, size_t len) {
  static const char kHex[] = "0123456789ABCDEF";
  std::string out;
  out.reserve(len * 2);
  for (size_t i = 0; i < len; ++i) {
    out.push_back(kHex[(data[i] >> 4) & 0x0F]);
    out.push_back(kHex[data[i] & 0x0F]);
  }
  return out;
}

std::string printable_ascii(const uint8_t *data, size_t len) {
  std::string out;
  for (size_t i = 0; i < len; ++i) {
    if (data[i] >= 0x20 && data[i] <= 0x7E) {
      out.push_back(static_cast<char>(data[i]));
    }
  }
  // Trim surrounding whitespace.
  size_t begin = 0;
  while (begin < out.size() && out[begin] == ' ') ++begin;
  size_t end = out.size();
  while (end > begin && out[end - 1] == ' ') --end;
  return out.substr(begin, end - begin);
}

}  // namespace garo
