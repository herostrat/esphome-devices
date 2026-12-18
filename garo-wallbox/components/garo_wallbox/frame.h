#pragma once

// Pure protocol core for the GARO GLB Pi <-> AVR serial link.
// No Arduino/ESPHome dependencies, so it also builds in host tests.
//
// build_readonly_request() is the only read-only request encoder and
// rejects every state-changing command. Writes (st/sl) live in control.cpp.

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace garo {

constexpr uint8_t kStartMarker = 0x02;
constexpr uint8_t kTypeRequest = 'C';   // Pi -> AVR
constexpr uint8_t kTypeResponse = 'A';  // AVR -> Pi replies
constexpr uint8_t kTypeEvent = 'I';     // AVR -> Pi unsolicited events
constexpr uint8_t kTypeDebug = 'D';     // defined by vendor, never used
constexpr size_t kBaseFrameLength = 7;  // header(6) + XOR(1), empty payload
// Parser payload bound; rx_buffer_size in the YAML must cover
// 512 + 7 + margin = 544.
constexpr uint16_t kMaxPayloadLength = 512;
constexpr size_t kMaxFrameLength = kMaxPayloadLength + kBaseFrameLength;
// Pi -> AVR length byte holds payload_length + 2, so max 253 bytes.
constexpr size_t kMaxTxPayloadLength = 253;

// Command IDs, including write commands st/sl.
enum class Command : uint16_t {
  kConfig = 0x2829,             // "()": factory config / DIP read
  kFirmwareVersion = 0x626D,    // bm (read with command byte 0 only)
  kLoadBalance101 = 0x6563,     // ec (read)
  kEvent = 0x6765,              // ge (AVR -> Pi events, receive only)
  kRfidReaderPresent = 0x6879,  // hy
  kId = 0x6964,                 // id
  kChargeLimits = 0x7261,       // ra
  kChargingState = 0x7263,      // rc
  kEnergyMeter = 0x7265,        // re
  kLoadBalanceConfig = 0x726C,  // rl (read, master's own config)
  kSystemStatus = 0x7273,       // rs
  kRtc = 0x7274,                // rt (read only; never sc)
  kEventResponse = 0x7275,      // ru (receive-side decode only; never sent)
  kMinChargeLimits = 0x7771,    // wq (read)
  kChangeChargeLimit = 0x7374,  // st (write)
  kPowerToggle = 0x736C,        // sl (write)
};

// Validated AVR -> Pi frame. `payload` excludes command bytes and XOR.
struct Frame {
  uint8_t type = 0;  // kTypeResponse ('A') or kTypeEvent ('I')
  Command command = static_cast<Command>(0);
  std::vector<uint8_t> payload;

  size_t total_length() const { return payload.size() + kBaseFrameLength; }
  uint16_t command_id() const { return static_cast<uint16_t>(command); }
};

// Plain longitudinal XOR checksum (vendor "calcCRC").
uint8_t xor_checksum(const uint8_t *data, size_t len);

// True iff frame[len-1] equals XOR of frame[1..len-2] (byte 0 excluded).
bool checksum_valid(const uint8_t *frame, size_t len);

// Big-endian payload helpers; return false if out of bounds.
bool payload_u8(const std::vector<uint8_t> &p, size_t off, uint8_t *out);
bool payload_u16be(const std::vector<uint8_t> &p, size_t off, uint16_t *out);
bool payload_i16be(const std::vector<uint8_t> &p, size_t off, int16_t *out);
bool payload_u24be(const std::vector<uint8_t> &p, size_t off, uint32_t *out);
bool payload_u32be(const std::vector<uint8_t> &p, size_t off, uint32_t *out);
bool payload_i32be(const std::vector<uint8_t> &p, size_t off, int32_t *out);
bool payload_bytes(const std::vector<uint8_t> &p, size_t off, size_t len,
                   const uint8_t **out);

// Strict minimum total frame length, or 0 for unknown IDs. Corrects the
// vendor off-by-one minima (rs: 22 not 21, ec: 12 not 11).
uint16_t strict_min_reply_length(uint16_t command_id);
bool is_known_command(uint16_t command_id);

// Builds an allowlisted read-only request:
//   [0x02, 0x00, total-5, 'C', cmdHi, cmdLo, payload..., XOR]
// Allowed: (), bm, ec, hy, id, ra, rc, re, rl, rs, rt, wq.
//   re: wire byte 1; bm: serial (u32 BE) + 0; rl/wq: serial (u32 BE).
// bm/rl/wq require serial_known and serial != 0xFFFFFFFF. Anything else
// (ge, ru, state-changing commands) returns false.
bool build_readonly_request(Command cmd, uint32_t serial, bool serial_known,
                            uint8_t *out, size_t out_cap, size_t *out_len);

// --- Decoded replies (offsets are payload-relative) ---

struct RcReply {
  uint8_t charging_status = 0;  // enum
  bool power_activated = false;
  uint8_t pp_level = 0;
};
bool decode_rc(const Frame &f, RcReply *out);

struct RsReply {
  uint8_t firmware_version = 0;
  uint8_t firmware_revision = 0;
  uint8_t product_id = 0;
  uint8_t state = 0;  // "powerbackupStatus"; semantics unknown
  uint32_t serial = 0;
  uint8_t factory_limit = 0;  // A
  uint8_t switch_limit = 0;   // A, DIP-derived; 0 at startup
  uint8_t rfid_status = 0;    // semantics unknown
  int16_t temperature = 0;    // deg C (sign byte + magnitude on wire)
  uint8_t warning_temperature = 0;
  uint8_t cutoff_temperature = 0;
  // Tiered: serial needs a 26-byte frame, switch limit 27 bytes.
  bool has_twin = false;
  uint32_t twin_serial = 0;
  bool has_twin_switch_limit = false;
  uint8_t twin_switch_limit = 0;
};
bool decode_rs(const Frame &f, RsReply *out);

struct ReReply {
  uint8_t success = 0;                       // 0 = meter read ok
  uint16_t meter_type = 0;                   // model code (57/103/104/341, ...)
  int32_t acc_energy = 0;                    // raw counter, unit unknown
  int16_t phase_current_raw[3] = {0, 0, 0};  // wire i16 BE, unscaled
  int16_t phase_power_raw[3] = {0, 0, 0};    // wire i16 BE, unscaled
  int32_t inst_power_raw = 0;                // wire i32 BE, unscaled
  std::string meter_serial;                  // printable-cleaned ASCII
  bool has_grid_net_type = false;            // only when frame length > 37
  uint8_t grid_net_type = 0;                 // 0 = TN, non-zero = IT
};
bool decode_re(const Frame &f, ReReply *out);

struct RaReply {
  uint8_t soft_limit = 0;  // A
  uint8_t hard_limit = 0;  // A
};
bool decode_ra(const Frame &f, RaReply *out);

struct IdReply {
  uint8_t product_id = 0;
  uint8_t firmware_version = 0;
  uint8_t firmware_revision = 0;
  uint8_t pending_reset = 0;
};
bool decode_id(const Frame &f, IdReply *out);

struct BmReply {
  uint32_t serial = 0;  // must echo the request serial (checked by hub)
  uint8_t firmware_version = 0;
  uint8_t firmware_revision = 0;
  uint32_t cpu_type = 0;  // u24 BE, e.g. 0x1E9801
  bool has_twin = false;
  uint32_t twin_serial = 0;
  uint8_t twin_version = 0;
  uint8_t twin_revision = 0;
};
bool decode_bm(const Frame &f, BmReply *out);

struct HyReply {
  bool reader_present = false;  // wire rfidConnected == 1
};
bool decode_hy(const Frame &f, HyReply *out);

struct ConfigReply {  // "()" factory-config read-back
  uint8_t product_code = 0;
  uint32_t serial = 0;
  uint8_t relay_check = 0;
  uint8_t rccb_mounted = 0;
  uint8_t auto_rccb = 0;
  uint8_t firmware_charge_limit = 0;  // A
  uint16_t pp_level = 0;
  uint16_t cp_level_high = 0;
  uint16_t cp_level_low = 0;
  uint8_t sw1_value = 0;  // loadBalanceValue
  uint8_t sw2_value = 0;
  uint8_t master_mode = 0;  // 0 = master
  uint8_t remote_control = 0;
  uint8_t load_balance_phase = 0;
};
bool decode_config(const Frame &f, ConfigReply *out);

struct RtReply {
  uint8_t year_minus_2000 = 0;
  uint8_t month = 0;
  uint8_t day = 0;
  uint8_t weekday_skipped = 0;  // skipped by parser; semantics unknown
  uint8_t hour = 0;
  uint8_t minute = 0;
  uint8_t second = 0;
};
bool decode_rt(const Frame &f, RtReply *out);

struct EcReply {
  bool active_lb = false;
  uint16_t max_phase_current = 0;  // A
  uint8_t max_phase_power_kw = 0;  // kW, 0 = disabled
  uint8_t phase = 0;               // low nibble is the phase code
};
bool decode_ec(const Frame &f, EcReply *out);

struct RlReply {
  bool active_lb = false;          // packed low nibble
  uint16_t max_phase_current = 0;  // A (12-bit: packed hi nibble + lo byte)
  uint8_t max_phase_power_kw = 0;  // kW, 0 = disabled
  uint8_t phase_code = 0;          // packed phase & 0xF
};
bool decode_rl(const Frame &f, RlReply *out);

struct WqReply {
  int8_t left_min_current = 0;   // A (Pi reads signed; wire type is u8)
  int8_t right_min_current = 0;  // A
};
bool decode_wq(const Frame &f, WqReply *out);

// Write-command replies.
struct StReply {
  uint8_t limit_status = 0;  // payload @6; 0 = ok, other codes unknown
  uint8_t echo = 0;          // softChargeLimitEcho @7 (absolute), A
};
bool decode_st_reply(const Frame &f, StReply *out);

struct SlReply {
  uint8_t status = 0;  // payload @0 (absolute @6); 0 = set ok
  // Diagnostic bytes only; never used as confirmation.
  std::vector<uint8_t> rest;
};
bool decode_sl_reply(const Frame &f, SlReply *out);

// ge event. Local layout (eventcode & 8 == 0) is fully decoded; slave
// layout (bit 3 set) best-effort for logging only.
struct GeEvent {
  uint8_t eventcode = 0;
  bool is_slave = false;
  bool complete = false;  // local: frame >= 24 B; slave: frame >= 29 B
  // Local layout:
  uint8_t meter_status = 0;
  int32_t energy_meter = 0;  // raw counter, same unit as re (inferred)
  std::string rfid_tag_hex;  // 7 bytes -> 14 upper-case hex chars
  uint32_t serial = 0;
  // Slave layout (log-only):
  uint8_t slave_counter = 0;
  uint8_t product_id = 0;
  uint8_t charge_status = 0;
  uint8_t phase = 0;
  bool is_load_balanced = false;
  std::string meter_serial;
};
bool decode_ge(const Frame &f, GeEvent *out);

// --- Naming / scaling helpers ---

// Unknown codes map to GENERAL_FAULT.
const char *charging_status_name(uint8_t charging_status);
bool charging_status_is_fault(uint8_t charging_status);
bool charging_status_is_charging(uint8_t charging_status);        // == 64
bool charging_status_is_active_session(uint8_t charging_status);  // 64 or 66

// Display strings; unknown codes stay explicit.
std::string product_id_name(uint8_t product_id);
std::string meter_type_name(uint16_t meter_type);
std::string cpu_type_name(uint32_t cpu_type);

// Meter current multiplier by firmware version (Castra variant omitted).
// Callers must wait for an `id` reply before publishing scaled values.
uint32_t current_multiplier(uint8_t firmware_version,
                            uint8_t firmware_revision);

// Bit names for a ge eventcode (joins all set bits).
std::string describe_eventcode(uint8_t eventcode);

std::string hex_upper(const uint8_t *data, size_t len);

// Printable-ASCII cleaning mirroring the vendor charArrayToPrintableString.
std::string printable_ascii(const uint8_t *data, size_t len);

}  // namespace garo
