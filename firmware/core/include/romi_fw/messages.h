// romi_fw/messages.h -- message structs and the frame codec API (spec 14).
//
// CONTRACT FILE (sprint 001, ticket 001). Frozen: changes go through a ticket
// exception. protocol/protocol.json is the single machine-readable table of
// the same information; a drift test (ticket 002) compares the two and
// python/romi_proto/src/romi_proto/messages.py.
//
// Portable C++11, no heap, no Arduino includes, -fno-exceptions -fno-rtti.
//
// Layout rules the drift test relies on (keep them when reading this file):
//   * one wire field per line in each struct, in wire order, fixed-width type;
//   * the struct for protocol.json frame "X" has the C++ name given by the
//     frame's "cpp" key; fields keep their protocol.json names;
//   * enumerator names are the protocol.json names with a prefix
//     (MSG_, ST_, FLAG_, REASON_, SEGFLAG_).
//
// The structs are IN-MEMORY representations. They are not packed and are never
// memcpy'd to the wire; pack()/unpack() serialise field by field, little
// endian (spec 14.1).
//
// Ownership: ticket 002 implements everything declared here that is not
// defined inline (firmware/core/src/codec/**).
#ifndef ROMI_FW_MESSAGES_H
#define ROMI_FW_MESSAGES_H

#include <stddef.h>
#include <stdint.h>

namespace romi_fw {

// ---- Frame constants (spec 14.1) -------------------------------------------

static const size_t kMaxPayload = 58;        // payload bytes before encoding
static const size_t kMaxFrame = 62;          // type+seq+payload+crc, unencoded
static const size_t kMaxEncodedFrame = 64;   // COBS-encoded + 0x00 delimiter
static const uint8_t kSeqMin = 1;            // commands are numbered 1..255
static const uint8_t kSeqMax = 255;          // then wrap to 1; 0 = none yet
static const uint16_t kCrcInit = 0xFFFF;     // CRC-16/CCITT-FALSE, poly 0x1021
static const uint16_t kCrcPoly = 0x1021;
static const uint32_t kUartBaud = 250000;    // spec 3.4
static const size_t kMaxName = 16;           // SET_IDENTITY name, bytes
static const size_t kMaxTextLine = 63;       // longest text line (no '\n')

// Text lines that share the stream (spec 3.5, 14.1). The line terminator is
// '\n' and is not part of the strings below.
#define ROMI_FW_HELLO "HELLO"
#define ROMI_FW_DEVICE_PREFIX "DEVICE:"   // DEVICE:ROMI:robot:<name>:<uid8hex>

// ---- Frame types (spec 14.3, 14.4) ----------------------------------------

enum MsgType : uint8_t {
  // Commands, Pi to 32U4
  MSG_JOG = 0x01,
  MSG_SEG = 0x02,
  MSG_STOP = 0x03,
  MSG_ESTOP = 0x04,
  MSG_ESTOP_CLEAR = 0x05,
  MSG_CONFIG = 0x10,
  MSG_SET_IDENTITY = 0x11,
  MSG_SET_POSE = 0x12,
  MSG_SET_LEDS = 0x20,
  // Reports, 32U4 to Pi
  MSG_ACK = 0x80,
  MSG_TLM_FAST = 0x81,
  MSG_TLM_SLOW = 0x82,
  MSG_SEG_DONE = 0x83
};

// ---- Status codes (spec 14.2). Code 1 is reserved/unused. ------------------

enum Status : uint8_t {
  ST_OK = 0,
  ST_QUEUE_FULL = 2,
  ST_REST_TO_REST = 3,
  ST_REVERSAL = 4,
  ST_ESTOPPED = 5,
  ST_NOT_CONFIGURED = 6,
  ST_UNKNOWN_TYPE = 7,
  ST_BAD_ARGUMENT = 8
};

// ---- TLM_FAST flags, 16 bits (spec 14.4) ----------------------------------
// Bits 0-3, 6-9 are produced by the motion engine (MotionState::flags).
// Bits 4, 5 and 10 are produced by the link layer, which ORs them in.

enum FastFlag : uint16_t {
  FLAG_ESTOP_LATCHED = 1u << 0,
  FLAG_MOVING = 1u << 1,
  FLAG_ACCEL_LIMITED = 1u << 2,
  FLAG_SATURATED = 1u << 3,
  FLAG_IMPACT = 1u << 4,          // link layer
  FLAG_SKID = 1u << 5,            // link layer
  FLAG_GYRO_CALIBRATING = 1u << 6,
  FLAG_CONFIGURED = 1u << 7,
  FLAG_JOG_ACTIVE = 1u << 8,
  FLAG_IMU_FAULT = 1u << 9,
  FLAG_LOW_BATTERY = 1u << 10     // link layer
};

// ---- SEG_DONE reasons and flags (spec 14.4) --------------------------------

enum SegReason : uint8_t {
  REASON_DONE = 0,
  REASON_REPLACED = 1,
  REASON_TIMEOUT = 2,
  REASON_STOPPED = 3,
  REASON_ESTOP = 4,
  REASON_EXPIRED = 5     // jog expired
};

// SEG_DONE.flags (DECIDED in ticket 001; spec 14.4 left the byte unnamed):
enum SegDoneFlag : uint8_t {
  SEGFLAG_ACCEL_LIMITED = 1u << 0,   // rule 5.5(1) applied during the segment
  SEGFLAG_OVERSHOOT = 1u << 1,       // rule 5.5(2): overshoot is non-zero
  SEGFLAG_SATURATED = 1u << 2        // motors could not follow the reference
};

// JOG/SEG `flags` byte (spec 14.3).
static const uint8_t kMotionFlagReplace = 0x01;   // SEG only: set=replace, clear=chain

// ---- Command payloads (Pi to 32U4), spec 14.3 -------------------------------
// Units: velocities mm/s; s, x, y 0.1 mm; time ms; yaw 0.01 degree (CCW
// positive, not wrapped); wheel_accel mm/s^2; track_width micrometres;
// count_len nanometres of wheel travel per encoder count; tlm_period ms;
// timeout_margin percent of the advisory time.

struct Jog {
  int16_t vl;
  int16_t vr;
  uint32_t s;
  uint16_t time;
  uint8_t flags;
};

struct Seg {
  int16_t vl;
  int16_t vr;
  uint32_t s;
  uint16_t time;
  uint8_t flags;
};

// STOP, ESTOP and ESTOP_CLEAR have no payload and no struct.

struct Config {
  uint16_t wheel_accel;
  uint32_t track_width;
  uint32_t count_len;
  uint8_t tlm_period;
  uint8_t timeout_margin;
};

// SET_IDENTITY. On the wire: uid:u32 name_len:u8 name[name_len]. In memory
// the name is name[0..name_len), not NUL-terminated.
struct SetIdentity {
  uint32_t uid;
  uint8_t name_len;
  uint8_t name[kMaxName];
};

struct SetPose {
  int32_t x;
  int32_t y;
  int32_t yaw;
};

struct SetLeds {
  uint8_t mask;
  uint8_t values;
};

// ---- Report payloads (32U4 to Pi), spec 14.4 --------------------------------

struct Ack {
  uint8_t status;
};

struct TlmFast {
  uint32_t t;
  uint8_t ack_seq;
  uint8_t ack_status;
  uint8_t seg_id;
  uint8_t queue;
  uint16_t flags;
  int32_t enc_l;
  int32_t enc_r;
  int16_t vel_l;
  int16_t vel_r;
  int16_t ref_l;
  int16_t ref_r;
  int32_t yaw;
  int32_t x;
  int32_t y;
  int16_t gyro[3];
  int16_t accel[3];
};

struct TlmSlow {
  uint16_t battery_mv;
  uint8_t buttons;
  uint16_t crc_errors;
  uint16_t rx_overruns;
  uint16_t i2c_errors;
  uint16_t loop_overruns;
  uint8_t impact_count;
  int16_t impact_peak;
  uint8_t skid_count;
  int16_t skid_peak;
  uint32_t uptime_s;
};

struct SegDone {
  uint8_t seg_id;
  uint8_t reason;
  uint8_t flags;
  int16_t time_diff;
  uint16_t overshoot;
};

// ---- One decoded frame ---------------------------------------------------------
//
// `seq` is the frame's sequence byte: for commands the Pi's number 1..255;
// for ACK the echoed command seq; for TLM_FAST, TLM_SLOW and SEG_DONE the
// 32U4's own report counter (so the Pi can count lost reports).
// Only the union member selected by `type` is meaningful; STOP, ESTOP and
// ESTOP_CLEAR use none.
struct Message {
  uint8_t type;   // MsgType
  uint8_t seq;
  union Body {
    Jog jog;
    Seg seg;
    Config config;
    SetIdentity set_identity;
    SetPose set_pose;
    SetLeds set_leds;
    Ack ack;
    TlmFast tlm_fast;
    TlmSlow tlm_slow;
    SegDone seg_done;
  } body;
};

// ---- Codec API (ticket 002 implements; firmware/core/src/codec/) ----------

// CRC-16/CCITT-FALSE over data (poly 0x1021, init `crc`, no reflection).
// Pass kCrcInit to start.
uint16_t crc16(const uint8_t* data, size_t len, uint16_t crc = kCrcInit);

// COBS. cobs_encode writes the encoded bytes WITHOUT the 0x00 delimiter and
// returns their count (0 if cap is too small). cobs_decode returns the decoded
// length, or 0 on malformed input or if cap is too small.
size_t cobs_encode(const uint8_t* in, size_t len, uint8_t* out, size_t cap);
size_t cobs_decode(const uint8_t* in, size_t len, uint8_t* out, size_t cap);

// Payload only (no type, seq or CRC). Returns false for an unknown type, a
// payload that does not fit cap, or (pack) an invalid field such as
// name_len > kMaxName. On success *out_len is the byte count.
bool pack(const Message& m, uint8_t* payload, size_t cap, size_t* out_len);

// Inverse of pack for message type `type`. Returns false if len does not
// match the type's payload size exactly (SET_IDENTITY: 5 + name_len) or the
// type is unknown. On success out->type is set; out->seq is left untouched.
bool unpack(uint8_t type, const uint8_t* payload, size_t len, Message* out);

// type, seq, payload, CRC (little endian), COBS, then the 0x00 delimiter.
// Returns the total bytes written to out (<= kMaxEncodedFrame), or 0 on
// failure (cap too small or pack failed).
size_t encode_frame(const Message& m, uint8_t* out, size_t cap);

// Decode ONE frame given the COBS bytes without the delimiter: COBS-decode,
// check length and CRC, unpack. Fills out (type, seq, body). Returns false on
// any failure (the caller counts it as a CRC/format error).
bool decode_frame(const uint8_t* encoded, size_t len, Message* out);

// ---- Stream parser (spec 14.1) ---------------------------------------------
//
// Feed one received byte at a time. Collects bytes until 0x00 (a frame) or
// until '\n' when the collected bytes are exactly "HELLO" or start with
// "DEVICE:" (a text line). Frames whose CRC or format is wrong, and frames
// longer than kMaxEncodedFrame, are dropped and counted; the parser
// resynchronises on the next 0x00. Constructor and accessors are inline
// here; feed() is implemented by ticket 002.
enum ParseEvent : uint8_t { PARSE_NONE = 0, PARSE_FRAME = 1, PARSE_TEXT = 2 };

class StreamParser {
 public:
  StreamParser()
      : len_(0), discarding_(false), crc_errors_(0), overruns_(0) {
    for (size_t i = 0; i < sizeof(buf_); ++i) buf_[i] = 0;
  }

  // Consume one byte. PARSE_FRAME: message() is valid until the next feed().
  // PARSE_TEXT: text() is valid until the next feed().
  ParseEvent feed(uint8_t byte);

  const Message& message() const { return msg_; }
  // NUL-terminated line without the terminator. Lives in the parser's own
  // receive buffer (a line is at most kMaxTextLine chars, so the NUL fits);
  // the implementation writes the NUL at buf_[len] before returning PARSE_TEXT.
  const char* text() const { return reinterpret_cast<const char*>(buf_); }

  // Frames dropped for bad CRC / bad format (wraps at 65535).
  uint16_t crc_errors() const { return crc_errors_; }
  // Frames or text lines dropped for exceeding the buffer.
  uint16_t overruns() const { return overruns_; }

 private:
  uint8_t buf_[kMaxEncodedFrame];
  uint8_t len_;
  bool discarding_;                // overflowed: skip to the next 0x00
  uint16_t crc_errors_;
  uint16_t overruns_;
  Message msg_;
};

}  // namespace romi_fw

#endif  // ROMI_FW_MESSAGES_H
