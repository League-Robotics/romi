// pack/unpack of every payload, encode_frame, decode_frame (spec 14.1, 14.3,
// 14.4). Field by field, little endian; never memcpy of a struct.
#include "romi_fw/messages.h"

// Direction trimming (ticket 018). The 32U4 only ever sends reports and only
// ever receives commands, so on the AVR the other direction of pack()/unpack()
// is compiled out (those types return false, as for an unknown type). Host and
// simulation builds keep both directions: the tests and the sim encode commands
// and decode reports. This is the ONLY target-dependent code in the codec.
#if defined(__AVR__)
#define ROMI_FW_CODEC_PACK_COMMANDS 0
#define ROMI_FW_CODEC_UNPACK_REPORTS 0
#else
#define ROMI_FW_CODEC_PACK_COMMANDS 1
#define ROMI_FW_CODEC_UNPACK_REPORTS 1
#endif

namespace romi_fw {
namespace {

// Writer/reader over a fixed buffer. Overflow sets `ok_ = false`.
class Writer {
 public:
  Writer(uint8_t* p, size_t cap) : p_(p), cap_(cap), n_(0), ok_(true) {}
  void u8(uint8_t v) { if (n_ < cap_) p_[n_++] = v; else ok_ = false; }
  void u16(uint16_t v) { u8(static_cast<uint8_t>(v)); u8(static_cast<uint8_t>(v >> 8)); }
  void u32(uint32_t v) { u16(static_cast<uint16_t>(v)); u16(static_cast<uint16_t>(v >> 16)); }
  void i16(int16_t v) { u16(static_cast<uint16_t>(v)); }
  void i32(int32_t v) { u32(static_cast<uint32_t>(v)); }
  bool ok() const { return ok_; }
  size_t size() const { return n_; }
 private:
  uint8_t* p_;
  size_t cap_;
  size_t n_;
  bool ok_;
};

class Reader {
 public:
  Reader(const uint8_t* p, size_t len) : p_(p), len_(len), n_(0) {}
  uint8_t u8() { return n_ < len_ ? p_[n_++] : 0; }
  uint16_t u16() { uint16_t lo = u8(); return static_cast<uint16_t>(lo | (u8() << 8)); }
  uint32_t u32() { uint32_t lo = u16(); return lo | (static_cast<uint32_t>(u16()) << 16); }
  int16_t i16() { return static_cast<int16_t>(u16()); }
  int32_t i32() { return static_cast<int32_t>(u32()); }
 private:
  const uint8_t* p_;
  size_t len_;
  size_t n_;
};

// Fixed payload size per type, or -1 for unknown (SET_IDENTITY is variable).
int payload_size(uint8_t type) {
  switch (type) {
    case MSG_JOG: case MSG_SEG: return 11;
    case MSG_STOP: case MSG_ESTOP: case MSG_ESTOP_CLEAR: return 0;
    case MSG_CONFIG: return 12;
    case MSG_SET_IDENTITY: return 5;   // minimum; plus name_len
    case MSG_SET_POSE: return 12;
    case MSG_SET_LEDS: return 2;
#if ROMI_FW_CODEC_UNPACK_REPORTS
    case MSG_ACK: return 1;
    case MSG_TLM_FAST: return 50;
    case MSG_TLM_SLOW: return 21;
    case MSG_SEG_DONE: return 7;
#endif
    default: return -1;
  }
}

}  // namespace

bool pack(const Message& m, uint8_t* payload, size_t cap, size_t* out_len) {
  Writer w(payload, cap);
  const Message::Body& b = m.body;
  switch (m.type) {
#if ROMI_FW_CODEC_PACK_COMMANDS
    case MSG_JOG:
      w.i16(b.jog.vl); w.i16(b.jog.vr); w.u32(b.jog.s); w.u16(b.jog.time); w.u8(b.jog.flags);
      break;
    case MSG_SEG:
      w.i16(b.seg.vl); w.i16(b.seg.vr); w.u32(b.seg.s); w.u16(b.seg.time); w.u8(b.seg.flags);
      break;
    case MSG_STOP: case MSG_ESTOP: case MSG_ESTOP_CLEAR:
      break;
    case MSG_CONFIG:
      w.u16(b.config.wheel_accel); w.u32(b.config.track_width); w.u32(b.config.count_len);
      w.u8(b.config.tlm_period); w.u8(b.config.timeout_margin);
      break;
    case MSG_SET_IDENTITY:
      if (b.set_identity.name_len > kMaxName) return false;
      w.u32(b.set_identity.uid); w.u8(b.set_identity.name_len);
      for (uint8_t i = 0; i < b.set_identity.name_len; ++i) w.u8(b.set_identity.name[i]);
      break;
    case MSG_SET_POSE:
      w.i32(b.set_pose.x); w.i32(b.set_pose.y); w.i32(b.set_pose.yaw);
      break;
    case MSG_SET_LEDS:
      w.u8(b.set_leds.mask); w.u8(b.set_leds.values);
      break;
#endif
    case MSG_ACK:
      w.u8(b.ack.status);
      break;
    case MSG_TLM_FAST: {
      const TlmFast& t = b.tlm_fast;
      w.u32(t.t); w.u8(t.ack_seq); w.u8(t.ack_status); w.u8(t.seg_id); w.u8(t.queue);
      w.u16(t.flags); w.i32(t.enc_l); w.i32(t.enc_r);
      w.i16(t.vel_l); w.i16(t.vel_r); w.i16(t.ref_l); w.i16(t.ref_r);
      w.i32(t.yaw); w.i32(t.x); w.i32(t.y);
      for (int i = 0; i < 3; ++i) w.i16(t.gyro[i]);
      for (int i = 0; i < 3; ++i) w.i16(t.accel[i]);
      break;
    }
    case MSG_TLM_SLOW: {
      const TlmSlow& t = b.tlm_slow;
      w.u16(t.battery_mv); w.u8(t.buttons); w.u16(t.crc_errors); w.u16(t.rx_overruns);
      w.u16(t.i2c_errors); w.u16(t.loop_overruns); w.u8(t.impact_count); w.i16(t.impact_peak);
      w.u8(t.skid_count); w.i16(t.skid_peak); w.u32(t.uptime_s);
      break;
    }
    case MSG_SEG_DONE:
      w.u8(b.seg_done.seg_id); w.u8(b.seg_done.reason); w.u8(b.seg_done.flags);
      w.i16(b.seg_done.time_diff); w.u16(b.seg_done.overshoot);
      break;
    default:
      return false;
  }
  if (!w.ok()) return false;
  *out_len = w.size();
  return true;
}

bool unpack(uint8_t type, const uint8_t* payload, size_t len, Message* out) {
  const int want = payload_size(type);
  if (want < 0) return false;
  if (type == MSG_SET_IDENTITY) {
    if (len < 5) return false;
    const uint8_t n = payload[4];
    if (n > kMaxName || len != static_cast<size_t>(5 + n)) return false;
  } else if (len != static_cast<size_t>(want)) {
    return false;
  }
  Reader r(payload, len);
  Message::Body& b = out->body;
  out->type = type;
  switch (type) {
    case MSG_JOG:
      b.jog.vl = r.i16(); b.jog.vr = r.i16(); b.jog.s = r.u32(); b.jog.time = r.u16();
      b.jog.flags = r.u8();
      break;
    case MSG_SEG:
      b.seg.vl = r.i16(); b.seg.vr = r.i16(); b.seg.s = r.u32(); b.seg.time = r.u16();
      b.seg.flags = r.u8();
      break;
    case MSG_STOP: case MSG_ESTOP: case MSG_ESTOP_CLEAR:
      break;
    case MSG_CONFIG:
      b.config.wheel_accel = r.u16(); b.config.track_width = r.u32();
      b.config.count_len = r.u32(); b.config.tlm_period = r.u8();
      b.config.timeout_margin = r.u8();
      break;
    case MSG_SET_IDENTITY:
      b.set_identity.uid = r.u32();
      b.set_identity.name_len = r.u8();
      for (uint8_t i = 0; i < kMaxName; ++i)
        b.set_identity.name[i] = (i < b.set_identity.name_len) ? r.u8() : 0;
      break;
    case MSG_SET_POSE:
      b.set_pose.x = r.i32(); b.set_pose.y = r.i32(); b.set_pose.yaw = r.i32();
      break;
    case MSG_SET_LEDS:
      b.set_leds.mask = r.u8(); b.set_leds.values = r.u8();
      break;
#if ROMI_FW_CODEC_UNPACK_REPORTS
    case MSG_ACK:
      b.ack.status = r.u8();
      break;
    case MSG_TLM_FAST: {
      TlmFast& t = b.tlm_fast;
      t.t = r.u32(); t.ack_seq = r.u8(); t.ack_status = r.u8(); t.seg_id = r.u8();
      t.queue = r.u8(); t.flags = r.u16(); t.enc_l = r.i32(); t.enc_r = r.i32();
      t.vel_l = r.i16(); t.vel_r = r.i16(); t.ref_l = r.i16(); t.ref_r = r.i16();
      t.yaw = r.i32(); t.x = r.i32(); t.y = r.i32();
      for (int i = 0; i < 3; ++i) t.gyro[i] = r.i16();
      for (int i = 0; i < 3; ++i) t.accel[i] = r.i16();
      break;
    }
    case MSG_TLM_SLOW: {
      TlmSlow& t = b.tlm_slow;
      t.battery_mv = r.u16(); t.buttons = r.u8(); t.crc_errors = r.u16();
      t.rx_overruns = r.u16(); t.i2c_errors = r.u16(); t.loop_overruns = r.u16();
      t.impact_count = r.u8(); t.impact_peak = r.i16(); t.skid_count = r.u8();
      t.skid_peak = r.i16(); t.uptime_s = r.u32();
      break;
    }
    case MSG_SEG_DONE:
      b.seg_done.seg_id = r.u8(); b.seg_done.reason = r.u8(); b.seg_done.flags = r.u8();
      b.seg_done.time_diff = r.i16(); b.seg_done.overshoot = r.u16();
      break;
#endif
    default:
      return false;
  }
  return true;
}

size_t encode_frame(const Message& m, uint8_t* out, size_t cap) {
  uint8_t raw[kMaxFrame];
  size_t plen = 0;
  if (!pack(m, raw + 2, kMaxPayload, &plen)) return 0;
  raw[0] = m.type;
  raw[1] = m.seq;
  const size_t n = 2 + plen;
  const uint16_t crc = crc16(raw, n);
  raw[n] = static_cast<uint8_t>(crc);
  raw[n + 1] = static_cast<uint8_t>(crc >> 8);
  if (cap == 0) return 0;
  const size_t enc = cobs_encode(raw, n + 2, out, cap - 1);
  if (enc == 0) return 0;
  out[enc] = 0;
  return enc + 1;
}

bool decode_frame(const uint8_t* encoded, size_t len, Message* out) {
  if (len + 1 > kMaxEncodedFrame) return false;
  uint8_t raw[kMaxFrame];
  const size_t n = cobs_decode(encoded, len, raw, sizeof(raw));
  if (n < 4) return false;
  const uint16_t got = static_cast<uint16_t>(raw[n - 2] | (raw[n - 1] << 8));
  if (got != crc16(raw, n - 2)) return false;
  if (!unpack(raw[0], raw + 2, n - 4, out)) return false;
  out->seq = raw[1];
  return true;
}

}  // namespace romi_fw
