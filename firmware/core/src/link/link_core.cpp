// link/link_core.cpp -- see link_core.h.
#include "link/link_core.h"

#include <string.h>

namespace romi_fw {

// RAM budget: LinkCore holds no parser or tx buffers (the facade owns the
// per-port receive parsers and the shared tx scratch). 104 B on a 64-bit
// host; smaller on the 8-bit AVR (2-byte pointers).
static_assert(sizeof(LinkCore) <= 128, "LinkCore RAM budget");

// Out-of-class definitions (C++11: needed if a constant is ever odr-used).
const uint16_t LinkCore::kEepromMagicAddr;
const uint8_t LinkCore::kEepromMagic;
const uint8_t LinkCore::kDefaultTlmPeriodMs;
const uint32_t LinkCore::kSlowPeriodUs;
const int16_t LinkCore::kImpactBaseCounts;
const int32_t LinkCore::kSkidThresholdMdps;
const uint16_t LinkCore::kLowBatteryMv;

namespace {

const uint16_t kAddrUid = 1;
const uint16_t kAddrNameLen = 5;
const uint16_t kAddrName = 6;
const char kDefaultName[] = "romi";

int32_t abs32(int32_t v) { return v < 0 ? -v : v; }

int16_t sat16(int32_t v) {
  return v > 32767 ? 32767 : (v < -32768 ? -32768 : static_cast<int16_t>(v));
}

// 1000 * n / d without overflowing 32 bits for n up to ~2^31/1000 * d.
int32_t mul1000_div(int32_t n, int32_t d) {
  int32_t q = n / d;
  int32_t r = n % d;
  return q * 1000 + (r * 1000) / d;
}

bool name_ok(const uint8_t* name, uint8_t len) {
  for (uint8_t i = 0; i < len; ++i) {
    if (name[i] < 0x20 || name[i] > 0x7E || name[i] == ':') return false;
  }
  return true;
}

void clear(Message* m, uint8_t type, uint8_t seq) {
  memset(m, 0, sizeof(*m));
  m->type = type;
  m->seq = seq;
}

}  // namespace

LinkCore::LinkCore(Hal& hal, MotionEngine& motion, LinkOutput& out)
    : hal_(hal),
      motion_(motion),
      out_(out),
      uid_(0),
      active_(false),
      port_(Port::Usb),
      last_seq_(0),
      last_status_(ST_OK),
      report_seq_(0),
      leds_(0),
      tlm_period_ms_(kDefaultTlmPeriodMs),
      wheel_accel_(0),
      fast_started_(false),
      slow_started_(false),
      last_fast_us_(0),
      last_slow_us_(0),
      battery_mv_(0),
      impact_latched_(false),
      skid_latched_(false),
      impact_above_(false),
      skid_above_(false),
      impact_count_(0),
      impact_peak_(0),
      skid_count_(0),
      skid_peak_(0) {
  memset(name_, 0, sizeof(name_));
  memset(&counters_, 0, sizeof(counters_));
}

// ---- Identity -----------------------------------------------------------

void LinkCore::load_identity() {
  memset(name_, 0, sizeof(name_));
  uid_ = 0;
  uint8_t len = 0;
  if (hal_.eeprom_read(kEepromMagicAddr) == kEepromMagic) {
    len = hal_.eeprom_read(kAddrNameLen);
    if (len <= kMaxName) {
      uint8_t raw[kMaxName];
      for (uint8_t i = 0; i < len; ++i) {
        raw[i] = hal_.eeprom_read(kAddrName + i);
      }
      if (name_ok(raw, len)) {
        for (uint8_t i = 0; i < 4; ++i) {
          uid_ |= static_cast<uint32_t>(hal_.eeprom_read(kAddrUid + i))
                  << (8 * i);
        }
        memcpy(name_, raw, len);
      } else {
        len = 0;
      }
    } else {
      len = 0;
    }
  }
  if (len == 0) {
    strcpy(name_, kDefaultName);
  }
}

void LinkCore::store_identity(const SetIdentity& id) {
  hal_.eeprom_write(kEepromMagicAddr, kEepromMagic);
  for (uint8_t i = 0; i < 4; ++i) {
    hal_.eeprom_write(kAddrUid + i, static_cast<uint8_t>(id.uid >> (8 * i)));
  }
  hal_.eeprom_write(kAddrNameLen, id.name_len);
  for (uint8_t i = 0; i < id.name_len; ++i) {
    hal_.eeprom_write(kAddrName + i, id.name[i]);
  }
  load_identity();
  // Keep the stored uid even when the name is blank (load_identity only
  // trusts the uid together with a valid name).
  uid_ = id.uid;
}

void LinkCore::announce(Port port) {
  // DEVICE:ROMI:robot:<name>:<uid8hex>
  char line[kMaxTextLine + 1];
  static const char kHex[] = "0123456789ABCDEF";
  size_t n = 0;
  const char* prefix = ROMI_FW_DEVICE_PREFIX "ROMI:robot:";
  for (const char* p = prefix; *p; ++p) line[n++] = *p;
  for (const char* p = name_; *p; ++p) line[n++] = *p;
  line[n++] = ':';
  for (int shift = 28; shift >= 0; shift -= 4) {
    line[n++] = kHex[(uid_ >> shift) & 0xF];
  }
  line[n] = '\0';
  if (!out_.send_text(port, line)) ++counters_.tx_dropped;
}

// ---- Lifecycle and input ------------------------------------------------

void LinkCore::begin(uint32_t now_us) {
  (void)now_us;
  load_identity();
  battery_mv_ = hal_.battery_mv();
  active_ = false;
  last_seq_ = 0;
  last_status_ = ST_OK;
  announce(Port::Usb);
  announce(Port::Uart);
}

void LinkCore::on_text(Port port, const char* line) {
  if (strcmp(line, ROMI_FW_HELLO) != 0) return;
  announce(port);
  active_ = true;
  port_ = port;
  last_seq_ = 0;
  last_status_ = ST_OK;
  fast_started_ = false;
  slow_started_ = false;
}

void LinkCore::send_ack(uint8_t seq, uint8_t status) {
  Message m;
  clear(&m, MSG_ACK, seq);
  m.body.ack.status = status;
  if (!out_.send_report(port_, m)) ++counters_.tx_dropped;
}

uint8_t LinkCore::handle_command(const Message& cmd) {
  switch (cmd.type) {
    case MSG_SET_IDENTITY: {
      const SetIdentity& id = cmd.body.set_identity;
      if (id.name_len > kMaxName || !name_ok(id.name, id.name_len)) {
        return ST_BAD_ARGUMENT;
      }
      store_identity(id);
      return ST_OK;
    }
    case MSG_SET_LEDS: {
      const SetLeds& l = cmd.body.set_leds;
      if (l.mask & ~(kLedYellow | kLedRed | kLedGreen)) return ST_BAD_ARGUMENT;
      leds_ = static_cast<uint8_t>((leds_ & ~l.mask) | (l.values & l.mask));
      hal_.set_leds(leds_);
      return ST_OK;
    }
    case MSG_JOG:
    case MSG_SEG:
    case MSG_STOP:
    case MSG_ESTOP:
    case MSG_ESTOP_CLEAR:
    case MSG_SET_POSE:
      return motion_.apply(cmd);
    case MSG_CONFIG: {
      uint8_t st = motion_.apply(cmd);
      if (st == ST_OK) {
        tlm_period_ms_ = cmd.body.config.tlm_period
                             ? cmd.body.config.tlm_period
                             : kDefaultTlmPeriodMs;
        wheel_accel_ = cmd.body.config.wheel_accel;
      }
      return st;
    }
    default:
      return ST_UNKNOWN_TYPE;
  }
}

void LinkCore::on_command(Port port, const Message& cmd) {
  if (!active_ || port != port_) return;
  const bool wants_ack = cmd.type != MSG_JOG;
  if (cmd.seq == last_seq_ && last_seq_ != 0) {
    if (wants_ack) send_ack(cmd.seq, last_status_);
    return;
  }
  uint8_t status = handle_command(cmd);
  last_seq_ = cmd.seq;
  last_status_ = status;
  if (wants_ack) send_ack(cmd.seq, status);
}

// ---- Periodic work --------------------------------------------------------

bool LinkCore::send_report(Message* m) {
  m->seq = ++report_seq_;
  bool ok = out_.send_report(port_, *m);
  if (!ok) ++counters_.tx_dropped;
  return ok;
}

void LinkCore::detect(const MotionState& st) {
  if (st.flags & FLAG_IMU_FAULT) return;

  // Impact: horizontal acceleration the commanded motion does not explain.
  int32_t a = abs32(st.accel[0]);
  int32_t ay = abs32(st.accel[1]);
  if (ay > a) a = ay;
  int32_t limit = kImpactBaseCounts;
  if ((st.flags & FLAG_MOVING) || st.ref_l != 0 || st.ref_r != 0) {
    limit += (static_cast<int32_t>(wheel_accel_) * 5) / 3;  // mm/s^2 -> counts
  }
  bool above = a > limit;
  if (above) {
    if (!impact_above_) {
      ++impact_count_;
      if (!impact_latched_) impact_peak_ = 0;
      impact_latched_ = true;
    }
    if (a > impact_peak_) impact_peak_ = sat16(a);
  }
  impact_above_ = above;

  // Skid: gyro yaw rate against the wheel-implied rate.
  if (st.track_width != 0 && !(st.flags & FLAG_GYRO_CALIBRATING)) {
    int32_t gyro_mdps = (static_cast<int32_t>(st.gyro[2]) * 35) / 4;
    int32_t dv = static_cast<int32_t>(st.vel_r) - st.vel_l;      // mm/s
    // rad/s = dv / (track_width/1000 mm) ; 1 rad = 57295.78 mdeg
    int32_t wheel_mdps = mul1000_div(dv * 57296, static_cast<int32_t>(
                                         st.track_width));
    int32_t diff = abs32(gyro_mdps - wheel_mdps);
    // Hysteresis: once in a skid, stay in it until the disagreement falls
    // below half the threshold, so a rate that hovers around the threshold
    // is one event, not many (ticket 011).
    bool sk = skid_above_ ? diff > kSkidThresholdMdps / 2
                          : diff > kSkidThresholdMdps;
    if (diff > kSkidThresholdMdps) {
      if (!skid_above_) {
        ++skid_count_;
        if (!skid_latched_) skid_peak_ = 0;
        skid_latched_ = true;
      }
      int16_t p = sat16(diff / 100);   // 0.1 deg/s
      if (p > skid_peak_) skid_peak_ = p;
    }
    skid_above_ = sk;
  } else {
    skid_above_ = false;
  }
}

void LinkCore::send_fast(const MotionState& st) {
  Message m;
  clear(&m, MSG_TLM_FAST, 0);
  TlmFast& f = m.body.tlm_fast;
  f.t = hal_.millis();
  f.ack_seq = last_seq_;
  f.ack_status = last_status_;
  f.seg_id = st.seg_id;
  f.queue = st.queue;
  uint16_t flags = st.flags;
  if (impact_latched_) flags |= FLAG_IMPACT;
  if (skid_latched_) flags |= FLAG_SKID;
  if (battery_mv_ != 0 && battery_mv_ < kLowBatteryMv) flags |= FLAG_LOW_BATTERY;
  f.flags = flags;
  f.enc_l = st.enc_l;
  f.enc_r = st.enc_r;
  f.vel_l = st.vel_l;
  f.vel_r = st.vel_r;
  f.ref_l = st.ref_l;
  f.ref_r = st.ref_r;
  f.yaw = st.yaw;
  f.x = st.x;
  f.y = st.y;
  for (int i = 0; i < 3; ++i) {
    f.gyro[i] = st.gyro[i];
    f.accel[i] = st.accel[i];
  }
  if (send_report(&m)) {
    // The frame carried the latched flags: they clear once reported.
    if (flags & FLAG_IMPACT) impact_latched_ = false;
    if (flags & FLAG_SKID) skid_latched_ = false;
  }
}

void LinkCore::send_slow(const MotionState& st) {
  battery_mv_ = hal_.battery_mv();
  Message m;
  clear(&m, MSG_TLM_SLOW, 0);
  TlmSlow& s = m.body.tlm_slow;
  s.battery_mv = battery_mv_;
  s.buttons = hal_.buttons();
  s.crc_errors = counters_.crc_errors;
  s.rx_overruns = counters_.rx_overruns;
  s.i2c_errors = st.i2c_errors;
  s.loop_overruns = counters_.loop_overruns;
  s.impact_count = impact_count_;
  s.impact_peak = impact_peak_;
  s.skid_count = skid_count_;
  s.skid_peak = skid_peak_;
  s.uptime_s = hal_.millis() / 1000UL;
  send_report(&m);
}

void LinkCore::step(uint32_t now_us) {
  // SEG_DONE events: sent once, unacknowledged.
  SegDoneEvent ev;
  while (motion_.pop_seg_done(&ev)) {
    if (!active_) continue;
    Message m;
    clear(&m, MSG_SEG_DONE, 0);
    SegDone& d = m.body.seg_done;
    d.seg_id = ev.seg_id;
    d.reason = ev.reason;
    d.flags = ev.flags;
    d.time_diff = ev.time_diff;
    d.overshoot = ev.overshoot;
    send_report(&m);
  }

  const MotionState& st = motion_.state();
  detect(st);

  if (!active_) return;

  const uint32_t fast_us = static_cast<uint32_t>(tlm_period_ms_) * 1000UL;
  if (!fast_started_ || static_cast<uint32_t>(now_us - last_fast_us_) >= fast_us) {
    if (!fast_started_) {
      last_fast_us_ = now_us;
      fast_started_ = true;
    } else {
      last_fast_us_ += fast_us;
      if (static_cast<uint32_t>(now_us - last_fast_us_) >= fast_us) {
        last_fast_us_ = now_us;  // fell behind: resynchronise
      }
    }
    send_fast(st);
  }

  if (!slow_started_ ||
      static_cast<uint32_t>(now_us - last_slow_us_) >= kSlowPeriodUs) {
    if (!slow_started_) {
      last_slow_us_ = now_us;
      slow_started_ = true;
    } else {
      last_slow_us_ += kSlowPeriodUs;
      if (static_cast<uint32_t>(now_us - last_slow_us_) >= kSlowPeriodUs) {
        last_slow_us_ = now_us;
      }
    }
    send_slow(st);
  }
}

}  // namespace romi_fw
