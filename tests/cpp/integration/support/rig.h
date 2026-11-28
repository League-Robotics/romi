// Host-side rig for the firmware-in-the-loop tests (spec 16 level 2): the real
// Firmware facade inside SimRobot (stepped, virtual time), driven only through
// the serial links with the C++ codec, exactly as the Pi would.
#ifndef ROMI_TESTS_INTEGRATION_RIG_H
#define ROMI_TESTS_INTEGRATION_RIG_H

#include "doctest/doctest.h"

#include <math.h>
#include <string.h>

#include <string>
#include <vector>

#include "romi_fw/messages.h"
#include "romi_sim/sim_robot.h"

namespace itest {

using namespace romi_fw;

struct Rx {
  StreamParser parser;
  std::vector<Message> frames;   // every frame received, in order
  std::vector<std::string> lines;
  uint16_t crc_errors = 0;       // host-side view of the robot's tx stream
  size_t cursor = 0;             // for "frames since" queries
};

inline Message cmd(uint8_t type) {
  Message m;
  memset(&m, 0, sizeof(m));
  m.type = type;
  return m;
}
inline Message jog(int16_t vl, int16_t vr, uint16_t time_ms) {
  Message m = cmd(MSG_JOG);
  m.body.jog.vl = vl;
  m.body.jog.vr = vr;
  m.body.jog.time = time_ms;
  return m;
}
// s in 0.1 mm, time in ms.
inline Message seg(int16_t vl, int16_t vr, uint32_t s, uint16_t time_ms,
                   bool replace = false) {
  Message m = cmd(MSG_SEG);
  m.body.seg.vl = vl;
  m.body.seg.vr = vr;
  m.body.seg.s = s;
  m.body.seg.time = time_ms;
  m.body.seg.flags = replace ? kMotionFlagReplace : 0;
  return m;
}
// Matches the sim plant defaults: 141 mm track, 1440 counts per 70 mm wheel turn.
inline Message config(uint16_t accel = 1000, uint8_t tlm_ms = 20) {
  Message m = cmd(MSG_CONFIG);
  m.body.config.wheel_accel = accel;
  m.body.config.track_width = 141000;
  m.body.config.count_len = 152714;
  m.body.config.tlm_period = tlm_ms;
  m.body.config.timeout_margin = 50;
  return m;
}

struct Rig {
  romi_sim::SimRobot robot;
  Rx rx[kPortCount];
  uint8_t next_seq;

  explicit Rig(const romi_sim::SimConfig& cfg = romi_sim::SimConfig())
      : robot(cfg), next_seq(1) {
    robot.start();
    pump();
  }

  Rx& usb() { return rx[0]; }
  Rx& uart() { return rx[1]; }

  // ---- host -> robot ------------------------------------------------------
  void write_raw(Port p, const std::vector<uint8_t>& b) {
    if (!b.empty()) robot.host_write(p, b.data(), b.size());
  }
  void send_text(Port p, const std::string& s) {
    std::vector<uint8_t> b(s.begin(), s.end());
    b.push_back('\n');
    write_raw(p, b);
  }
  void hello(Port p) {
    next_seq = 1;
    send_text(p, "HELLO");
  }
  void send_frame(Port p, const Message& m) {
    uint8_t buf[kMaxEncodedFrame];
    const size_t n = encode_frame(m, buf, sizeof(buf));
    robot.host_write(p, buf, n);
  }

  uint8_t take_seq() {
    const uint8_t s = next_seq;
    next_seq = next_seq == kSeqMax ? kSeqMin : next_seq + 1;
    return s;
  }

  // Send `m` with a fresh seq on port p and run until its ACK arrives (resend
  // with the same seq every 100 ms). Returns the status, or -1 for no ACK
  // (JOG never gets one). `seq_out` receives the seq used.
  int command(Message m, Port p = Port::Usb, uint8_t* seq_out = nullptr) {
    m.seq = take_seq();
    if (seq_out) *seq_out = m.seq;
    Rx& r = rx[static_cast<int>(p)];
    const size_t from = r.frames.size();
    const int tries = m.type == MSG_JOG ? 1 : 8;
    for (int t = 0; t < tries; ++t) {
      send_frame(p, m);
      run(m.type == MSG_JOG ? 0.03 : 0.1, 0.005);
      for (size_t i = from; i < r.frames.size(); ++i) {
        if (r.frames[i].type == MSG_ACK && r.frames[i].seq == m.seq) {
          return r.frames[i].body.ack.status;
        }
      }
    }
    return -1;
  }

  // ---- time -------------------------------------------------------------
  // Advance `seconds` of virtual time, pulling robot output every `slice`.
  void run(double seconds, double slice = 0.01) {
    double done = 0;
    while (done + 1e-9 < seconds) {
      const double d = seconds - done < slice ? seconds - done : slice;
      robot.run_for(d);
      done += d;
      pump();
    }
  }
  void pump() {
    for (uint8_t i = 0; i < kPortCount; ++i) {
      uint8_t buf[512];
      size_t n;
      while ((n = robot.host_read(static_cast<Port>(i), buf, sizeof(buf))) > 0) {
        for (size_t k = 0; k < n; ++k) {
          const ParseEvent ev = rx[i].parser.feed(buf[k]);
          if (ev == PARSE_FRAME) rx[i].frames.push_back(rx[i].parser.message());
          else if (ev == PARSE_TEXT) rx[i].lines.push_back(rx[i].parser.text());
        }
      }
      rx[i].crc_errors = rx[i].parser.crc_errors();
    }
  }

  // ---- reading what came back -------------------------------------------
  static const Message* last_of(const Rx& r, uint8_t type, size_t from = 0) {
    for (size_t i = r.frames.size(); i > from; --i)
      if (r.frames[i - 1].type == type) return &r.frames[i - 1];
    return nullptr;
  }
  const TlmFast& fast(Port p = Port::Usb) const {
    const Message* m = last_of(rx[static_cast<int>(p)], MSG_TLM_FAST);
    REQUIRE_MESSAGE(m != nullptr, "no TLM_FAST yet");
    return m->body.tlm_fast;
  }
  const TlmSlow& slow(Port p = Port::Usb) const {
    const Message* m = last_of(rx[static_cast<int>(p)], MSG_TLM_SLOW);
    REQUIRE_MESSAGE(m != nullptr, "no TLM_SLOW yet");
    return m->body.tlm_slow;
  }
  std::vector<SegDone> seg_dones(Port p = Port::Usb) const {
    std::vector<SegDone> v;
    const Rx& r = rx[static_cast<int>(p)];
    for (size_t i = 0; i < r.frames.size(); ++i)
      if (r.frames[i].type == MSG_SEG_DONE) v.push_back(r.frames[i].body.seg_done);
    return v;
  }
  bool find_done(uint8_t id, SegDone* out, Port p = Port::Usb) const {
    std::vector<SegDone> v = seg_dones(p);
    for (size_t i = 0; i < v.size(); ++i)
      if (v[i].seg_id == id) { *out = v[i]; return true; }
    return false;
  }

  // HELLO on USB, CONFIG, and wait out the gyro bias calibration.
  void configure(uint16_t accel = 1000) {
    hello(Port::Usb);
    run(0.05);
    REQUIRE(command(config(accel)) == ST_OK);
    run(1.0);
    REQUIRE((fast().flags & FLAG_GYRO_CALIBRATING) == 0);
    REQUIRE((fast().flags & FLAG_CONFIGURED) != 0);
  }

  // Run until the queue is empty and the robot is at rest (max `limit` s).
  void settle(double limit = 6.0) {
    for (double t = 0; t < limit; t += 0.1) {
      run(0.1);
      const TlmFast& f = fast();
      if (f.queue == 0 && fabs(f.vel_l) < 2 && fabs(f.vel_r) < 2 && f.ref_l == 0 &&
          f.ref_r == 0)
        return;
    }
  }

  // ---- shared motion helpers ---------------------------------------------
  // A trapezoid in three chained SEGs for wheel speeds (vl, vr): accelerate
  // over t_acc, cruise for t_cruise, decelerate over t_acc. Returns the last
  // seq used. s = total wheel travel in 0.1 mm per leg.
  void trapezoid(int16_t vl, int16_t vr, double t_acc, double t_cruise,
                 uint8_t* last_seq = nullptr) {
    const double sig = fabs((double)vl) + fabs((double)vr);
    const uint32_t s_acc = static_cast<uint32_t>(sig * t_acc * 0.5 * 10 + 0.5);
    const uint32_t s_cr = static_cast<uint32_t>(sig * t_cruise * 10 + 0.5);
    uint8_t sq = 0;
    REQUIRE(command(seg(vl, vr, s_acc, static_cast<uint16_t>(t_acc * 1000)), Port::Usb, &sq) == ST_OK);
    REQUIRE(command(seg(vl, vr, s_cr, static_cast<uint16_t>(t_cruise * 1000)), Port::Usb, &sq) == ST_OK);
    REQUIRE(command(seg(0, 0, s_acc, static_cast<uint16_t>(t_acc * 1000)), Port::Usb, &sq) == ST_OK);
    if (last_seq) *last_seq = sq;
  }
};

}  // namespace itest

#endif  // ROMI_TESTS_INTEGRATION_RIG_H
