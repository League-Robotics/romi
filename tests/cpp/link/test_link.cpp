// Link layer tests (ticket 004). Doctest filter: "link".
#include <stdio.h>

#include "doctest/doctest.h"
#include "link/link_core.h"
#include "link/support/link_fakes.h"

using namespace linktest;

namespace {

struct Rig {
  FakeHal hal;
  FakeMotion motion;
  CaptureOutput out;
  LinkCore* link;
  Rig() : link(new LinkCore(hal, motion, out)) {}
  ~Rig() { delete link; }
  void begin() { link->begin(hal.now_us); }
  void hello(Port p) { link->on_text(p, "HELLO"); }
  void tick(uint32_t us) {
    hal.now_us += us;
    link->step(hal.now_us);
  }
};

Message config(uint8_t seq, uint8_t period_ms, uint16_t wheel_accel = 3000) {
  Message m = cmd(MSG_CONFIG, seq);
  m.body.config.wheel_accel = wheel_accel;
  m.body.config.track_width = 140000;
  m.body.config.count_len = 150000;
  m.body.config.tlm_period = period_ms;
  m.body.config.timeout_margin = 50;
  return m;
}

}  // namespace

TEST_CASE("link: announcement on both ports at begin, defaults when blank") {
  Rig r;
  r.begin();
  REQUIRE(r.out.texts.size() == 2);
  CHECK(r.out.texts[0].port == Port::Usb);
  CHECK(r.out.texts[1].port == Port::Uart);
  CHECK(r.out.texts[0].line == "DEVICE:ROMI:robot:romi:00000000");
  CHECK(r.out.texts[1].line == r.out.texts[0].line);
  CHECK_FALSE(r.link->has_active_port());
  // Nothing is sent to anyone before a HELLO.
  r.tick(1000000);
  r.tick(1000000);
  CHECK(r.out.reports.empty());
}

TEST_CASE("link: HELLO answered on its own port, latest HELLO is active") {
  Rig r;
  r.begin();
  r.out.clear();
  r.hello(Port::Uart);
  REQUIRE(r.out.texts.size() == 1);
  CHECK(r.out.texts[0].port == Port::Uart);
  CHECK(r.link->has_active_port());
  CHECK(r.link->active_port() == Port::Uart);

  r.link->on_text(Port::Usb, "garbage");   // ignored
  CHECK(r.link->active_port() == Port::Uart);
  CHECK(r.out.texts.size() == 1);

  // Commands and telemetry follow the active port only.
  r.link->on_command(Port::Usb, cmd(MSG_STOP, 1));
  CHECK(r.motion.applied.empty());
  r.link->on_command(Port::Uart, cmd(MSG_STOP, 1));
  REQUIRE(r.motion.applied.size() == 1);
  r.tick(0);
  for (size_t i = 0; i < r.out.reports.size(); ++i) {
    CHECK(r.out.reports[i].port == Port::Uart);
  }

  // Switch: the seq restarts at 0, so seq 1 is a new command again.
  r.out.clear();
  r.hello(Port::Usb);
  CHECK(r.link->active_port() == Port::Usb);
  r.link->on_command(Port::Uart, cmd(MSG_STOP, 1));     // old port ignored
  CHECK(r.motion.applied.size() == 1);
  r.link->on_command(Port::Usb, cmd(MSG_STOP, 1));
  CHECK(r.motion.applied.size() == 2);
  r.tick(100000);
  CHECK(r.out.count(MSG_ACK) == 1);
  for (size_t i = 0; i < r.out.reports.size(); ++i) {
    CHECK(r.out.reports[i].port == Port::Usb);
  }
}

TEST_CASE("link: commands before any HELLO are ignored") {
  Rig r;
  r.begin();
  r.link->on_command(Port::Usb, cmd(MSG_STOP, 1));
  CHECK(r.motion.applied.empty());
  CHECK(r.out.reports.empty());
}

TEST_CASE("link: sequence handling, repeats, wrap, ACK content") {
  Rig r;
  r.begin();
  r.hello(Port::Usb);
  r.motion.status = ST_QUEUE_FULL;
  r.link->on_command(Port::Usb, cmd(MSG_SEG, 7));
  REQUIRE(r.motion.applied.size() == 1);
  const Message* ack = r.out.last(MSG_ACK);
  REQUIRE(ack);
  CHECK(ack->seq == 7);
  CHECK(ack->body.ack.status == ST_QUEUE_FULL);

  // Repeat: not re-executed, re-ACKed with the original status even if the
  // motion engine would now answer differently.
  r.motion.status = ST_OK;
  r.link->on_command(Port::Usb, cmd(MSG_SEG, 7));
  CHECK(r.motion.applied.size() == 1);
  CHECK(r.out.count(MSG_ACK) == 2);
  CHECK(r.out.last(MSG_ACK)->body.ack.status == ST_QUEUE_FULL);

  // TLM_FAST repeats the last processed seq and status.
  r.tick(0);
  const Message* f = r.out.last(MSG_TLM_FAST);
  REQUIRE(f);
  CHECK(f->body.tlm_fast.ack_seq == 7);
  CHECK(f->body.tlm_fast.ack_status == ST_QUEUE_FULL);

  // Wrap 255 -> 1.
  r.link->on_command(Port::Usb, cmd(MSG_STOP, 255));
  r.link->on_command(Port::Usb, cmd(MSG_STOP, 255));
  CHECK(r.motion.applied.size() == 2);
  r.link->on_command(Port::Usb, cmd(MSG_STOP, 1));
  CHECK(r.motion.applied.size() == 3);
  CHECK(r.out.last(MSG_ACK)->seq == 1);
}

TEST_CASE("link: JOG is not acknowledged but its seq is recorded") {
  Rig r;
  r.begin();
  r.hello(Port::Usb);
  r.link->on_command(Port::Usb, cmd(MSG_JOG, 3));
  r.link->on_command(Port::Usb, cmd(MSG_JOG, 3));
  CHECK(r.motion.applied.size() == 1);
  CHECK(r.out.count(MSG_ACK) == 0);
  r.tick(0);
  CHECK(r.out.last(MSG_TLM_FAST)->body.tlm_fast.ack_seq == 3);
}

TEST_CASE("link: unknown command type answers ST_UNKNOWN_TYPE") {
  Rig r;
  r.begin();
  r.hello(Port::Usb);
  r.link->on_command(Port::Usb, cmd(0x7E, 1));
  CHECK(r.motion.applied.empty());
  CHECK(r.out.last(MSG_ACK)->body.ack.status == ST_UNKNOWN_TYPE);
}

TEST_CASE("link: SET_LEDS goes through the Hal with mask semantics") {
  Rig r;
  r.begin();
  r.hello(Port::Usb);
  Message m = cmd(MSG_SET_LEDS, 1);
  m.body.set_leds.mask = kLedRed | kLedGreen;
  m.body.set_leds.values = kLedRed;
  r.link->on_command(Port::Usb, m);
  CHECK(r.hal.leds == kLedRed);
  m.seq = 2;
  m.body.set_leds.mask = kLedYellow;
  m.body.set_leds.values = kLedYellow;
  r.link->on_command(Port::Usb, m);
  CHECK(r.hal.leds == (kLedRed | kLedYellow));
  m.seq = 3;
  m.body.set_leds.mask = 0x80;
  r.link->on_command(Port::Usb, m);
  CHECK(r.out.last(MSG_ACK)->body.ack.status == ST_BAD_ARGUMENT);
  CHECK(r.motion.applied.empty());
}

TEST_CASE("link: SET_IDENTITY persists across a new LinkCore") {
  FakeHal hal;
  FakeMotion motion;
  CaptureOutput out;
  {
    LinkCore a(hal, motion, out);
    a.begin(0);
    a.on_text(Port::Usb, "HELLO");
    a.on_command(Port::Usb, set_identity(1, 0xDEADBEEFu, "Rover7"));
    CHECK(out.last(MSG_ACK)->body.ack.status == ST_OK);
    CHECK(motion.applied.empty());
    out.clear();
    a.on_text(Port::Usb, "HELLO");
    CHECK(out.texts[0].line == "DEVICE:ROMI:robot:Rover7:DEADBEEF");
  }
  out.clear();
  LinkCore b(hal, motion, out);
  b.begin(0);
  REQUIRE(out.texts.size() == 2);
  CHECK(out.texts[0].line == "DEVICE:ROMI:robot:Rover7:DEADBEEF");
  CHECK(out.texts[1].line == out.texts[0].line);
  CHECK(b.uid() == 0xDEADBEEFu);
}

TEST_CASE("link: SET_IDENTITY rejects bad names and keeps the old identity") {
  Rig r;
  r.begin();
  r.hello(Port::Usb);
  r.link->on_command(Port::Usb, set_identity(1, 5, "good"));
  r.link->on_command(Port::Usb, set_identity(2, 6, "bad:name"));
  CHECK(r.out.last(MSG_ACK)->body.ack.status == ST_BAD_ARGUMENT);
  Message too_long = set_identity(3, 6, "x");
  too_long.body.set_identity.name_len = kMaxName + 1;
  r.link->on_command(Port::Usb, too_long);
  CHECK(r.out.last(MSG_ACK)->body.ack.status == ST_BAD_ARGUMENT);
  CHECK(std::string(r.link->name()) == "good");
  CHECK(r.link->uid() == 5);
  // Empty name: keeps the uid, announces the default name.
  r.link->on_command(Port::Usb, set_identity(4, 0x1234, ""));
  CHECK(r.out.last(MSG_ACK)->body.ack.status == ST_OK);
  r.out.clear();
  r.hello(Port::Usb);
  CHECK(r.out.texts[0].line == "DEVICE:ROMI:robot:romi:00001234");
}

TEST_CASE("link: TLM_FAST content field by field") {
  Rig r;
  r.begin();
  r.hello(Port::Usb);
  MotionState& s = r.motion.st;
  s.enc_l = -123456; s.enc_r = 654321;
  s.vel_l = -50; s.vel_r = 75;
  s.ref_l = -60; s.ref_r = 80;
  s.yaw = -4500; s.x = 1000; s.y = -2000;
  s.seg_id = 9; s.queue = 3;
  s.flags = FLAG_CONFIGURED | FLAG_MOVING;
  s.gyro[0] = 1; s.gyro[1] = -2; s.gyro[2] = 3;
  s.accel[0] = -4; s.accel[1] = 5; s.accel[2] = 16384;
  r.link->on_command(Port::Usb, cmd(MSG_STOP, 4));
  r.hal.now_us = 123456000;
  r.link->step(r.hal.now_us);
  const Message* m = r.out.last(MSG_TLM_FAST);
  REQUIRE(m);
  const TlmFast& f = m->body.tlm_fast;
  CHECK(f.t == 123456);
  CHECK(f.ack_seq == 4);
  CHECK(f.ack_status == ST_OK);
  CHECK(f.seg_id == 9);
  CHECK(f.queue == 3);
  CHECK(f.flags == (FLAG_CONFIGURED | FLAG_MOVING));
  CHECK(f.enc_l == -123456);
  CHECK(f.enc_r == 654321);
  CHECK(f.vel_l == -50);
  CHECK(f.vel_r == 75);
  CHECK(f.ref_l == -60);
  CHECK(f.ref_r == 80);
  CHECK(f.yaw == -4500);
  CHECK(f.x == 1000);
  CHECK(f.y == -2000);
  CHECK(f.gyro[0] == 1); CHECK(f.gyro[1] == -2); CHECK(f.gyro[2] == 3);
  CHECK(f.accel[0] == -4); CHECK(f.accel[1] == 5); CHECK(f.accel[2] == 16384);
}

TEST_CASE("link: TLM_FAST period defaults to 20 ms and follows CONFIG") {
  Rig r;
  r.begin();
  r.hello(Port::Usb);
  r.tick(0);                       // first frame immediately
  CHECK(r.out.count(MSG_TLM_FAST) == 1);
  for (int i = 0; i < 100; ++i) r.tick(1000);   // 100 ms in 1 ms polls
  CHECK(r.out.count(MSG_TLM_FAST) == 1 + 5);

  r.link->on_command(Port::Usb, config(1, 50));
  size_t before = r.out.count(MSG_TLM_FAST);
  for (int i = 0; i < 200; ++i) r.tick(1000);   // 200 ms
  CHECK(r.out.count(MSG_TLM_FAST) - before == 4);

  // A rejected CONFIG does not change the period.
  r.motion.status = ST_BAD_ARGUMENT;
  r.link->on_command(Port::Usb, config(2, 10));
  r.motion.status = ST_OK;
  before = r.out.count(MSG_TLM_FAST);
  for (int i = 0; i < 100; ++i) r.tick(1000);
  CHECK(r.out.count(MSG_TLM_FAST) - before == 2);
}

TEST_CASE("link: TLM_FAST does not drift when polled irregularly") {
  Rig r;
  r.begin();
  r.hello(Port::Usb);
  r.tick(0);
  for (int i = 0; i < 50; ++i) r.tick(7000);    // 350 ms
  CHECK(r.out.count(MSG_TLM_FAST) == 1 + 17);
}

TEST_CASE("link: TLM_SLOW content and rate") {
  Rig r;
  r.begin();
  r.hello(Port::Usb);
  r.hal.battery = 7123;
  r.hal.btn = kButtonA | kButtonC;
  r.motion.st.i2c_errors = 11;
  r.link->note_crc_errors(2);
  r.link->note_crc_errors(1);
  r.link->note_rx_overruns(4);
  r.link->note_loop_overrun();
  r.hal.now_us = 5000000;
  r.link->step(r.hal.now_us);
  const Message* m = r.out.last(MSG_TLM_SLOW);
  REQUIRE(m);
  const TlmSlow& s = m->body.tlm_slow;
  CHECK(s.battery_mv == 7123);
  CHECK(s.buttons == (kButtonA | kButtonC));
  CHECK(s.crc_errors == 3);
  CHECK(s.rx_overruns == 4);
  CHECK(s.i2c_errors == 11);
  CHECK(s.loop_overruns == 1);
  CHECK(s.impact_count == 0);
  CHECK(s.skid_count == 0);
  CHECK(s.uptime_s == 5);
  for (int i = 0; i < 3000; ++i) r.tick(1000);  // 3 s
  CHECK(r.out.count(MSG_TLM_SLOW) == 4);
  CHECK(r.out.last(MSG_TLM_SLOW)->body.tlm_slow.uptime_s == 8);
}

TEST_CASE("link: low battery flag") {
  Rig r;
  r.begin();
  r.hello(Port::Usb);
  r.tick(0);   // first fast + slow frame, battery fine
  CHECK((r.out.last(MSG_TLM_FAST)->body.tlm_fast.flags & FLAG_LOW_BATTERY) == 0);
  r.hal.battery = 5500;
  r.tick(20000);   // battery is sampled at slow rate: not yet seen
  CHECK((r.out.last(MSG_TLM_FAST)->body.tlm_fast.flags & FLAG_LOW_BATTERY) == 0);
  r.tick(1000000);   // next slow frame sees 5500 mV
  r.tick(20000);
  CHECK((r.out.last(MSG_TLM_FAST)->body.tlm_fast.flags & FLAG_LOW_BATTERY) != 0);
}

TEST_CASE("link: impact latches, counts, records peak, clears once reported") {
  Rig r;
  r.begin();
  r.hello(Port::Usb);
  r.tick(0);
  CHECK((r.out.last(MSG_TLM_FAST)->body.tlm_fast.flags & FLAG_IMPACT) == 0);

  // A spike shorter than a telemetry period: seen by step(), gone before the
  // next frame, yet still reported.
  r.motion.st.accel[0] = 15000;
  r.tick(1000);
  r.motion.st.accel[0] = -20000;    // bigger, same event
  r.tick(1000);
  r.motion.st.accel[0] = 0;
  r.tick(1000);
  r.tick(20000);
  const Message* f = r.out.last(MSG_TLM_FAST);
  CHECK((f->body.tlm_fast.flags & FLAG_IMPACT) != 0);
  r.tick(20000);
  f = r.out.last(MSG_TLM_FAST);
  CHECK((f->body.tlm_fast.flags & FLAG_IMPACT) == 0);   // cleared after report

  // Second, separate event on the y axis.
  r.motion.st.accel[1] = 12000;
  r.tick(1000);
  r.motion.st.accel[1] = 0;
  r.tick(1000000);   // slow frame
  const TlmSlow& s = r.out.last(MSG_TLM_SLOW)->body.tlm_slow;
  CHECK(s.impact_count == 2);
  CHECK(s.impact_peak == 12000);   // peak of the latest event
  CHECK(s.skid_count == 0);
}

TEST_CASE("link: first impact peak is the max within the event") {
  Rig r;
  r.begin();
  r.hello(Port::Usb);
  r.motion.st.accel[0] = 15000;
  r.tick(1000);
  r.motion.st.accel[0] = -20000;
  r.tick(1000);
  r.motion.st.accel[0] = 18000;
  r.tick(1000);
  r.motion.st.accel[0] = 0;
  r.tick(1000000);
  const TlmSlow& s = r.out.last(MSG_TLM_SLOW)->body.tlm_slow;
  CHECK(s.impact_count == 1);
  CHECK(s.impact_peak == 20000);
}

TEST_CASE("link: acceleration explained by commanded motion is not an impact") {
  Rig r;
  r.begin();
  r.hello(Port::Usb);
  r.link->on_command(Port::Usb, config(1, 20, 3000));   // 3000 mm/s^2
  r.motion.st.flags |= FLAG_MOVING;
  r.motion.st.ref_l = r.motion.st.ref_r = 200;
  r.motion.st.accel[0] = 12000;     // < 9836 + 5000
  r.tick(1000);
  r.tick(20000);
  CHECK((r.out.last(MSG_TLM_FAST)->body.tlm_fast.flags & FLAG_IMPACT) == 0);
  // Same reading while at rest is unexplained.
  r.motion.st.flags &= ~FLAG_MOVING;
  r.motion.st.ref_l = r.motion.st.ref_r = 0;
  r.tick(1000);
  r.tick(20000);
  CHECK((r.out.last(MSG_TLM_FAST)->body.tlm_fast.flags & FLAG_IMPACT) != 0);
}

TEST_CASE("link: skid from gyro versus wheel-implied yaw rate") {
  Rig r;
  r.begin();
  r.hello(Port::Usb);
  r.motion.st.track_width = 140000;   // um
  // Spinning in place at +-200 mm/s: wheels say ~163.7 deg/s CCW.
  r.motion.st.vel_l = -200;
  r.motion.st.vel_r = 200;
  r.motion.st.gyro[2] = 18708;        // 163.7 deg/s: consistent
  r.tick(1000);
  r.tick(20000);
  CHECK((r.out.last(MSG_TLM_FAST)->body.tlm_fast.flags & FLAG_SKID) == 0);

  r.motion.st.gyro[2] = 0;            // wheels spin, robot does not turn
  r.tick(1000);
  r.motion.st.gyro[2] = 18708;
  r.tick(1000);
  r.tick(20000);
  CHECK((r.out.last(MSG_TLM_FAST)->body.tlm_fast.flags & FLAG_SKID) != 0);
  r.tick(20000);
  CHECK((r.out.last(MSG_TLM_FAST)->body.tlm_fast.flags & FLAG_SKID) == 0);
  r.tick(1000000);
  const TlmSlow& s = r.out.last(MSG_TLM_SLOW)->body.tlm_slow;
  CHECK(s.skid_count == 1);
  CHECK(s.skid_peak > 1600);
  CHECK(s.skid_peak < 1650);   // 163.7 deg/s in 0.1 deg/s units
  CHECK(s.impact_count == 0);
}

TEST_CASE("link: no skid detection before CONFIG or while the gyro calibrates") {
  Rig r;
  r.begin();
  r.hello(Port::Usb);
  r.motion.st.vel_l = -200;
  r.motion.st.vel_r = 200;
  r.motion.st.gyro[2] = 0;
  r.tick(1000);                       // track_width == 0
  r.motion.st.track_width = 140000;
  r.motion.st.flags |= FLAG_GYRO_CALIBRATING;
  r.tick(1000);
  r.tick(1000000);
  CHECK(r.out.last(MSG_TLM_SLOW)->body.tlm_slow.skid_count == 0);
}

TEST_CASE("link: a port with no room never blocks step and counts drops") {
  Rig r;
  r.begin();
  r.hello(Port::Usb);
  r.out.accept[0] = false;
  r.motion.events.push_back(SegDoneEvent{1, REASON_DONE, 0, 0, 0});
  for (int i = 0; i < 2000; ++i) r.tick(1000);
  CHECK(r.link->counters().loop_overruns == 0);
  CHECK(r.link->counters().tx_dropped >= 100 + 2);
  CHECK(r.motion.events.empty());     // SEG_DONE drained, not retried

  // Recovers cleanly when the port drains again.
  r.out.accept[0] = true;
  r.tick(20000);
  CHECK(r.out.count(MSG_TLM_FAST) >= 1);
}

TEST_CASE("link: a dropped TLM_FAST keeps the impact latched until it is sent") {
  Rig r;
  r.begin();
  r.hello(Port::Usb);
  r.tick(0);
  r.out.accept[0] = false;
  r.motion.st.accel[0] = 20000;
  r.tick(1000);
  r.motion.st.accel[0] = 0;
  r.tick(20000);                      // dropped
  r.out.accept[0] = true;
  r.tick(20000);
  CHECK((r.out.last(MSG_TLM_FAST)->body.tlm_fast.flags & FLAG_IMPACT) != 0);
}

TEST_CASE("link: reports carry their own seq counter, SEG_DONE sent once") {
  Rig r;
  r.begin();
  r.hello(Port::Usb);
  r.link->on_command(Port::Usb, cmd(MSG_STOP, 200));
  r.motion.events.push_back(SegDoneEvent{5, REASON_TIMEOUT, SEGFLAG_OVERSHOOT, -12, 340});
  r.tick(0);
  CHECK(r.out.count(MSG_SEG_DONE) == 1);
  const Message* d = nullptr;
  for (size_t i = 0; i < r.out.reports.size(); ++i) {
    if (r.out.reports[i].msg.type == MSG_SEG_DONE) d = &r.out.reports[i].msg;
  }
  REQUIRE(d);
  CHECK(d->body.seg_done.seg_id == 5);
  CHECK(d->body.seg_done.reason == REASON_TIMEOUT);
  CHECK(d->body.seg_done.flags == SEGFLAG_OVERSHOOT);
  CHECK(d->body.seg_done.time_diff == -12);
  CHECK(d->body.seg_done.overshoot == 340);
  for (int i = 0; i < 100; ++i) r.tick(1000);
  CHECK(r.out.count(MSG_SEG_DONE) == 1);

  // Report seqs of TLM/SEG_DONE are consecutive and independent of the
  // command seq (200); ACK echoes the command seq.
  uint8_t prev = 0;
  bool first = true;
  for (size_t i = 0; i < r.out.reports.size(); ++i) {
    const Message& m = r.out.reports[i].msg;
    if (m.type == MSG_ACK) { CHECK(m.seq == 200); continue; }
    if (!first) CHECK(m.seq == static_cast<uint8_t>(prev + 1));
    prev = m.seq;
    first = false;
  }
}

TEST_CASE("link: SEG_DONE events while no port is active are discarded") {
  Rig r;
  r.begin();
  r.motion.events.push_back(SegDoneEvent{1, REASON_DONE, 0, 0, 0});
  r.tick(1000);
  CHECK(r.motion.events.empty());
  r.hello(Port::Usb);
  r.tick(0);
  CHECK(r.out.count(MSG_SEG_DONE) == 0);
}

TEST_CASE("link: sizeof(LinkCore) is small and fixed (no heap)") {
  printf("sizeof(LinkCore) = %zu bytes (host build)\n", sizeof(LinkCore));
  CHECK(sizeof(LinkCore) <= 128);
}
