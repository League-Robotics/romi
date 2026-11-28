// Firmware-in-the-loop (spec 16 level 2): the whole firmware, stepped in
// virtual time against the simulated plant, judged by the plant's ground truth.
// UC-001 jog, UC-003 SEG straight/arc/pivot, UC-004 chain, UC-005 replace,
// every rule of 5.5, UC-007 stop, UC-008 estop, UC-022 command silence.
#include <math.h>

#include "doctest/doctest.h"
#include "integration/support/rig.h"

using namespace itest;

namespace {
const double kPi = 3.14159265358979323846;
const double kTrack = 0.141;   // m, plant wheel base

double deg(double rad) { return rad * 180.0 / kPi; }

// Telemetry reference velocities seen since frame index `from`.
double max_ref_step(const Rx& r, size_t from) {
  double worst = 0;
  bool have = false;
  int ll = 0, lr = 0;
  for (size_t i = from; i < r.frames.size(); ++i) {
    if (r.frames[i].type != MSG_TLM_FAST) continue;
    const TlmFast& f = r.frames[i].body.tlm_fast;
    if (have) {
      worst = fmax(worst, fmax(fabs(f.ref_l - ll), fabs(f.ref_r - lr)));
    }
    ll = f.ref_l;
    lr = f.ref_r;
    have = true;
  }
  return worst;
}
}  // namespace

// ---- refusal ------------------------------------------------------------------

TEST_CASE("integration: motion is refused before CONFIG, STOP and SET_POSE are not") {
  Rig r;
  r.hello(Port::Usb);
  r.run(0.1);
  CHECK(r.command(seg(100, 100, 1000, 500)) == ST_NOT_CONFIGURED);
  CHECK(r.command(jog(100, 100, 500)) == -1);   // JOG is never ACKed
  r.run(0.1);
  CHECK(r.fast().ref_l == 0);                   // ... and it did nothing
  CHECK(r.command(cmd(MSG_STOP)) == ST_OK);
  Message sp = cmd(MSG_SET_POSE);
  sp.body.set_pose.x = 1234;
  sp.body.set_pose.yaw = 9000;
  CHECK(r.command(sp) == ST_OK);
  r.run(0.1);
  CHECK(r.fast().x == 1234);
  CHECK(r.fast().yaw == 9000);
  CHECK((r.fast().flags & FLAG_CONFIGURED) == 0);
  CHECK(r.command(config()) == ST_OK);
  CHECK(r.command(cmd(MSG_SET_LEDS)) == ST_OK);
}

// ---- UC-001 jog ------------------------------------------------------------------

TEST_CASE("integration: UC-001 jog reaches velocity, holds, and expires to zero") {
  Rig r;
  r.configure();
  const double x0 = r.robot.truth().x;
  r.command(jog(300, 300, 1500));
  r.run(0.6);
  CHECK((r.fast().flags & FLAG_JOG_ACTIVE) != 0);
  CHECK(r.fast().ref_l == 300);
  CHECK(fabs(r.robot.truth().vl - 0.300) < 0.02);
  CHECK(fabs(r.robot.truth().vr - 0.300) < 0.02);
  CHECK(fabs(r.fast().vel_l - 300) < 20);
  r.run(2.5);   // 1.5 s jog, then the ramp to zero
  CHECK(fabs(r.robot.truth().vl) < 0.005);
  CHECK((r.fast().flags & FLAG_JOG_ACTIVE) == 0);
  CHECK(r.fast().ref_l == 0);
  // Ground-truth distance: ~ramp 45 mm + cruise 1.2 s * 300 + ramp-down 45.
  const double d = r.robot.truth().x - x0;
  CHECK(d > 0.40);
  CHECK(d < 0.55);
  std::vector<SegDone> sd = r.seg_dones();
  REQUIRE(sd.size() == 1);
  CHECK(sd[0].reason == REASON_EXPIRED);
}

TEST_CASE("integration: UC-022 command silence ramps to zero, keep-alives hold") {
  Rig r;
  r.configure();
  // A jog with a short expiry, refreshed every 200 ms: the robot keeps going.
  for (int i = 0; i < 8; ++i) {
    r.command(jog(250, 250, 400));
    r.run(0.2);
  }
  CHECK(fabs(r.robot.truth().vl - 0.25) < 0.02);
  CHECK(r.fast().ref_l == 250);
  // Then the host goes silent: within expiry + ramp the robot is stopped.
  r.run(0.4 + 0.3 + 0.2);
  CHECK(fabs(r.robot.truth().vl) < 0.01);
  CHECK(r.fast().ref_l == 0);
  CHECK(r.fast().queue == 0);
}

// ---- UC-003 / UC-004: segments --------------------------------------------------

TEST_CASE("integration: UC-003 straight SEGs land on the commanded distance") {
  Rig r;
  r.configure();
  const size_t from = r.usb().frames.size();
  uint8_t last = 0;
  r.trapezoid(300, 300, 0.5, 1.0, &last);   // 75 + 300 + 75 mm per wheel
  r.settle();
  const romi_sim::Truth t = r.robot.truth();
  CHECK(fabs(t.x - 0.450) < 0.005);
  CHECK(fabs(t.y) < 0.005);
  CHECK(fabs(deg(t.yaw)) < 1.0);
  // Firmware's own pose agrees with the truth (0.1 mm units).
  CHECK(fabs(r.fast().x / 10000.0 - t.x) < 0.005);
  CHECK(fabs(r.fast().y / 10000.0 - t.y) < 0.005);
  // Three SEG_DONE, all "done", ids are the seqs.
  std::vector<SegDone> sd = r.seg_dones();
  REQUIRE(sd.size() == 3);
  for (size_t i = 0; i < 3; ++i) {
    CHECK(sd[i].reason == REASON_DONE);
    CHECK(sd[i].seg_id == static_cast<uint8_t>(last - 2 + i));
    CHECK(abs(sd[i].time_diff) <= 20);
    CHECK(sd[i].overshoot == 0);
    CHECK(sd[i].flags == 0);
  }
  // UC-004: the three legs chain without a velocity step.
  CHECK(max_ref_step(r.usb(), from) <= 20);
  CHECK(r.fast().queue == 0);
  CHECK(r.fast().seg_id == 0);
}

TEST_CASE("integration: UC-003 arc SEGs land on the commanded heading and path") {
  Rig r;
  r.configure();
  r.trapezoid(200, 300, 0.5, 1.0);   // left 300 mm, right 450 mm
  r.settle();
  const romi_sim::Truth t = r.robot.truth();
  const double dth = (0.450 - 0.300) / kTrack;   // rad, CCW (right wheel faster)
  CHECK(fabs(t.yaw - dth) < 2.0 * kPi / 180.0);
  // Centre-line arc: chord from the closed form.
  const double dc = (0.450 + 0.300) / 2;
  const double rad = dc / dth;
  const double ex = rad * sin(dth), ey = rad * (1 - cos(dth));
  CHECK(fabs(t.x - ex) < 0.012);
  CHECK(fabs(t.y - ey) < 0.012);
  CHECK(fabs(r.fast().yaw / 100.0 - deg(t.yaw)) < 2.0);
}

TEST_CASE("integration: UC-003 pivot SEGs turn by the commanded heading") {
  Rig r;
  r.configure();
  // 90 degrees left in place: each wheel travels kTrack*(pi/2)/2 = 110.8 mm.
  const double per_wheel = kTrack * (kPi / 2) / 2;
  const double acc = 0.5 * 150 * 0.5 * 1e-3;   // m per wheel in each ramp
  const double cruise_mm = (per_wheel - 2 * acc) * 1000;
  REQUIRE(cruise_mm > 0);
  const uint32_t s_acc = 750;   // 75 mm total, both wheels
  const uint32_t s_cr = static_cast<uint32_t>(2 * cruise_mm * 10 + 0.5);
  REQUIRE(r.command(seg(-150, 150, s_acc, 500)) == ST_OK);
  REQUIRE(r.command(seg(-150, 150, s_cr, static_cast<uint16_t>(cruise_mm / 150 * 1000))) == ST_OK);
  REQUIRE(r.command(seg(0, 0, s_acc, 500)) == ST_OK);
  r.settle();
  const romi_sim::Truth t = r.robot.truth();
  CHECK(fabs(deg(t.yaw) - 90.0) < 2.0);
  CHECK(fabs(t.x) < 0.01);
  CHECK(fabs(t.y) < 0.01);
  CHECK(fabs(r.fast().yaw / 100.0 - 90.0) < 2.0);
}

TEST_CASE("integration: UC-005 a replacing SEG ends the one in progress") {
  Rig r;
  r.configure();
  uint8_t acc = 0, first = 0, second = 0;
  REQUIRE(r.command(seg(300, 300, 3000, 1000), Port::Usb, &acc) == ST_OK);   // 0 -> 300
  REQUIRE(r.command(seg(300, 300, 30000, 5000), Port::Usb, &first) == ST_OK);   // long cruise
  r.run(1.6);
  CHECK(r.fast().seg_id == first);
  CHECK(fabs(r.robot.truth().vl - 0.3) < 0.02);
  // 300 -> 0 over 150 mm (0.5 s, within the limit), replacing the cruise.
  REQUIRE(r.command(seg(0, 0, 1500, 500, true), Port::Usb, &second) == ST_OK);
  CHECK(r.fast().queue <= 1);
  r.settle();
  SegDone d;
  REQUIRE(r.find_done(acc, &d));
  CHECK(d.reason == REASON_DONE);
  REQUIRE(r.find_done(first, &d));
  CHECK(d.reason == REASON_REPLACED);
  REQUIRE(r.find_done(second, &d));
  CHECK(d.reason == REASON_DONE);
  CHECK(fabs(r.robot.truth().vl) < 0.01);
  CHECK(r.fast().queue == 0);
}

// ---- 5.5 edge rules through the full stack -------------------------------------

TEST_CASE("integration: 5.5(1) acceleration-limited SEG keeps its distance") {
  Rig r;
  r.configure(1000);
  const double x0 = r.robot.truth().x;
  uint8_t id = 0;
  // 0 -> 600 in 0.48 s needs 1250 mm/s^2, the limit is 1000: it takes 0.6 s.
  REQUIRE(r.command(seg(600, 600, 2880, 480), Port::Usb, &id) == ST_OK);
  bool saw_flag = false;
  for (int i = 0; i < 80 && !saw_flag; ++i) {
    r.run(0.01);
    saw_flag = (r.fast().flags & FLAG_ACCEL_LIMITED) != 0;
  }
  CHECK(saw_flag);
  r.run(1.0);
  SegDone d;
  REQUIRE(r.find_done(id, &d));
  CHECK(d.reason == REASON_DONE);
  CHECK((d.flags & SEGFLAG_ACCEL_LIMITED) != 0);
  // The velocity actually reached is carried on: the robot is still moving
  // (empty queue at non-zero velocity: rule 5.5(5) ramps it down by itself).
  r.settle();
  CHECK(fabs(r.robot.truth().vl) < 0.005);
  CHECK(r.robot.truth().x - x0 > 0.28);   // 288 mm commanded, plus the brake distance
}

TEST_CASE("integration: 5.5(2) braking to zero overshoots and says so") {
  Rig r;
  r.configure(1000);
  uint8_t a = 0, b = 0;
  REQUIRE(r.command(seg(300, 300, 3000, 1000), Port::Usb, &a) == ST_OK);   // 150 mm/wheel
  // Brake from 300 to 0 within 10 mm of travel: impossible at 1000 mm/s^2
  // (it takes 0.3 s and ~45 mm per wheel; the advisory time says so).
  REQUIRE(r.command(seg(0, 0, 100, 300), Port::Usb, &b) == ST_OK);
  r.settle();
  SegDone d;
  REQUIRE(r.find_done(b, &d));
  CHECK((d.flags & SEGFLAG_OVERSHOOT) != 0);
  // 0.1 mm, summed over both wheels like s: braking 300 -> 0 at 1000 mm/s^2
  // takes 90 mm of summed travel, 10 mm were commanded: 80 mm = 800.
  CHECK(d.overshoot > 700);
  CHECK(d.overshoot < 900);
  CHECK(r.robot.truth().x > 0.15 + 0.005);
}

TEST_CASE("integration: 5.5(3) rest-to-rest and 5.5(4) reversal are rejected") {
  Rig r;
  r.configure();
  CHECK(r.command(seg(0, 0, 1000, 500)) == ST_REST_TO_REST);
  REQUIRE(r.command(seg(200, 200, 2000, 1000)) == ST_OK);
  CHECK(r.command(seg(-100, 200, 1000, 500)) == ST_REVERSAL);
  CHECK(r.command(seg(200, -100, 1000, 500)) == ST_REVERSAL);
  CHECK(r.fast().queue == 1);   // neither was queued
}

TEST_CASE("integration: 5.5(5) an empty queue at speed ramps to zero by itself") {
  Rig r;
  r.configure();
  uint8_t id = 0;
  REQUIRE(r.command(seg(300, 300, 1500, 500), Port::Usb, &id) == ST_OK);   // 0 -> 300
  r.run(0.7);
  r.settle();
  SegDone d;
  REQUIRE(r.find_done(id, &d));
  CHECK(d.reason == REASON_DONE);
  CHECK(fabs(r.robot.truth().vl) < 0.005);
  CHECK(r.fast().ref_l == 0);
  // The inserted ramp is not a segment: exactly one SEG_DONE for the one SEG.
  CHECK(r.seg_dones().size() == 1);
}

TEST_CASE("integration: 5.5(6) a full queue rejects, a new seq is accepted later") {
  Rig r;
  r.configure();
  int ok = 0, full = 0;
  for (int i = 0; i < 6; ++i) {
    const int st = r.command(seg(100, 100, 2000, 2000));
    ok += st == ST_OK;
    full += st == ST_QUEUE_FULL;
  }
  CHECK(ok == 4);
  CHECK(full == 2);
  CHECK(r.fast().queue == 4);
  r.command(cmd(MSG_STOP));
  r.settle();
  CHECK(r.command(seg(100, 100, 2000, 2000)) == ST_OK);
}

// ---- UC-007 stop, UC-008 estop ---------------------------------------------------

TEST_CASE("integration: UC-007 STOP ramps to zero and clears the queue") {
  Rig r;
  r.configure();
  uint8_t a = 0;
  REQUIRE(r.command(seg(300, 300, 3000, 1000)) == ST_OK);                  // 0 -> 300
  REQUIRE(r.command(seg(300, 300, 30000, 5000), Port::Usb, &a) == ST_OK);   // cruise
  REQUIRE(r.command(seg(300, 300, 30000, 5000)) == ST_OK);
  r.run(1.6);
  REQUIRE(fabs(r.robot.truth().vl - 0.3) < 0.03);
  CHECK(r.command(cmd(MSG_STOP)) == ST_OK);
  r.run(0.1);
  CHECK(r.fast().queue == 0);
  CHECK(r.robot.truth().vl > 0.02);   // still ramping down, not an instant stop
  r.run(1.0);
  CHECK(fabs(r.robot.truth().vl) < 0.005);
  SegDone d;
  REQUIRE(r.find_done(a, &d));
  CHECK(d.reason == REASON_STOPPED);
  CHECK((r.fast().flags & FLAG_ESTOP_LATCHED) == 0);
  CHECK(r.command(seg(100, 100, 500, 300)) == ST_OK);   // still accepts motion
}

TEST_CASE("integration: UC-008 ESTOP cuts the motors, latches, and clears on request") {
  Rig r;
  r.configure();
  uint8_t a = 0;
  REQUIRE(r.command(seg(300, 300, 3000, 1000)) == ST_OK);                  // 0 -> 300
  REQUIRE(r.command(seg(300, 300, 30000, 5000), Port::Usb, &a) == ST_OK);   // cruise
  r.run(1.6);
  REQUIRE(fabs(r.robot.truth().vl - 0.3) < 0.03);
  CHECK(r.command(cmd(MSG_ESTOP)) == ST_OK);
  CHECK(r.robot.duty_left() == 0);
  CHECK(r.robot.duty_right() == 0);
  r.run(0.5);
  CHECK((r.fast().flags & FLAG_ESTOP_LATCHED) != 0);
  CHECK(r.fast().queue == 0);
  CHECK(fabs(r.robot.truth().vl) < 0.02);
  SegDone d;
  REQUIRE(r.find_done(a, &d));
  CHECK(d.reason == REASON_ESTOP);
  // Latched: motion refused, STOP/CONFIG/SET_POSE accepted.
  CHECK(r.command(seg(100, 100, 500, 300)) == ST_ESTOPPED);
  CHECK(r.command(jog(100, 100, 300)) == -1);
  r.run(0.3);
  CHECK(r.fast().ref_l == 0);
  CHECK(r.command(cmd(MSG_STOP)) == ST_OK);
  // Clear: motion works again.
  CHECK(r.command(cmd(MSG_ESTOP_CLEAR)) == ST_OK);
  r.run(0.1);
  CHECK((r.fast().flags & FLAG_ESTOP_LATCHED) == 0);
  CHECK(r.command(seg(200, 200, 1000, 500)) == ST_OK);
  r.run(0.5);
  CHECK(r.robot.truth().vl > 0.05);
}

// ---- telemetry vs ground truth -------------------------------------------------

TEST_CASE("integration: telemetry content matches ground truth") {
  Rig r;
  r.configure();
  // Stationary: IMU scales. Accel z is +1 g in raw counts, gyro z is the bias.
  const TlmFast& f0 = r.fast();
  CHECK(abs(f0.accel[2] - 16393) < 600);   // 1 g / 0.061 mg
  CHECK(abs(f0.accel[0]) < 600);
  CHECK(abs(f0.accel[1]) < 600);
  const double bias_counts = 0.4 / 0.00875;   // plant gyro z bias, dps / (dps/LSB)
  CHECK(fabs(f0.gyro[2] - bias_counts) < 50);

  // A left turn drives the gyro z positive, in the right scale.
  r.command(jog(-100, 100, 1500));
  r.run(0.8);
  const double w_true = r.robot.truth().vr - r.robot.truth().vl;   // m/s
  const double yaw_rate_dps = deg(w_true / kTrack);
  const TlmFast& f1 = r.fast();
  CHECK(f1.gyro[2] > 0);
  CHECK(fabs(f1.gyro[2] * 0.00875 - 0.4 - yaw_rate_dps) < 0.1 * yaw_rate_dps);

  // Encoders and yaw once everything has stopped.
  r.run(3.0);
  r.settle();
  int32_t el = 0, er = 0;
  r.robot.read_encoders(&el, &er);
  CHECK(r.fast().enc_l == el);
  CHECK(r.fast().enc_r == er);
  CHECK(r.fast().enc_l < 0);   // left wheel went backwards
  CHECK(r.fast().enc_r > 0);
  CHECK(fabs(r.fast().yaw / 100.0 - deg(r.robot.truth().yaw)) < 1.5);
  // t is ms since boot.
  CHECK(fabs(r.fast().t - r.robot.now_us() / 1000.0) < 60);
  // TLM_SLOW: sane battery, no faults.
  r.run(1.2);
  const TlmSlow& s = r.slow();
  CHECK(s.battery_mv == 7500);
  CHECK(s.crc_errors == 0);
  CHECK(s.rx_overruns == 0);
  CHECK(s.loop_overruns == 0);
  CHECK(s.i2c_errors == 0);
  CHECK(s.impact_count == 0);
  CHECK(s.skid_count == 0);
  CHECK(s.uptime_s >= 4);
}

// ---- impact and skid ----------------------------------------------------------

namespace {
size_t flagged_frames(const Rx& r, size_t from, uint16_t flag) {
  size_t n = 0;
  for (size_t i = from; i < r.frames.size(); ++i)
    if (r.frames[i].type == MSG_TLM_FAST && (r.frames[i].body.tlm_fast.flags & flag)) ++n;
  return n;
}
}  // namespace

TEST_CASE("integration: an impact is detected and reported once") {
  Rig r;
  r.configure();
  r.run(0.5);
  const size_t from = r.usb().frames.size();
  r.robot.plant().push(0.0, 0.4, 0.0, 0.02);   // sideways shove, 20 m/s^2
  r.run(1.5);
  CHECK(flagged_frames(r.usb(), from, FLAG_IMPACT) == 1);
  CHECK(flagged_frames(r.usb(), from, FLAG_SKID) == 0);
  r.run(1.0);
  const TlmSlow& s = r.slow();
  CHECK(s.impact_count == 1);
  CHECK(s.impact_peak > 9836);
  // A second, separate shove counts again.
  r.robot.plant().push(0.4, 0.0, 0.0, 0.02);
  r.run(1.5);
  CHECK(r.slow().impact_count == 2);
}

TEST_CASE("integration: ordinary driving is not an impact") {
  Rig r;
  r.configure();
  r.trapezoid(300, 300, 0.4, 1.0);
  r.settle();
  CHECK(r.slow().impact_count == 0);
  CHECK(r.slow().skid_count == 0);
}

TEST_CASE("integration: a slipping wheel is detected as a skid, once") {
  Rig r;
  r.configure();
  r.command(jog(250, 250, 3000));
  r.run(0.8);
  const size_t from = r.usb().frames.size();
  r.robot.plant().set_slip(0.0, 1.0);   // left wheel spins, the robot does not follow
  r.run(0.6);
  r.robot.plant().set_slip(1.0, 1.0);
  r.command(cmd(MSG_STOP));
  r.settle();
  CHECK(flagged_frames(r.usb(), from, FLAG_SKID) == 1);
  r.run(1.2);
  CHECK(r.slow().skid_count == 1);
  CHECK(r.slow().skid_peak > 0);
}
