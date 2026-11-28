// MotionCore in virtual time against the in-test plant: spec 5.2 and every
// rule of 5.5, JOG, STOP/ESTOP, refusal, SEG timeout, UC-022.
#include <math.h>

#include "doctest/doctest.h"
#include "motion/support/plant.h"

using namespace romi_fw;
using namespace motiontest;

namespace {
// Reach a steady 300/300 with a JOG, then return with an idle queue.
void cruise(Rig& r, int16_t v = 300) {
  REQUIRE(r.send(make_jog(1, v, v, 5000)) == ST_OK);
  r.run(1.2f);
  REQUIRE(r.st().ref_l == v);
  r.drain();
  r.events.clear();
}
}  // namespace

TEST_CASE("motion: refuses motion before CONFIG, accepts STOP/SET_POSE") {
  Rig r;
  CHECK(r.send(make_jog(1, 100, 100, 500)) == ST_NOT_CONFIGURED);
  CHECK(r.send(make_seg(2, 100, 100, 1000, 500)) == ST_NOT_CONFIGURED);
  CHECK(r.send(make_cmd(MSG_STOP)) == ST_OK);
  Message sp = make_cmd(MSG_SET_POSE);
  sp.body.set_pose.x = 123;
  sp.body.set_pose.y = -45;
  sp.body.set_pose.yaw = 9000;
  CHECK(r.send(sp) == ST_OK);
  CHECK(r.st().x == 123);
  CHECK(r.st().yaw == 9000);
  CHECK((r.st().flags & FLAG_CONFIGURED) == 0);
  CHECK(r.send(make_cmd(MSG_SET_LEDS)) == ST_UNKNOWN_TYPE);
  r.run(0.2f);
  CHECK(r.last_out.duty_l == 0);
  CHECK(r.send(make_config()) == ST_OK);
  CHECK((r.st().flags & FLAG_CONFIGURED) != 0);
  CHECK(r.st().track_width == 150000u);
}

TEST_CASE("motion: BAD_ARGUMENT cases") {
  Rig r;
  CHECK(r.send(make_config(0)) == ST_BAD_ARGUMENT);
  CHECK(r.send(make_config(1000, 0)) == ST_BAD_ARGUMENT);
  CHECK(r.send(make_config(1000, 150000, 0)) == ST_BAD_ARGUMENT);
  CHECK(r.send(make_config(1000, 150000, 152700, 0)) == ST_BAD_ARGUMENT);
  CHECK((r.st().flags & FLAG_CONFIGURED) == 0);   // a bad CONFIG does not configure
  r.configure();
  CHECK(r.send(make_jog(1, 100, 100, 0)) == ST_BAD_ARGUMENT);
  CHECK(r.send(make_seg(2, 100, 100, 0, 500)) == ST_BAD_ARGUMENT);
}

TEST_CASE("motion: 5.2 single SEG from non-zero start lands within 0.5 mm") {
  Rig r;
  r.configure();
  cruise(r);
  // The jog's reference path: 0.3 s ramp (45 mm/wheel) then cruise to 1.2 s.
  const float jog_path = 2 * (45.f + 300.f * 0.9f);
  // 300/300 -> 0, 150 mm: T = 2*150/600 = 0.5 s, decel 600 (not limited).
  REQUIRE(r.send(make_seg(10, 0, 0, 1500, 500, true)) == ST_OK);
  r.run(0.45f);
  CHECK(r.events.size() == 1);   // the REPLACED jog
  r.run(2.5f);
  SegDoneEvent e;
  REQUIRE(r.find_event(10, &e));
  CHECK(e.reason == REASON_DONE);
  CHECK(e.flags == 0);
  CHECK(abs(e.time_diff) <= 1);
  CHECK(e.overshoot == 0);
  CHECK(fabsf(r.sum_travel() - (jog_path + 150.f)) <= 0.5f);
  CHECK(fabsf(r.plant.vel(0)) < 1.f);
  CHECK(r.last_out.duty_l == 0);
}

TEST_CASE("motion: 5.2 chained SEGs join without a velocity step") {
  Rig r;
  r.configure();
  REQUIRE(r.send(make_seg(1, 300, 300, 1200, 400)) == ST_OK);    // accelerate
  REQUIRE(r.send(make_seg(2, 300, 300, 3000, 500)) == ST_OK);    // cruise 150 mm
  REQUIRE(r.send(make_seg(3, 0, 0, 1200, 400)) == ST_OK);        // decelerate
  CHECK(r.st().queue == 3);
  int prev = r.st().ref_l;
  int max_step = 0;
  for (int i = 0; i < 1600; ++i) {
    r.run(0.001f);
    const int cur = r.st().ref_l;
    if (abs(cur - prev) > max_step) max_step = abs(cur - prev);
    prev = cur;
  }
  // 750 mm/s^2 over 10 ms is 7.5 mm/s per cycle; a step would be far larger.
  CHECK(max_step <= 8);
  CHECK(r.events.size() == 3);
  for (size_t i = 0; i < r.events.size(); ++i) {
    CHECK(r.events[i].reason == REASON_DONE);
    CHECK(r.events[i].seg_id == i + 1);
    CHECK(abs(r.events[i].time_diff) <= 1);
  }
  // 60 + 150 + 60 mm per wheel.
  CHECK(fabsf(r.sum_travel() - 540.f) <= 0.5f);
  CHECK(r.st().queue == 0);
}

TEST_CASE("motion: 5.5(1) accel limit keeps distance, flags, carries velocity") {
  Rig r;
  r.configure();
  // 50 mm total, needs 3200 mm/s^2: limited to 1000, reaches ~223.6 mm/s.
  REQUIRE(r.send(make_seg(1, 400, 400, 500, 200)) == ST_OK);
  REQUIRE(r.send(make_seg(2, 400, 400, 50000, 0)) == ST_OK);   // keeps going
  r.run(0.1f);
  CHECK((r.st().flags & FLAG_ACCEL_LIMITED) != 0);
  r.run(0.13f);                      // just past the first segment's end
  SegDoneEvent e;
  r.drain();
  REQUIRE(r.find_event(1, &e));
  CHECK(e.reason == REASON_DONE);
  CHECK((e.flags & SEGFLAG_ACCEL_LIMITED) != 0);
  CHECK((e.flags & SEGFLAG_OVERSHOOT) == 0);
  CHECK(e.time_diff >= 20);            // took ~224 ms against 200 advised
  CHECK(e.time_diff <= 28);
  CHECK(r.st().seg_id == 2);
  // The carried velocity is the reached one (~224), not the commanded 400,
  // and the next segment continues smoothly from it.
  CHECK(r.st().ref_l >= 215);
  CHECK(r.st().ref_l <= 245);
  // Distance kept: both wheels covered 50 mm at the end of segment 1.
  CHECK(fabsf(r.plant.travel(0) + r.plant.travel(1) - 50.f) < 8.f);   // lag of the motors
}

TEST_CASE("motion: 5.5(2) zero end velocity overshoots and reports it") {
  Rig r;
  r.configure();
  cruise(r);
  const float jog_path = 2 * (45.f + 300.f * 0.9f);
  REQUIRE(r.send(make_seg(5, 0, 0, 500, 250, true)) == ST_OK);   // 50 mm: can't stop
  r.run(3.0f);
  SegDoneEvent e;
  REQUIRE(r.find_event(5, &e));
  CHECK(e.reason == REASON_DONE);
  CHECK((e.flags & SEGFLAG_OVERSHOOT) != 0);
  CHECK((e.flags & SEGFLAG_ACCEL_LIMITED) != 0);
  CHECK(abs((int)e.overshoot - 400) <= 3);   // 90 mm stop - 50 mm commanded
  CHECK(fabsf(r.sum_travel() - (jog_path + 90.f)) <= 0.6f);
  CHECK(r.st().ref_l == 0);
}

TEST_CASE("motion: 5.5(3) rest to rest is rejected") {
  Rig r;
  r.configure();
  CHECK(r.send(make_seg(1, 0, 0, 1000, 500)) == ST_REST_TO_REST);
  CHECK(r.send(make_seg(2, 0, 0, 1000, 500, true)) == ST_REST_TO_REST);
  CHECK(r.st().queue == 0);
  // Chained after a segment that ends at rest is also rest to rest.
  REQUIRE(r.send(make_seg(3, 300, 300, 1200, 400)) == ST_OK);
  REQUIRE(r.send(make_seg(4, 0, 0, 1200, 400)) == ST_OK);
  CHECK(r.send(make_seg(5, 0, 0, 1000, 500)) == ST_REST_TO_REST);
  CHECK(r.st().queue == 2);
}

TEST_CASE("motion: 5.5(4) per-wheel reversal is rejected") {
  Rig r;
  r.configure();
  cruise(r);
  CHECK(r.send(make_seg(2, -100, 100, 1000, 500, true)) == ST_REVERSAL);
  CHECK(r.send(make_seg(3, 300, -100, 1000, 500, true)) == ST_REVERSAL);
  CHECK(r.st().ref_l == 300);   // rejected command left motion untouched
  // Chained: after a segment ending at +300/+300, a pivot is a reversal.
  REQUIRE(r.send(make_seg(4, 300, 300, 3000, 500, true)) == ST_OK);
  CHECK(r.send(make_seg(5, -100, 100, 1000, 500)) == ST_REVERSAL);
  // Via an intermediate segment that stops the wheels, it is legal.
  REQUIRE(r.send(make_seg(6, 0, 0, 1200, 400)) == ST_OK);
  CHECK(r.send(make_seg(7, -100, 100, 1000, 500)) == ST_OK);
}

TEST_CASE("motion: 5.5(5) empty queue at speed inserts a ramp to zero") {
  Rig r;
  r.configure();
  REQUIRE(r.send(make_seg(1, 300, 300, 1200, 400)) == ST_OK);
  r.run(0.45f);
  r.drain();
  CHECK(r.events.size() == 1);        // done; nothing else queued
  CHECK(r.st().queue == 0);
  CHECK(r.st().ref_l > 0);            // a ramp to zero is running, 300 -> 0
  CHECK(r.st().ref_l < 300);
  CHECK((r.st().flags & FLAG_MOVING) != 0);
  r.run(0.5f);
  CHECK(r.st().ref_l == 0);
  r.run(1.0f);
  CHECK(fabsf(r.plant.vel(0)) < 1.f);
  CHECK((r.st().flags & FLAG_MOVING) == 0);
  CHECK(r.events.size() == 1);        // the inserted ramp is not a segment
}

TEST_CASE("motion: 5.5(6) full queue is rejected, replace still works") {
  Rig r;
  r.configure();
  REQUIRE(r.send(make_seg(1, 100, 100, 100000, 0)) == ST_OK);
  for (uint8_t i = 2; i <= 4; ++i)
    REQUIRE(r.send(make_seg(i, 100, 100, 1000, 0)) == ST_OK);
  CHECK(r.st().queue == 4);
  CHECK(r.send(make_seg(5, 100, 100, 1000, 0)) == ST_QUEUE_FULL);
  CHECK(r.st().queue == 4);
  CHECK(r.send(make_seg(6, 100, 100, 1000, 0, true)) == ST_OK);
  CHECK(r.st().queue == 1);
}

TEST_CASE("motion: JOG replaces the queue and scales wheels to arrive together") {
  Rig r;
  r.configure();
  REQUIRE(r.send(make_seg(1, 200, 200, 100000, 0)) == ST_OK);
  REQUIRE(r.send(make_seg(2, 200, 200, 1000, 0)) == ST_OK);
  r.run(0.2f);
  REQUIRE(r.send(make_jog(3, 300, 100, 2000)) == ST_OK);
  CHECK(r.st().queue == 1);
  CHECK(r.st().seg_id == 3);
  CHECK((r.st().flags & FLAG_JOG_ACTIVE) != 0);
  r.drain();
  REQUIRE(r.events.size() == 1);
  CHECK(r.events[0].seg_id == 1);
  CHECK(r.events[0].reason == REASON_REPLACED);
  // From (~?,~?) the wheels reach 300/100 at the same instant: the later of
  // the two ramps sets the duration, so the ratio holds throughout.
  r.run(1.0f);
  CHECK(r.st().ref_l == 300);
  CHECK(r.st().ref_r == 100);
  // A fresh jog from rest shows the scaling: Dl=300 -> 0.3 s at 1000 mm/s^2.
  Rig q;
  q.configure();
  REQUIRE(q.send(make_jog(1, 300, 100, 2000)) == ST_OK);
  q.run(0.15f);
  CHECK(abs(q.st().ref_l - 150) <= 2);
  CHECK(abs(q.st().ref_r - 50) <= 2);
  q.run(0.16f);
  CHECK(q.st().ref_l == 300);
  CHECK(q.st().ref_r == 100);
}

TEST_CASE("motion: JOG expires after time and ramps to zero") {
  Rig r;
  r.configure();
  REQUIRE(r.send(make_jog(7, 300, 300, 800)) == ST_OK);
  r.run(0.75f);
  CHECK(r.st().ref_l == 300);
  CHECK((r.st().flags & FLAG_JOG_ACTIVE) != 0);
  r.run(0.1f);
  r.drain();
  REQUIRE(r.events.size() == 1);
  CHECK(r.events[0].seg_id == 7);
  CHECK(r.events[0].reason == REASON_EXPIRED);
  CHECK((r.st().flags & FLAG_JOG_ACTIVE) == 0);
  CHECK(r.st().ref_l < 300);
  r.run(1.0f);
  CHECK(r.st().ref_l == 0);
  CHECK(fabsf(r.plant.vel(0)) < 3.f);
}

TEST_CASE("motion: UC-022 stops when commands stop (jog lapses, queue runs dry)") {
  {
    Rig r;
    r.configure();
    // A client that keeps refreshing the jog, then goes quiet.
    for (int i = 0; i < 10; ++i) {
      REQUIRE(r.send(make_jog((uint8_t)(i + 1), 250, 250, 300)) == ST_OK);
      r.run(0.2f);
    }
    CHECK(r.st().ref_l == 250);       // refreshes kept it alive
    r.run(3.0f);                      // silence
    CHECK(r.st().ref_l == 0);
    CHECK(fabsf(r.plant.vel(0)) < 1.f);
    CHECK((r.st().flags & FLAG_MOVING) == 0);
  }
  {
    Rig r;
    r.configure();
    REQUIRE(r.send(make_seg(1, 250, 250, 2000, 0)) == ST_OK);
    r.run(5.0f);                      // queue runs dry
    CHECK(r.st().ref_l == 0);
    CHECK(fabsf(r.plant.vel(0)) < 1.f);
    CHECK(r.st().queue == 0);
  }
}

TEST_CASE("motion: SEG timeout (advisory + margin) ends with reason timeout") {
  Rig r;
  r.configure();
  // Needs 0.4 s but advises 100 ms; margin 25% -> timeout at 125 ms.
  REQUIRE(r.send(make_seg(3, 300, 300, 1200, 100)) == ST_OK);
  r.run(0.13f);
  SegDoneEvent e;
  r.drain();
  REQUIRE(r.find_event(3, &e));
  CHECK(e.reason == REASON_TIMEOUT);
  CHECK(abs(e.time_diff - 25) <= 1);
  // Velocity reached so far (~94) is carried into an inserted ramp to zero.
  CHECK(r.st().ref_l > 80);
  CHECK(r.st().ref_l < 100);
  r.run(1.0f);
  CHECK(r.st().ref_l == 0);
}

TEST_CASE("motion: STOP ramps to zero at the limit and clears the queue") {
  Rig r;
  r.configure();
  REQUIRE(r.send(make_seg(1, 300, 300, 1200, 0)) == ST_OK);
  REQUIRE(r.send(make_seg(2, 300, 300, 100000, 0)) == ST_OK);
  REQUIRE(r.send(make_seg(3, 300, 300, 10000, 0)) == ST_OK);
  r.run(1.5f);
  r.drain();
  r.events.clear();
  REQUIRE(r.st().ref_l == 300);
  CHECK(r.send(make_cmd(MSG_STOP, 9)) == ST_OK);
  CHECK(r.st().queue == 0);
  r.drain();
  REQUIRE(r.events.size() == 1);
  CHECK(r.events[0].reason == REASON_STOPPED);
  CHECK(r.events[0].seg_id == 2);
  r.run(0.15f);
  CHECK(abs(r.st().ref_l - 150) <= 12);    // 1000 mm/s^2 from 300
  r.run(0.3f);
  CHECK(r.st().ref_l == 0);
}

TEST_CASE("motion: ESTOP zeroes output at once, latches until ESTOP_CLEAR") {
  Rig r;
  r.configure();
  REQUIRE(r.send(make_jog(1, 300, 300, 5000)) == ST_OK);
  r.run(1.0f);
  REQUIRE(r.last_out.duty_l != 0);
  CHECK(r.send(make_cmd(MSG_ESTOP, 2)) == ST_OK);
  CHECK((r.st().flags & FLAG_ESTOP_LATCHED) != 0);
  CHECK(r.st().ref_l == 0);
  CHECK(r.st().queue == 0);
  r.drain();
  REQUIRE(r.events.size() == 1);
  CHECK(r.events[0].reason == REASON_ESTOP);
  MotionOutputs o;
  r.eng.step(r.now_us, r.plant.inputs(), &o);
  CHECK(o.duty_l == 0);
  CHECK(o.duty_r == 0);
  r.run(0.5f);
  CHECK(r.last_out.duty_l == 0);
  CHECK(r.send(make_jog(3, 100, 100, 500)) == ST_ESTOPPED);
  CHECK(r.send(make_seg(4, 100, 100, 1000, 500)) == ST_ESTOPPED);
  CHECK(r.send(make_cmd(MSG_STOP, 5)) == ST_OK);
  CHECK(r.send(make_config()) == ST_OK);
  CHECK((r.st().flags & FLAG_ESTOP_LATCHED) != 0);   // CONFIG does not clear
  CHECK(r.send(make_cmd(MSG_ESTOP_CLEAR, 6)) == ST_OK);
  CHECK((r.st().flags & FLAG_ESTOP_LATCHED) == 0);
  CHECK(r.send(make_jog(7, 100, 100, 500)) == ST_OK);
  r.run(0.5f);
  CHECK(r.st().ref_l == 100);
}

TEST_CASE("motion: events are bounded and drop the oldest") {
  Rig r;
  r.configure();
  for (uint8_t i = 1; i <= 6; ++i) {
    r.send(make_jog(i, 100, 100, 5000));   // each replaces the previous
  }
  SegDoneEvent e;
  int n = 0;
  uint8_t first = 0;
  while (r.eng.pop_seg_done(&e)) { if (!n) first = e.seg_id; ++n; }
  CHECK(n == 4);       // 5 replaced events, capacity 4, oldest dropped
  CHECK(first == 2);
}
