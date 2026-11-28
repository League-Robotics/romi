// A blocked robot (ticket 003 reopened; spec 5.4, UC-003): a SEG ends DONE only
// when the measured wheel travel landed; with a stalled wheel it ends with
// TIMEOUT at its backstop, the queue is dropped and the robot rests. Whole
// firmware in the loop, sim wheel stall and slip faults, virtual time.
#include "doctest/doctest.h"
#include "integration/support/rig.h"

using namespace itest;

namespace {
bool done_of(const Rig& r, uint8_t id, SegDone* d) { return r.find_done(id, d); }
}  // namespace

TEST_CASE("blocked: both wheels stalled -> TIMEOUT, queue dropped, robot rests") {
  Rig r;
  r.configure();
  r.robot.plant().set_stall(true, true);
  uint8_t a = 0, b = 0;
  REQUIRE(r.command(seg(200, 200, 2000, 1000), Port::Usb, &a) == ST_OK);
  REQUIRE(r.command(seg(0, 0, 2000, 1000), Port::Usb, &b) == ST_OK);
  r.run(1.2);   // reference done at ~1 s; backstop 1.5 s (+0.5 s to land)
  SegDone d;
  CHECK_FALSE(done_of(r, a, &d));   // not DONE just because the profile ended
  r.run(1.2);
  REQUIRE(done_of(r, a, &d));
  CHECK(d.reason == REASON_TIMEOUT);
  CHECK(r.fast().queue == 0);       // second SEG dropped, never executed
  CHECK_FALSE(done_of(r, b, &d));
  // Stall released: the robot must not lurch to make up the lost travel.
  r.robot.plant().set_stall(false, false);
  r.run(2.0);
  CHECK(fabs(r.robot.truth().x) < 0.003);
  CHECK(fabs(r.fast().vel_l) < 2);
  CHECK(r.fast().ref_l == 0);
}

TEST_CASE("blocked: one wheel stalled -> TIMEOUT") {
  Rig r;
  r.configure();
  r.robot.plant().set_stall(false, true);
  uint8_t a = 0;
  REQUIRE(r.command(seg(200, 200, 2000, 1000), Port::Usb, &a) == ST_OK);
  REQUIRE(r.command(seg(0, 0, 2000, 1000)) == ST_OK);
  r.run(3.0);
  SegDone d;
  REQUIRE(done_of(r, a, &d));
  CHECK(d.reason == REASON_TIMEOUT);
  CHECK(r.fast().queue == 0);
}

TEST_CASE("blocked: final (zero end velocity) segment stalled after the chain ran") {
  Rig r;
  r.configure();
  uint8_t a = 0, b = 0;
  REQUIRE(r.command(seg(200, 200, 2000, 1000), Port::Usb, &a) == ST_OK);
  REQUIRE(r.command(seg(0, 0, 2000, 1000), Port::Usb, &b) == ST_OK);
  r.run(1.0);
  r.robot.plant().set_stall(true, true);   // blocked during the braking leg
  r.run(3.0);
  SegDone d;
  REQUIRE(done_of(r, a, &d));
  CHECK(d.reason == REASON_DONE);
  REQUIRE(done_of(r, b, &d));
  CHECK(d.reason == REASON_TIMEOUT);
  CHECK(r.fast().queue == 0);
}

TEST_CASE("blocked: a stall that clears before the backstop still lands DONE") {
  Rig r;
  r.configure();
  uint8_t a = 0, b = 0;
  REQUIRE(r.command(seg(200, 200, 2000, 1000), Port::Usb, &a) == ST_OK);
  REQUIRE(r.command(seg(0, 0, 2000, 1000), Port::Usb, &b) == ST_OK);
  r.run(0.3);
  r.robot.plant().set_stall(true, true);
  r.run(0.2);
  r.robot.plant().set_stall(false, false);
  r.settle(5.0);
  SegDone d;
  REQUIRE(done_of(r, a, &d));
  CHECK(d.reason == REASON_DONE);
  REQUIRE(done_of(r, b, &d));
  CHECK(d.reason == REASON_DONE);
  // 200 mm per wheel commanded, measured travel really got there.
  CHECK(fabs(r.robot.truth().x - 0.2) < 0.003);
}

TEST_CASE("blocked: stall in the middle of a chain ends it with TIMEOUT") {
  Rig r;
  r.configure();
  uint8_t last = 0;
  r.trapezoid(250, 250, 0.5, 1.0, &last);
  r.run(1.0);   // inside the cruise leg
  r.robot.plant().set_stall(true, true);
  r.run(4.0);
  int timeouts = 0, dones = 0;
  const std::vector<SegDone> v = r.seg_dones();
  for (size_t i = 0; i < v.size(); ++i) {
    timeouts += v[i].reason == REASON_TIMEOUT;
    dones += v[i].reason == REASON_DONE;
  }
  CHECK(timeouts == 1);
  CHECK(dones == 1);                 // only the acceleration leg before the stall
  SegDone d;
  CHECK_FALSE(done_of(r, last, &d));  // the braking leg never ran
  CHECK(r.fast().queue == 0);
  r.robot.plant().set_stall(false, false);
  const double x = r.robot.truth().x;
  r.run(2.0);
  CHECK(fabs(r.robot.truth().x - x) < 0.003);
}

TEST_CASE("blocked: advisory time 0 still ends with TIMEOUT (default backstop)") {
  Rig r;
  r.configure();
  r.robot.plant().set_stall(true, true);
  uint8_t a = 0;
  REQUIRE(r.command(seg(200, 200, 2000, 0), Port::Usb, &a) == ST_OK);
  r.run(4.0);   // planned 1 s * 1.5 + 0.5 s
  SegDone d;
  REQUIRE(done_of(r, a, &d));
  CHECK(d.reason == REASON_TIMEOUT);
}

TEST_CASE("blocked: a stalled jog still expires and stops") {
  Rig r;
  r.configure();
  r.robot.plant().set_stall(true, true);
  const uint8_t id = 0;
  (void)id;
  CHECK(r.command(jog(200, 200, 500)) == -1);   // JOG gets no ACK
  r.run(0.3);
  CHECK((r.fast().flags & FLAG_JOG_ACTIVE) != 0);
  r.run(1.5);
  CHECK((r.fast().flags & FLAG_JOG_ACTIVE) == 0);
  CHECK(r.fast().ref_l == 0);
  CHECK(r.fast().queue == 0);
}

TEST_CASE("blocked: slipping wheels cannot be seen by encoders (known limit)") {
  Rig r;
  r.configure();
  r.robot.plant().set_slip(0.5, 0.5);
  uint8_t a = 0, b = 0;
  REQUIRE(r.command(seg(200, 200, 2000, 1000), Port::Usb, &a) == ST_OK);
  REQUIRE(r.command(seg(0, 0, 2000, 1000), Port::Usb, &b) == ST_OK);
  r.settle(5.0);
  SegDone d;
  REQUIRE(done_of(r, b, &d));
  // The encoders counted the full travel, so the segment lands DONE; the robot
  // itself only gained half of it. Detecting that needs the IMU/Pi, not this loop.
  CHECK(d.reason == REASON_DONE);
  CHECK(r.robot.truth().x < 0.12);
}
