// Gyro calibration, fused yaw, pose, IMU fault fallback, determinism, wrap,
// and the static (RAM / no-heap) checks.
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <string>

#include "doctest/doctest.h"
#include "motion/support/plant.h"

using namespace romi_fw;
using namespace motiontest;

// RAM budget: the whole core must fit ~1270 B on the 32U4; motion gets < 500.
static_assert(sizeof(MotionCore) <= 500, "MotionCore RAM budget (32U4)");

TEST_CASE("motion: sizeof(MotionCore) is reported and within budget") {
  MESSAGE("sizeof(MotionCore) = " << sizeof(MotionCore) << " bytes");
  CHECK(sizeof(MotionCore) <= 500);
}

TEST_CASE("motion: gyro bias calibration at start-up holds yaw still") {
  Rig r;                                   // gyro bias 1.5 dps, robot at rest
  r.eng.step(r.now_us, r.plant.inputs(), &r.last_out);
  r.eng.apply(make_config());
  CHECK((r.st().flags & FLAG_GYRO_CALIBRATING) != 0);
  r.run(0.3f);
  CHECK((r.st().flags & FLAG_GYRO_CALIBRATING) != 0);
  r.run(0.4f);
  CHECK((r.st().flags & FLAG_GYRO_CALIBRATING) == 0);
  r.run(20.f);                             // 30 dps*s of uncorrected bias if it failed
  CHECK(abs(r.st().yaw) < 10);             // < 0.1 deg
  CHECK(abs(r.st().x) < 5);
  CHECK(r.last_out.duty_l == 0);
}

TEST_CASE("motion: segments wait for calibration, then run") {
  Rig r;
  r.eng.step(r.now_us, r.plant.inputs(), &r.last_out);
  r.eng.apply(make_config());
  REQUIRE(r.send(make_seg(1, 200, 200, 2000, 0)) == ST_OK);
  r.run(0.3f);
  CHECK(r.st().ref_l == 0);                // held
  CHECK(r.st().queue == 1);
  r.run(1.0f);
  CHECK(r.st().ref_l > 0);
}

TEST_CASE("motion: pose x follows a straight segment, y and yaw stay ~0") {
  Rig r;
  r.configure();
  REQUIRE(r.send(make_seg(1, 300, 300, 1200, 400)) == ST_OK);
  REQUIRE(r.send(make_seg(2, 300, 300, 3000, 500)) == ST_OK);
  REQUIRE(r.send(make_seg(3, 0, 0, 1200, 400)) == ST_OK);
  r.run(4.0f);
  // 270 mm per wheel = 2700 units
  CHECK(abs(r.st().x - 2700) <= 8);
  CHECK(abs(r.st().y) <= 8);
  CHECK(abs(r.st().yaw) <= 30);
}

TEST_CASE("motion: pivot yaw and pose heading agree with the wheels") {
  Rig r;
  r.configure();
  REQUIRE(r.send(make_seg(1, -100, 100, 1000, 0)) == ST_OK);   // 50 mm per wheel
  REQUIRE(r.send(make_seg(2, 0, 0, 200, 0)) == ST_OK);         // 10 mm per wheel
  r.run(3.5f);
  // 60 mm each way: theta = 120/150 rad = 45.84 deg
  CHECK(abs(r.st().yaw - 4584) <= 40);
  CHECK(fabsf(r.plant.heading_deg() * 100.f - 4584.f) <= 60.f);
  CHECK(abs(r.st().x) <= 5);   // pivot in place
  CHECK(abs(r.st().y) <= 5);
}

TEST_CASE("motion: gyro closes yaw against a wheel-diameter mismatch") {
  // The right wheel's true circumference is 3% larger than the encoder
  // scale says: encoders alone would curve the robot by ~11 deg over 1 m.
  PlantParams p;
  p.dist_scale[1] = 1.03f;
  Rig r(p);
  r.configure();
  REQUIRE(r.send(make_seg(1, 300, 300, 2000, 0)) == ST_OK);
  REQUIRE(r.send(make_seg(2, 300, 300, 14000, 0)) == ST_OK);
  REQUIRE(r.send(make_seg(3, 0, 0, 2000, 0)) == ST_OK);
  r.run(5.0f);
  CHECK(r.st().queue == 0);
  CHECK(fabsf(r.plant.heading_deg()) < 1.0f);   // true heading, not the estimate
  CHECK(abs(r.st().yaw) < 150);

  // The same plant with a dead gyro curves, which shows the gyro did the work.
  Rig q(p);
  q.configure();
  q.plant.set_imu_ok(false);
  REQUIRE(q.send(make_seg(1, 300, 300, 2000, 0)) == ST_OK);
  REQUIRE(q.send(make_seg(2, 300, 300, 14000, 0)) == ST_OK);
  REQUIRE(q.send(make_seg(3, 0, 0, 2000, 0)) == ST_OK);
  q.run(5.0f);
  CHECK(fabsf(q.plant.heading_deg()) > 5.0f);
}

TEST_CASE("motion: IMU failure falls back to encoders and sets the flag") {
  Rig r;
  r.configure();
  CHECK((r.st().flags & FLAG_IMU_FAULT) == 0);
  REQUIRE(r.send(make_jog(1, -100, 100, 1500)) == ST_OK);   // spin
  r.run(0.5f);
  r.plant.set_imu_ok(false);
  r.run(0.1f);
  CHECK((r.st().flags & FLAG_IMU_FAULT) != 0);
  CHECK(r.st().i2c_errors >= 90);
  const int32_t y0 = r.st().yaw;
  r.run(0.5f);
  // The estimate keeps tracking the (encoder-derived) turn: ~ -?; sign CCW+.
  CHECK(r.st().yaw - y0 > 1000);
  CHECK(fabsf(r.plant.heading_deg() * 100.f - (float)r.st().yaw) < 150.f);
  r.plant.set_imu_ok(true);
  r.run(0.05f);
  CHECK((r.st().flags & FLAG_IMU_FAULT) == 0);
  // Motion survived the fault.
  CHECK(r.st().ref_l == -100);
}

TEST_CASE("motion: state exposes what TLM_FAST needs") {
  Rig r;
  r.configure();
  REQUIRE(r.send(make_seg(9, 300, 300, 1200, 400)) == ST_OK);
  REQUIRE(r.send(make_seg(10, 300, 300, 3000, 500)) == ST_OK);
  r.run(0.2f);
  const MotionState& s = r.st();
  CHECK(s.seg_id == 9);
  CHECK(s.queue == 2);
  CHECK((s.flags & FLAG_MOVING) != 0);
  CHECK((s.flags & FLAG_CONFIGURED) != 0);
  CHECK(s.ref_l == s.ref_r);
  CHECK(s.ref_l > 100);
  CHECK(s.vel_l > 50);
  CHECK(s.enc_l > 50);
  CHECK(s.enc_l == r.plant.inputs().enc_l);
  CHECK(s.gyro[2] != 0);                       // raw gyro echoed
  CHECK(s.accel[2] == 16393);
  CHECK(s.track_width == 150000u);
  r.run(2.5f);
  CHECK(s.seg_id == 0);
}

TEST_CASE("motion: saturation is flagged when the motors cannot follow") {
  PlantParams p;
  p.gain[0] = p.gain[1] = 0.2f;     // weak motors: 300 mm/s needs duty > 1000
  Rig r(p);
  r.configure();
  REQUIRE(r.send(make_jog(1, 300, 300, 3000)) == ST_OK);
  r.run(1.5f);
  CHECK((r.st().flags & FLAG_SATURATED) != 0);
  CHECK(abs(r.last_out.duty_l) <= kDutyMax);
}

TEST_CASE("motion: virtual time is repeatable and survives micros() wrap") {
  auto scenario = [](uint32_t t0, int32_t* enc, int16_t* ref) {
    Rig r(PlantParams(), t0);
    r.configure();
    r.send(make_seg(1, 300, 300, 1200, 400));
    r.send(make_seg(2, 0, 0, 1200, 400));
    r.run(2.0f);
    *enc = r.st().enc_l;
    *ref = r.st().ref_l;
  };
  int32_t e1, e2, e3;
  int16_t r1, r2, r3;
  scenario(1000, &e1, &r1);
  scenario(1000, &e2, &r2);
  scenario(0xFFFFFFFFu - 2000000u, &e3, &r3);   // wraps mid-run
  CHECK(e1 == e2);
  CHECK(r1 == r2);
  CHECK(e3 == e1);
  CHECK(r3 == r1);
}

TEST_CASE("motion: static check - no heap, no exceptions/RTTI in the engine sources") {
  static const char* files[] = {"motion_core.cpp", "motion_core.h", "profile.cpp",
                                "profile.h", "segment_queue.h", "wheel_pid.h",
                                "yaw_fusion.h", "pose.h", "motion_params.h"};
  static const char* banned[] = {"new ", "delete ", "malloc", "calloc", "realloc",
                                 "std::vector", "std::string", "std::map",
                                 "std::list", "std::function", "throw ", "try {",
                                 "dynamic_cast", "typeid", "double ", "printf"};
  // __FILE__ = <root>/tests/cpp/motion/test_engine_yaw.cpp
  std::string here(__FILE__);
  std::string root = here.substr(0, here.rfind("/tests/cpp/"));
  for (size_t f = 0; f < sizeof(files) / sizeof(files[0]); ++f) {
    std::string path = root + "/firmware/core/src/motion/" + files[f];
    FILE* fp = fopen(path.c_str(), "r");
    REQUIRE_MESSAGE(fp != nullptr, path);
    char line[512];
    while (fgets(line, sizeof line, fp)) {
      // Skip comment text.
      std::string l(line);
      size_t c = l.find("//");
      if (c != std::string::npos) l = l.substr(0, c);
      for (size_t b = 0; b < sizeof(banned) / sizeof(banned[0]); ++b)
        CHECK_MESSAGE(l.find(banned[b]) == std::string::npos,
                      files[f] << " uses '" << banned[b] << "': " << line);
    }
    fclose(fp);
  }
}
