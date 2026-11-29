// The control loop rate is ONE constant (motion/motion_params.h,
// kControlHz / kControlPeriodUs, ticket 019) and everything derives from it.
// These tests check the derivation and that the firmware facade, stepped by
// the simulator exactly as in the stepped tests AND as in the real-time
// process (variable wall-clock ticks, no fixed 1 ms), runs the wheel loop at
// that cadence.
#include <math.h>
#include <stdint.h>

#include <vector>

#include "doctest/doctest.h"
#include "integration/support/rig.h"
#include "motion/motion_params.h"

using namespace itest;
namespace m = romi_fw::motion;

namespace {

// Number of control cycles per second seen as changes of the motor duty while
// the reference ramps (the feedforward changes every cycle on a ramp). `jitter`
// = 0 steps the sim at its fixed loop_us; otherwise ticks have a pseudo-random
// length in [loop_us, loop_us + jitter] like the wall-clock loop of romi_sim.
struct Cadence {
  double hz;
  double min_gap_us, max_gap_us;
};

Cadence measure(uint32_t tick_us, uint32_t jitter_us) {
  romi_sim::SimConfig cfg;
  Rig r(cfg);
  r.configure(500);
  // A slow ramp: jog to 400 mm/s at 500 mm/s^2 takes 0.8 s of changing ff.
  REQUIRE(r.command(jog(400, 400, 2000)) == -1);   // JOG has no ACK
  r.run(0.05);
  std::vector<double> t_change;
  int16_t last = r.robot.duty_left();
  uint32_t lcg = 12345;
  const uint64_t t0 = r.robot.now_us();
  while (r.robot.now_us() - t0 < 700000) {
    lcg = lcg * 1664525u + 1013904223u;
    const uint32_t dt = tick_us + (jitter_us ? (lcg >> 8) % (jitter_us + 1) : 0);
    r.robot.tick(dt);
    const int16_t d = r.robot.duty_left();
    if (d != last) {
      t_change.push_back(static_cast<double>(r.robot.now_us()));
      last = d;
    }
  }
  Cadence c;
  c.min_gap_us = 1e9;
  c.max_gap_us = 0;
  for (size_t i = 1; i < t_change.size(); ++i) {
    const double g = t_change[i] - t_change[i - 1];
    c.min_gap_us = fmin(c.min_gap_us, g);
    c.max_gap_us = fmax(c.max_gap_us, g);
  }
  c.hz = t_change.size() > 1
             ? (t_change.size() - 1) * 1e6 / (t_change.back() - t_change.front())
             : 0;
  return c;
}

}  // namespace

TEST_CASE("control rate: one constant, everything derives from it") {
  static_assert(m::kControlPeriodUs * m::kControlHz == 1000000UL,
                "period and rate must agree");
  // Cycle-count constants are written in time and converted.
  CHECK(m::kCalSamples * m::kControlPeriodUs == 500000UL);          // 0.5 s of gyro samples
  CHECK(m::kCalMaxCycles * m::kControlPeriodUs == 1500000UL);       // give up after 1.5 s
  CHECK(m::kIdleReleaseCycles * m::kControlPeriodUs == 1500000UL);  // hold released after 1.5 s
  CHECK(m::kFlagHoldCycles * m::kControlPeriodUs == 100000UL);      // flag hold 100 ms
  // The simulator's fixed step divides the period (stepped mode).
  romi_sim::SimConfig cfg;
  CHECK(m::kControlPeriodUs % cfg.loop_us == 0);
}

TEST_CASE("control rate: stepped sim runs the wheel loop at kControlHz") {
  const Cadence c = measure(1000, 0);
  INFO("measured " << c.hz << " Hz, gaps " << c.min_gap_us << ".." << c.max_gap_us << " us");
  CHECK(c.hz > 0.90 * m::kControlHz);   // a cycle whose duty did not change is not seen
  CHECK(c.hz < 1.03 * m::kControlHz);
}

TEST_CASE("control rate: wall-clock-like variable ticks keep the cadence within one tick") {
  // The real-time process ticks with the elapsed wall time (a few hundred us
  // to ~1.3 ms); a cycle runs on the first tick at or after the period, so
  // the average period is at most one tick above nominal.
  const Cadence c = measure(250, 500);
  INFO("measured " << c.hz << " Hz, gaps " << c.min_gap_us << ".." << c.max_gap_us << " us");
  CHECK(c.hz > 0.85 * m::kControlHz);
  CHECK(c.hz < 1.03 * m::kControlHz);
  CHECK(c.min_gap_us >= m::kControlPeriodUs - 1);   // never faster than the period
}

TEST_CASE("control rate: gyro calibration lasts 0.5 s at any rate") {
  Rig r;
  r.hello(Port::Usb);
  r.run(0.05);
  REQUIRE(r.command(config(1000)) == ST_OK);
  double t_done = -1;
  for (int i = 0; i < 400 && t_done < 0; ++i) {
    r.run(0.005, 0.005);
    if ((r.fast().flags & FLAG_GYRO_CALIBRATING) == 0) t_done = r.robot.time_s();
  }
  REQUIRE(t_done > 0);
  // The bias measurement starts at boot (the control cycles run before CONFIG).
  CHECK(t_done > 0.47);
  CHECK(t_done < 0.60);
}
