// Fixed-point motion arithmetic against double references (ticket 018): the
// segment planner (the float planner of ticket 003 is kept here as the
// reference), pose integration and the wheel PI loop.
#include <math.h>
#include <stdint.h>

#include "doctest/doctest.h"
#include "motion/pose.h"
#include "motion/profile.h"
#include "motion/wheel_pid.h"
#include "romi_fw/hal.h"

using namespace romi_fw::motion;

namespace {

uint32_t rng_state = 987654321;
uint32_t rnd() {
  rng_state = rng_state * 1664525u + 1013904223u;
  return rng_state >> 8;
}
double urand(double lo, double hi) { return lo + (hi - lo) * (rnd() & 0xFFFF) / 65535.0; }

// The original floating-point planner (ticket 003), in doubles.
struct RefPlan {
  double t_nom, tau_end, overshoot_mm, rate[2];
  bool limited, zero_end;
};
double sgnd(double v) { return v > 0 ? 1 : (v < 0 ? -1 : 0); }
bool ref_plan(RefPlan* p, double v0l, double v0r, double v1l, double v1r,
              double s_units, double accel) {
  const double v0[2] = {v0l, v0r}, v1[2] = {v1l, v1r};
  double dir[2], m0[2], m1[2];
  for (int w = 0; w < 2; ++w) {
    dir[w] = v1[w] != 0 ? sgnd(v1[w]) : sgnd(v0[w]);
    m0[w] = dir[w] * v0[w];
    if (m0[w] < 0) m0[w] = 0;
    m1[w] = fabs(v1[w]);
  }
  const double s0 = m0[0] + m0[1], s1 = m1[0] + m1[1], s_mm = s_units * 0.1;
  if (s_units == 0 || s0 + s1 <= 0) return false;
  p->t_nom = 2 * s_mm / (s0 + s1);
  double req = 0;
  for (int w = 0; w < 2; ++w) req = fmax(req, fabs(v1[w] - v0[w]) / p->t_nom);
  double k = 1;
  if (accel > 0 && req > accel) k = accel / req;
  p->limited = k < 1;
  p->zero_end = s1 <= 0;
  double a_sigma = 0;
  for (int w = 0; w < 2; ++w) {
    p->rate[w] = (v1[w] - v0[w]) * k / p->t_nom;
    a_sigma += dir[w] * p->rate[w];
  }
  p->overshoot_mm = 0;
  if (!p->limited) {
    p->tau_end = p->t_nom;
  } else if (p->zero_end) {
    p->tau_end = p->t_nom / k;
    const double stop = s0 * p->tau_end * 0.5;
    if (stop > s_mm) p->overshoot_mm = stop - s_mm;
  } else {
    double disc = s0 * s0 + 2 * a_sigma * s_mm;
    if (disc < 0) disc = 0;
    p->tau_end = 2 * s_mm / (s0 + sqrt(disc));
  }
  return true;
}

}  // namespace

TEST_CASE("fixed engine: planner agrees with the float reference (random sweep)") {
  int planned = 0, limited = 0, zero_end = 0;
  for (int i = 0; i < 6000; ++i) {
    // Wheel speeds in the range a Romi reaches; chains keep the sign (rule 5.5).
    const bool fwd = rnd() & 1;
    const double sg = fwd ? 1 : -1;
    const int v0l = (int)(sg * urand(0, 600)), v0r = (int)(sg * urand(0, 600));
    const bool stop = rnd() % 4 == 0;   // a quarter of the segments end at rest
    const int16_t v1l = (int16_t)(stop || rnd() % 8 == 0 ? 0 : sg * urand(1, 700));
    const int16_t v1r = (int16_t)(stop || rnd() % 8 == 0 ? 0 : sg * urand(1, 700));
    const uint32_t s = 1 + rnd() % 8000;   // 0.1 mm: up to 800 mm
    const uint16_t accel = (uint16_t)(100 + rnd() % 3000);
    RefPlan ref;
    SegProfile p;
    const bool rok = ref_plan(&ref, v0l, v0r, v1l, v1r, s, accel);
    const bool ok = plan_segment(&p, v0l * 4096, v0r * 4096, v1l, v1r, s, accel);
    INFO("v0 " << v0l << "," << v0r << " v1 " << v1l << "," << v1r << " s " << s << " accel " << accel);
    REQUIRE(ok == rok);
    if (!ok) continue;
    ++planned;
    limited += ref.limited;
    zero_end += ref.limited && ref.zero_end;
    REQUIRE(p.limited == ref.limited);
    REQUIRE(p.zero_end == ref.zero_end);
    const double tol_t = 2e-6 + 1.5e-3 * ref.tau_end;   // 1.5e-3 relative, 2 us absolute
    REQUIRE(fabs(p.t_nominal * 1e-6 - ref.t_nom) < 2e-6 + 1e-5 * ref.t_nom);
    REQUIRE(fabs(p.tau_end * 1e-6 - ref.tau_end) < tol_t);
    for (int w = 0; w < 2; ++w) {
      const double rate = p.rate[w] / 4096.0 / (1048576.0 * 1e-6);   // mm/s^2
      // Relative 1e-4, plus the one-microsecond resolution of the planned
      // times (matters only for sub-millisecond segments).
      REQUIRE(fabs(rate - ref.rate[w]) <
              0.05 + (1e-4 + 2e-6 / ref.t_nom) * fabs(ref.rate[w]));
    }
    REQUIRE(fabs(p.overshoot / 10.0 - ref.overshoot_mm) < 0.11 + 1e-3 * ref.overshoot_mm);
  }
  CHECK(planned > 4000);
  CHECK(limited > 500);     // the sweep exercises rule 5.5(1)/(2)
  CHECK(zero_end > 50);
}

TEST_CASE("fixed engine: pose integrates a circle like the double reference") {
  // Drive a 400 mm-radius circle at 300 mm/s for 3 laps in 10 ms steps.
  int32_t x = 0, y = 0, yaw = 0, xr = 0, yr = 0, yawr = 0;
  double rx = 0, ry = 0, rth = 0;
  const double v = 300.0, radius = 400.0, dt = 0.01;
  for (int i = 0; i < 3 * (int)(2 * M_PI * radius / v / dt); ++i) {
    const double dth = v / radius * dt;   // rad
    const int32_t dist_nm = (int32_t)llround(v * dt * 1e6);
    const int32_t dth_udeg = (int32_t)llround(dth * 180.0 / M_PI * 1e6);
    pose_advance(&x, &xr, &y, &yr, &yaw, &yawr, dist_nm, dth_udeg);
    rx += v * dt * cos(rth + 0.5 * dth);
    ry += v * dt * sin(rth + 0.5 * dth);
    rth += dth;
  }
  CHECK(fabs(x * 0.1 - rx) < 0.5);    // mm, after ~7.5 m of travel
  CHECK(fabs(y * 0.1 - ry) < 0.5);
  CHECK(fabs(yaw * 0.01 - rth * 180.0 / M_PI) < 0.02);   // degrees
}

TEST_CASE("fixed engine: pose heading beyond +-360 degrees and negative yaw") {
  for (int32_t yaw0 : {-3600000L, -45000L, 0L, 17000L, 36000L, 3600000L, 2000000000L}) {
    int32_t x = 0, y = 0, yaw = yaw0, xr = 0, yr = 0, yawr = 0;
    pose_advance(&x, &xr, &y, &yr, &yaw, &yawr, 100000000L, 0);   // 100 mm
    const double th = fmod(yaw0 * 0.01, 360.0) * M_PI / 180.0;
    // The pose is in 0.1 mm units, truncated toward zero: error < 0.1 mm.
    CHECK(fabs(x * 0.1 - 100.0 * cos(th)) < 0.1);
    CHECK(fabs(y * 0.1 - 100.0 * sin(th)) < 0.1);
  }
}

TEST_CASE("fixed engine: pose remainders keep sub-unit increments") {
  int32_t x = 0, y = 0, yaw = 0, xr = 0, yr = 0, yawr = 0;
  // 0.02 mm per step along x: 5000 steps must reach exactly 100 mm.
  for (int i = 0; i < 5000; ++i) pose_advance(&x, &xr, &y, &yr, &yaw, &yawr, 20000, 0);
  CHECK(x == 1000);   // 0.1 mm units
  CHECK(y == 0);
  // 0.003 deg per step: 10000 steps reach 30 degrees.
  for (int i = 0; i < 10000; ++i) pose_advance(&x, &xr, &y, &yr, &yaw, &yawr, 0, 3000);
  CHECK(yaw == 3000);
}

TEST_CASE("fixed engine: wheel PI loop gains, saturation and anti-windup") {
  WheelPid pid;
  bool sat = false;
  const uint32_t dt_q20 =
      (static_cast<uint32_t>(kControlPeriodUs) * 16384u) / 15625u;   // one period
  const double dt_s = kControlPeriodUs * 1e-6;
  const int32_t ff = 130 * 256;   // feedforward duty, Q8 (computed by the caller)
  // At the reference with no error: duty = the feedforward.
  CHECK(pid.update(ff, 100 * 4096, 100 * 4096, dt_q20, &sat) == 130);
  CHECK_FALSE(sat);
  // 10 mm/s error: kp * 10 now; the integrator's first step (ki * 10 * dt) shows
  // in the next call.
  pid.reset();
  const int16_t d = pid.update(ff, 110 * 4096, 100 * 4096, dt_q20, &sat);
  CHECK(abs(d - (130 + static_cast<int>(kKpDutyPerMmps * 10))) <= 1);
  const int16_t d2 = pid.update(ff, 110 * 4096, 100 * 4096, dt_q20, &sat);
  CHECK(abs(d2 - d - static_cast<int>(kKiDutyPerMmpsS * 10 * dt_s)) <= 1);
  // Saturation sets the flag, clamps to the duty limit, and does not wind up:
  pid.reset();
  for (int i = 0; i < 500; ++i) {
    sat = false;
    CHECK(pid.update(1500 * 256, 0, 0, dt_q20, &sat) == romi_fw::kDutyMax);
    CHECK(sat);
  }
  sat = false;
  // An immediate reversal must come out of saturation without 500 steps of windup.
  int16_t out = pid.update(-100 * 256, 0, 0, dt_q20, &sat);
  CHECK(out < 0);
  // Integral clamp: a long steady error settles at +-kIntegralMaxDuty of integral.
  pid.reset();
  int16_t last = 0;
  for (int i = 0; i < 20000; ++i) {
    sat = false;
    last = pid.update(0, 0, -100 * 4096, dt_q20, &sat);   // err +100 mm/s, v_cmd 0
  }
  CHECK(abs(last - (static_cast<int>(kKpDutyPerMmps * 100) + kIntegralMaxDuty)) <= 1);   // P + integral clamp
  // At rest the integrator is dropped: no leftover drives the wheel.
  pid.update(0, 0, 0, dt_q20, &sat, true);
  CHECK(pid.update(0, 0, 0, dt_q20, &sat) == 0);
}
