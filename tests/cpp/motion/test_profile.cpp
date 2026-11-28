// Pure-maths tests of the profile planner (spec 5.1, 5.2, 5.5(1)(2)). The
// planner is integer/fixed-point (ticket 018): velocities are vq (mm/s*4096),
// times microseconds, rates vq per 2^20 us; the helpers below convert back to
// physical units so the assertions read as before.
#include <math.h>

#include "doctest/doctest.h"
#include "motion/profile.h"

using namespace romi_fw::motion;

namespace {

int32_t vq_of(double mmps) { return (int32_t)lround(mmps * 4096.0); }
double mmps_of(int32_t vq) { return vq / 4096.0; }
double secs(int32_t us) { return us * 1e-6; }
// mm/s^2 of a rate stored as vq per 2^20 us.
double accel_of(int32_t rate) { return rate / 4096.0 / (1048576.0 * 1e-6); }

bool plan(SegProfile* p, double v0l, double v0r, int16_t v1l, int16_t v1r,
          uint32_t s, uint16_t accel) {
  return plan_segment(p, vq_of(v0l), vq_of(v0r), v1l, v1r, s, accel);
}

}  // namespace

TEST_CASE("motion: profile timing T = 2s/(sigma0+sigma1)") {
  SegProfile p;
  // rest -> 300/300, s = 120 mm: T = 2*120/600 = 0.4 s, accel 750.
  REQUIRE(plan(&p, 0, 0, 300, 300, 1200, 1000));
  CHECK(secs(p.t_nominal) == doctest::Approx(0.4).epsilon(1e-6));
  CHECK(secs(p.tau_end) == doctest::Approx(0.4).epsilon(1e-6));
  CHECK_FALSE(p.limited);
  CHECK(accel_of(p.rate[0]) == doctest::Approx(750.0).epsilon(1e-5));
  CHECK(p.overshoot == 0);
}

TEST_CASE("motion: profile distance equals s for every unlimited ramp") {
  const int16_t v0s[] = {0, 100, 250};
  const int16_t v1s[] = {0, 150, 300};
  for (int a = 0; a < 3; ++a)
    for (int b = 0; b < 3; ++b) {
      if (v0s[a] + v1s[b] == 0) continue;
      SegProfile p;
      const uint32_t s = 4000;   // 400 mm: gentle enough not to be limited
      REQUIRE(plan(&p, v0s[a], v0s[a] / 2, v1s[b], v1s[b] / 2, s, 5000));
      double dist = 0;
      for (int w = 0; w < 2; ++w)
        dist += 0.5 * (mmps_of(p.v0[w]) + mmps_of(profile_velocity(p, w, p.tau_end))) *
                secs(p.tau_end);
      CHECK(dist == doctest::Approx(40.0 * 10.0).epsilon(0.001));
    }
}

TEST_CASE("motion: rule 1 limited accel keeps distance, ends below target") {
  SegProfile p;
  REQUIRE(plan(&p, 0, 0, 400, 400, 500, 1000));   // 50 mm, needs 3200
  CHECK(p.limited);
  CHECK(accel_of(p.rate[0]) == doctest::Approx(1000.0).epsilon(1e-4));
  // per wheel 25 mm = 0.5*1000*tau^2
  CHECK(secs(p.tau_end) == doctest::Approx(sqrt(0.05)).epsilon(0.001));
  CHECK(mmps_of(profile_velocity(p, 0, p.tau_end)) < 400.0);
  CHECK(p.overshoot == 0);
}

TEST_CASE("motion: rule 1 limited deceleration to a non-zero end velocity") {
  SegProfile p;
  // 400 -> 100 mm/s over 20 mm with a 1000 mm/s^2 limit: sigma0 = 800,
  // a_sigma = -2000, tau = 2s/(sigma0+sqrt(sigma0^2 - 2*2000*20)) = 0.0258 s.
  REQUIRE(plan(&p, 400, 400, 100, 100, 200, 1000));
  CHECK(p.limited);
  CHECK_FALSE(p.zero_end);
  CHECK(accel_of(p.rate[0]) == doctest::Approx(-1000.0).epsilon(1e-4));
  const double expect = 2.0 * 20.0 / (800.0 + sqrt(800.0 * 800.0 - 2.0 * 2000.0 * 20.0));
  CHECK(secs(p.tau_end) == doctest::Approx(expect).epsilon(0.002));
}

TEST_CASE("motion: rule 2 zero end velocity overshoots") {
  SegProfile p;
  REQUIRE(plan(&p, 300, 300, 0, 0, 500, 1000));   // needs 1800 > 1000
  CHECK(p.limited);
  CHECK(p.zero_end);
  // stopping distance 2 * 300^2/(2*1000) = 90 mm; overshoot 40 mm = 400 units.
  CHECK(p.overshoot == doctest::Approx(400).epsilon(0.002));
  CHECK(secs(p.tau_end) == doctest::Approx(0.3).epsilon(1e-5));
}

TEST_CASE("motion: rest to rest and zero distance are not plannable") {
  SegProfile p;
  CHECK_FALSE(plan(&p, 0, 0, 0, 0, 1000, 1000));
  CHECK_FALSE(plan(&p, 0, 0, 100, 100, 0, 1000));
}

TEST_CASE("motion: profile survives extreme inputs without overflow") {
  SegProfile p;
  // Very fast, very short: finishes in a few microseconds, must not crash.
  REQUIRE(plan_segment(&p, 0, 0, 32767, 32767, 1, 65535));
  CHECK(p.t_nominal >= 1);
  // Very slow and long: saturates at the planner's maximum.
  REQUIRE(plan_segment(&p, 0, 0, 1, 1, 4000000000u, 1000));
  CHECK(p.t_nominal <= kMaxPlanUs);
  CHECK(p.tau_end <= kMaxPlanUs);
}
