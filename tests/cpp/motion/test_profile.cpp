// Pure-maths tests of the profile planner (spec 5.1, 5.2, 5.5(1)(2)).
#include <math.h>

#include "doctest/doctest.h"
#include "motion/profile.h"

using namespace romi_fw::motion;

TEST_CASE("motion: profile timing T = 2s/(sigma0+sigma1)") {
  SegProfile p;
  // rest -> 300/300, s = 120 mm: T = 2*120/600 = 0.4 s, accel 750.
  REQUIRE(plan_segment(&p, 0, 0, 300, 300, 1200, 1000.f));
  CHECK(p.t_nominal == doctest::Approx(0.4f));
  CHECK(p.tau_end == doctest::Approx(0.4f));
  CHECK_FALSE(p.limited);
  CHECK(p.rate[0] == doctest::Approx(750.f));
  CHECK(p.overshoot_mm == 0.f);
}

TEST_CASE("motion: profile distance equals s for every unlimited ramp") {
  const int16_t v0s[] = {0, 100, 250};
  const int16_t v1s[] = {0, 150, 300};
  for (int a = 0; a < 3; ++a)
    for (int b = 0; b < 3; ++b) {
      if (v0s[a] + v1s[b] == 0) continue;
      SegProfile p;
      const uint32_t s = 4000;   // 400 mm: gentle enough not to be limited
      REQUIRE(plan_segment(&p, v0s[a], -0.f + v0s[a] / 2, v1s[b], v1s[b] / 2, s,
                           5000.f));
      float dist = 0;
      for (int w = 0; w < 2; ++w)
        dist += 0.5f * (p.v0[w] + profile_velocity(p, w, p.tau_end)) * p.tau_end;
      CHECK(dist == doctest::Approx(40.0f * 10.f).epsilon(0.001));
    }
}

TEST_CASE("motion: rule 1 limited accel keeps distance, ends below target") {
  SegProfile p;
  REQUIRE(plan_segment(&p, 0, 0, 400, 400, 500, 1000.f));   // 50 mm, needs 3200
  CHECK(p.limited);
  CHECK(p.rate[0] == doctest::Approx(1000.f));
  // per wheel 25 mm = 0.5*1000*tau^2
  CHECK(p.tau_end == doctest::Approx(sqrtf(0.05f)).epsilon(0.001));
  CHECK(profile_velocity(p, 0, p.tau_end) < 400.f);
  CHECK(p.overshoot_mm == 0.f);
}

TEST_CASE("motion: rule 2 zero end velocity overshoots") {
  SegProfile p;
  REQUIRE(plan_segment(&p, 300, 300, 0, 0, 500, 1000.f));   // needs 1800 > 1000
  CHECK(p.limited);
  CHECK(p.zero_end);
  // stopping distance 2 * 300^2/(2*1000) = 90 mm; overshoot 40 mm.
  CHECK(p.overshoot_mm == doctest::Approx(40.f).epsilon(0.001));
  CHECK(p.tau_end == doctest::Approx(0.3f));
}

TEST_CASE("motion: rest to rest and zero distance are not plannable") {
  SegProfile p;
  CHECK_FALSE(plan_segment(&p, 0, 0, 0, 0, 1000, 1000.f));
  CHECK_FALSE(plan_segment(&p, 0, 0, 100, 100, 0, 1000.f));
}
