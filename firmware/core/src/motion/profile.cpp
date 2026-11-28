#include "motion/profile.h"

namespace romi_fw {
namespace motion {

namespace {

inline int sgn(int32_t v) { return v > 0 ? 1 : (v < 0 ? -1 : 0); }

inline int32_t cap_us(uint32_t v) {
  return v > static_cast<uint32_t>(kMaxPlanUs) ? kMaxPlanUs
                                               : static_cast<int32_t>(v);
}

}  // namespace

bool plan_segment(SegProfile* p, int32_t v0l, int32_t v0r, int16_t v1l,
                  int16_t v1r, uint32_t s_units, uint16_t accel) {
  const int32_t v0[2] = {v0l, v0r};
  const int32_t v1[2] = {static_cast<int32_t>(v1l) * kVqOne,
                         static_cast<int32_t>(v1r) * kVqOne};
  int dir[2];
  int32_t m0[2], m1[2];
  for (int w = 0; w < 2; ++w) {
    dir[w] = v1[w] != 0 ? sgn(v1[w]) : sgn(v0[w]);
    m0[w] = dir[w] * v0[w];
    if (m0[w] < 0) m0[w] = 0;   // defensive: reversal is rejected earlier
    m1[w] = abs32(v1[w]);
  }
  const uint32_t sigma0 = static_cast<uint32_t>(m0[0]) + static_cast<uint32_t>(m0[1]);
  const uint32_t sigma1 = static_cast<uint32_t>(m1[0]) + static_cast<uint32_t>(m1[1]);
  if (s_units == 0 || sigma0 + sigma1 == 0) return false;

  // T = 2 s / (sigma0 + sigma1): s_units * 0.1 mm * 2 * 1e6 us * 4096 / sigma.
  int32_t t_nom = cap_us(muldiv(s_units, 819200000UL, sigma0 + sigma1));
  if (t_nom < 1) t_nom = 1;

  uint32_t maxd = 0;
  for (int w = 0; w < 2; ++w) {
    const uint32_t d = static_cast<uint32_t>(abs32(v1[w] - v0[w]));
    if (d > maxd) maxd = d;
  }
  // Acceleration limit (rule 5.5(1)/(2)): the largest wheel velocity change
  // needs at least t_lim at `accel`; if that is longer than T the profile is
  // stretched by k = T / t_lim (Q20). Compared as times so a very short
  // segment cannot overflow an acceleration.
  uint32_t k = 1UL << 20;
  if (accel > 0) {
    const uint32_t t_lim = muldiv(maxd, 1000000UL,
                                  static_cast<uint32_t>(accel) * kVqOne);
    if (t_lim > static_cast<uint32_t>(t_nom)) {
      k = muldiv(static_cast<uint32_t>(t_nom), 1UL << 20, t_lim);
      if (k == 0) k = 1;
    }
  }

  p->limited = k < (1UL << 20);
  p->zero_end = sigma1 == 0;
  int32_t a_sigma = 0;
  for (int w = 0; w < 2; ++w) {
    p->v0[w] = v0[w];
    p->v1[w] = v1[w];
    const int32_t d = v1[w] - v0[w];
    uint32_t ru = muldiv(static_cast<uint32_t>(abs32(d)), k,
                         static_cast<uint32_t>(t_nom));
    if (ru > 0x7FFFFFFFUL) ru = 0x7FFFFFFFUL;
    const int32_t r = static_cast<int32_t>(ru);
    p->rate[w] = d < 0 ? -r : r;
    a_sigma += dir[w] * p->rate[w];
  }
  p->t_nominal = t_nom;
  p->overshoot = 0;

  if (!p->limited) {
    p->tau_end = t_nom;
  } else if (p->zero_end) {
    // Rule 5.5(2): brake at the limit to zero and overshoot.
    p->tau_end = cap_us(muldiv(static_cast<uint32_t>(t_nom), 1UL << 20, k));
    const uint32_t stop = muldiv(sigma0, static_cast<uint32_t>(p->tau_end),
                                 819200000UL);   // 0.1 mm: sigma0 * tau / 2
    if (stop > s_units) p->overshoot = stop - s_units;
  } else {
    // Rule 5.5(1): run at the limit until the commanded distance is covered:
    // tau = 2 s / (sigma0 + sqrt(sigma0^2 + 2 a s)). The radicand is held in
    // (mm/s)^2 * 64 (flash-cheap isqrt32 instead of a float sqrt).
    uint32_t term1 = muldiv(sigma0, sigma0, 262144UL);
    const uint32_t term2 =
        muldiv(static_cast<uint32_t>(abs32(a_sigma) >> 10) * 3125UL, s_units, 1024UL);
    uint32_t disc;
    if (a_sigma >= 0) {
      disc = term1 + term2 < term1 ? 0xFFFFFFFFUL : term1 + term2;
    } else {
      disc = term1 > term2 ? term1 - term2 : 0;
    }
    const uint32_t root = isqrt32(disc);               // mm/s * 8
    const uint32_t den = (sigma0 >> 9) + root;         // mm/s * 8
    p->tau_end = den == 0 ? t_nom : cap_us(muldiv(s_units, 1600000UL, den));
  }
  return true;
}

}  // namespace motion
}  // namespace romi_fw
