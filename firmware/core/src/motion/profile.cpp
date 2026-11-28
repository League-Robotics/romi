#include "motion/profile.h"

#include <math.h>

namespace romi_fw {
namespace motion {

namespace {
inline float sgn(float v) { return v > 0.f ? 1.f : (v < 0.f ? -1.f : 0.f); }
}  // namespace

bool plan_segment(SegProfile* p, float v0l, float v0r, int16_t v1l, int16_t v1r,
                  uint32_t s_units, float accel) {
  const float v0[2] = {v0l, v0r};
  const float v1[2] = {(float)v1l, (float)v1r};
  float dir[2], m0[2], m1[2];
  for (int w = 0; w < 2; ++w) {
    dir[w] = v1[w] != 0.f ? sgn(v1[w]) : sgn(v0[w]);
    m0[w] = dir[w] * v0[w];
    if (m0[w] < 0.f) m0[w] = 0.f;   // defensive: reversal is rejected earlier
    m1[w] = fabsf(v1[w]);
  }
  const float sigma0 = m0[0] + m0[1];
  const float sigma1 = m1[0] + m1[1];
  const float s_mm = (float)s_units * 0.1f;
  if (s_units == 0 || sigma0 + sigma1 <= 0.f) return false;

  const float t_nom = 2.f * s_mm / (sigma0 + sigma1);
  float req = 0.f;
  for (int w = 0; w < 2; ++w) {
    const float r = fabsf(v1[w] - v0[w]) / t_nom;
    if (r > req) req = r;
  }
  float k = 1.f;
  if (accel > 0.f && req > accel) k = accel / req;

  p->limited = k < 1.f;
  p->zero_end = sigma1 <= 0.f;
  float a_sigma = 0.f;
  for (int w = 0; w < 2; ++w) {
    p->v0[w] = v0[w];
    p->v1[w] = v1[w];
    p->rate[w] = (v1[w] - v0[w]) * k / t_nom;
    a_sigma += dir[w] * p->rate[w];
  }
  p->sigma0 = sigma0;
  p->s_mm = s_mm;
  p->t_nominal = t_nom;
  p->overshoot_mm = 0.f;

  if (!p->limited) {
    p->tau_end = t_nom;
  } else if (p->zero_end) {
    // Rule 5.5(2): brake at the limit to zero and overshoot.
    p->tau_end = t_nom / k;
    const float stop_dist = sigma0 * p->tau_end * 0.5f;
    if (stop_dist > s_mm) p->overshoot_mm = stop_dist - s_mm;
  } else {
    // Rule 5.5(1): run at the limit until the commanded distance is covered.
    float disc = sigma0 * sigma0 + 2.f * a_sigma * s_mm;
    if (disc < 0.f) disc = 0.f;
    p->tau_end = 2.f * s_mm / (sigma0 + sqrtf(disc));
  }
  return true;
}

}  // namespace motion
}  // namespace romi_fw
