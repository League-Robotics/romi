// Segment profile planning (spec 5.1, 5.2, 5.5). Pure functions, no state, no
// floating point.
//
// Wheel velocities are vq (mm/s * 4096, signed), distance s in 0.1 mm, times in
// microseconds, rates in vq per 2^20 us (see fixed.h).
#ifndef ROMI_FW_PROFILE_H
#define ROMI_FW_PROFILE_H

#include <stdint.h>

#include "motion/fixed.h"

namespace romi_fw {
namespace motion {

struct SegProfile {
  int32_t v0[2];        // start velocity, L and R, signed vq
  int32_t v1[2];        // commanded end velocity, vq
  int32_t rate[2];      // signed vq per 2^20 us actually applied (after limiting)
  int32_t t_nominal;    // T = 2s/(sigma0+sigma1), us
  int32_t tau_end;      // when the segment really ends, us (>= t_nominal if limited)
  uint32_t overshoot;   // rule 5.5(2), 0.1 mm; 0 otherwise
  bool limited;         // rule 5.5(1)/(2): acceleration limit applied
  bool zero_end;        // commanded end velocity is zero
};

// Longest planned time (about 18 minutes); longer ones saturate.
static const int32_t kMaxPlanUs = 1L << 30;

// Plan a segment starting from (v0l, v0r) in vq. Returns false when there is
// nothing to run (sigma0+sigma1 == 0, or s == 0). accel = per-wheel limit,
// mm/s^2.
bool plan_segment(SegProfile* p, int32_t v0l, int32_t v0r, int16_t v1l,
                  int16_t v1r, uint32_t s_units, uint16_t accel);

// Velocity of wheel w (0 = left, 1 = right) tau microseconds into the segment.
inline int32_t profile_velocity(const SegProfile& p, int w, int32_t tau) {
  return p.v0[w] + mulshr(p.rate[w], tau, 20);
}

}  // namespace motion
}  // namespace romi_fw

#endif  // ROMI_FW_PROFILE_H
