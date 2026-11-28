// Segment profile planning (spec 5.1, 5.2, 5.5). Pure functions, no state.
//
// Wheel velocities in mm/s (signed), distance s in mm, times in seconds.
#ifndef ROMI_FW_PROFILE_H
#define ROMI_FW_PROFILE_H

#include <stdint.h>

namespace romi_fw {
namespace motion {

struct SegProfile {
  float v0[2];        // start velocity, L and R, signed mm/s
  float v1[2];        // commanded end velocity
  float rate[2];      // signed mm/s^2 actually applied (after limiting)
  float sigma0;       // |vL|+|vR| at start, mm/s
  float s_mm;         // commanded distance bound
  float t_nominal;    // T = 2s/(sigma0+sigma1), s
  float tau_end;      // when the segment really ends, s (>= t_nominal if limited)
  float overshoot_mm; // rule 5.5(2); 0 otherwise
  bool limited;       // rule 5.5(1)/(2): acceleration limit applied
  bool zero_end;      // commanded end velocity is zero
};

// Plan a segment starting from (v0l, v0r). Returns false when there is
// nothing to run (sigma0+sigma1 == 0, or s == 0). accel = per-wheel limit.
bool plan_segment(SegProfile* p, float v0l, float v0r, int16_t v1l, int16_t v1r,
                  uint32_t s_units, float accel);

// Velocity of wheel w (0 = left, 1 = right) at time tau into the segment.
inline float profile_velocity(const SegProfile& p, int w, float tau) {
  return p.v0[w] + p.rate[w] * tau;
}

}  // namespace motion
}  // namespace romi_fw

#endif  // ROMI_FW_PROFILE_H
