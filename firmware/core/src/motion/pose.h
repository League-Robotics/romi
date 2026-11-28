// Pose accumulation: integer storage with a float remainder so that tiny
// per-cycle increments are not lost at large magnitudes.
#ifndef ROMI_FW_POSE_H
#define ROMI_FW_POSE_H

#include <math.h>
#include <stdint.h>

namespace romi_fw {
namespace motion {

inline void accum_add(int32_t* whole, float* frac, float v) {
  float f = *frac + v;
  const int32_t i = (int32_t)f;
  *whole += i;
  *frac = f - (float)i;
}

// Advance x, y (0.1 mm) and yaw (0.01 deg) by dist_mm travelled along the
// mid-step heading, given the step's heading change in degrees.
inline void pose_advance(int32_t* x, float* xf, int32_t* y, float* yf,
                         int32_t* yaw, float* yawf, float dist_mm,
                         float dtheta_deg) {
  const float mid_deg = fmodf((float)*yaw * 0.01f + 0.5f * dtheta_deg, 360.f);
  const float th = mid_deg * 0.01745329f;
  accum_add(x, xf, dist_mm * 10.f * cosf(th));
  accum_add(y, yf, dist_mm * 10.f * sinf(th));
  accum_add(yaw, yawf, dtheta_deg * 100.f);
}

}  // namespace motion
}  // namespace romi_fw

#endif  // ROMI_FW_POSE_H
