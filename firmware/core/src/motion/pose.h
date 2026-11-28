// Pose accumulation. x, y (0.1 mm) and yaw (0.01 deg) are the wire values; a
// remainder in nm / micro-degrees keeps tiny per-cycle increments from being
// lost at large magnitudes.
#ifndef ROMI_FW_POSE_H
#define ROMI_FW_POSE_H

#include <stdint.h>

#include "motion/fixed.h"

namespace romi_fw {
namespace motion {

// Add `v` to a (whole, remainder) pair where one whole unit is `unit` of the
// remainder's unit.
inline void accum_add(int32_t* whole, int32_t* rem, int32_t v, int32_t unit) {
  const int32_t f = *rem + v;
  const int32_t i = f / unit;
  *whole += i;
  *rem = f - i * unit;
}

// Advance x, y by dist_nm travelled along the mid-step heading and yaw by
// dtheta_udeg (the step's heading change). xr, yr are nm remainders (unit
// 1e5 nm = 0.1 mm), yawr a micro-degree remainder (unit 1e4 = 0.01 deg).
inline void pose_advance(int32_t* x, int32_t* xr, int32_t* y, int32_t* yr,
                         int32_t* yaw, int32_t* yawr, int32_t dist_nm,
                         int32_t dtheta_udeg) {
  const int32_t mid =
      (*yaw % 36000L) * 10000L + *yawr + dtheta_udeg / 2;   // micro-degrees
  accum_add(x, xr, mulshr(dist_nm, cos_q15(mid), 15), 100000L);
  accum_add(y, yr, mulshr(dist_nm, sin_q15(mid), 15), 100000L);
  accum_add(yaw, yawr, dtheta_udeg, 10000L);
}

}  // namespace motion
}  // namespace romi_fw

#endif  // ROMI_FW_POSE_H
