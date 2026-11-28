// Gyro bias calibration and gyro/encoder yaw fusion (fixed point: heading
// changes in micro-degrees, time in microseconds).
#ifndef ROMI_FW_YAW_FUSION_H
#define ROMI_FW_YAW_FUSION_H

#include <stdint.h>

#include "motion/fixed.h"
#include "motion/motion_params.h"
#include "romi_fw/engine.h"
#include "romi_fw/hal.h"

namespace romi_fw {
namespace motion {

// Micro-degrees per (raw gyro count * us), Q20: 8.75 mdps/LSB = 0.00875
// udeg per count and us.
constexpr int32_t kGyroUdegPerCountUsQ20 =
    Q(kGyroMicroDpsPerLsb * 1e-6, 20);

static_assert(kGyroUdegPerCountUsQ20 == 9175, "gyro scale differs between targets");

class YawFusion {
 public:
  YawFusion() : sum_(0), n_(0), cycles_(0), bias_q4_(0), calibrating_(true),
                imu_fault_(false) {}

  bool calibrating() const { return calibrating_; }
  bool imu_fault() const { return imu_fault_; }
  // True when the gyro drives the estimate this cycle.
  bool gyro_in_use() const { return !calibrating_ && !imu_fault_; }

  // One control cycle. enc_dtheta_udeg is the wheel-implied heading change.
  // Returns the fused heading change, micro-degrees (CCW positive).
  int32_t update(const MotionInputs& in, int32_t enc_dtheta_udeg,
                 uint32_t dt_us) {
    imu_fault_ = !in.imu_ok;
    if (calibrating_) {
      ++cycles_;
      if (in.imu_ok) { sum_ += in.gyro[2]; ++n_; }
      if (n_ >= kCalSamples || cycles_ >= kCalMaxCycles) {
        bias_q4_ = n_ ? (sum_ * 16 + (sum_ >= 0 ? n_ / 2 : -(n_ / 2))) /
                            static_cast<int32_t>(n_)
                      : 0;
        calibrating_ = false;
      }
      return enc_dtheta_udeg;
    }
    if (imu_fault_) return enc_dtheta_udeg;   // fall back to the encoders
    const int32_t raw_q4 = static_cast<int32_t>(in.gyro[2]) * 16 - bias_q4_;
    const int32_t g = mulshr(raw_q4,
                             static_cast<int32_t>(dt_us) * kGyroUdegPerCountUsQ20,
                             24);
    return g + mulshr(enc_dtheta_udeg - g, kFuseBetaQ16, 16);
  }

 private:
  int32_t sum_;
  uint16_t n_;
  uint16_t cycles_;
  int32_t bias_q4_;   // raw counts * 16
  bool calibrating_;
  bool imu_fault_;
};

}  // namespace motion
}  // namespace romi_fw

#endif  // ROMI_FW_YAW_FUSION_H
