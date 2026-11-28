// Gyro bias calibration and gyro/encoder yaw fusion.
#ifndef ROMI_FW_YAW_FUSION_H
#define ROMI_FW_YAW_FUSION_H

#include <stdint.h>

#include "motion/motion_params.h"
#include "romi_fw/engine.h"
#include "romi_fw/hal.h"

namespace romi_fw {
namespace motion {

class YawFusion {
 public:
  YawFusion() : sum_(0), n_(0), cycles_(0), bias_(0.f), calibrating_(true),
                imu_fault_(false) {}

  bool calibrating() const { return calibrating_; }
  bool imu_fault() const { return imu_fault_; }
  // True when the gyro drives the estimate this cycle.
  bool gyro_in_use() const { return !calibrating_ && !imu_fault_; }

  // One control cycle. enc_dtheta_deg is the wheel-implied heading change.
  // Returns the fused heading change, degrees (CCW positive).
  float update(const MotionInputs& in, float enc_dtheta_deg, float dt) {
    imu_fault_ = !in.imu_ok;
    if (calibrating_) {
      ++cycles_;
      if (in.imu_ok) { sum_ += in.gyro[2]; ++n_; }
      if (n_ >= kCalSamples || cycles_ >= kCalMaxCycles) {
        bias_ = n_ ? (float)sum_ / (float)n_ : 0.f;
        calibrating_ = false;
      }
      return enc_dtheta_deg;
    }
    if (imu_fault_) return enc_dtheta_deg;   // fall back to the encoders
    const float rate_dps =
        ((float)in.gyro[2] - bias_) * (kGyroMicroDpsPerLsb * 1e-6f);
    const float g = rate_dps * dt;
    return g + kFuseBeta * (enc_dtheta_deg - g);
  }

 private:
  int32_t sum_;
  uint16_t n_;
  uint16_t cycles_;
  float bias_;
  bool calibrating_;
  bool imu_fault_;
};

}  // namespace motion
}  // namespace romi_fw

#endif  // ROMI_FW_YAW_FUSION_H
