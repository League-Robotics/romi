// Per-wheel speed loop: feedforward + PI with anti-windup (no heap, no state
// beyond the integrator).
#ifndef ROMI_FW_WHEEL_PID_H
#define ROMI_FW_WHEEL_PID_H

#include <stdint.h>

#include "motion/motion_params.h"
#include "romi_fw/hal.h"

namespace romi_fw {
namespace motion {

class WheelPid {
 public:
  WheelPid() : i_(0.f) {}
  void reset() { i_ = 0.f; }

  // v_cmd, v_meas in mm/s. ff_scale compensates the battery voltage.
  // *saturated is set when the output hit the duty limit.
  int16_t update(float v_cmd, float v_meas, float dt, float ff_scale,
                 bool* saturated) {
    const float err = v_cmd - v_meas;
    float duty = kFfDutyPerMmps * ff_scale * v_cmd + kKp * err + i_;
    const float lim = (float)kDutyMax;
    bool sat = false;
    if (duty > lim) { duty = lim; sat = true; }
    if (duty < -lim) { duty = -lim; sat = true; }
    // Anti-windup: integrate unless that would push further into saturation.
    if (!sat || (duty > 0.f) != (err > 0.f)) {
      i_ += kKi * err * dt;
      if (i_ > kIntegralMax) i_ = kIntegralMax;
      if (i_ < -kIntegralMax) i_ = -kIntegralMax;
    }
    if (sat) *saturated = true;
    return (int16_t)duty;
  }

 private:
  float i_;
};

}  // namespace motion
}  // namespace romi_fw

#endif  // ROMI_FW_WHEEL_PID_H
