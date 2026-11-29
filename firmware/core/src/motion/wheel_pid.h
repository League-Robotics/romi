// Per-wheel speed loop: PI feedback with anti-windup on top of a feedforward
// duty computed by the caller (no heap, no state beyond the integrator). Fixed
// point: velocities vq, duty internally Q8.
#ifndef ROMI_FW_WHEEL_PID_H
#define ROMI_FW_WHEEL_PID_H

#include <stdint.h>

#include "motion/fixed.h"
#include "motion/motion_params.h"
#include "romi_fw/hal.h"

namespace romi_fw {
namespace motion {

class WheelPid {
 public:
  WheelPid() : i_(0) {}
  void reset() { i_ = 0; }

  // ff_q8: feedforward duty (Q8). v_cmd, v_meas in vq. dt_q20 is the step in
  // seconds * 2^20. *saturated is set when the output hit the duty limit.
  int16_t update(int32_t ff_q8, int32_t v_cmd, int32_t v_meas, uint32_t dt_q20,
                 bool* saturated, bool at_rest = false) {
    // At rest the feedforward is zero duty by construction, so whatever the
    // integrator holds is a leftover of the ramp (it would drive the wheel
    // backwards through the stop): drop it.
    if (at_rest) i_ = 0;
    const int32_t err = v_cmd - v_meas;
    // vq * Q16 gain -> duty * 256: shift = 12 + 16 - 8.
    int32_t duty = ff_q8 + mulshr(err, kKpQ16, 20) + i_;
    bool sat = false;
    if (duty > kDutyMaxQ8) { duty = kDutyMaxQ8; sat = true; }
    if (duty < -kDutyMaxQ8) { duty = -kDutyMaxQ8; sat = true; }
    // Anti-windup: integrate unless that would push further into saturation.
    if (!sat || (duty > 0) != (err > 0)) {
      // dt is clamped (62 ms) so the product stays inside 32 bits: kKiQ8 < 2^15.
      const uint32_t dt = dt_q20 < 65536u ? dt_q20 : 65536u;
      i_ += mulshr(err, static_cast<int32_t>(dt) * kKiQ8, 32);
      i_ = clamp32(i_, -kIntegralMaxQ8, kIntegralMaxQ8);
    }
    if (sat) *saturated = true;
    return static_cast<int16_t>(duty / 256);
  }

 private:
  int32_t i_;   // duty * 256
};

}  // namespace motion
}  // namespace romi_fw

#endif  // ROMI_FW_WHEEL_PID_H
