// MotionCore: the firmware core's motion engine (ticket 003; spec 3.7, 5, 14.3).
//
// Concrete MotionEngine, default-constructible, plain object, no heap.
// Pipeline per control cycle (10 ms): encoders -> wheel speed, fused yaw and
// pose -> reference generator (segment/jog/ramp state machine) -> wheel
// position + speed loops -> duty.
#ifndef ROMI_FW_MOTION_CORE_H
#define ROMI_FW_MOTION_CORE_H

#include <stdint.h>

#include "motion/profile.h"
#include "motion/segment_queue.h"
#include "motion/wheel_pid.h"
#include "motion/yaw_fusion.h"
#include "romi_fw/engine.h"

namespace romi_fw {

class MotionCore : public MotionEngine {
 public:
  MotionCore();

  uint8_t apply(const Message& cmd) override;
  void step(uint32_t now_us, const MotionInputs& in,
            MotionOutputs* out) override;
  const MotionState& state() const override { return st_; }
  bool pop_seg_done(SegDoneEvent* ev) override;

 private:
  enum Mode : uint8_t { M_IDLE = 0, M_SEG = 1, M_RAMP = 2 };

  void cycle(float dt, const MotionInputs& in);
  void advance_ref(float dt, float* rd);
  void seg_move(float t, float* rd);
  void ramp_move(float t, float* rd);
  void start_ramp(float tl, float tr);
  void start_next();
  void finish_seg(uint8_t reason);
  void end_current(uint8_t reason);
  void expire_jog();
  void push_event(uint8_t id, uint8_t reason, uint8_t flags, int16_t time_diff,
                  uint16_t overshoot);
  uint8_t depth() const;
  void refresh_state();

  uint8_t do_config(const Config& c);
  uint8_t do_jog(const Message& m);
  uint8_t do_seg(const Message& m);
  void do_stop();
  void do_estop();

  // ---- published state
  MotionState st_;
  SegDoneEvent ev_[motion::kEventCapacity];
  uint8_t ev_head_, ev_n_;

  // ---- configuration
  uint32_t count_nm_;
  uint16_t accel_;
  uint8_t margin_;
  bool configured_, estop_, started_;

  // ---- timing and encoders
  uint32_t last_us_;
  int32_t last_enc_[2];
  int16_t duty_[2];

  // ---- reference generator
  motion::SegQueue q_;
  Mode mode_;
  bool jog_;
  uint8_t jog_id_;
  float ref_[2];            // reference wheel velocity, mm/s
  float jog_left_;          // s until the jog expires
  float ramp_tgt_[2], ramp_rate_[2], ramp_left_;
  motion::SegProfile seg_;  // segment in progress
  float tau_, lim_tau_;
  bool timed_out_, seg_sat_;
  uint8_t seg_id_;
  uint16_t seg_adv_ms_;

  // ---- wheel and yaw control
  float vf_[2];             // filtered measured velocity, mm/s
  float e_[2];              // position error, mm (reference - measured)
  float yaw_err_;           // reference heading - fused heading, rad
  float x_frac_, y_frac_, yaw_frac_;
  motion::WheelPid pid_[2];
  motion::YawFusion fusion_;
  uint16_t idle_cnt_;
  uint8_t accel_hold_, sat_hold_;
};

}  // namespace romi_fw

#endif  // ROMI_FW_MOTION_CORE_H
