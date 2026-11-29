// MotionCore: the firmware core's motion engine (ticket 003; spec 3.7, 5, 14.3).
//
// Concrete MotionEngine, default-constructible, plain object, no heap.
// Pipeline per control cycle (10 ms): encoders -> wheel speed, fused yaw and
// pose -> reference generator (segment/jog/ramp state machine) -> wheel
// position + speed loops -> duty.
//
// Integer / fixed-point arithmetic only (ticket 018; units in motion/fixed.h):
// velocities vq (mm/s * 4096), distances nm, times us, angles micro-degrees.
#ifndef ROMI_FW_MOTION_CORE_H
#define ROMI_FW_MOTION_CORE_H

#include <stdint.h>

#include "motion/profile.h"
#include "motion/segment_queue.h"
#include "motion/wheel_pid.h"
#include "motion/yaw_fusion.h"
#include "romi_fw/engine.h"

namespace romi_fw {

// All state of MotionCore, in a base class so that the constructor can
// value-initialise it with one compact zeroing loop (a member-by-member
// initialiser list costs about 0.5 KB of flash on the 32U4).
struct MotionData {
  enum Mode : uint8_t { M_IDLE = 0, M_SEG = 1, M_RAMP = 2 };

  // ---- published state
  MotionState st_;
  SegDoneEvent ev_[motion::kEventCapacity];
  uint8_t ev_head_, ev_n_;

  // ---- configuration
  uint32_t count_nm_;       // nm per encoder count (saturated)
  uint32_t track_um_;       // track width, um (saturated)
  uint32_t enc_k_;          // wheel arc difference nm -> udeg, Q22
  uint32_t arc_k_;          // udeg -> wheel arc difference nm, Q16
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
  int32_t ref_[2];          // reference wheel velocity at the generator's time (published), vq
  int32_t refc_[2];         // the same one period earlier: what the loop tracks now, vq
  int32_t rdp_[2];          // reference travel of the period just measured, nm
  int32_t jog_left_;        // us until the jog expires
  int32_t ramp_tgt_[2], ramp_rate_[2], ramp_left_;   // vq, vq/2^20us, us
  motion::SegProfile seg_;  // segment in progress
  int32_t tau_, lim_tau_;   // us
  bool timed_out_, seg_sat_;
  bool no_hold_;            // after a timeout: ramp to rest without a position hold
  bool settling_;           // reference finished, waiting for the measurement
  int32_t to_tau_;          // timeout backstop, us from segment start
  uint8_t seg_id_;
  uint16_t seg_adv_ms_;

  // ---- wheel and yaw control
  int32_t vf_[2];           // estimated wheel velocity, vq (wheel_est)
  int32_t eps_[2];          // estimator position residual, nm
  int32_t e_[2];            // position error, nm (reference - measured)
  int32_t yint_, yvp_;      // yaw loop integral and applied differential speed, vq
  int32_t yaw_err_;         // reference heading - fused heading, as wheel arc nm
  int32_t x_rem_, y_rem_, yaw_rem_;   // pose remainders (nm, nm, udeg)
  motion::WheelPid pid_[2];
  motion::YawFusion fusion_;
  uint16_t idle_cnt_;
  uint8_t accel_hold_, sat_hold_;
};

class MotionCore : public MotionEngine, private MotionData {
 public:
  MotionCore();

  // Objects of this class are never heap-allocated. Declaring the deallocator
  // keeps the compiler-generated deleting destructor (reached through the
  // virtual destructor) from linking malloc/free into the 32U4 image.
  static void operator delete(void*) {}

  uint8_t apply(const Message& cmd) override;
  void step(uint32_t now_us, const MotionInputs& in,
            MotionOutputs* out) override;
  const MotionState& state() const override { return st_; }
  bool pop_seg_done(SegDoneEvent* ev) override;

 private:
  void cycle(uint32_t dt_us, const MotionInputs& in);
  bool landed() const;
  void advance_ref(int32_t dt, int32_t* rd);
  void seg_move(int32_t t, int32_t* rd);
  void ramp_move(int32_t t, int32_t* rd);
  void start_ramp(int32_t tl, int32_t tr);
  void start_next();
  void finish_seg(uint8_t reason);
  void end_current(uint8_t reason);
  void expire_jog();
  void push_event(uint8_t id, uint8_t reason, uint8_t flags, int16_t time_diff,
                  uint16_t overshoot);
  uint8_t depth() const;
  void refresh_state();
  void release_hold();

  uint8_t do_config(const Config& c);
  uint8_t do_jog(const Message& m);
  uint8_t do_seg(const Message& m);
  void do_stop();
  void do_estop();

};

}  // namespace romi_fw

#endif  // ROMI_FW_MOTION_CORE_H
