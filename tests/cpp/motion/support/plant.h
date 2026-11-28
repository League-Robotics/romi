// In-test plant for the motion engine: first-order motor model with dead
// band, battery scaling and left/right mismatch, an encoder quantiser, a
// gyro with bias, and ground-truth differential-drive pose. Virtual time only.
#ifndef ROMI_TEST_MOTION_PLANT_H
#define ROMI_TEST_MOTION_PLANT_H

#include <stdint.h>
#include <vector>

#include "motion/motion_core.h"
#include "romi_fw/engine.h"

namespace motiontest {

struct PlantParams {
  PlantParams();
  float gain[2];         // steady-state mm/s per duty count (after dead band)
  float tau_s;           // motor time constant
  float deadband;        // duty counts that produce no motion
  float dist_scale[2];   // true travel per counted mm (wheel diameter error)
  float count_len_mm;    // true encoder resolution (mm per count)
  float track_mm;        // true track width
  float gyro_bias_dps;
  float battery_mv;
};

class Plant {
 public:
  explicit Plant(const PlantParams& p);

  // 1 ms physics step with the given duty held.
  void advance(float dt, int16_t duty_l, int16_t duty_r);
  romi_fw::MotionInputs inputs() const;

  void set_imu_ok(bool ok) { imu_ok_ = ok; }
  void set_battery_mv(float mv) { p_.battery_mv = mv; }

  float travel(int w) const { return travel_[w]; }      // |true| path, mm
  float signed_travel(int w) const { return pos_[w]; }  // true signed, mm
  float heading_deg() const { return heading_deg_; }    // truth, CCW+
  float vel(int w) const { return v_[w]; }

 private:
  PlantParams p_;
  float v_[2], pos_[2], travel_[2];
  float heading_deg_;
  bool imu_ok_;
};

// Engine + plant stepped in virtual time. Polls the engine every 1 ms; the
// engine decides when its 10 ms cycle is due.
class Rig {
 public:
  explicit Rig(const PlantParams& p = PlantParams(), uint32_t t0_us = 1000);

  romi_fw::MotionCore eng;
  Plant plant;
  uint32_t now_us;
  romi_fw::MotionOutputs last_out;
  std::vector<romi_fw::SegDoneEvent> events;   // every event popped so far

  uint8_t send(const romi_fw::Message& m) { return eng.apply(m); }
  void run(float seconds);               // advance virtual time
  void configure(uint16_t accel = 1000); // CONFIG and wait out calibration
  const romi_fw::MotionState& st() const { return eng.state(); }
  // Net forward travel of both wheels (signed, so a brief reversal counts).
  float sum_travel() const { return plant.signed_travel(0) + plant.signed_travel(1); }
  bool find_event(uint8_t seg_id, romi_fw::SegDoneEvent* out) const;
  size_t drain();                        // pop pending events into `events`
};

romi_fw::Message make_config(uint16_t accel = 1000, uint32_t track_um = 150000,
                             uint32_t count_nm = 152700, uint8_t tlm = 20,
                             uint8_t margin = 25);
romi_fw::Message make_jog(uint8_t seq, int16_t vl, int16_t vr, uint16_t time_ms);
romi_fw::Message make_seg(uint8_t seq, int16_t vl, int16_t vr, uint32_t s,
                          uint16_t time_ms, bool replace = false);
romi_fw::Message make_cmd(uint8_t type, uint8_t seq = 1);

}  // namespace motiontest

#endif
