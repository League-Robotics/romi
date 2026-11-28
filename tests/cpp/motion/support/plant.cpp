#include "motion/support/plant.h"

#include <math.h>
#include <string.h>

namespace motiontest {

using namespace romi_fw;

PlantParams::PlantParams()
    : tau_s(0.05f), deadband(40.f), count_len_mm(0.1527f), track_mm(150.f),
      gyro_bias_dps(1.5f), battery_mv(7500.f) {
  gain[0] = gain[1] = 0.8f;
  dist_scale[0] = dist_scale[1] = 1.f;
}

Plant::Plant(const PlantParams& p) : p_(p), heading_deg_(0.f), imu_ok_(true) {
  for (int i = 0; i < 2; ++i) v_[i] = pos_[i] = travel_[i] = 0.f;
}

void Plant::advance(float dt, int16_t duty_l, int16_t duty_r) {
  const float duty[2] = {(float)duty_l, (float)duty_r};
  const float bat = p_.battery_mv / 7500.f;
  for (int w = 0; w < 2; ++w) {
    float d = fabsf(duty[w]) - p_.deadband;
    if (d < 0.f) d = 0.f;
    const float target = (duty[w] < 0 ? -d : d) * p_.gain[w] * bat;
    v_[w] += (target - v_[w]) * (dt / p_.tau_s);
    const float dx = v_[w] * dt * p_.dist_scale[w];   // true travel
    pos_[w] += dx;
    travel_[w] += fabsf(dx);
  }
  heading_deg_ +=
      (v_[1] * p_.dist_scale[1] - v_[0] * p_.dist_scale[0]) / p_.track_mm * dt *
      57.29578f;
}

MotionInputs Plant::inputs() const {
  MotionInputs in;
  memset(&in, 0, sizeof(in));
  // Encoders count the nominal travel (true / dist_scale).
  in.enc_l = (int32_t)floorf(pos_[0] / p_.dist_scale[0] / p_.count_len_mm);
  in.enc_r = (int32_t)floorf(pos_[1] / p_.dist_scale[1] / p_.count_len_mm);
  // True yaw rate from the true wheel speeds (CCW+), plus bias.
  const float rate_dps = (v_[1] * p_.dist_scale[1] - v_[0] * p_.dist_scale[0]) /
                         p_.track_mm * 57.29578f;
  in.gyro[2] = (int16_t)lrintf((rate_dps + p_.gyro_bias_dps) /
                               (kGyroMicroDpsPerLsb * 1e-6f));
  in.accel[2] = 16393;
  in.imu_ok = imu_ok_;
  in.battery_mv = (uint16_t)p_.battery_mv;
  return in;
}

Rig::Rig(const PlantParams& p, uint32_t t0_us) : plant(p), now_us(t0_us) {
  last_out.duty_l = last_out.duty_r = 0;
}

void Rig::run(float seconds) {
  const int n = (int)lrintf(seconds * 1000.f);
  for (int i = 0; i < n; ++i) {
    plant.advance(0.001f, last_out.duty_l, last_out.duty_r);
    now_us += 1000;
    eng.step(now_us, plant.inputs(), &last_out);
    drain();
  }
}

size_t Rig::drain() {
  size_t n = 0;
  SegDoneEvent e;
  while (eng.pop_seg_done(&e)) { events.push_back(e); ++n; }
  return n;
}

void Rig::configure(uint16_t accel) {
  eng.step(now_us, plant.inputs(), &last_out);   // start the clock
  eng.apply(make_config(accel));
  run(0.7f);                                     // gyro bias calibration
}

bool Rig::find_event(uint8_t seg_id, SegDoneEvent* out) const {
  for (size_t i = 0; i < events.size(); ++i)
    if (events[i].seg_id == seg_id) { *out = events[i]; return true; }
  return false;
}

Message make_cmd(uint8_t type, uint8_t seq) {
  Message m;
  memset(&m, 0, sizeof(m));
  m.type = type;
  m.seq = seq;
  return m;
}

Message make_config(uint16_t accel, uint32_t track_um, uint32_t count_nm,
                    uint8_t tlm, uint8_t margin) {
  Message m = make_cmd(MSG_CONFIG, 1);
  m.body.config.wheel_accel = accel;
  m.body.config.track_width = track_um;
  m.body.config.count_len = count_nm;
  m.body.config.tlm_period = tlm;
  m.body.config.timeout_margin = margin;
  return m;
}

Message make_jog(uint8_t seq, int16_t vl, int16_t vr, uint16_t time_ms) {
  Message m = make_cmd(MSG_JOG, seq);
  m.body.jog.vl = vl;
  m.body.jog.vr = vr;
  m.body.jog.time = time_ms;
  return m;
}

Message make_seg(uint8_t seq, int16_t vl, int16_t vr, uint32_t s,
                 uint16_t time_ms, bool replace) {
  Message m = make_cmd(MSG_SEG, seq);
  m.body.seg.vl = vl;
  m.body.seg.vr = vr;
  m.body.seg.s = s;
  m.body.seg.time = time_ms;
  m.body.seg.flags = replace ? kMotionFlagReplace : 0;
  return m;
}

}  // namespace motiontest
