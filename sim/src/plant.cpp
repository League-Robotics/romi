#include "romi_sim/plant.h"

#include <math.h>

namespace romi_sim {

namespace {
const double kRadToDps = 57.29577951308232;
const double kMaxSubstep = 0.001;

int16_t clamp16(double v) {
  if (v > 32767.0) return 32767;
  if (v < -32768.0) return -32768;
  return static_cast<int16_t>(lround(v));
}
}  // namespace

Plant::Plant(const PlantParams& p, uint64_t seed)
    : p_(p), rng_(seed), stall_l_(false), stall_r_(false), slip_l_(1.0), slip_r_(1.0) {
  reset(seed);
}

void Plant::reset(uint64_t seed) {
  rng_.reseed(seed);
  duty_l_ = duty_r_ = 0;
  battery_mv_ = p_.nominal_battery_mv;
  t_ = 0;
  vl_ = vr_ = 0;
  pos_l_ = pos_r_ = 0;
  pose_ = Pose();
  ext_vx_ = ext_vy_ = ext_w_ = 0;
  pulse_left_s_ = pulse_ax_ = pulse_ay_ = 0;
  a_fwd_ = v_fwd_ = w_ = 0;
}

void Plant::set_duty(int l, int r) {
  duty_l_ = l > 1000 ? 1000 : (l < -1000 ? -1000 : l);
  duty_r_ = r > 1000 ? 1000 : (r < -1000 ? -1000 : r);
}

void Plant::push(double vx, double vy, double omega, double duration_s) {
  if (duration_s < 1e-3) duration_s = 1e-3;
  ext_vx_ += vx;
  ext_vy_ += vy;
  ext_w_ += omega;
  // The accelerometer sees the impulse as a constant acceleration for the
  // duration of the push; the gyro sees the resulting rate directly.
  pulse_left_s_ = duration_s;
  pulse_ax_ = vx / duration_s;
  pulse_ay_ = vy / duration_s;
}

double Plant::target_speed(int duty, double gain) const {
  const double mag = fabs(static_cast<double>(duty));
  if (mag <= p_.dead_band_duty) return 0.0;
  const double span = 1000.0 - p_.dead_band_duty;
  double v = (mag - p_.dead_band_duty) / span * p_.max_speed_mps * gain *
             (battery_mv_ / p_.nominal_battery_mv);
  return duty < 0 ? -v : v;
}

void Plant::step(double dt_s) {
  while (dt_s > 1e-12) {
    const double dt = dt_s > kMaxSubstep ? kMaxSubstep : dt_s;
    substep(dt);
    dt_s -= dt;
  }
}

void Plant::substep(double dt) {
  // First-order lag toward the target; exact for a constant target.
  const double vl0 = vl_, vr0 = vr_;
  const double k = 1.0 - exp(-dt / p_.tau_s);
  vl_ += (target_speed(duty_l_, p_.gain_left) - vl_) * k;
  vr_ += (target_speed(duty_r_, p_.gain_right) - vr_) * k;
  if (stall_l_) vl_ = 0;
  if (stall_r_) vr_ = 0;

  // Distances use the mean speed over the substep (trapezoid rule), which
  // tracks the exponential lag to second order.
  const double ml = 0.5 * (vl0 + vl_), mr = 0.5 * (vr0 + vr_);

  // Encoders count the wheel's own motion, slip or not.
  pos_l_ += ml * dt;
  pos_r_ += mr * dt;

  // The robot only gains `slip` of each wheel's motion.
  const double el = ml * slip_l_, er = mr * slip_r_;
  const double v_end = 0.5 * (vl_ * slip_l_ + vr_ * slip_r_);
  const double w_wheels = (er - el) / p_.wheel_base_m;
  a_fwd_ = (v_end - v_fwd_) / dt;
  v_fwd_ = v_end;

  // Pushed velocity decays with surface friction.
  const double decay = exp(-dt / p_.push_decay_tau_s);
  ext_vx_ *= decay;
  ext_vy_ *= decay;
  ext_w_ *= decay;
  if (pulse_left_s_ > 0) {
    pulse_left_s_ -= dt;
    if (pulse_left_s_ <= 0) pulse_left_s_ = pulse_ax_ = pulse_ay_ = 0;
  }

  w_ = (vr_ * slip_r_ - vl_ * slip_l_) / p_.wheel_base_m + ext_w_;  // rate at the end of the step
  const double wm = w_wheels + ext_w_;
  const double vx = 0.5 * (el + er) + ext_vx_, vy = ext_vy_;
  const double mid = pose_.yaw + 0.5 * wm * dt;
  const double c = cos(mid), s = sin(mid);
  pose_.x += (vx * c - vy * s) * dt;
  pose_.y += (vx * s + vy * c) * dt;
  pose_.yaw += wm * dt;
  t_ += dt;
}

int32_t Plant::encoder_left() const {
  return static_cast<int32_t>(static_cast<uint32_t>(
      static_cast<int64_t>(floor(pos_l_ * p_.counts_per_m))));
}
int32_t Plant::encoder_right() const {
  return static_cast<int32_t>(static_cast<uint32_t>(
      static_cast<int64_t>(floor(pos_r_ * p_.counts_per_m))));
}

void Plant::ideal_imu(double gyro[3], double accel[3]) const {
  gyro[0] = gyro[1] = 0;
  gyro[2] = w_;
  const double sp = sin(p_.pitch_rad), cp = cos(p_.pitch_rad);
  const double sr = sin(p_.roll_rad), cr = cos(p_.roll_rad);
  accel[0] = a_fwd_ + pulse_ax_ + kGravity * sp;
  accel[1] = v_fwd_ * w_ + pulse_ay_ + kGravity * cp * sr;
  accel[2] = kGravity * cp * cr;
}

void Plant::read_imu(int16_t gyro[3], int16_t accel[3]) {
  double g[3], a[3];
  ideal_imu(g, a);
  for (int i = 0; i < 3; ++i) {
    const double dps = g[i] * kRadToDps + p_.gyro_bias_dps[i] +
                       p_.gyro_noise_dps * rng_.normal();
    gyro[i] = clamp16(dps * 1e6 / 8750.0);            // 8.75 mdps / LSB
    const double ag = a[i] / kGravity + p_.accel_noise_g * rng_.normal();
    accel[i] = clamp16(ag * 1e6 / 61.0);              // 0.061 mg / LSB
  }
}

}  // namespace romi_sim
