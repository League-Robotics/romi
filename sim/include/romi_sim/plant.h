// romi_sim/plant.h -- the physical model of the Romi (spec 15.2).
//
// Pure physics, no Hal, no I/O: motor duty in, wheel speeds / encoders / pose /
// raw IMU counts out. Units are SI unless a name says otherwise. Conventions
// follow romi_fw/hal.h: x forward, y left, z up, yaw counter-clockwise.
#ifndef ROMI_SIM_PLANT_H
#define ROMI_SIM_PLANT_H

#include <stdint.h>

#include "romi_sim/rng.h"

namespace romi_sim {

struct PlantParams {
  // Motor: duty (-1000..1000) -> steady wheel surface speed.
  double max_speed_mps = 0.70;       // at duty 1000 and nominal battery
  double nominal_battery_mv = 7500;  // battery voltage at which max_speed holds
  double dead_band_duty = 60;        // |duty| <= this produces no motion
  double tau_s = 0.08;               // first-order time constant
  double gain_left = 1.0;            // left/right motor mismatch
  double gain_right = 1.0;

  // Geometry (Romi chassis, 70 mm wheels, 12 CPR x 120:1 / 4 -> 1440 counts/rev).
  double wheel_base_m = 0.141;
  double counts_per_m = 1440.0 / (3.14159265358979323846 * 0.070);

  // IMU.
  double gyro_bias_dps[3] = {0.3, -0.2, 0.4};  // constant offset
  double gyro_noise_dps = 0.1;                 // 1-sigma per sample
  double accel_noise_g = 0.003;                // 1-sigma per sample
  double pitch_rad = 0.0;                      // static tilt: nose up positive
  double roll_rad = 0.0;                       // left side up positive

  // How fast an externally pushed velocity decays (surface friction).
  double push_decay_tau_s = 0.15;
};

struct Pose {
  double x = 0, y = 0, yaw = 0;
};

class Plant {
 public:
  static constexpr double kGravity = 9.80665;

  explicit Plant(const PlantParams& p = PlantParams(), uint64_t seed = 1);

  // Back to the initial state (pose 0, wheels at rest, battery full). Faults
  // are kept (they are cleared separately); the noise generator is reseeded.
  void reset(uint64_t seed);

  // ---- inputs ------------------------------------------------------------
  void set_duty(int duty_left, int duty_right);  // clamped to +/-1000
  void set_battery_mv(double mv) { battery_mv_ = mv; }
  double battery_mv() const { return battery_mv_; }

  void set_stall(bool left, bool right) { stall_l_ = left; stall_r_ = right; }
  // factor in [0,1]: share of that wheel's motion the robot actually gains.
  void set_slip(double left, double right) { slip_l_ = left; slip_r_ = right; }
  bool stall_left() const { return stall_l_; }
  bool stall_right() const { return stall_r_; }
  double slip_left() const { return slip_l_; }
  double slip_right() const { return slip_r_; }
  // Body-frame velocity impulse the wheels did not cause (see control doc).
  void push(double vx, double vy, double omega, double duration_s);

  // ---- time --------------------------------------------------------------
  // Advance by dt seconds (internally substepped at <= 1 ms).
  void step(double dt_s);

  // ---- outputs -----------------------------------------------------------
  const Pose& pose() const { return pose_; }
  double wheel_speed_left() const { return vl_; }
  double wheel_speed_right() const { return vr_; }
  double time_s() const { return t_; }

  // Quantised encoder counts (signed, wrapping at 32 bits).
  int32_t encoder_left() const;
  int32_t encoder_right() const;

  // Raw IMU counts with bias and noise (consumes random numbers).
  void read_imu(int16_t gyro[3], int16_t accel[3]);

  // Noise-free body-frame acceleration (m/s^2, gravity included as reaction)
  // and angular rate (rad/s), for tests.
  void ideal_imu(double gyro_rad_s[3], double accel_mps2[3]) const;

  const PlantParams& params() const { return p_; }

 private:
  void substep(double dt);
  double target_speed(int duty, double gain) const;

  PlantParams p_;
  Rng rng_;

  int duty_l_, duty_r_;
  double battery_mv_;
  bool stall_l_, stall_r_;
  double slip_l_, slip_r_;

  double t_;
  double vl_, vr_;      // true wheel surface speeds
  double pos_l_, pos_r_;  // wheel travel in metres (encoders count this)
  Pose pose_;

  // Externally pushed body velocity (decays) and the accel pulse that made it.
  double ext_vx_, ext_vy_, ext_w_;
  double pulse_left_s_, pulse_ax_, pulse_ay_;

  // Last body-frame kinematics, for the accelerometer.
  double a_fwd_;        // d(forward speed)/dt from the wheels
  double v_fwd_, w_;    // forward speed and yaw rate actually achieved
};

}  // namespace romi_sim

#endif  // ROMI_SIM_PLANT_H
