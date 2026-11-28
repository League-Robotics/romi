// Control-quality bench (ticket 019): the real MotionCore stepped in virtual
// time against the SIMULATOR's plant (romi_sim::Plant: first-order motor with
// dead band, battery scaling, quantised encoders, gyro noise), exactly as the
// sim facade drives it (1 ms ticks: plant step, then engine step).
//
// Every metric is taken on the TRUE wheel surface speed from the plant
// (ground truth, what the floor sees) and also on the speed the firmware
// reports in telemetry (what the charts show).
#ifndef ROMI_TEST_CONTROL_BENCH_H
#define ROMI_TEST_CONTROL_BENCH_H

#include <math.h>
#include <stdint.h>
#include <string.h>

#include <vector>

#include "motion/motion_core.h"
#include "motion/motion_params.h"
#include "romi_fw/engine.h"
#include "romi_sim/plant.h"

namespace ctlbench {

// Plant variation of the robustness sweep (all factors, 1.0 = default plant).
struct Variation {
  double tau;         // motor time constant factor
  double gain;        // motor gain factor (both wheels)
  double battery_mv;  // absolute battery voltage
  double mismatch;    // right gain = left gain * (1 + mismatch)
  double deadband;    // dead band factor
  Variation() : tau(1), gain(1), battery_mv(7500), mismatch(0), deadband(1) {}
};

struct Sample {
  double t;            // seconds since the move command
  double ref[2];       // reference wheel speed (telemetry, mm/s)
  double est[2];       // firmware's measured speed (telemetry, mm/s)
  double tru[2];       // true wheel speed (mm/s)
};

struct Bench {
  romi_sim::Plant plant;
  romi_fw::MotionCore eng;
  romi_fw::MotionOutputs out;
  uint32_t now_us;
  std::vector<Sample> tr;
  bool record;
  double t0;
  int gyro_hold_ms;            // >1: the IMU sample is only refreshed this often
  romi_fw::MotionInputs held_;
  long ticks_;

  explicit Bench(const Variation& v = Variation(), uint16_t accel = 1000)
      : plant(make_params(v)), now_us(1000), record(false), t0(0), gyro_hold_ms(1), ticks_(0) {
    out.duty_l = out.duty_r = 0;
    plant.set_battery_mv(v.battery_mv);
    tick();   // start the clock
    romi_fw::Message m;
    memset(&m, 0, sizeof(m));
    m.type = romi_fw::MSG_CONFIG;
    m.body.config.wheel_accel = accel;
    m.body.config.track_width = 141000;
    m.body.config.count_len = 152714;
    m.body.config.tlm_period = 20;
    m.body.config.timeout_margin = 50;
    eng.apply(m);
    run(0.7);   // gyro bias calibration
  }

  static romi_sim::PlantParams make_params(const Variation& v) {
    romi_sim::PlantParams p;
    p.tau_s *= v.tau;
    p.max_speed_mps *= v.gain;
    p.dead_band_duty *= v.deadband;
    p.gain_right = p.gain_left * (1.0 + v.mismatch);
    return p;
  }

  void tick() {
    plant.step(0.001);
    now_us += 1000;
    romi_fw::MotionInputs in;
    memset(&in, 0, sizeof(in));
    in.enc_l = plant.encoder_left();
    in.enc_r = plant.encoder_right();
    plant.read_imu(in.gyro, in.accel);
    in.imu_ok = true;
    if (gyro_hold_ms > 1) {   // stale IMU: keep the last fresh sample between refreshes
      if (ticks_ % gyro_hold_ms == 0) memcpy(held_.gyro, in.gyro, sizeof(in.gyro));
      memcpy(in.gyro, held_.gyro, sizeof(in.gyro));
    }
    ++ticks_;
    in.battery_mv = static_cast<uint16_t>(plant.battery_mv());
    eng.step(now_us, in, &out);
    plant.set_duty(out.duty_l, out.duty_r);
    if (record) {
      const romi_fw::MotionState& s = eng.state();
      Sample x;
      x.t = plant.time_s() - t0;
      x.ref[0] = s.ref_l; x.ref[1] = s.ref_r;
      x.est[0] = s.vel_l; x.est[1] = s.vel_r;
      x.tru[0] = plant.wheel_speed_left() * 1000.0;
      x.tru[1] = plant.wheel_speed_right() * 1000.0;
      tr.push_back(x);
    }
  }

  void run(double seconds) {
    const int n = static_cast<int>(seconds * 1000.0 + 0.5);
    for (int i = 0; i < n; ++i) tick();
  }

  uint8_t seg(int vl, int vr, double s_mm_sum, bool replace = false) {
    romi_fw::Message m;
    memset(&m, 0, sizeof(m));
    m.type = romi_fw::MSG_SEG;
    m.seq = ++seq_;
    m.body.seg.vl = static_cast<int16_t>(vl);
    m.body.seg.vr = static_cast<int16_t>(vr);
    m.body.seg.s = static_cast<uint32_t>(s_mm_sum * 10.0 + 0.5);
    m.body.seg.flags = replace ? romi_fw::kMotionFlagReplace : 0;
    return eng.apply(m);
  }

  // A move of wheel speeds (vl, vr): accelerate, cruise, decelerate as three
  // chained segments. `leg_mm` = travel of the faster wheel in the cruise leg.
  // Ends with the reference at rest; runs until `total_s` after the command.
  void move(int vl, int vr, double cruise_mm, double total_s, uint16_t accel = 1000) {
    const double vmax = fmax(fabs((double)vl), fabs((double)vr));
    const double acc_mm = vmax * vmax / (2.0 * accel);   // per fast wheel
    const double sum_acc = acc_mm * (fabs((double)vl) + fabs((double)vr)) / vmax;
    const double sum_cr = cruise_mm * (fabs((double)vl) + fabs((double)vr)) / vmax;
    tr.clear();
    t0 = plant.time_s();
    record = true;
    seg(vl, vr, sum_acc);
    seg(vl, vr, sum_cr);
    seg(0, 0, sum_acc);
    run(total_s);
    record = false;
  }

 private:
  uint8_t seq_ = 0;
};

// ---- metrics ----------------------------------------------------------------

struct Metrics {
  double over_true, over_est;     // peak / cruise - 1 before the stop starts
  double rev_true, rev_est;       // peak reversal / cruise during the stop
  double settle_s_true;           // ref==0 -> |v| <= 5 mm/s for good, seconds
  double lag_true_ms, lag_est_ms; // worst ramp-up lag, ms
  double cruise_err;              // mean |v_true - ref| / cruise, steady state
  double cruise_err_est;
  double vmax_true;
};

// Evaluate wheel `w` (sign-normalised so the cruise is positive) of a move
// recorded in `tr`. cruise = commanded cruise speed (mm/s, positive).
inline Metrics evaluate(const std::vector<Sample>& tr, int w, double sign,
                        double cruise, double accel) {
  Metrics m;
  memset(&m, 0, sizeof(m));
  // Phases from the reference: ramp-up ends when ref first reaches cruise;
  // stop begins when ref first drops below cruise afterwards.
  size_t i_top = 0, i_dec = tr.size(), i_zero = tr.size();
  for (size_t i = 0; i < tr.size(); ++i)
    if (sign * tr[i].ref[w] >= cruise - 0.6) { i_top = i; break; }
  for (size_t i = i_top; i < tr.size(); ++i)
    if (sign * tr[i].ref[w] < cruise - 0.6) { i_dec = i; break; }
  for (size_t i = i_dec; i < tr.size(); ++i)
    if (sign * tr[i].ref[w] <= 0.6) { i_zero = i; break; }
  for (size_t i = 0; i < i_dec; ++i) {
    const double vt = sign * tr[i].tru[w], ve = sign * tr[i].est[w];
    if (vt > m.vmax_true) m.vmax_true = vt;
    if (ve / cruise - 1 > m.over_est) m.over_est = ve / cruise - 1;
  }
  m.over_true = m.vmax_true / cruise - 1;
  if (m.over_true < 0) m.over_true = 0;
  for (size_t i = i_dec; i < tr.size(); ++i) {
    const double vt = sign * tr[i].tru[w], ve = sign * tr[i].est[w];
    if (-vt / cruise > m.rev_true) m.rev_true = -vt / cruise;
    if (-ve / cruise > m.rev_est) m.rev_est = -ve / cruise;
  }
  // Settling: last time after the reference reached zero that |v| > 5 mm/s.
  double last_bad = tr.empty() ? 0 : tr[i_zero < tr.size() ? i_zero : tr.size() - 1].t;
  const double t_zero = i_zero < tr.size() ? tr[i_zero].t : tr.back().t;
  for (size_t i = i_zero; i < tr.size(); ++i)
    if (fabs(tr[i].tru[w]) > 5.0) last_bad = tr[i].t;
  m.settle_s_true = last_bad > t_zero ? last_bad - t_zero : 0;
  // Ramp lag: (ref - v) / accel over the ramp from 20% of its time onward
  // (the very start is the unavoidable actuator lag; real ff makes it small).
  double lt = 0, le = 0;
  for (size_t i = 0; i < i_top; ++i) {
    if (sign * tr[i].ref[w] < 0.2 * cruise) continue;
    const double r = sign * tr[i].ref[w];
    const double l1 = (r - sign * tr[i].tru[w]) / accel * 1000.0;
    const double l2 = (r - sign * tr[i].est[w]) / accel * 1000.0;
    if (l1 > lt) lt = l1;
    if (l2 > le) le = l2;
  }
  m.lag_true_ms = lt;
  m.lag_est_ms = le;
  // Cruise error: mean over the second half of the cruise phase.
  const size_t a = i_top + (i_dec - i_top) / 2;
  double st = 0, se = 0;
  size_t n = 0;
  for (size_t i = a; i < i_dec; ++i, ++n) {
    st += fabs(sign * tr[i].tru[w] - cruise);
    se += fabs(sign * tr[i].est[w] - cruise);
  }
  m.cruise_err = n ? st / n / cruise : 0;
  m.cruise_err_est = n ? se / n / cruise : 0;
  return m;
}

}  // namespace ctlbench

#endif
