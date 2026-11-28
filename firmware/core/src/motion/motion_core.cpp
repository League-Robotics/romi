#include "motion/motion_core.h"

#include <math.h>

#include "motion/motion_params.h"
#include "motion/pose.h"

namespace romi_fw {

using namespace motion;

namespace {

inline int16_t to_i16(float v) {
  if (v >= 32767.f) return 32767;
  if (v <= -32768.f) return -32768;
  return (int16_t)(v >= 0.f ? v + 0.5f : v - 0.5f);
}

inline float fabs_(float v) { return v < 0.f ? -v : v; }

const float kNearZero = 0.01f;

}  // namespace

MotionCore::MotionCore()
    : ev_head_(0), ev_n_(0), count_nm_(0), accel_(0), margin_(0),
      configured_(false), estop_(false), started_(false), last_us_(0),
      mode_(M_IDLE), jog_(false), jog_id_(0), jog_left_(0.f), ramp_left_(0.f),
      tau_(0.f), lim_tau_(0.f), timed_out_(false), seg_sat_(false),
      seg_id_(0), seg_adv_ms_(0), yaw_err_(0.f), x_frac_(0.f), y_frac_(0.f),
      yaw_frac_(0.f), idle_cnt_(0), accel_hold_(0), sat_hold_(0) {
  st_ = MotionState();
  for (int i = 0; i < 2; ++i) {
    last_enc_[i] = 0;
    duty_[i] = 0;
    ref_[i] = vf_[i] = e_[i] = 0.f;
    ramp_tgt_[i] = ramp_rate_[i] = 0.f;
  }
  seg_ = SegProfile();
  for (uint8_t i = 0; i < kEventCapacity; ++i) ev_[i] = SegDoneEvent();
  refresh_state();
}

// ---------------------------------------------------------------------------
// Events and state
// ---------------------------------------------------------------------------

void MotionCore::push_event(uint8_t id, uint8_t reason, uint8_t flags,
                            int16_t time_diff, uint16_t overshoot) {
  if (ev_n_ == kEventCapacity) {   // drop the oldest
    ev_head_ = (uint8_t)((ev_head_ + 1) % kEventCapacity);
    --ev_n_;
  }
  SegDoneEvent& e = ev_[(ev_head_ + ev_n_) % kEventCapacity];
  e.seg_id = id;
  e.reason = reason;
  e.flags = flags;
  e.time_diff = time_diff;
  e.overshoot = overshoot;
  ++ev_n_;
}

bool MotionCore::pop_seg_done(SegDoneEvent* ev) {
  if (ev_n_ == 0) return false;
  *ev = ev_[ev_head_];
  ev_head_ = (uint8_t)((ev_head_ + 1) % kEventCapacity);
  --ev_n_;
  return true;
}

uint8_t MotionCore::depth() const {
  return (uint8_t)(q_.size() + ((mode_ == M_SEG || jog_) ? 1 : 0));
}

void MotionCore::refresh_state() {
  st_.vel_l = to_i16(vf_[0]);
  st_.vel_r = to_i16(vf_[1]);
  st_.ref_l = to_i16(ref_[0]);
  st_.ref_r = to_i16(ref_[1]);
  st_.seg_id = mode_ == M_SEG ? seg_id_ : (jog_ ? jog_id_ : 0);
  st_.queue = depth();
  uint16_t f = 0;
  if (estop_) f |= FLAG_ESTOP_LATCHED;
  const bool moving = mode_ != M_IDLE || fabs_(ref_[0]) > kNearZero ||
                      fabs_(ref_[1]) > kNearZero ||
                      fabs_(vf_[0]) > kStoppedMmps ||
                      fabs_(vf_[1]) > kStoppedMmps;
  if (moving) f |= FLAG_MOVING;
  if (accel_hold_) f |= FLAG_ACCEL_LIMITED;
  if (sat_hold_) f |= FLAG_SATURATED;
  if (fusion_.calibrating()) f |= FLAG_GYRO_CALIBRATING;
  if (configured_) f |= FLAG_CONFIGURED;
  if (jog_) f |= FLAG_JOG_ACTIVE;
  if (fusion_.imu_fault()) f |= FLAG_IMU_FAULT;
  st_.flags = f;
}

// ---------------------------------------------------------------------------
// Commands
// ---------------------------------------------------------------------------

uint8_t MotionCore::apply(const Message& m) {
  uint8_t st = ST_OK;
  switch (m.type) {
    case MSG_CONFIG: st = do_config(m.body.config); break;
    case MSG_SET_POSE:
      st_.x = m.body.set_pose.x;
      st_.y = m.body.set_pose.y;
      st_.yaw = m.body.set_pose.yaw;
      x_frac_ = y_frac_ = yaw_frac_ = 0.f;
      break;
    case MSG_STOP: do_stop(); break;
    case MSG_ESTOP: do_estop(); break;
    case MSG_ESTOP_CLEAR:
      estop_ = false;
      e_[0] = e_[1] = 0.f;
      yaw_err_ = 0.f;
      idle_cnt_ = 0;
      break;
    case MSG_JOG: st = do_jog(m); break;
    case MSG_SEG: st = do_seg(m); break;
    default: st = ST_UNKNOWN_TYPE; break;
  }
  refresh_state();
  return st;
}

uint8_t MotionCore::do_config(const Config& c) {
  if (c.wheel_accel == 0 || c.track_width == 0 || c.count_len == 0 ||
      c.tlm_period == 0)
    return ST_BAD_ARGUMENT;
  accel_ = c.wheel_accel;
  st_.track_width = c.track_width;
  count_nm_ = c.count_len;
  margin_ = c.timeout_margin;
  configured_ = true;
  return ST_OK;
}

void MotionCore::end_current(uint8_t reason) {
  if (mode_ == M_SEG) {
    const int32_t actual = (int32_t)(tau_ * 1000.f + 0.5f);
    int32_t td = actual - (int32_t)seg_adv_ms_;
    uint8_t fl = 0;
    if (seg_.limited) fl |= SEGFLAG_ACCEL_LIMITED;
    if (seg_sat_) fl |= SEGFLAG_SATURATED;
    push_event(seg_id_, reason, fl, to_i16((float)td), 0);
    mode_ = M_IDLE;
  } else if (jog_) {
    push_event(jog_id_, reason, 0, 0, 0);
    jog_ = false;
    mode_ = M_IDLE;
  }
}

void MotionCore::do_stop() {
  end_current(REASON_STOPPED);
  q_.clear();
  mode_ = M_IDLE;
  if (accel_ > 0 && (fabs_(ref_[0]) > kNearZero || fabs_(ref_[1]) > kNearZero)) {
    start_ramp(0.f, 0.f);
  } else {
    ref_[0] = ref_[1] = 0.f;
  }
}

void MotionCore::do_estop() {
  end_current(REASON_ESTOP);
  q_.clear();
  mode_ = M_IDLE;
  ref_[0] = ref_[1] = 0.f;
  e_[0] = e_[1] = 0.f;
  yaw_err_ = 0.f;
  pid_[0].reset();
  pid_[1].reset();
  duty_[0] = duty_[1] = 0;
  estop_ = true;
}

uint8_t MotionCore::do_jog(const Message& m) {
  if (estop_) return ST_ESTOPPED;
  if (!configured_) return ST_NOT_CONFIGURED;
  const Jog& j = m.body.jog;
  if (j.time == 0) return ST_BAD_ARGUMENT;
  end_current(REASON_REPLACED);
  q_.clear();
  jog_ = true;
  jog_id_ = m.seq;
  jog_left_ = (float)j.time * 0.001f;
  start_ramp((float)j.vl, (float)j.vr);
  return ST_OK;
}

uint8_t MotionCore::do_seg(const Message& m) {
  if (estop_) return ST_ESTOPPED;
  if (!configured_) return ST_NOT_CONFIGURED;
  const Seg& s = m.body.seg;
  const bool replace = (s.flags & kMotionFlagReplace) != 0;
  if (s.s == 0) return ST_BAD_ARGUMENT;
  if (!replace && depth() >= kQueueCapacity) return ST_QUEUE_FULL;

  // Start velocity the segment will have (commanded; spec 5).
  float p0[2] = {ref_[0], ref_[1]};
  if (!replace) {
    if (q_.size() > 0) {
      p0[0] = q_.back().vl;
      p0[1] = q_.back().vr;
    } else if (mode_ == M_SEG) {
      p0[0] = seg_.v1[0];
      p0[1] = seg_.v1[1];
    }
  }
  const float v1[2] = {(float)s.vl, (float)s.vr};
  if (fabs_(p0[0]) + fabs_(p0[1]) + fabs_(v1[0]) + fabs_(v1[1]) < kNearZero)
    return ST_REST_TO_REST;
  for (int w = 0; w < 2; ++w)
    if ((p0[w] > kNearZero && v1[w] < 0.f) || (p0[w] < -kNearZero && v1[w] > 0.f))
      return ST_REVERSAL;

  if (replace || jog_) {
    end_current(REASON_REPLACED);
    if (replace) q_.clear();
  }
  QSeg qs;
  qs.vl = s.vl;
  qs.vr = s.vr;
  qs.s = s.s;
  qs.time = s.time;
  qs.id = m.seq;
  q_.push(qs);
  if (mode_ != M_SEG) start_next();
  return ST_OK;
}

// ---------------------------------------------------------------------------
// Reference generator
// ---------------------------------------------------------------------------

void MotionCore::start_ramp(float tl, float tr) {
  ramp_tgt_[0] = tl;
  ramp_tgt_[1] = tr;
  const float d0 = tl - ref_[0], d1 = tr - ref_[1];
  float dmax = fabs_(d0) > fabs_(d1) ? fabs_(d0) : fabs_(d1);
  if (dmax < kNearZero || accel_ == 0) {
    ramp_left_ = 0.f;
    ramp_rate_[0] = ramp_rate_[1] = 0.f;
    ref_[0] = tl;
    ref_[1] = tr;
  } else {
    ramp_left_ = dmax / (float)accel_;   // wheels scaled to arrive together
    ramp_rate_[0] = d0 / ramp_left_;
    ramp_rate_[1] = d1 / ramp_left_;
  }
  mode_ = M_RAMP;
}

void MotionCore::start_next() {
  QSeg q;
  while (q_.pop(&q)) {
    if (plan_segment(&seg_, ref_[0], ref_[1], q.vl, q.vr, q.s, (float)accel_)) {
      seg_id_ = q.id;
      seg_adv_ms_ = q.time;
      tau_ = 0.f;
      timed_out_ = false;
      lim_tau_ = seg_.tau_end;
      if (q.time > 0) {
        const float to = (float)q.time * (float)(100u + margin_) * 1e-5f;
        if (to < seg_.tau_end) { lim_tau_ = to; timed_out_ = true; }
      }
      seg_sat_ = false;
      mode_ = M_SEG;
      return;
    }
    push_event(q.id, REASON_DONE, 0, 0, 0);   // nothing to run
  }
  // Rule 5.5(5): empty queue at non-zero velocity -> ramp to zero.
  if (fabs_(ref_[0]) > kNearZero || fabs_(ref_[1]) > kNearZero) {
    start_ramp(0.f, 0.f);
  } else {
    ref_[0] = ref_[1] = 0.f;
    mode_ = M_IDLE;
  }
}

void MotionCore::seg_move(float t, float* rd) {
  for (int w = 0; w < 2; ++w) {
    const float va = profile_velocity(seg_, w, tau_);
    const float vb = profile_velocity(seg_, w, tau_ + t);
    rd[w] += 0.5f * (va + vb) * t;
    ref_[w] = vb;
  }
  tau_ += t;
}

void MotionCore::finish_seg(uint8_t reason) {
  if (reason == REASON_DONE) {
    // Snap to the end velocity actually reached (rule 5.5(1)).
    for (int w = 0; w < 2; ++w)
      ref_[w] = seg_.limited && !seg_.zero_end
                    ? profile_velocity(seg_, w, seg_.tau_end)
                    : seg_.v1[w];
  }
  const int32_t actual = (int32_t)(tau_ * 1000.f + 0.5f);
  uint8_t fl = 0;
  if (seg_.limited) fl |= SEGFLAG_ACCEL_LIMITED;
  if (seg_sat_) fl |= SEGFLAG_SATURATED;
  uint16_t over = 0;
  if (reason == REASON_DONE && seg_.overshoot_mm > 0.f) {
    fl |= SEGFLAG_OVERSHOOT;
    const float o = seg_.overshoot_mm * 10.f + 0.5f;
    over = o > 65535.f ? 65535 : (uint16_t)o;
  }
  push_event(seg_id_, reason, fl,
             to_i16((float)(actual - (int32_t)seg_adv_ms_)), over);
  mode_ = M_IDLE;
  start_next();
}

void MotionCore::ramp_move(float t, float* rd) {
  float tr = t < ramp_left_ ? t : ramp_left_;
  if (tr > 0.f) {
    for (int w = 0; w < 2; ++w) {
      const float va = ref_[w];
      ref_[w] += ramp_rate_[w] * tr;
      rd[w] += 0.5f * (va + ref_[w]) * tr;
    }
    ramp_left_ -= tr;
    if (ramp_left_ <= 0.f) {
      ramp_left_ = 0.f;
      ref_[0] = ramp_tgt_[0];
      ref_[1] = ramp_tgt_[1];
    }
  }
  const float th = t - tr;
  if (th > 0.f) {
    rd[0] += ref_[0] * th;
    rd[1] += ref_[1] * th;
  }
}

void MotionCore::expire_jog() {
  push_event(jog_id_, REASON_EXPIRED, 0, 0, 0);
  jog_ = false;
  start_ramp(0.f, 0.f);
}

void MotionCore::advance_ref(float dt, float* rd) {
  float rem = dt;
  for (int guard = 0; guard < 8 && rem > 0.f; ++guard) {
    if (mode_ == M_IDLE) return;
    if (mode_ == M_SEG) {
      const float to_end = lim_tau_ - tau_;
      if (rem < to_end) {
        seg_move(rem, rd);
        return;
      }
      if (to_end > 0.f) seg_move(to_end, rd);
      rem -= to_end > 0.f ? to_end : 0.f;
      tau_ = lim_tau_;
      finish_seg(timed_out_ ? REASON_TIMEOUT : REASON_DONE);
      continue;
    }
    // M_RAMP: a jog (held until it expires) or a plain ramp to zero.
    float t = rem;
    if (jog_ && jog_left_ < t) t = jog_left_;
    ramp_move(t, rd);
    rem -= t;
    if (jog_) {
      jog_left_ -= t;
      if (jog_left_ <= 0.f) expire_jog();
    } else if (ramp_left_ <= 0.f) {
      mode_ = M_IDLE;
    }
  }
}

// ---------------------------------------------------------------------------
// Control cycle
// ---------------------------------------------------------------------------

void MotionCore::step(uint32_t now_us, const MotionInputs& in,
                      MotionOutputs* out) {
  st_.enc_l = in.enc_l;
  st_.enc_r = in.enc_r;
  for (int i = 0; i < 3; ++i) {
    st_.gyro[i] = in.gyro[i];
    st_.accel[i] = in.accel[i];
  }
  if (!in.imu_ok && st_.i2c_errors != 0xFFFF) ++st_.i2c_errors;

  if (!started_) {
    started_ = true;
    last_us_ = now_us;
    last_enc_[0] = in.enc_l;
    last_enc_[1] = in.enc_r;
  }
  const uint32_t el = now_us - last_us_;
  if (el >= kControlPeriodUs) {
    last_us_ = now_us;
    float dt = (float)el * 1e-6f;
    if (dt > kMaxDt) dt = kMaxDt;
    cycle(dt, in);
  }
  out->duty_l = duty_[0];
  out->duty_r = duty_[1];
}

void MotionCore::cycle(float dt, const MotionInputs& in) {
  const int32_t dc[2] = {(int32_t)((uint32_t)in.enc_l - (uint32_t)last_enc_[0]),
                         (int32_t)((uint32_t)in.enc_r - (uint32_t)last_enc_[1])};
  last_enc_[0] = in.enc_l;
  last_enc_[1] = in.enc_r;

  const bool cfg = configured_;
  const float count_mm = (float)count_nm_ * 1e-6f;
  const float track_mm = (float)st_.track_width * 1e-3f;
  float dm[2] = {0.f, 0.f};      // measured wheel travel this cycle, mm
  float enc_dth = 0.f;
  if (cfg) {
    dm[0] = (float)dc[0] * count_mm;
    dm[1] = (float)dc[1] * count_mm;
    enc_dth = (dm[1] - dm[0]) / track_mm * 57.29578f;
  }
  const float fdth = fusion_.update(in, enc_dth, dt);
  if (cfg) {
    pose_advance(&st_.x, &x_frac_, &st_.y, &y_frac_, &st_.yaw, &yaw_frac_,
                 0.5f * (dm[0] + dm[1]), fdth);
  }
  for (int w = 0; w < 2; ++w)
    vf_[w] += kVelFilter * (dm[w] / dt - vf_[w]);

  // Reference. Held while the gyro bias is being measured.
  float rd[2] = {0.f, 0.f};
  if (cfg && !estop_ && !fusion_.calibrating()) advance_ref(dt, rd);

  bool sat = false;
  if (!cfg || estop_) {
    e_[0] = e_[1] = 0.f;
    yaw_err_ = 0.f;
    pid_[0].reset();
    pid_[1].reset();
    duty_[0] = duty_[1] = 0;
  } else {
    for (int w = 0; w < 2; ++w) {
      e_[w] += rd[w] - dm[w];
      if (e_[w] > kPosErrMax) e_[w] = kPosErrMax;
      if (e_[w] < -kPosErrMax) e_[w] = -kPosErrMax;
    }
    // Close yaw on the fused heading: shift the wheel position targets
    // differentially so the gyro-measured heading follows the reference.
    if (fusion_.gyro_in_use()) {
      yaw_err_ += (rd[1] - rd[0]) / track_mm - fdth * 0.01745329f;
      const float dyc = kKyaw * yaw_err_ * track_mm * dt;
      e_[0] -= 0.5f * dyc;
      e_[1] += 0.5f * dyc;
    } else {
      yaw_err_ = 0.f;
    }
    const bool idle = mode_ == M_IDLE;
    if (idle) {
      if (idle_cnt_ < 0xFFFF) ++idle_cnt_;
    } else {
      idle_cnt_ = 0;
    }
    if (idle && idle_cnt_ >= kIdleReleaseCycles) {
      // Settled (or gave up): release the hold, motors off.
      e_[0] = e_[1] = 0.f;
      yaw_err_ = 0.f;
      pid_[0].reset();
      pid_[1].reset();
      duty_[0] = duty_[1] = 0;
    } else {
      const float scale =
          in.battery_mv ? kNominalBatteryMv / (float)in.battery_mv : 1.f;
      const float hold_thr = 0.8f * count_mm;
      for (int w = 0; w < 2; ++w) {
        if (idle && fabs_(e_[w]) < hold_thr) {
          duty_[w] = 0;
          continue;
        }
        float corr = (idle ? kKposHold : kKpos) * e_[w];
        if (corr > kPosCorrMax) corr = kPosCorrMax;
        if (corr < -kPosCorrMax) corr = -kPosCorrMax;
        duty_[w] = pid_[w].update(ref_[w] + corr, vf_[w], dt, scale, &sat);
      }
    }
  }

  if (sat) {
    sat_hold_ = kFlagHoldCycles;
    if (mode_ == M_SEG) seg_sat_ = true;
  } else if (sat_hold_) {
    --sat_hold_;
  }
  if (mode_ == M_SEG && seg_.limited) {
    accel_hold_ = kFlagHoldCycles;
  } else if (accel_hold_) {
    --accel_hold_;
  }
  refresh_state();
}

}  // namespace romi_fw
