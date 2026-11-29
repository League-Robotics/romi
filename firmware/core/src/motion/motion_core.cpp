#include "motion/motion_core.h"

#include "motion/fixed.h"
#include "motion/motion_params.h"
#include "motion/pose.h"

namespace romi_fw {

using namespace motion;

namespace {

inline int32_t vq32(int16_t mmps) { return static_cast<int32_t>(mmps) * kVqOne; }

// Rounded milliseconds from microseconds.
inline int32_t us_to_ms(int32_t us) { return (us + 500) / 1000; }

inline int16_t sat_i16(int32_t v) {
  return static_cast<int16_t>(clamp32(v, -32768, 32767));
}

}  // namespace

// MotionData() value-initialises (zeroes) every field; the only non-zero start
// state is what refresh_state() publishes (e.g. the gyro-calibrating flag).
MotionCore::MotionCore() : MotionData() { refresh_state(); }

// ---------------------------------------------------------------------------
// Events and state
// ---------------------------------------------------------------------------

void MotionCore::push_event(uint8_t id, uint8_t reason, uint8_t flags,
                            int16_t time_diff, uint16_t overshoot) {
  if (ev_n_ == kEventCapacity) {   // drop the oldest
    ev_head_ = static_cast<uint8_t>((ev_head_ + 1) % kEventCapacity);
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
  ev_head_ = static_cast<uint8_t>((ev_head_ + 1) % kEventCapacity);
  --ev_n_;
  return true;
}

uint8_t MotionCore::depth() const {
  return static_cast<uint8_t>(q_.size() + ((mode_ == M_SEG || jog_) ? 1 : 0));
}

void MotionCore::refresh_state() {
  st_.vel_l = vq_to_i16(vf_[0]);
  st_.vel_r = vq_to_i16(vf_[1]);
  st_.ref_l = vq_to_i16(ref_[0]);
  st_.ref_r = vq_to_i16(ref_[1]);
  st_.seg_id = mode_ == M_SEG ? seg_id_ : (jog_ ? jog_id_ : 0);
  st_.queue = depth();
  uint16_t f = 0;
  if (estop_) f |= FLAG_ESTOP_LATCHED;
  const bool moving = mode_ != M_IDLE || abs32(ref_[0]) > kNearZeroVq ||
                      abs32(ref_[1]) > kNearZeroVq ||
                      abs32(vf_[0]) > kStoppedVq || abs32(vf_[1]) > kStoppedVq;
  if (moving) f |= FLAG_MOVING;
  if (accel_hold_) f |= FLAG_ACCEL_LIMITED;
  if (sat_hold_) f |= FLAG_SATURATED;
  if (fusion_.calibrating()) f |= FLAG_GYRO_CALIBRATING;
  if (configured_) f |= FLAG_CONFIGURED;
  if (jog_) f |= FLAG_JOG_ACTIVE;
  if (fusion_.imu_fault()) f |= FLAG_IMU_FAULT;
  st_.flags = f;
}

void MotionCore::release_hold() {
  e_[0] = e_[1] = 0;
  yaw_err_ = 0;
  yint_ = yvp_ = 0;
  pid_[0].reset();
  pid_[1].reset();
  duty_[0] = duty_[1] = 0;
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
      x_rem_ = y_rem_ = yaw_rem_ = 0;
      break;
    case MSG_STOP: do_stop(); break;
    case MSG_ESTOP: do_estop(); break;
    case MSG_ESTOP_CLEAR:
      estop_ = false;
      e_[0] = e_[1] = 0;
      yaw_err_ = 0;
      yint_ = yvp_ = 0;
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
  count_nm_ = c.count_len < kCountNmMax ? c.count_len : kCountNmMax;
  track_um_ = c.track_width < kTrackUmMax ? c.track_width : kTrackUmMax;
  // Wheel arc difference (nm) -> heading (udeg): 57295.78 / track_um, Q22.
  uint32_t k = muldiv(57296UL, 1UL << 22, track_um_);
  enc_k_ = k > 0x7FFFFFFFUL ? 0x7FFFFFFFUL : k;
  // Heading (udeg) -> wheel arc (nm): track_um * 1e3 * pi / 180e6, Q16.
  arc_k_ = muldiv(track_um_, 1143801UL, 1000000UL);
  margin_ = c.timeout_margin;
  configured_ = true;
  return ST_OK;
}

void MotionCore::end_current(uint8_t reason) {
  if (mode_ == M_SEG) {
    const int32_t td = us_to_ms(tau_) - static_cast<int32_t>(seg_adv_ms_);
    uint8_t fl = 0;
    if (seg_.limited) fl |= SEGFLAG_ACCEL_LIMITED;
    if (seg_sat_) fl |= SEGFLAG_SATURATED;
    push_event(seg_id_, reason, fl, sat_i16(td), 0);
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
  if (accel_ > 0 && (abs32(ref_[0]) > kNearZeroVq || abs32(ref_[1]) > kNearZeroVq)) {
    start_ramp(0, 0);
  } else {
    ref_[0] = ref_[1] = 0;
  }
}

void MotionCore::do_estop() {
  end_current(REASON_ESTOP);
  q_.clear();
  mode_ = M_IDLE;
  ref_[0] = ref_[1] = 0;
  release_hold();
  estop_ = true;
}

uint8_t MotionCore::do_jog(const Message& m) {
  if (estop_) return ST_ESTOPPED;
  if (!configured_) return ST_NOT_CONFIGURED;
  no_hold_ = false;
  const Jog& j = m.body.jog;
  if (j.time == 0) return ST_BAD_ARGUMENT;
  end_current(REASON_REPLACED);
  q_.clear();
  jog_ = true;
  jog_id_ = m.seq;
  jog_left_ = static_cast<int32_t>(j.time) * 1000L;
  start_ramp(vq32(j.vl), vq32(j.vr));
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
  int32_t p0[2] = {ref_[0], ref_[1]};
  if (!replace) {
    if (q_.size() > 0) {
      p0[0] = vq32(q_.back().vl);
      p0[1] = vq32(q_.back().vr);
    } else if (mode_ == M_SEG) {
      p0[0] = seg_.v1[0];
      p0[1] = seg_.v1[1];
    }
  }
  const int32_t v1[2] = {vq32(s.vl), vq32(s.vr)};
  if (abs32(p0[0]) + abs32(p0[1]) + abs32(v1[0]) + abs32(v1[1]) < kNearZeroVq)
    return ST_REST_TO_REST;
  for (int w = 0; w < 2; ++w)
    if ((p0[w] > kNearZeroVq && v1[w] < 0) || (p0[w] < -kNearZeroVq && v1[w] > 0))
      return ST_REVERSAL;

  no_hold_ = false;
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

void MotionCore::start_ramp(int32_t tl, int32_t tr) {
  ramp_tgt_[0] = tl;
  ramp_tgt_[1] = tr;
  const int32_t d[2] = {tl - ref_[0], tr - ref_[1]};
  const int32_t dmax = abs32(d[0]) > abs32(d[1]) ? abs32(d[0]) : abs32(d[1]);
  if (dmax < kNearZeroVq || accel_ == 0) {
    ramp_left_ = 0;
    ramp_rate_[0] = ramp_rate_[1] = 0;
    ref_[0] = tl;
    ref_[1] = tr;
  } else {
    // Wheels are scaled to arrive together: duration = dmax / accel.
    uint32_t left = muldiv(static_cast<uint32_t>(dmax), 1000000UL,
                           static_cast<uint32_t>(accel_) << kVqBits);
    if (left < 100) left = 100;
    if (left > static_cast<uint32_t>(kMaxPlanUs)) left = kMaxPlanUs;
    ramp_left_ = static_cast<int32_t>(left);
    for (int w = 0; w < 2; ++w) {
      const int32_t r = static_cast<int32_t>(
          muldiv(static_cast<uint32_t>(abs32(d[w])), 1UL << 20, left));
      ramp_rate_[w] = d[w] < 0 ? -r : r;
    }
  }
  mode_ = M_RAMP;
}

void MotionCore::start_next() {
  QSeg q;
  while (q_.pop(&q)) {
    if (plan_segment(&seg_, ref_[0], ref_[1], q.vl, q.vr, q.s, accel_)) {
      seg_id_ = q.id;
      seg_adv_ms_ = q.time;
      tau_ = 0;
      timed_out_ = false;
      settling_ = false;
      lim_tau_ = seg_.tau_end;
      // Backstop (spec 5.4): advisory time * (100 + margin) %; with advisory
      // time 0 the planned duration stands in for it. A segment whose
      // reference has finished gets kSettleSlackUs more to land.
      if (q.time > 0) {
        to_tau_ = static_cast<int32_t>(q.time) *
                  static_cast<int32_t>(100 + margin_) * 10L;
      } else {
        const uint32_t d = muldiv(static_cast<uint32_t>(seg_.tau_end),
                                  100UL + margin_, 100UL);
        to_tau_ = d > 0x3FFFFFFFUL ? 0x3FFFFFFFL : static_cast<int32_t>(d);
      }
      if (to_tau_ < seg_.tau_end) { lim_tau_ = to_tau_; timed_out_ = true; }
      seg_sat_ = false;
      mode_ = M_SEG;
      return;
    }
    push_event(q.id, REASON_DONE, 0, 0, 0);   // nothing to run
  }
  // Rule 5.5(5): empty queue at non-zero velocity -> ramp to zero.
  if (abs32(ref_[0]) > kNearZeroVq || abs32(ref_[1]) > kNearZeroVq) {
    start_ramp(0, 0);
  } else {
    ref_[0] = ref_[1] = 0;
    mode_ = M_IDLE;
  }
}

void MotionCore::seg_move(int32_t t, int32_t* rd) {
  for (int w = 0; w < 2; ++w) {
    const int32_t va = ref_[w];
    const int32_t vb = va + mulshr(seg_.rate[w], t, 20);
    rd[w] += mulshr(va + vb, t, kVqBits + 1);   // trapezoid: 0.5 * (va + vb) * t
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
  uint8_t fl = 0;
  if (seg_.limited) fl |= SEGFLAG_ACCEL_LIMITED;
  if (seg_sat_) fl |= SEGFLAG_SATURATED;
  uint16_t over = 0;
  if (reason == REASON_DONE && seg_.overshoot > 0) {
    fl |= SEGFLAG_OVERSHOOT;
    over = seg_.overshoot > 65535UL ? 65535 : static_cast<uint16_t>(seg_.overshoot);
  }
  push_event(seg_id_, reason, fl,
             sat_i16(us_to_ms(tau_) - static_cast<int32_t>(seg_adv_ms_)), over);
  mode_ = M_IDLE;
  if (reason == REASON_TIMEOUT) {
    // A blocked robot must not go on with the rest of the path: drop the
    // queue, forget the unreached travel (no lurch afterwards) and ramp to
    // rest from the reference velocity.
    q_.clear();
    release_hold();
    no_hold_ = true;
  }
  start_next();
}

void MotionCore::ramp_move(int32_t t, int32_t* rd) {
  const int32_t tr = t < ramp_left_ ? t : ramp_left_;
  if (tr > 0) {
    for (int w = 0; w < 2; ++w) {
      const int32_t va = ref_[w];
      ref_[w] += mulshr(ramp_rate_[w], tr, 20);
      rd[w] += mulshr(va + ref_[w], tr, kVqBits + 1);
    }
    ramp_left_ -= tr;
    if (ramp_left_ <= 0) {
      ramp_left_ = 0;
      ref_[0] = ramp_tgt_[0];
      ref_[1] = ramp_tgt_[1];
    }
  }
  const int32_t th = t - tr;
  if (th > 0) {
    rd[0] += mulshr(ref_[0], th, kVqBits);
    rd[1] += mulshr(ref_[1], th, kVqBits);
  }
}

void MotionCore::expire_jog() {
  push_event(jog_id_, REASON_EXPIRED, 0, 0, 0);
  jog_ = false;
  start_ramp(0, 0);
}

// True when the measurement has caught up with the reference: within the
// landing tolerance for a segment that ends at rest, within the stall bound for
// a chained one (it carries on at speed and must not wait for exact landing).
bool MotionCore::landed() const {
  const int32_t tol = seg_.zero_end ? kLandTolNm : kStallBoundNm;
  return abs32(e_[0]) <= tol && abs32(e_[1]) <= tol;
}

void MotionCore::advance_ref(int32_t dt, int32_t* rd) {
  int32_t rem = dt;
  for (int guard = 0; guard < 8 && rem > 0; ++guard) {
    if (mode_ == M_IDLE) return;
    if (mode_ == M_SEG) {
      if (settling_) {
        // Reference done (and held at its end state, no travel): wait for the
        // measurement, or for the backstop.
        if (landed()) {
          finish_seg(REASON_DONE);
          continue;
        }
        tau_ += rem;
        if (tau_ >= to_tau_ + kSettleSlackUs) {
          tau_ = to_tau_ + kSettleSlackUs;
          finish_seg(REASON_TIMEOUT);
          continue;
        }
        return;
      }
      const int32_t to_end = lim_tau_ - tau_;
      if (rem < to_end) {
        seg_move(rem, rd);
        return;
      }
      if (to_end > 0) {
        seg_move(to_end, rd);
        rem -= to_end;
      }
      tau_ = lim_tau_;
      if (timed_out_) {
        finish_seg(REASON_TIMEOUT);
        continue;
      }
      // Reference finished: snap to the end velocity actually reached (5.5(1)).
      for (int w = 0; w < 2; ++w)
        ref_[w] = seg_.limited && !seg_.zero_end
                      ? profile_velocity(seg_, w, seg_.tau_end)
                      : seg_.v1[w];
      if (landed()) {
        finish_seg(REASON_DONE);
      } else {
        settling_ = true;
        // Backstop may already have passed (it only equals tau_end here).
      }
      continue;
    }
    // M_RAMP: a jog (held until it expires) or a plain ramp to zero.
    int32_t t = rem;
    if (jog_ && jog_left_ < t) t = jog_left_;
    ramp_move(t, rd);
    rem -= t;
    if (jog_) {
      jog_left_ -= t;
      if (jog_left_ <= 0) expire_jog();
    } else if (ramp_left_ <= 0) {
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
    cycle(el > kMaxDtUs ? kMaxDtUs : el, in);
  }
  out->duty_l = duty_[0];
  out->duty_r = duty_[1];
}

void MotionCore::cycle(uint32_t dt_us, const MotionInputs& in) {
  const int32_t dc[2] = {static_cast<int32_t>(static_cast<uint32_t>(in.enc_l) -
                                              static_cast<uint32_t>(last_enc_[0])),
                         static_cast<int32_t>(static_cast<uint32_t>(in.enc_r) -
                                              static_cast<uint32_t>(last_enc_[1]))};
  last_enc_[0] = in.enc_l;
  last_enc_[1] = in.enc_r;

  const bool cfg = configured_;
  const int32_t dt = static_cast<int32_t>(dt_us);
  const uint32_t dt_q20 = (dt_us * 16384UL) / 15625UL;   // dt in s * 2^20
  int32_t dm[2] = {0, 0};      // measured wheel travel this cycle, nm
  int32_t enc_dth = 0;         // wheel-implied heading change, udeg
  if (cfg) {
    for (int w = 0; w < 2; ++w)
      dm[w] = clamp32(mulshr(dc[w], static_cast<int32_t>(count_nm_), 0),
                      -(1L << 29), 1L << 29);
    enc_dth = mulshr(dm[1] - dm[0], static_cast<int32_t>(enc_k_), 22);
  }
  const int32_t fdth = fusion_.update(in, enc_dth, dt_us);
  if (cfg) {
    pose_advance(&st_.x, &x_rem_, &st_.y, &y_rem_, &st_.yaw, &yaw_rem_,
                 (dm[0] + dm[1]) / 2, fdth);
  }
  // Reference. Held while the gyro bias is being measured.
  // The loop runs ONE PERIOD BEHIND the generator (ticket 019). rk is the
  // generator's reference before this cycle's advance (now), ref_ after it
  // (the end of the coming period). The duty computed now acts during the
  // coming period, so the feedforward is taken from the profile over exactly
  // that period: no zero-order-hold error, the acceleration term is already
  // off in the period after a ramp ends. The price is one period of latency
  // between the published reference and the wheel. The position error
  // compares the reference travel of the period just measured (rdp_) with the
  // measured travel.
  const int32_t rk[2] = {ref_[0], ref_[1]};
  const int32_t dref[2] = {rk[0] - refc_[0], rk[1] - refc_[1]};   // last period, vq
  refc_[0] = rk[0];
  refc_[1] = rk[1];
  int32_t rd[2] = {0, 0};   // reference wheel travel of the coming period, nm
  if (cfg && !estop_ && !fusion_.calibrating()) advance_ref(dt, rd);
  const int32_t rdp[2] = {rdp_[0], rdp_[1]};   // travel of the period just measured
  rdp_[0] = rd[0];
  rdp_[1] = rd[1];

  for (int w = 0; w < 2; ++w) {
    // Speed estimator: alpha-beta tracker on the wheel position, aided by the
    // reference acceleration over the period just measured (the wheel is being
    // driven to follow it, so a ramp is predicted with no lag). Predicted
    // travel of this cycle is (v + dref/2) * dt; the innovation (counts seen
    // minus predicted, plus the position residual carried over) corrects both
    // position and speed.
    const int32_t s = clamp32(
        eps_[w] + dm[w] - mulshr(vf_[w] + dref[w] / 2, dt, kVqBits),
        -(1L << 28), 1L << 28);
    eps_[w] = s - mulshr(s, kEstGQ16, 16);
    vf_[w] += dref[w] + mulshr(s, kEstHQ20, 20);
  }

  bool sat = false;
  if (!cfg || estop_) {
    release_hold();
  } else {
    for (int w = 0; w < 2; ++w)
      e_[w] = no_hold_ ? 0 : clamp32(e_[w] + rdp[w] - dm[w], -kPosErrMaxNm, kPosErrMaxNm);
    // Idle = the generator is done AND the loop has caught up with it (the
    // generator runs one period ahead, the last period still has to be driven).
    const bool idle = mode_ == M_IDLE && abs32(rk[0]) <= kNearZeroVq &&
                      abs32(rk[1]) <= kNearZeroVq;
    // Close yaw on the fused heading: a PI law turns the heading error into a
    // differential wheel speed (right +yv/2, left -yv/2) that is added to the
    // wheel commands. The wheel travel it causes is added to the reference
    // travel of the position error (target shift), so the position loop does
    // not undo it and the hold does not pivot back at the stop. Frozen at rest:
    // an integral inside the motor dead band would wind up unseen and kick a
    // wheel half a second after the stop.
    int32_t yt = 0;   // target differential speed
    if (idle) {
      yaw_err_ = 0;
      yint_ = 0;
    } else if (fusion_.gyro_in_use()) {
      yaw_err_ = no_hold_ ? 0 : clamp32(yaw_err_ + (rdp[1] - rdp[0]) -
                             mulshr(fdth, static_cast<int32_t>(arc_k_), 16),
                         -kYawErrMaxNm, kYawErrMaxNm);
      yint_ = clamp32(yint_ + mulshr(yaw_err_, kYawKiQ20, 20), -kPosCorrMaxVq, kPosCorrMaxVq);
      yt = clamp32(mulshr(yaw_err_, kYawKpQ20, 20) + yint_, -2 * kPosCorrMaxVq,
                   2 * kPosCorrMaxVq);
    } else {
      yaw_err_ = 0;
      yint_ = 0;
    }
    // The correction respects the wheels' own acceleration limit (both wheels,
    // so twice per wheel), also when it ends: a sudden heading error (a skid, a
    // push) or the stop must not become an instant wheel reversal.
    const int32_t slew = mulshr(static_cast<int32_t>(accel_) << 13,
                                static_cast<int32_t>(dt_q20), 20);
    const int32_t yv = yvp_ + clamp32(yt - yvp_, -slew, slew);
    {
      const int32_t shift = mulshr(yvp_ / 2, dt, kVqBits);   // nm, applied last period
      e_[0] -= shift;
      e_[1] += shift;
      yvp_ = yv;
    }
    if (idle) {
      if (idle_cnt_ < 0xFFFF) ++idle_cnt_;
    } else {
      idle_cnt_ = 0;
    }
    if (idle && idle_cnt_ >= kIdleReleaseCycles) {
      // Settled (or gave up): release the hold, motors off.
      release_hold();
    } else {
      int32_t scale = 256;   // nominal / battery, Q8
      if (in.battery_mv)
        scale = clamp32(static_cast<int32_t>((kNominalBatteryMv << 8) / in.battery_mv),
                        kBatteryScaleMinQ8, kBatteryScaleMaxQ8);
      const int32_t ff_q16 = (kFfQ16 * scale) >> 8;
      const int32_t hold_thr = static_cast<int32_t>(count_nm_ / 5 * 4);   // 0.8 count
      // Acceleration the feedforward may use: 1.25 x the configured limit (the
      // clamp also keeps dn * kControlHz inside 32 bits after a stalled cycle).
      const int32_t dn_max = static_cast<int32_t>(accel_) * (kVqOne + kVqOne / 4) /
                             static_cast<int32_t>(kControlHz);
      for (int w = 0; w < 2; ++w) {
        if (idle && abs32(e_[w]) < hold_thr) {
          duty_[w] = 0;
          continue;
        }
        // Position error -> speed correction, with a dead zone: a residual
        // below kPosDeadNm is not worth reversing a wheel through its motor
        // dead band for (that limit-cycles at stand-still).
        const int32_t ed = e_[w] > kPosDeadNm ? e_[w] - kPosDeadNm
                           : (e_[w] < -kPosDeadNm ? e_[w] + kPosDeadNm : 0);
        // The reference of this wheel is at rest (done, or settling while the
        // measurement catches up): the hold gain, not the tracking gain.
        const bool rest = abs32(rk[w]) <= kNearZeroVq && abs32(ref_[w]) <= kNearZeroVq;
        const int32_t corr = clamp32(
            mulshr(ed, rest ? kKposHoldQ20 : kKposQ20, 20), -kPosCorrMaxVq,
            kPosCorrMaxVq) + (w ? yv / 2 : -(yv / 2));
        const int32_t cmd = rk[w] + corr;
        // Feedforward over the coming period = the inverse of the motor
        // model at the speed the motor must be driven TOWARD to follow the
        // reference: x = mean reference speed + tau * acceleration (the lag
        // made transparent), duty = x / gain + sign(x) * dead band.
        const int32_t dn = ref_[w] - rk[w];                  // vq per period
        const int32_t a_q = clamp32(dn, -dn_max, dn_max) *
                            static_cast<int32_t>(kControlHz);   // vq per second
        const int32_t x = rk[w] + dn / 2 + corr + mulshr(a_q, kTauFfQ16, 16);
        const int32_t db = (clamp32(x, -kDbRampVq, kDbRampVq) * kDbQ8) / kDbRampVq;
        const int32_t ff = mulshr(x, ff_q16, 20) + db;
        duty_[w] = pid_[w].update(ff, cmd, vf_[w], dt_q20, &sat, rest);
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
