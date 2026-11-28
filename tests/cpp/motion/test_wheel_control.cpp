// Wheel control quality (ticket 019): step/ramp/stop responses of the real
// MotionCore against the SIMULATOR's plant (romi_sim::Plant), and a plant
// robustness sweep. Virtual time, 1 ms ticks, exactly as the sim facade steps.
//
// All metrics are taken on the TRUE wheel surface speed (ground truth from the
// plant) and on the speed the firmware reports in telemetry (what the charts
// show). Developer switches (environment variables, all off by default):
//   ROMI_CTL_REPORT=1  print the nominal table; with ROMI_CTL_SWEEP=1 also the
//                      plant sweep worst cases (used for the ticket's tables)
//   ROMI_CTL_DUMP=v    print one move's reference/measured/true speeds
//                      (v < 0: pivot); ROMI_CTL_VAR=tau,gain,mV,mismatch,dead
//                      sets the plant, ROMI_CTL_LO/HI/STEP the window (ms)
#include "doctest/doctest.h"

#include <stdio.h>
#include <stdlib.h>

#include "motion/support/control_bench.h"

using namespace ctlbench;

namespace {

// ---- acceptance criteria (ticket 019) ------------------------------------------
const double kOverNominal = 0.05;     // ramp-up overshoot, nominal plant
const double kOverSweep = 0.10;       // ... across the plant sweep
const double kReversal = 0.05;        // wheel reversal at a stop, of the cruise speed
const double kSettleS = 0.150;        // |v| <= 5 mm/s this long after the reference stops
const double kLagMs = 25.0;           // measured speed behind the reference on a ramp
const double kCruiseErr = 0.02;       // steady-state error, mean
// Telemetry speed at 100 mm/s: one count per period is 15 mm/s at 100 Hz, so the
// reported speed of the slowest scenario carries a ripple that only the higher
// rates bring under 2%.
const double kCruiseErrEst = romi_fw::motion::kControlHz >= 200 ? 0.02 : 0.03;

// Plant-sweep limits. The ticket's criteria are kOverSweep (10%), kReversal,
// kSettleS, kLagMs and kCruiseErr; the loop meets them across most of the sweep
// and misses them in the extreme corners (a slow, weak plant: motor time constant
// x1.6 with gain x0.8, dead band 0..2x; a fast strong one: x0.6 with gain x1.2).
// These are the measured worst cases at the default rate (ticket 019 reports
// them against the criteria) plus a small margin: a regression guard, not a
// claim that the criteria hold. Only checked at the default 200 Hz; other
// rates (ROMI_CONTROL_HZ experiments) have their own worst cases.
struct SweepLimit {
  double over, rev, settle_s, lag_ms, cruise;
};
const SweepLimit kSweepLimit = {0.17, 0.09, 0.29, 31.0, 0.023};
const bool kSweepChecked = romi_fw::motion::kControlHz == 200;

struct Scenario {
  const char* name;
  int vl, vr;          // wheel speeds, mm/s
  double cruise_mm;    // travel of the faster wheel while cruising
  double total_s;
  uint16_t accel;      // mm/s^2
};

// Worst metrics over both wheels.
Metrics run_scenario(const Scenario& sc, const Variation& v) {
  Bench b(v, sc.accel);
  b.move(sc.vl, sc.vr, sc.cruise_mm, sc.total_s, sc.accel);
  Metrics worst;
  memset(&worst, 0, sizeof(worst));
  for (int w = 0; w < 2; ++w) {
    const int v1 = w == 0 ? sc.vl : sc.vr;
    if (v1 == 0) continue;
    const Metrics m = evaluate(b.tr, w, v1 > 0 ? 1 : -1, fabs((double)v1), sc.accel);
    worst.over_true = fmax(worst.over_true, m.over_true);
    worst.over_est = fmax(worst.over_est, m.over_est);
    worst.rev_true = fmax(worst.rev_true, m.rev_true);
    worst.rev_est = fmax(worst.rev_est, m.rev_est);
    worst.settle_s_true = fmax(worst.settle_s_true, m.settle_s_true);
    worst.lag_true_ms = fmax(worst.lag_true_ms, m.lag_true_ms);
    worst.lag_est_ms = fmax(worst.lag_est_ms, m.lag_est_ms);
    worst.cruise_err = fmax(worst.cruise_err, m.cruise_err);
    worst.cruise_err_est = fmax(worst.cruise_err_est, m.cruise_err_est);
  }
  return worst;
}

// The sweep scenarios: straights at 100, 200 and 400 mm/s and a 90 degree pivot
// at 150 mm/s wheel speed (110.8 mm per wheel = 2 * 11.25 mm ramps + cruise).
const Scenario kSweepScenarios[] = {
    {"straight 200", 200, 200, 400, 3.0, 1000},
    {"straight 100", 100, 100, 200, 3.5, 1000},
    {"straight 400", 400, 400, 800, 3.5, 1000},
    {"pivot 90 deg 150", -150, 150, 88.3, 3.0, 1000},
};
// Extra nominal-plant cases: other accelerations.
const Scenario kNominalExtra[] = {
    {"straight 200 @500", 200, 200, 400, 3.5, 500},
    {"straight 200 @2000", 200, 200, 400, 3.0, 2000},
    {"arc 150/300", 150, 300, 300, 3.0, 1000},
};

const double kTau[] = {0.6, 1.0, 1.6};
const double kGain[] = {0.8, 1.0, 1.2};
const double kBatt[] = {6500, 7500, 8500};
const double kMism[] = {-0.08, 0.0, 0.08};
const double kDead[] = {0.0, 1.0, 2.0};

void describe(char* out, const Variation& v) {
  snprintf(out, 64, "tau x%.1f gain x%.1f %.1fV mism %+.0f%% db x%.0f", v.tau, v.gain,
           v.battery_mv / 1000, v.mismatch * 100, v.deadband);
}

// Worst case over the plant sweep (full factorial, 243 plants) per scenario.
struct Worst {
  Metrics m;
  char at[8][64];   // which plant gave each worst value
};

void keep(Worst* w, int slot, double* cur, double val, const Variation& v) {
  if (val > *cur) {
    *cur = val;
    describe(w->at[slot], v);
  }
}

Worst sweep(const Scenario& sc) {
  Worst w;
  memset(&w, 0, sizeof(w));
  for (size_t a = 0; a < 3; ++a)
    for (size_t b = 0; b < 3; ++b)
      for (size_t c = 0; c < 3; ++c)
        for (size_t d = 0; d < 3; ++d)
          for (size_t e = 0; e < 3; ++e) {
            Variation v;
            v.tau = kTau[a];
            v.gain = kGain[b];
            v.battery_mv = kBatt[c];
            v.mismatch = kMism[d];
            v.deadband = kDead[e];
            const Metrics m = run_scenario(sc, v);
            keep(&w, 0, &w.m.over_true, m.over_true, v);
            keep(&w, 1, &w.m.over_est, m.over_est, v);
            keep(&w, 2, &w.m.rev_true, m.rev_true, v);
            keep(&w, 3, &w.m.rev_est, m.rev_est, v);
            keep(&w, 4, &w.m.settle_s_true, m.settle_s_true, v);
            keep(&w, 5, &w.m.lag_true_ms, m.lag_true_ms, v);
            keep(&w, 6, &w.m.lag_est_ms, m.lag_est_ms, v);
            keep(&w, 7, &w.m.cruise_err, m.cruise_err, v);
          }
  return w;
}

void print(const char* tag, const Metrics& m) {
  printf("%-20s over %5.1f%% (est %5.1f%%) rev %5.1f%% (est %5.1f%%) settle %4.0f ms "
         "lag %4.0f ms (est %4.0f) cruise err %4.2f%% (est %4.2f%%)\n",
         tag, 100 * m.over_true, 100 * m.over_est, 100 * m.rev_true, 100 * m.rev_est,
         1000 * m.settle_s_true, m.lag_true_ms, m.lag_est_ms, 100 * m.cruise_err,
         100 * m.cruise_err_est);
}

template <size_t N>
void check_nominal(const Scenario (&list)[N]) {
  for (size_t i = 0; i < N; ++i) {
    const Metrics m = run_scenario(list[i], Variation());
    INFO(list[i].name);
    CHECK(m.over_true <= kOverNominal);
    CHECK(m.over_est <= kOverNominal);
    CHECK(m.rev_true <= kReversal);
    CHECK(m.rev_est <= kReversal);
    CHECK(m.settle_s_true <= kSettleS);
    CHECK(m.lag_true_ms <= kLagMs);
    CHECK(m.lag_est_ms <= kLagMs);
    CHECK(m.cruise_err <= kCruiseErr);
    CHECK(m.cruise_err_est <= kCruiseErrEst);
  }
}

}  // namespace

// ---- nominal plant ---------------------------------------------------------------

TEST_CASE("wheel control: nominal plant, straights and pivot meet the ticket criteria") {
  check_nominal(kSweepScenarios);
}

TEST_CASE("wheel control: nominal plant, other accelerations and an arc") {
  check_nominal(kNominalExtra);
}

TEST_CASE("wheel control: the stop does not swing back and the wheels end at rest") {
  // The chart in the ticket: 200 mm/s straight on the nominal plant. After the
  // reference reaches zero neither wheel may reverse by more than 5% of the
  // cruise speed and both must be within 5 mm/s of rest soon after.
  Bench b;
  b.move(200, 200, 400, 3.0);
  double min_v = 1e9, max_after = 0;
  double t_zero = -1;
  for (size_t i = 0; i < b.tr.size(); ++i) {
    if (t_zero < 0 && b.tr[i].t > 1.0 && b.tr[i].ref[0] == 0) t_zero = b.tr[i].t;
    if (t_zero > 0) {
      min_v = fmin(min_v, fmin(b.tr[i].tru[0], b.tr[i].tru[1]));
      if (b.tr[i].t > t_zero + kSettleS)
        max_after = fmax(max_after, fmax(fabs(b.tr[i].tru[0]), fabs(b.tr[i].tru[1])));
    }
  }
  REQUIRE(t_zero > 0);
  CHECK(min_v >= -kReversal * 200);
  CHECK(max_after <= 5.0);
}

TEST_CASE("wheel control: the speed loop does not need a fresh gyro sample every cycle") {
  // The IMU enters only the yaw fusion, which integrates rate * dt: a sample
  // held for 10 ms (two cycles at 200 Hz; the gyro itself makes 1.66 kHz) must
  // not disturb the wheel speed loop or the stop.
  for (size_t i = 0; i < sizeof(kSweepScenarios) / sizeof(kSweepScenarios[0]); ++i) {
    const Scenario& sc = kSweepScenarios[i];
    Bench b(Variation(), sc.accel);
    b.gyro_hold_ms = 10;
    b.move(sc.vl, sc.vr, sc.cruise_mm, sc.total_s, sc.accel);
    const double cruise = fmax(fabs((double)sc.vl), fabs((double)sc.vr));
    const Metrics m = evaluate(b.tr, 1, 1, cruise, sc.accel);   // right wheel, forward
    INFO(sc.name);
    CHECK(m.over_true <= kOverNominal);
    CHECK(m.rev_true <= kReversal);
    CHECK(m.settle_s_true <= kSettleS);
    CHECK(m.lag_true_ms <= kLagMs);
  }
}

// ---- robustness sweep --------------------------------------------------------------

TEST_CASE("wheel control: plant sweep (tau, gain, battery, mismatch, dead band)") {
  // 3^5 plants per scenario: motor time constant x0.6..1.6, motor gain
  // x0.8..1.2, battery 6.5..8.5 V, left/right gain mismatch -8..+8%, dead band
  // 0..2x. The ticket relaxes the overshoot limit to 10% here.
  for (size_t i = 0; i < sizeof(kSweepScenarios) / sizeof(kSweepScenarios[0]); ++i) {
    const Worst w = sweep(kSweepScenarios[i]);
    INFO(kSweepScenarios[i].name << ": over " << w.m.over_true << " at " << w.at[0]
         << "; reversal " << w.m.rev_true << " at " << w.at[2] << "; settle "
         << w.m.settle_s_true << " at " << w.at[4] << "; lag " << w.m.lag_true_ms << " at "
         << w.at[5] << "; cruise err " << w.m.cruise_err << " at " << w.at[7]);
    if (!kSweepChecked) continue;
    CHECK(w.m.over_true <= kSweepLimit.over);
    CHECK(w.m.over_est <= kSweepLimit.over);
    CHECK(w.m.rev_true <= kSweepLimit.rev);
    CHECK(w.m.rev_est <= kSweepLimit.rev);
    CHECK(w.m.settle_s_true <= kSweepLimit.settle_s);
    CHECK(w.m.lag_true_ms <= kSweepLimit.lag_ms);
    CHECK(w.m.cruise_err <= kSweepLimit.cruise);
  }
}

// ---- developer reports --------------------------------------------------------------

TEST_CASE("control report (ROMI_CTL_REPORT=1)") {
  if (!getenv("ROMI_CTL_REPORT")) return;
  printf("\nperiod %u us\n", (unsigned)romi_fw::motion::kControlPeriodUs);
  for (size_t i = 0; i < sizeof(kSweepScenarios) / sizeof(kSweepScenarios[0]); ++i)
    print(kSweepScenarios[i].name, run_scenario(kSweepScenarios[i], Variation()));
  if (getenv("ROMI_CTL_SWEEP")) {
    Metrics all;
    memset(&all, 0, sizeof(all));
    for (size_t i = 0; i < sizeof(kSweepScenarios) / sizeof(kSweepScenarios[0]); ++i) {
      const Worst w = sweep(kSweepScenarios[i]);
      print("SWEEP worst", w.m);
      printf("   %s: over[%s] rev[%s] settle[%s] lag[%s] cruise[%s]\n",
             kSweepScenarios[i].name, w.at[0], w.at[2], w.at[4], w.at[5], w.at[7]);
      all.over_true = fmax(all.over_true, w.m.over_true);
      all.over_est = fmax(all.over_est, w.m.over_est);
      all.rev_true = fmax(all.rev_true, w.m.rev_true);
      all.rev_est = fmax(all.rev_est, w.m.rev_est);
      all.settle_s_true = fmax(all.settle_s_true, w.m.settle_s_true);
      all.lag_true_ms = fmax(all.lag_true_ms, w.m.lag_true_ms);
      all.lag_est_ms = fmax(all.lag_est_ms, w.m.lag_est_ms);
      all.cruise_err = fmax(all.cruise_err, w.m.cruise_err);
    }
    print("ALL-SWEEP", all);
  }
}

TEST_CASE("control dump (ROMI_CTL_DUMP=v, negative = pivot)") {
  const char* d = getenv("ROMI_CTL_DUMP");
  if (!d) return;
  int v = atoi(d);
  const int lo = getenv("ROMI_CTL_LO") ? atoi(getenv("ROMI_CTL_LO")) : 0;
  const int hi = getenv("ROMI_CTL_HI") ? atoi(getenv("ROMI_CTL_HI")) : 3000;
  const int step = getenv("ROMI_CTL_STEP") ? atoi(getenv("ROMI_CTL_STEP")) : 10;
  Variation var;
  if (const char* e = getenv("ROMI_CTL_VAR"))
    sscanf(e, "%lf,%lf,%lf,%lf,%lf", &var.tau, &var.gain, &var.battery_mv, &var.mismatch,
           &var.deadband);
  Bench b(var);
  const int vl = v < 0 ? v : v, vr = v < 0 ? -v : v;
  if (v < 0) v = -v;
  b.tr.clear();
  b.record = true;
  const double acc = v * v / 2000.0 * 2, cr = v < 150 ? 4.0 * v : (v > 150 ? 4.0 * v : 160.0);
  b.seg(vl, vr, acc);
  b.seg(vl, vr, cr);
  b.seg(0, 0, acc);
  for (int i = 0; i < hi; ++i) {
    b.tick();
    romi_fw::SegDoneEvent ev;
    while (b.eng.pop_seg_done(&ev))
      printf("# t=%.3f seg %d done reason %d\n", b.tr.back().t, ev.seg_id, ev.reason);
    if (i >= lo && i % step == 0)
      printf("%.3f ref %4.0f est %6.1f true %6.1f | R ref %4.0f true %6.1f\n", b.tr.back().t,
             b.tr.back().ref[0], b.tr.back().est[0], b.tr.back().tru[0], b.tr.back().ref[1],
             b.tr.back().tru[1]);
  }
}
