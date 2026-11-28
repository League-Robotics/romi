// Tunable constants of the motion engine (private to firmware/core/src/motion).
// Fixed-point units are documented in fixed.h; every Q constant is derived at
// compile time from the physical value written next to it.
#ifndef ROMI_FW_MOTION_PARAMS_H
#define ROMI_FW_MOTION_PARAMS_H

#include <stdint.h>

#include "motion/fixed.h"

namespace romi_fw {
namespace motion {

// Control loop rate: THE one place that sets it (ticket 019). step() may be
// polled faster; a cycle runs when kControlPeriodUs has elapsed (wrapping
// microseconds). Everything that counted cycles or assumed 10 ms derives from
// these (the cycle-count constants below are written in seconds/milliseconds
// and converted). Override with -DROMI_CONTROL_HZ=<n> for experiments; the
// rate must divide 1e6 exactly and have a tuning set in wheel_tuning.h.
#ifndef ROMI_CONTROL_HZ
#define ROMI_CONTROL_HZ 200
#endif
static const uint32_t kControlHz = ROMI_CONTROL_HZ;
static const uint32_t kControlPeriodUs = 1000000UL / ROMI_CONTROL_HZ;
static_assert(1000000UL % ROMI_CONTROL_HZ == 0, "control rate must divide 1 MHz");
// Cycles in `ms` milliseconds (rounded, at least 1).
constexpr uint16_t cycles_ms(uint32_t ms) {
  return static_cast<uint16_t>((ms * kControlHz + 500) / 1000 > 0
                                   ? (ms * kControlHz + 500) / 1000
                                   : 1);
}
static const uint32_t kMaxDtUs = 100000;        // clamp for a stalled loop (0.1 s)

// Segment queue, including the segment in progress (spec 5.5(6): 4 to 8, provisional; 4 keeps the 32U4 RAM budget).
static const uint8_t kQueueCapacity = 4;
static const uint8_t kEventCapacity = 4;

// ---- Wheel loop (see README.md in this directory for the structure) ---------
// duty = ff(v_lead, a) + kp*(v_cmd - v_est) + integral.
// Gains are continuous-time numbers; anything that depends on the loop period
// is derived from kControlPeriodUs below, so the rate change re-derives it.
#include "motion/wheel_tuning.h"
static const int32_t kIntegralMaxQ8 = kIntegralMaxDuty * 256L;   // duty, Q8
static const int32_t kDutyMaxQ8 = 1000L * 256;      // kDutyMax, Q8
static const uint32_t kNominalBatteryMv = 7500;
static const int32_t kBatteryScaleMinQ8 = 64;   // clamp 0.25 .. 4.0
static const int32_t kBatteryScaleMaxQ8 = 1024;
// Position error (mm) -> speed (mm/s): corr_vq = e_nm * K * 4096 / 1e6.
constexpr int32_t kKposQ20 = Q(kPosLoopHz * 4.096e-3, 20);          // K 1/s
constexpr int32_t kKposHoldQ20 = Q(kPosHoldHz * 4.096e-3, 20);      // K 1/s once the
                                                // reference stopped (breaks out
                                                // of the motor dead band)
static const int32_t kPosCorrMaxVq = 150L * 4096;   // 150 mm/s cap on the correction
static const int32_t kPosErrMaxNm = 100L * 1000000L;  // 100 mm cap on the stored error

// Yaw.
static const uint16_t kCalSamples = cycles_ms(500);     // gyro bias samples (0.5 s)
static const uint16_t kCalMaxCycles = cycles_ms(1500);  // give up (bias 0) after this
constexpr int32_t kFuseBetaQ16 = Q(1.0 / kControlHz, 16);   // encoder weight per cycle: 1/s
static const int32_t kYawErrMaxNm = 1L << 29;   // cap on the stored arc error

// After this many idle cycles the position hold is released (motors off).
static const uint16_t kIdleReleaseCycles = cycles_ms(1500);
// Flags that would flicker in 20 ms telemetry are held for this many cycles.
static const uint8_t kFlagHoldCycles = cycles_ms(100);
// Segment completion (spec 5.4, ticket 003 reopened). DONE needs the measured
// wheel travel to have landed on the commanded travel; the reference
// finishing is not enough.
// Landing tolerance per wheel: 3 mm (20 encoder counts of 0.15 mm). The error
// the loop sees includes the yaw loop's deliberate differential shift, which
// settles at a gyro-versus-encoder heading disagreement of up to ~1 degree
// (about 1.2 mm per wheel on a 141 mm track) and keeps 1 mm from ever being
// reached on an arc (measured with the real-time sim). A stalled wheel
// misses by the whole travel, tens of mm, so 3 mm cannot hide a stall; the
// final landing accuracy of 5.2 (0.5 mm) is unaffected, it is the loop's.
static const int32_t kLandTolNm = 3000000L;
// Chained segment (non-zero end velocity): carry on into the next segment
// while the following error (reference - measured travel) is below this
// (30 mm; normal tracking lag is a few mm); above it the wheel is stalled
// and the segment is held until its backstop and then ends with TIMEOUT.
static const int32_t kStallBoundNm = 30000000L;
// Timeout backstop (spec 5.4) = advisory time * (100+margin)% from the segment
// start; advisory time 0 (no advice) uses the planned duration instead, so no
// segment is ever unbounded. Once the reference has finished, the closed loop
// gets this much more to land (position loop time constant 1/8 s: from the
// 30 mm stall bound to 1 mm takes ln(30)/8 = 0.43 s).
static const int32_t kSettleSlackUs = 500000L;

// Below this speed a wheel counts as stopped (3 mm/s), and a velocity below
// 0.01 mm/s counts as zero.
static const int32_t kStoppedVq = 3L * 4096;
static const int32_t kNearZeroVq = 41;           // 0.01 mm/s

// Q() is evaluated by the compiler: in double on the host, in 32-bit float on
// the AVR (double == float there). These pin the results so both targets are
// guaranteed to build the same constants.
static_assert(kFuseBetaQ16 == static_cast<int32_t>((65536UL + kControlHz / 2) / kControlHz),
              "filter gains differ between targets");

// Pinned fixed-point constants of the default rate (Q() is evaluated in double
// on the host and in 32-bit float on the AVR; these make a difference in
// rounding a build error instead of a different robot).
#if ROMI_CONTROL_HZ == 200
static_assert(kFfQ16 == 74449 && kTauFfQ16 == 8487 && kDbQ8 == 10465 &&
                  kKpQ16 == 337445 && kKiQ8 == 31334,
              "wheel loop gains differ between targets");
static_assert(kEstGQ16 == 56656 && kEstHQ20 == 160494 && kKposQ20 == 2438 &&
                  kKposHoldQ20 == 27325 && kYawKpQ20 == 17180 && kYawKiQ20 == 258,
              "estimator / position / yaw gains differ between targets");
#endif
static_assert(kKiQ8 < 32768, "integral gain overflows the 32-bit step product");

// Internal saturation of CONFIG values (a physical wheel and track are far
// inside these; they keep every 32-bit intermediate in range).
static const uint32_t kCountNmMax = 100000000UL;   // 100 mm per count
static const uint32_t kTrackUmMax = 4000000UL;     // 4 m

}  // namespace motion
}  // namespace romi_fw

#endif  // ROMI_FW_MOTION_PARAMS_H
