// Wheel loop tuning: every gain of the speed loop in ONE place (ticket 019).
// Included by motion_params.h (after kControlHz is defined); do not include
// directly. Continuous-time numbers (per second); the per-cycle fixed-point
// constants are derived from the control rate at compile time. README.md in
// this directory documents each term and how to re-tune on the bench.
#ifndef ROMI_FW_WHEEL_TUNING_H
#define ROMI_FW_WHEEL_TUNING_H

// (Included inside namespace romi_fw::motion by motion_params.h.)

// One tuning set per supported rate: the loop's delay budget differs (estimator
// bandwidth, feedback gain), so the numbers are re-derived for each, not scaled.
// The sets were found by a search over the plant robustness sweep of
// tests/cpp/motion/test_wheel_control.cpp (see README.md); the model constants
// (kFfDutyPerMmps, kTauFfS, kDeadbandDuty) are the search's minimax choice, not
// the nominal plant, which is why they differ between sets.
#if ROMI_CONTROL_HZ == 100
// ---- 100 Hz
constexpr double kFfDutyPerMmps = 1.282;
constexpr double kTauFfS = 0.1023;
constexpr double kDeadbandDuty = 27.91;
constexpr double kKpDutyPerMmps = 4.304;
constexpr double kKiDutyPerMmpsS = 66.88;
constexpr double kEstW = 62.38;
constexpr double kPosLoopHz = 2.428;
constexpr double kPosHoldHz = 5.315;
constexpr int32_t kPosDeadNm = 64560;
constexpr int32_t kIntegralMaxDuty = 231;
#elif ROMI_CONTROL_HZ == 200
// ---- 200 Hz
constexpr double kFfDutyPerMmps = 1.136;
constexpr double kTauFfS = 0.1295;
constexpr double kDeadbandDuty = 40.88;
constexpr double kKpDutyPerMmps = 5.149;
constexpr double kKiDutyPerMmpsS = 122.4;
constexpr double kEstW = 86.45;
constexpr double kPosLoopHz = 0.5677;
constexpr double kPosHoldHz = 6.362;
constexpr int32_t kPosDeadNm = 68120;
constexpr int32_t kIntegralMaxDuty = 321;
#elif ROMI_CONTROL_HZ == 250
// ---- 250 Hz
constexpr double kFfDutyPerMmps = 1.0;
constexpr double kTauFfS = 0.1304;
constexpr double kDeadbandDuty = 45.74;
constexpr double kKpDutyPerMmps = 4.926;
constexpr double kKiDutyPerMmpsS = 107.8;
constexpr double kEstW = 94.95;
constexpr double kPosLoopHz = 0.5573;
constexpr double kPosHoldHz = 6.019;
constexpr int32_t kPosDeadNm = 84700;
constexpr int32_t kIntegralMaxDuty = 482;
#else
#error "no wheel tuning set for this ROMI_CONTROL_HZ (see wheel_tuning.h)"
#endif

// Yaw loop (PI on the heading error, expressed as wheel arc difference):
// differential wheel speed = kYawKp * err + kYawKi * integral(err). The
// values give wn = 4.9 rad/s, zeta = 0.8 (ticket 003's loop had the same
// integral gain, 3/s * 8/s = 24/s^2, and relied on the position loop for damping).
constexpr double kYawKpHz = 4.0;       // 1/s
constexpr double kYawKiHz2 = 12.0;     // 1/s^2

// ---- Derived fixed-point constants -------------------------------------------
constexpr int32_t kYawKpQ20 = Q(kYawKpHz * 4.096e-3, 20);
constexpr int32_t kYawKiQ20 = Q(kYawKiHz2 * 4.096e-3 / kControlHz, 20);   // per cycle
constexpr int32_t kFfQ16 = Q(kFfDutyPerMmps, 16);
constexpr int32_t kTauFfQ16 = Q(kTauFfS, 16);
constexpr int32_t kDbQ8 = Q(kDeadbandDuty, 8);
constexpr int32_t kDbRampVq = 8L << 12;   // dead band term fades in over 8 mm/s
constexpr int32_t kKpQ16 = Q(kKpDutyPerMmps, 16);
constexpr int32_t kKiQ8 = Q(kKiDutyPerMmpsS, 8);
// Estimator (alpha-beta on wheel position): g = 2 w T, h = (w T)^2 (critically
// damped); speed correction per nm of innovation = h/T * 4096 / 1e6 vq/nm.
constexpr int32_t kEstGQ16 = Q(2.0 * kEstW / kControlHz, 16);
constexpr int32_t kEstHQ20 = Q(kEstW * kEstW * 4.096e-3 / kControlHz, 20);

#endif  // ROMI_FW_WHEEL_TUNING_H
