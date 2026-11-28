// Tunable constants of the motion engine (private to firmware/core/src/motion).
#ifndef ROMI_FW_MOTION_PARAMS_H
#define ROMI_FW_MOTION_PARAMS_H

#include <stdint.h>

namespace romi_fw {
namespace motion {

// Control loop period. step() may be polled faster; a cycle runs when this
// much time has elapsed (wrapping microseconds).
static const uint32_t kControlPeriodUs = 10000;
static const float kMaxDt = 0.1f;               // clamp for a stalled loop, s

// Segment queue, including the segment in progress (spec 5.5(6): 4 to 8, provisional; 4 keeps the 32U4 RAM budget).
static const uint8_t kQueueCapacity = 4;
static const uint8_t kEventCapacity = 4;

// Wheel loop. duty = ff*v_cmd*(nominal/battery) + kp*(v_cmd - v) + integral.
static const float kFfDutyPerMmps = 1.3f;       // nominal duty per mm/s
static const float kKp = 0.8f;                  // duty per mm/s
static const float kKi = 8.0f;                  // duty per (mm/s * s)
static const float kIntegralMax = 600.0f;       // duty
static const float kNominalBatteryMv = 7500.0f;
static const float kVelFilter = 0.35f;          // measured-velocity low pass
static const float kKpos = 8.0f;                // 1/s, position error -> speed
static const float kKposHold = 30.0f;           // same, once the reference stopped
                                                // (breaks out of the motor dead band)
static const float kPosCorrMax = 150.0f;        // mm/s, cap on the correction
static const float kPosErrMax = 100.0f;         // mm, cap on the stored error

// Yaw.
static const uint16_t kCalSamples = 50;         // gyro bias samples (0.5 s)
static const uint16_t kCalMaxCycles = 150;      // give up (bias 0) after this
static const float kFuseBeta = 0.01f;           // encoder weight in the fusion
static const float kKyaw = 3.0f;                // 1/s, yaw error -> correction

// After this many idle cycles the position hold is released (motors off).
static const uint16_t kIdleReleaseCycles = 150;
// Flags that would flicker in 20 ms telemetry are held for this many cycles.
static const uint8_t kFlagHoldCycles = 10;
// Below this speed (mm/s) a wheel counts as stopped.
static const float kStoppedMmps = 3.0f;

}  // namespace motion
}  // namespace romi_fw

#endif  // ROMI_FW_MOTION_PARAMS_H
