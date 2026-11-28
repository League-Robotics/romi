---
id: "003"
title: "Firmware core motion engine"
status: in-progress
use-cases: [SUC-001, SUC-003, SUC-008]
depends-on: ["001"]
github-issue: ""
issue: firmware-core-motion.md
completes_issue: false
---
<!-- CLASI: Before changing code or making plans, review the SE process in CLAUDE.md -->

# Firmware core motion engine

## Description

Implement `MotionEngine` (declared in `engine.h`) per spec 3.7, 5 and 14.3:
closed-loop wheel speed on encoders, gyro bias calibration and yaw fused with
encoders, pose estimate, JOG/SEG execution (timing 5.2, distance and heading
references), segment queue (8 provisional), chain/replace, jog expiry,
segment timeout, every rule of 5.5, STOP/ESTOP/ESTOP_CLEAR/CONFIG, refusal
before CONFIG, stop when commands stop (UC-022). Portable C++11, no heap, no
Arduino includes. Works on `messages.h` structs; no bytes, no serial.

## Owned paths

`firmware/core/src/motion/**` (including private headers), `tests/cpp/motion/**`
(including `tests/cpp/motion/support/` in-test plant: first-order motor model
and encoder quantiser, written here because the sim is built in parallel).
Must NOT edit `engine.h`, `messages.h`, `hal.h`, `firmware.cpp`, or CMake files.

## Acceptance Criteria

- [ ] Stepped tests in virtual time against the in-test plant; no wall-clock waits; fully repeatable.
- [ ] 5.2: single SEG from non-zero start lands within 1 encoder count-equivalent (0.5 mm) of commanded `s`; chained SEGs join without velocity step.
- [ ] Each 5.5 rule has a test: (1) accel-limited keeps distance, flags, carries velocity; (2) zero end velocity overshoots, reports overshoot; (3) rest-to-rest rejected `REST_TO_REST`; (4) reversal rejected `REVERSAL`; (5) empty queue at speed inserts ramp to zero; (6) full queue `QUEUE_FULL`.
- [ ] JOG replaces queue, scales wheels to arrive together, expires after `time` and ramps to zero; no JOG/SEG in window -> robot stops (UC-022).
- [ ] SEG timeout (advisory time + margin) ends with reason timeout; STOP ramps and clears queue; ESTOP zeroes output immediately and latches until ESTOP_CLEAR; motion refused (`ESTOPPED`) while latched and (`NOT_CONFIGURED`) before CONFIG; BAD_ARGUMENT cases.
- [ ] Yaw closed with fused gyro: a wheel-mismatch plant still tracks commanded heading within tolerance; gyro failure (IMU fault flag input) falls back to encoders and sets the flag.
- [ ] `MotionState` exposes everything TLM_FAST needs (enc, vel, ref, yaw, pose, seg id, queue depth, flags: moving, accel-limited, saturated, jog active, calibrating, configured, estop) and emits `SegDoneEvent`s with reason, time_diff, overshoot.
- [ ] Static check: no `new`/`malloc`/STL containers with heap; compiles under `-std=c++11 -fno-exceptions -fno-rtti`; reports sizeof(MotionEngine) (target < 700 bytes RAM; note value in ticket).

## Implementation Plan

Fixed-point/integer math where cheap, float where the 32U4 budget allows
(note flash use). Files: `segment_queue`, `profile`, `wheel_pid`, `yaw_fusion`,
`pose`, `motion_engine.cpp` under `src/motion/`; tests by rule.

## Testing

- **Verification command**: `scripts/test-all.sh cpp` (doctest filter `motion`).
