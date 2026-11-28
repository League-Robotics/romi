---
status: in-progress
sprint: '001'
tickets:
- 001-003
- 001-011
---

# Firmware core: control loops and segment execution

Specification sections 3.7, 5 and 14, built as portable C++ against the
hardware interface (15.1) and tested stepped in virtual time (16, level 2).

- Closed-loop wheel speed on the encoders.
- Gyro bias calibration at start-up; yaw from the gyro fused with the
  encoders; pose estimate.
- `JOG` and `SEG` execution: profile timing (5.2), distance and heading
  references, the queue, chain and replace, jog expiry, segment timeout.
- Every rule in 5.5, `STOP`, `ESTOP`, `ESTOP_CLEAR`, `CONFIG`, and refusal
  to move before configuration.
- Stops when commands stop (use case UC-022).

No hardware needed. Gains are starting points until the bench.
