---
status: in-progress
sprint: '001'
tickets:
- 001-006
- 001-015
---

# `romi_base` motion planner (no ROS)

Specification sections 4 and 5; use cases UC-001 to UC-008.

- Twist to wheel velocities; limit checks before anything is sent.
- Trapezoidal profiles decomposed into segments for `wheels_x` and
  `move_x`, with `s` per 5.1 and advisory time per 5.2, carrying rounding
  remainders so chained distances do not drift.
- Chain and replace; intermediate segments so no wheel reverses within a
  segment; never emits a rest-to-rest segment.
- `wheels_v` and `move_v` as jogs with expiry.
- `go_to_r` and `go_to_w`: arc solve, re-solve as the robot proceeds,
  arrival tolerance, timeout.
- Keeps ahead of the queue, handles `QUEUE_FULL`, reports completion with a
  reason, and corrects reported overshoot.
- Pure logic tested against closed-form expectations, then against the
  simulated robot's ground truth.

No hardware needed.
