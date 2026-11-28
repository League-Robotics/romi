---
status: in-progress
sprint: '001'
tickets:
- 001-012
- 001-016
---

# `romi_base` ROS node, interfaces and claim

Specification sections 6 and 10; use cases UC-009, UC-010 and UC-023.

- Interfaces package: move action, wheel command, claim service, bump
  event. Settle names and definitions (open item in 12) and record them in
  the specification.
- `cmd_vel` as a jog with a short expiry; move action with chain or
  replace and a completion reason; wheel command; `stop` and `estop`.
- Claim with a lease: grant, renew, refuse others, lapse on silence.
- Republish telemetry as Odometry and TF, Imu, JointState, BatteryState,
  buttons and bump events.
- Tested in the container against the simulated robot.

No hardware needed.
