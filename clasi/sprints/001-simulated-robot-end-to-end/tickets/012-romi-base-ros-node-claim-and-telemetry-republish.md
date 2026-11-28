---
id: '012'
title: romi_base ROS node, claim and telemetry republish
status: in-progress
use-cases:
- SUC-003
- SUC-004
depends-on:
- '001'
- '006'
- '007'
github-issue: ''
issue: romi-base-ros-node.md
completes_issue: false
---
<!-- CLASI: Before changing code or making plans, review the SE process in CLAUDE.md -->

# romi_base ROS node, claim and telemetry republish

## Description

Spec 6 and 10; UC-009, UC-010, UC-023. The thin `rclpy` layer over
`romi_planner` and `romi_link`, implementing the interfaces settled in ticket
001. Everything non-ROS stays in the pure packages. Tested in the ROS container
against an in-process fake link client (the simulated robot is used in ticket 016).

## Owned paths

`ros/romi_base/**` (node, claim/lease logic as a pure module
`romi_base/claim.py`, republish conversions as pure functions in
`romi_base/convert.py`, launch file, params, tests). Must NOT edit
`romi_interfaces` (frozen; propose changes via exception) or the pure packages.

## Acceptance Criteria

- [ ] Node `romi_base` with params: link mode (`usb|uart|auto`), ports, limits, track width, `max_wheel_speed`, wheel/encoder constants, lease default.
- [ ] `cmd_vel` -> jog with short expiry only while unclaimed; `drive` / `wheel_cmd` with valid claim token; `move` and `go_to` actions (chain/replace, completion reason, feedback); `stop`, `estop`, `estop_clear` services; `play` buzzer path kept (maps to the link client or marked unsupported with a log).
- [ ] Claim: grant, renew (same token), refuse others (service error and command rejection), lapse after the lease with no renewal, re-claim after lapse, release; pure-unit tests of `claim.py` with a fake clock plus node tests.
- [ ] Republish from `FastTelemetry`/`SlowTelemetry`: `odom` + TF, `imu` (scaled from raw counts using documented constants), `joint_states`, `encoders`, `battery`, `buttons`, `bump` (from impact/skid latches, once per event), `status`.
- [ ] Limits enforced before sending: out-of-limit goals rejected with a clear result.
- [ ] Conversion functions unit-tested without rclpy (`uv run pytest ros/romi_base/test/pure`); node tests run in the container with a `FakeLinkClient`.
- [ ] Node README lists every topic/action/service as implemented against the spec 6 definitions; any discrepancy is reported as an exception, not patched in `romi_interfaces`.

## Testing

- **Verification command**: `uv run pytest ros/romi_base/test/pure && scripts/ros-container.sh colcon test --packages-select romi_base`
