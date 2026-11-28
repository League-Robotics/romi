---
id: "006"
title: "Motion planner (pure Python)"
status: in-progress
use-cases: [SUC-003]
depends-on: ["001"]
github-issue: ""
issue: romi-base-planner.md
completes_issue: false
---
<!-- CLASI: Before changing code or making plans, review the SE process in CLAUDE.md -->

# Motion planner (pure Python)

## Description

Implement `Planner` (`romi_planner/api.py`) per spec 4 and 5, UC-001 to UC-008,
pure Python, no ROS, no IO, no wall-clock (time passed in). Output are
`romi_proto.messages` objects (Jog, Seg, Stop, EStop) plus a finished reason.

## Owned paths

`python/romi_planner/**` (src and tests). Imports only `romi_proto.messages` and
`romi_link.telemetry` (frozen contracts). Must NOT edit those or any other package.

## Acceptance Criteria

- [ ] Twist -> wheel velocities (track width, mm/s); limit checks (body and yaw) reject before anything is emitted; `wheels_v`, `move_v` -> JOG with expiry.
- [ ] `wheels_x`, `move_x`: trapezoidal profile decomposed into accelerate/cruise/decelerate SEGs; `s = max(2d, b*theta)` (5.1); advisory time per 5.2; rounding remainders carried so chained distances do not drift (property test over 1000 random chains: total error < 1 unit of 0.1 mm).
- [ ] Closed-form checks: straight, arc, pivot, tight arc; body distance/heading from the emitted segments recomputed per 5.2 equals the request.
- [ ] Chain vs replace flag; intermediate segment inserted when a wheel would reverse; never emits rest-to-rest or opposite-sign-per-wheel segments (property test).
- [ ] Keeps ahead of the queue using telemetry queue depth; on `QUEUE_FULL` ack, retries with a new seq-agnostic resend request; completion reported with reason stop/timeout/estop/aborted; corrects reported overshoot on the final segment.
- [ ] `go_to_r` / `go_to_w`: arc solve, re-solve as pose telemetry arrives, arrival tolerance, timeout; simulated with an ideal in-test robot model to converge from several start poses.
- [ ] `stop` and `estop` immediate and not queued.
- [ ] Package imports without rclpy/pyserial.

## Testing

- **Verification command**: `uv run pytest python/romi_planner`
