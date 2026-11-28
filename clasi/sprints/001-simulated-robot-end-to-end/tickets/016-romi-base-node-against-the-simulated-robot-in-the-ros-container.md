---
id: '016'
title: romi_base node against the simulated robot in the ROS container
status: done
use-cases:
- SUC-003
- SUC-004
- SUC-008
depends-on:
- '011'
- '012'
github-issue: ''
issue: romi-base-ros-node.md
completes_issue: true
---
<!-- CLASI: Before changing code or making plans, review the SE process in CLAUDE.md -->

# romi_base node against the simulated robot in the ROS container

## Description

Spec 16 level 4. Build `romi_sim` inside the Kilted container, start
`romi_base` against its ptys, and test through ROS interfaces from launch-test /
pytest clients, judged against the sim ground truth. Test-only ticket (same
defect policy as 015).

## Concurrency note

Ticket 018 (fixed-point firmware size work) changes `firmware/core/src/**`
concurrently. This ticket must not edit `firmware/core`; report firmware defects
to the team lead. Tests should rely on behaviour, not firmware internals.

## Owned paths

`tests/integration/ros/**`, `scripts/tests.d/65-ros-sim.sh` (new).

## Acceptance Criteria

- [x] Container test harness starts `romi_sim` (pty paths on a shared path), `romi_base` with link `auto`/`usb`/`uart`, waits for `status` connected.
- [x] `cmd_vel` drive and expiry; `drive`/`wheel_cmd` with claim; `move` action straight/arc/pivot and chain, replace, completion reasons; `go_to` arrival; `stop`; `estop` then refusal then `estop_clear`; all judged against ground truth.
- [x] Claim: second client refused while lease held; lease lapses when the owner stops renewing (test kills the owner); re-claim works; robot stops when the owner dies mid-motion.
- [x] Republished state matches ground truth within tolerance: `odom`/TF pose, `imu`, `joint_states`, `encoders`, `battery`, `buttons`; push -> exactly one `bump`.
- [x] Fault runs: corrupted link, link drop mid-move (node reconnects, `status` reflects), stalled wheel -> `timeout` result.
- [x] Runs in under 10 minutes total in the arm64 container.

## Testing

- **Verification command**: `scripts/test-all.sh ros-sim` (docker required).

## Implementation notes

- Harness: `tests/integration/ros/rig.py` (sim + `romi_base` process + rclpy client,
  fresh per test, unique `ROS_DOMAIN_ID`); runner `scripts/tests.d/65-ros-sim.sh`.
- Defects found and fixed in `ros/romi_base` (with unit tests in `test/test_node.py`):
  1. romi_link's default dead-link timeout (10 telemetry periods = 200 ms) declared the
     link lost, aborted motion and rediscovered on ordinary scheduling hiccups of a
     loaded machine. New parameter `dead_link_ms` (default 1000) sets `dead_link_periods`.
  2. Telemetry messages were stamped when the 100 Hz timer processed them; they are now
     stamped with the frame's reception time (`rx_time`).
- Defects found elsewhere (tests are `xfail`, reasons in the markers):
  1. planner `_resync` treats a SEG still waiting for its ACK as one whose SEG_DONE was
     lost: under 0.3% byte corruption goals finish DONE early (robot short of its
     distance). Passes at 0.1% corruption.
  2. A stalled wheel never gives TIMEOUT with the default deadline: firmware segments are
     clocked and end DONE (SEG_DONE flag SATURATED); the planner ignores the flag. A goal
     whose own `timeout` is shorter does end in TIMEOUT (tested, passes).
- Firmware observations (not fixed): wheel speed overshoots ~25% on ramp-up from rest
  (0.256 m/s for a 0.2 m/s cruise); with one wheel stalled the PI winds up (duty pinned
  at 1000) and the other wheel reverses after the segment ends.
