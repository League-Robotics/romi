---
id: '016'
title: romi_base node against the simulated robot in the ROS container
status: in-progress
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

- [ ] Container test harness starts `romi_sim` (pty paths on a shared path), `romi_base` with link `auto`/`usb`/`uart`, waits for `status` connected.
- [ ] `cmd_vel` drive and expiry; `drive`/`wheel_cmd` with claim; `move` action straight/arc/pivot and chain, replace, completion reasons; `go_to` arrival; `stop`; `estop` then refusal then `estop_clear`; all judged against ground truth.
- [ ] Claim: second client refused while lease held; lease lapses when the owner stops renewing (test kills the owner); re-claim works; robot stops when the owner dies mid-motion.
- [ ] Republished state matches ground truth within tolerance: `odom`/TF pose, `imu`, `joint_states`, `encoders`, `battery`, `buttons`; push -> exactly one `bump`.
- [ ] Fault runs: corrupted link, link drop mid-move (node reconnects, `status` reflects), stalled wheel -> `timeout` result.
- [ ] Runs in under 10 minutes total in the arm64 container.

## Testing

- **Verification command**: `scripts/test-all.sh ros-sim` (docker required).
