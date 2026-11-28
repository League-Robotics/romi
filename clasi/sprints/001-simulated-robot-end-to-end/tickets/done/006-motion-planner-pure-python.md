---
id: '006'
title: Motion planner (pure Python)
status: done
use-cases:
- SUC-003
depends-on:
- '001'
github-issue: ''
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

- [x] Twist -> wheel velocities (track width, mm/s); limit checks (body and yaw) reject before anything is emitted; `wheels_v`, `move_v` -> JOG with expiry.
- [x] `wheels_x`, `move_x`: trapezoidal profile decomposed into accelerate/cruise/decelerate SEGs; `s = max(2d, b*theta)` (5.1); advisory time per 5.2; rounding remainders carried so chained distances do not drift (property test over 1000 random chains: total error < 1 unit of 0.1 mm).
- [x] Closed-form checks: straight, arc, pivot, tight arc; body distance/heading from the emitted segments recomputed per 5.2 equals the request.
- [x] Chain vs replace flag; intermediate segment inserted when a wheel would reverse; never emits rest-to-rest or opposite-sign-per-wheel segments (property test).
- [x] Keeps ahead of the queue using telemetry queue depth; on `QUEUE_FULL` ack, retries with a new seq-agnostic resend request; completion reported with reason stop/timeout/estop/aborted; corrects reported overshoot on the final segment.
- [x] `go_to_r` / `go_to_w`: arc solve, re-solve as pose telemetry arrives, arrival tolerance, timeout; simulated with an ideal in-test robot model to converge from several start poses.
- [x] `stop` and `estop` immediate and not queued.
- [x] Package imports without rclpy/pyserial.

## Testing

- **Verification command**: `uv run pytest python/romi_planner`

## Reopened (resync under corruption, stalled wheel)

Found by ticket 016: with 0.3% byte corruption the ROS goals finished DONE early.

- **Root cause.** `_resync` compared `len(inflight)` with the telemetry queue depth and,
  after 3 frames, treated the excess as "SEG_DONE lost". The link client resends a SEG
  every 100 ms until ACKed, one reliable command at a time, so a SEG still waiting for
  its ACK is legitimately absent from the 32U4 queue: it was counted as finished (goal
  DONE at 0 mm, or later segments mis-matched, giving TIMEOUT). Reproduced
  deterministically (`test_planner_acks.py`, link latency / ack delay / lost SEG_DONE,
  with and without the client's inferred report) and against the real-time sim
  (`pi_logic/test_faults.py::test_repeated_moves_never_finish_early_over_a_corrupted_link`).
- **Fix.** The planner now distinguishes sent / acknowledged / done: each in-flight
  segment has an `acked` flag set by the new `Planner.on_acked(command)` (additive to
  the frozen `api.py`; called by romi_base's `_on_ack` and the pi-logic rig on an OK
  ack). Resync only drops *acknowledged* segments beyond the reported queue depth, and
  only after 6 frames (> the link client's 3-frame SEG_DONE inference grace, so the
  inferred report normally fires first). If resync does drop a segment, the next
  inferred SEG_DONE is swallowed (`_resynced` credit) so the two inference mechanisms
  never count one segment twice.
- **Stalled wheel.** The firmware now ends a blocked SEG with TIMEOUT; the planner
  already maps that to `Reason.TIMEOUT`. `test_stalled_wheel_times_out_with_the_default_deadline`
  passes unchanged; both xfail markers removed from `tests/integration/ros/test_faults.py`.
- Known limit (not fixed): a late real SEG_DONE arriving after the client already
  inferred one would still double-count; the planner has no seg ids to tell them apart.
