---
id: '015'
title: Link client and planner against real-time simulated robot with fault injection
status: done
use-cases:
- SUC-002
- SUC-003
- SUC-008
- SUC-009
depends-on:
- '006'
- '007'
- '011'
github-issue: ''
issue:
- romi-base-link-client.md
- romi-base-planner.md
completes_issue: true
---
<!-- CLASI: Before changing code or making plans, review the SE process in CLAUDE.md -->

# Link client and planner against real-time simulated robot with fault injection

## Description

Spec 16 level 3, second half. Run the real Python codec, link client and
planner against `romi_sim` (real firmware, real-time ptys) using
`romi_simtools`, judge against ground truth, with injected faults. Test-only
ticket; defects found in other tickets' code are fixed by adding failing tests
here and reporting them to the team lead (or a minimal fix if the owning ticket
is already merged and the fix is confined to one function, noted in the ticket).

## Concurrency note

Ticket 018 (fixed-point firmware size work) changes `firmware/core/src/**`
concurrently. This ticket must not edit `firmware/core`; report firmware defects
to the team lead. Tests should rely on behaviour, not firmware internals.

## Owned paths

`tests/integration/pi_logic/**`, `scripts/tests.d/60-pi-logic.sh` (new).

## Acceptance Criteria

- [x] Discovery in `auto` with USB only, UART only, both (USB preferred), neither (retries), and a non-ROMI responder (ignored); CONFIG accepted; identity provisioning via the CLI changes the announced name/UID and persists across a sim restart.
- [x] Planner + link client drive the sim: `move_v`, `wheels_v` with expiry; `move_x` straight/arc/pivot within tolerance of commanded distance/heading by ground truth; chained path; replace; `go_to_r`/`go_to_w` arrival within tolerance; stop and estop (and clear).
- [x] UC-022: kill the client mid-jog -> robot stops by itself; kill mid-chain -> queue runs dry -> ramp to zero.
- [x] Fault runs: random byte corruption (lossy link) still completes a move; dropped link mid-move triggers dead-link detect and reconnect; link switch USB->UART mid-session; stalled wheel -> `timeout` completion reason; push -> bump flag reported once; battery sag flag; IMU failure flag; loop delay does not wedge.
- [x] Lost-frame counters and `crc_errors` agree with the injected loss within tolerance.
- [x] Tolerances and sim parameters documented in the test module docstrings.

## Testing

- **Verification command**: `scripts/test-all.sh pi-logic` (needs the built `romi_sim`; uses `ROMI_SIM_BIN`).

## Implementation notes

- Tests: `tests/integration/pi_logic/` (conftest, `pi_logic_rig.py` = real link client + real planner wired like romi_base, discovery, motion, UC-022, faults). Level script `scripts/tests.d/60-pi-logic.sh`. 45 tests: 44 pass, 1 strict xfail (see below).
- Defect found and fixed (planner, `profile.round_segments`): advisory segment time was rounded to nearest ms, so very short ramps (1.4 ms sent as 1 ms, produced by `go_to` re-planning) exceeded the firmware's 25 % timeout margin and ended with SEG_DONE TIMEOUT, failing the go_to (about 25 % of runs). Advisory time is now rounded up. Unit test added in `python/romi_planner/tests/test_planner.py`.
- Criterion "stalled wheel -> timeout": the firmware finishes a SEG on its reference clock, so a stall yields SEG_DONE DONE (flags SATURATED), never TIMEOUT. Documented by a passing test (stall is reported SATURATED, robot does not move) and a strict xfail test (`test_stalled_wheels_end_with_timeout`). TIMEOUT end to end is proven separately with a planner/firmware acceleration mismatch (`test_a_segment_that_cannot_finish_in_its_time_ends_with_timeout`). Reported to the team lead as a firmware/design gap.
- Environment: pyserial cannot set 250000 baud on a macOS pty (ENOTTY); the rig uses 115200 for the UART in simulation.
