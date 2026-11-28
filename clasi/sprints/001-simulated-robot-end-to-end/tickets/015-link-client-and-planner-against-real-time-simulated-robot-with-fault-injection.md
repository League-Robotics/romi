---
id: '015'
title: Link client and planner against real-time simulated robot with fault injection
status: in-progress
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

- [ ] Discovery in `auto` with USB only, UART only, both (USB preferred), neither (retries), and a non-ROMI responder (ignored); CONFIG accepted; identity provisioning via the CLI changes the announced name/UID and persists across a sim restart.
- [ ] Planner + link client drive the sim: `move_v`, `wheels_v` with expiry; `move_x` straight/arc/pivot within tolerance of commanded distance/heading by ground truth; chained path; replace; `go_to_r`/`go_to_w` arrival within tolerance; stop and estop (and clear).
- [ ] UC-022: kill the client mid-jog -> robot stops by itself; kill mid-chain -> queue runs dry -> ramp to zero.
- [ ] Fault runs: random byte corruption (lossy link) still completes a move; dropped link mid-move triggers dead-link detect and reconnect; link switch USB->UART mid-session; stalled wheel -> `timeout` completion reason; push -> bump flag reported once; battery sag flag; IMU failure flag; loop delay does not wedge.
- [ ] Lost-frame counters and `crc_errors` agree with the injected loss within tolerance.
- [ ] Tolerances and sim parameters documented in the test module docstrings.

## Testing

- **Verification command**: `scripts/test-all.sh pi-logic` (needs the built `romi_sim`; uses `ROMI_SIM_BIN`).
