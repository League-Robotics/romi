---
id: '017'
title: One-command compose bring-up, end-to-end tests and run document
status: in-progress
use-cases:
- SUC-001
- SUC-002
- SUC-003
- SUC-004
- SUC-005
- SUC-006
- SUC-007
- SUC-008
- SUC-010
depends-on:
- '013'
- '014'
- '015'
- '016'
- 018
github-issue: ''
issue: sim-bring-up-and-end-to-end-tests.md
completes_issue: true
---
<!-- CLASI: Before changing code or making plans, review the SE process in CLAUDE.md -->

# One-command compose bring-up, end-to-end tests and run document

## Description

Spec 15.3 and 16 level 5. Last ticket: wires all containers, proves each
use case that does not need hardware through its real entry point, folds
decisions into the specification, and documents how to run everything.

## Owned paths

`compose/**` (docker-compose.yml and any extra Dockerfiles for sim,
camera), `scripts/sim-up.sh`, `scripts/sim-down.sh`, `scripts/square-tour.sh`, `tests/e2e/**`,
`scripts/tests.d/70-e2e.sh` (new), `docs/running-the-simulation.md`, `README.md`,
`docs/design/specification.md` (fold in `spec-addenda/wpilib-mapping.md` to 3.8
and delete the addendum; record the provisioning tool in 3.5/12 and settled
decisions in 12; add 15.4 results: AVR size numbers, RobotPy container proof).

## Acceptance Criteria

- [x] `scripts/sim-up.sh` starts simulated 32U4 (`romi_sim` with real firmware), `romi_base`, WPILib bridge, web gateway and synthetic camera; prints the web URL; the page loads from the host browser on Apple Silicon; `scripts/sim-down.sh` stops it all.
- [x] End-to-end tests, each through its real entry point and judged against ground truth: UC-001/002 bounded velocity and wheel drive, UC-003 relative move, UC-004 chained path, UC-005 replace, UC-006 go-to, UC-007 stop, UC-008 estop, UC-018 discovery on either port, UC-022 stop when commands stop, UC-023 competing programs, UC-009/010 ROS client (from a second container), UC-011 HTTP/WebSocket client, UC-012/013 WPILib sample program local and from a second container, UC-014 camera frames served, UC-015/016 page driven by a scripted browser (Playwright or equivalent in a container) using buttons and a synthetic gamepad, UC-017 joystick data reaching the WPILib program, UC-019 CONFIG at connect, UC-020 provisioning.
- [x] **Square tour** (stakeholder request, 2026-11-27), driven through the ROS interface (`/romi/move` action goals from a ROS client, holding a claim), in two parts: (a) one straight trapezoid, 500 mm at 200 mm/s cruise: three segments, rest to cruise to rest; (b) a square with 400 mm sides: four times a straight trapezoid followed by a 90 degree pivot trapezoid (150 mm/s wheel cruise). Each part asserts every move ends `done`, no telemetry frames lost, and ground truth: (a) final position within 10 mm of 500 mm, lateral error under 8 mm; (b) final pose within 15 mm of the start and heading within 3 degrees of 360. Each part records left and right wheel speed, measured and commanded, from the telemetry `romi_base` republishes, and writes a CSV plus a chart image (PNG or SVG, two wheel speeds against seconds from start) under `build/e2e/square-tour/`. A script `scripts/square-tour.sh` runs it on its own against a running `sim-up` and prints the output paths; the run document describes it. Do not tune control gains to make the chart look better: the overshoot seen today (about 257 mm/s on a 200 mm/s command, swing-back to about -78 mm/s at the stop) is a known untuned-gain behaviour to be recorded, not hidden.
- [x] Fault runs end to end: corrupted link, dropped link mid-move, stalled wheel (the move must end `timeout`; the firmware now ends a blocked segment with timeout, reopened ticket 003), push.
- [x] `scripts/test-all.sh` (all levels) green; time for the full run recorded.
- [x] AVR size check re-run on the final tree (after ticket 018 made the firmware fit); numbers recorded in the spec and run doc, taken from ticket 018's final report.
- [x] `docs/running-the-simulation.md`: prerequisites, one-command start, running each test level, using the decoder tool, injecting faults by hand, container/pty notes, known limits (what simulation does not retire: IMU shared-bus, motor constants, gains, UART wiring, one confirming RobotPy run on the Pi).
- [x] Specification updated as listed; bench-verification issue left pending with a pointer.

## Testing

- **Verification command**: `scripts/test-all.sh` and `scripts/test-all.sh e2e`
