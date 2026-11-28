---
id: '011'
title: Firmware core integration and stepped firmware-in-the-loop tests
status: in-progress
use-cases:
- SUC-001
- SUC-003
- SUC-008
- SUC-010
depends-on:
- '002'
- '003'
- '004'
- '005'
- '010'
github-issue: ''
issue:
- firmware-core-motion.md
- firmware-core-link-and-telemetry.md
completes_issue: true
---
<!-- CLASI: Before changing code or making plans, review the SE process in CLAUDE.md -->

# Firmware core integration and stepped firmware-in-the-loop tests

## Description

Replace the stub `Firmware` facade with the real wiring: per port, bytes ->
codec `StreamParser` -> `LinkLayer` -> `MotionEngine`, and reports -> codec ->
port, driven by `Hal`. Then prove it stepped, in virtual time, against the real
plant from ticket 005 (spec 16 level 2, firmware-in-the-loop), and prove it
fits the 32U4.

## Owned paths

`firmware/core/src/firmware.cpp` and all of `firmware/core/**` (integration
fixes in motion/link/codec are allowed here since nothing else in this group
touches them; keep them minimal and log each), `tests/cpp/integration/**`.
Must NOT edit `sim/**` (raise an exception for sim defects).

## Acceptance Criteria

- [ ] Byte-level end to end in C++: encode commands with the C++ codec, feed the sim's ports, decode replies; discovery on USB only, UART only and both (HELLO reply on its own port, telemetry to the latest-HELLO port); non-blocking when a port has no listener.
- [ ] Stepped tests with ground truth for: UC-001 jog to velocity and expiry; UC-003 SEG straight/arc/pivot landing within tolerance of commanded distance and heading; UC-004 chain without velocity step; UC-005 replace; every 5.5 rule through the full stack; UC-007 stop; UC-008 estop latch and clear; UC-022 command silence ramps to zero; CONFIG refusal before configure.
- [ ] Telemetry content matches ground truth (encoder counts, yaw, pose, accel/gyro scales) and SEG_DONE reasons are correct; impact (sim push) and skid (sim wheel slip) detected and reported once.
- [ ] Frame-level fault tolerance: random byte corruption/drops on the link never wedge the firmware, `crc_errors` count rises, recovery within one resend.
- [ ] Python-C++ agreement: a test feeds the Python codec's vector file frames through the full firmware and checks replies (cross-implementation).
- [ ] `scripts/test-all.sh avr` passes on the integrated core (flash and RAM within `size_budget.json`); the numbers are recorded in this ticket. If it cannot fit, the shortfall and the largest contributors are recorded and the ticket is closed with an exception raised for the team lead (do not silently relax the budget).
- [ ] `romi_sim` real-time process now runs the real firmware: smoke test with `romi_simtools` (HELLO -> DEVICE line on both ptys).

## Testing

- **Verification command**: `scripts/test-all.sh cpp && scripts/test-all.sh avr && uv run pytest python/romi_simtools`
