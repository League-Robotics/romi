---
id: '011'
title: Firmware core integration and stepped firmware-in-the-loop tests
status: done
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
exception:
  resolved: moved size criterion to ticket 018
  thrown_by: programmer
  thrown_at: '2026-11-28T02:49:10.936668+00:00'
  attempted: 'Integrated codec + MotionCore + LinkCore in the Firmware facade; all
    other acceptance criteria are met (140 C++ cases pass on macOS and Linux, 28 simtools
    tests pass). Built the 32U4 sketch with scripts/test-all.sh avr: flash 34668 B
    vs budget 28672 B (5996 B over); static RAM 1556 B vs 2000 B (fits). The stub
    baseline is 12826 B flash, so the core costs about 21.8 KB. Largest contributors:
    MotionCore about 10.6 KB (soft-float), codec plus receive path inlined into the
    facade about 3.9 KB, LinkCore about 3.3 KB, Firmware static construction about
    1.4 KB, soft-float library about 1.8 KB. Measured trims: -mcall-prologues saves
    1.06 KB; replacing fmodf/sinf/cosf in pose.h saves 0.63 KB. Compiler flags (-fno-inline-small-functions
    etc.) gave nothing more. Estimated further low-risk trims (codec pack/unpack limited
    to the directions the 32U4 uses, lighter static construction) come to about 1.5
    KB. That still leaves about 2.5 KB over.'
  conflict: size_budget.json (flash_budget_bytes 28672) and the ticket 011 acceptance
    criterion that scripts/test-all.sh avr passes on the integrated core. The budget
    cannot be met without a structural change (motion engine in fixed point, or dropping
    features) or a decision to change the budget. Neither is within the programmer's
    remit, and the ticket forbids silently relaxing the budget.
  surface: internal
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

- [x] Byte-level end to end in C++: encode commands with the C++ codec, feed the sim's ports, decode replies; discovery on USB only, UART only and both (HELLO reply on its own port, telemetry to the latest-HELLO port); non-blocking when a port has no listener.
- [x] Stepped tests with ground truth for: UC-001 jog to velocity and expiry; UC-003 SEG straight/arc/pivot landing within tolerance of commanded distance and heading; UC-004 chain without velocity step; UC-005 replace; every 5.5 rule through the full stack; UC-007 stop; UC-008 estop latch and clear; UC-022 command silence ramps to zero; CONFIG refusal before configure.
- [x] Telemetry content matches ground truth (encoder counts, yaw, pose, accel/gyro scales) and SEG_DONE reasons are correct; impact (sim push) and skid (sim wheel slip) detected and reported once.
- [x] Frame-level fault tolerance: random byte corruption/drops on the link never wedge the firmware, `crc_errors` count rises, recovery within one resend.
- [x] Python-C++ agreement: a test feeds the Python codec's vector file frames through the full firmware and checks replies (cross-implementation).
- [x] The AVR size check (`scripts/test-all.sh avr`) is ENFORCED on the integrated core and its measured result is recorded here: flash 34668 B vs budget 28672 B (over), RAM 1556 B vs 2000 B (within). Fitting the budget is deferred to ticket 018 per the sprint.md Revision (size breakdown and trim measurements are in the notes below).
- [x] `romi_sim` real-time process now runs the real firmware: smoke test with `romi_simtools` (HELLO -> DEVICE line on both ptys).

## Testing

- **Verification command**: `scripts/test-all.sh cpp && scripts/test-all.sh avr && uv run pytest python/romi_simtools`


## Implementation notes

**Facade** (`firmware/core/src/firmware.cpp`): `Impl` (placement-constructed in
`storage_`) owns MotionCore, LinkCore, two StreamParsers and one shared tx
scratch (66 B), and implements `LinkOutput` (encode_frame -> `serial_write`;
a short write counts as a drop). `step()`: pump both ports (<= 96 B per port per
step) -> parser -> `on_command`/`on_text`, parser crc/overrun deltas ->
`note_*`; read encoders + IMU + battery on EVERY step (Hal encoders need
>= 100 Hz polling; the caller loops at kHz) -> `MotionCore::step` -> `set_motors`
-> `LinkCore::step`. A gap between steps > 20 ms is `note_loop_overrun()`.
`kStorageBytes`: 700 on AVR (650 does not fit), 1024 on a 64-bit host.

**Changes outside the facade (minimal, logged):**
- `link_core.cpp/.h`: skid threshold 40 -> 60 deg/s and re-arm hysteresis (a skid
  ends only when the disagreement falls below half the threshold). 40 deg/s gave a
  false skid when a pivot jog stops (filtered wheel velocity lags the gyro), and
  a hovering rate counted one slip as 3 events.
- `firmware/arduino/build-size-check.sh` (ticket 010's script): it copied only
  `*.cpp` of the core, but link/ and motion/ have private headers; it now copies
  `firmware/core/src` whole and puts it on the include path. Also an optional
  `ROMI_AVR_EXTRA_FLAGS` for experiments.
- `tests/cpp/sim/test_sim_robot.cpp`: the "serial_write never blocks" test relied
  on the stub being silent at boot (the real firmware announces); it now runs a
  quiet in-test Program.
- `python/romi_simtools/tests/test_firmware_smoke.py` (new): real-time process
  with the real firmware (HELLO -> DEVICE on both ptys, CONFIG, 3 chained SEGs
  land, telemetry flows). Passes on macOS and in romi-ros-kilted.

**Findings for downstream tickets:**
- SEG `time` is advisory but also the timeout backstop (time * (100+margin)%).
  An acceleration-limited SEG whose real duration exceeds 1.5x the advisory time
  ends with TIMEOUT, not DONE, and reports no overshoot. A planner that wants
  rule 5.5(1)/(2) reported must send the achievable duration.
- After a jog expires or a pivot stops, the position hold swings the wheels a few
  mm/s back past zero for ~0.3 s (truth vl up to ~ -0.06 m/s after a 100 mm/s
  pivot jog). Not a bug per se; tests do not assert < 5 mm/s straight after expiry.

**Tests:** `tests/cpp/integration/` (rig + discovery, motion stack, faults,
cross-implementation): 33 test cases. `scripts/test-all.sh cpp`: 140 cases pass
(macOS and Linux container); `uv run pytest python/romi_simtools`: 28 pass.

**AVR size (enforced, over budget; fitting moved to ticket 018).** `scripts/test-all.sh avr` now enforces the budget (the
"STUB facade" text is gone) and FAILS: flash 34668 B vs budget 28672 (5996 B
over), static RAM 1556 B vs 2000 (fits). Baseline with the stub facade: flash
12826 B, so the core costs ~21.8 KB of flash. Largest contributors (avr-nm):
MotionCore (step 4774 + start_next 2100 + apply 1806 + refresh_state 608 +
start_ramp 566 + seg_move 386 + rest = ~10.6 KB, soft-float), codec + receive
path inlined into the facade (pump 2460 + send_report 1420 = ~3.9 KB),
LinkCore ~3.3 KB (step 1676, on_command 552, load_identity 420), static
construction of the Firmware object ~1.4 KB, soft-float library ~1.8 KB.
Measured trims: `-mcall-prologues` -1.06 KB; replacing fmodf/sinf/cosf in
pose.h -0.63 KB; other known low-risk trims (codec pack/unpack restricted to the
directions the 32U4 uses, lighter static construction) are estimated at
~1.5 KB. Together still ~2.5 KB over: the gap needs a structural change (motion
in fixed point, or fewer features) or a decision on the budget.
