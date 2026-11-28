---
id: 018
title: 'Fit the firmware in the 32U4: fixed-point motion engine and size trims'
status: in-progress
use-cases:
- SUC-010
- SUC-001
depends-on:
- '011'
github-issue: ''
issue: ''
completes_issue: false
---
<!-- CLASI: Before changing code or making plans, review the SE process in CLAUDE.md -->

# Fit the firmware in the 32U4: fixed-point motion engine and size trims

## Description

Ticket 011 integrated the real firmware core and everything behaves correctly
in simulation, but the AVR build does not fit: flash 34,668 B against the
28,672 B budget (5,996 B over); static RAM 1,556 B of 2,000 B (fits). The stub
baseline is 12,826 B, so the core costs about 21.8 KB: motion engine about
10.6 KB (single-precision soft-float), codec and receive path about 3.9 KB,
link layer about 3.3 KB, static construction about 1.4 KB, soft-float library
about 1.8 KB. Measured trims: `-mcall-prologues` saves 1.06 KB; replacing
`fmodf/sinf/cosf` in `pose.h` saves 0.63 KB; limiting codec pack/unpack to the
directions the 32U4 uses plus lighter static construction is estimated at
about 1.5 KB. That is still about 2.5 KB over, so the motion engine moves to
integer/fixed-point arithmetic. No feature cuts: the budget is physical.
The AVR size criterion moved here from ticket 011 (see sprint.md Architecture
revision). Spec 15.4, verification task 3.

Constraints:

- Behaviour identical within stated tolerances: all existing stepped tests
  (motion, link, integration) keep passing; any tolerance that must loosen is
  listed in this ticket with the measured before/after and a reason.
- The host/sim build and the AVR build compile the SAME source: no forked or
  `#ifdef`-duplicated implementations. Fixed-point types are used by both
  builds (host too), so the simulated robot exercises exactly what the 32U4
  runs. Narrow `#if` for per-direction codec exposure is allowed.
- Aim for no float in the AVR build; any remaining float use is listed with its
  flash cost.

## Files to create or modify

Owned (this ticket only, nothing else running touches them except as noted):

- `firmware/core/src/**` (motion engine to fixed-point: `motion/*`,
  including `pose.h` trig via lookup table or CORDIC-style integer routines;
  codec per-direction pack/unpack; link layer and static construction trims)
- `firmware/core/include/romi_fw/firmware.h` -- `kStorageBytes` only (all other
  public contract headers stay frozen; raise an exception if a contract change
  is truly needed)
- `firmware/arduino/**` (compiler flags in the build script, e.g.
  `-mcall-prologues`, `-ffunction-sections -fdata-sections -Wl,--gc-sections`,
  `-fno-threadsafe-statics`; `size_budget.json` is NOT relaxed)
- `tests/cpp/motion/**`, `tests/cpp/link/**`, `tests/cpp/integration/**`
  (adapt tolerances/fixtures only as listed above; add fixed-point unit tests
  for any new arithmetic helper: saturation, rounding, range)

Must NOT edit `sim/**`, `python/**`, `ros/**`, `protocol/**`, `messages.h`,
`hal.h`, `engine.h`, `docs/design/specification.md`. Tickets 015 and 016 run
concurrently and only read `firmware/core`; they must not edit it.

## Acceptance Criteria

- [ ] `scripts/test-all.sh avr` passes for real: flash <= 28,672 B (stretch: at least ~1 KB headroom, <= 27,600 B) and static RAM within the 2,000 B budget; `size_budget.json` unchanged.
- [ ] `scripts/test-all.sh cpp` passes: all 140 existing C++ cases (including the 33 firmware-in-the-loop integration cases) still green.
- [ ] `uv run pytest python/romi_simtools` passes (real-time sim smoke test with the new engine).
- [ ] Motion engine arithmetic is integer/fixed-point; the AVR map/`avr-nm` shows no (or a documented, minimal) soft-float library; unit tests cover the fixed-point helpers (range, rounding, saturation, trig table accuracy vs `double` within a stated bound).
- [ ] Segment landing accuracy, heading, timing (5.2) and every 5.5 rule test behave as before; any changed tolerance is recorded in this ticket with before/after numbers.
- [ ] Host/sim and AVR builds use the same source files; a check (script or CI assertion) confirms no file under `firmware/core/src` is compiled only for one target except documented thin `#if` guards (list them).
- [ ] Final flash/RAM numbers and a per-module breakdown (motion, codec, link, static init, libs, sketch HAL) recorded in this ticket, with the size progression after each trim step (call-prologues, pose trig, codec per direction, static construction, fixed-point).
- [ ] If it still cannot fit after fixed-point conversion: stop and `throw_ticket_exception` with the numbers, the remaining largest contributors, and the options (feature cuts) instead of relaxing the budget or hiding the failure.

## Implementation Plan

1. Re-measure and record the baseline; apply the cheap measured trims first
   (`-mcall-prologues`, pose trig replacement, per-direction codec, lighter
   static construction) and record each step's size.
2. Convert the motion engine in slices (profile timing, wheel loop, yaw fusion,
   pose, segment accounting), running the stepped motion and integration tests
   after each slice; choose Q-formats per quantity and document ranges and
   overflow handling (use 32-bit intermediates; 64-bit multiplies are costly on
   AVR, avoid in hot paths).
3. Re-run avr size, cpp, simtools; record numbers.

## Testing

- **Existing tests to run**: `scripts/test-all.sh cpp`, `uv run pytest python/romi_simtools`.
- **New tests to write**: fixed-point helper tests under `tests/cpp/motion/`; any added tolerance regression tests.
- **Verification command**: `scripts/test-all.sh avr && scripts/test-all.sh cpp && uv run pytest python/romi_simtools`
