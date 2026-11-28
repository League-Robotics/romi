---
id: 019
title: 'Tune the wheel control loops: no overshoot, no swing-back'
status: in-progress
use-cases:
- SUC-001
- SUC-003
depends-on:
- '003'
- 018
github-issue: ''
issue: tune-wheel-control-to-remove-overshoot.md
completes_issue: true
---
<!-- CLASI: Before changing code or making plans, review the SE process in CLAUDE.md -->

# Tune the wheel control loops: no overshoot, no swing-back

## Description

Stakeholder request (2026-11-27): "those overshoots on your charts are
terrible, so we're going to have to add an extra ticket for tuning your PIDs to
get rid of those overshoots." The square-tour charts show about 257 mm/s on a
200 mm/s command and a swing-back to about -78 mm/s at the stop. Fix this in
the firmware control loops (spec 3.7), in the simulated plant, as starting
values for the bench (spec 15.4: gains tuned in simulation are starting points
only).

Method: diagnose before changing numbers. Record step and ramp responses and
find where the overshoot comes from: integrator wind-up during the ramp,
missing velocity/acceleration feedforward, the position/distance loop fighting
the velocity loop, the yaw loop's differential term, velocity-estimate lag from
encoder differencing, the position hold at stop. Prefer structural fixes
(feedforward from the reference velocity and acceleration, anti-windup or
conditional integration, a properly shaped hand-over into position hold) over
just lowering gains. A sluggish loop that hides overshoot by lagging fails the
tracking criterion.

## Files to create or modify

- `firmware/core/src/motion/**` (control structure, gains as named constants in
  one place, documentation of each term in the directory)
- `tests/cpp/motion/**` and `tests/cpp/integration/**` (new control-quality
  tests: step, ramp, stop, plant sweep)
- `sim/**` only to expose plant parameters to tests if strictly needed
  (additive changes only)
- `scripts/square-tour.sh` and `tests/e2e/square_tour/**` only to add pass/fail
  thresholds on overshoot (after ticket 017 has merged them; the team lead
  sequences this)

Must NOT edit: the wire format, the public interfaces of the contract headers,
`python/**`, `ros/**`.

## Acceptance Criteria

All measured on wheel speed against the commanded reference, in stepped
virtual-time firmware-in-the-loop tests with the sim plant, plus the real-time
square tour.

- [ ] Ramp-up overshoot <= 5% of the commanded cruise on a straight (200 mm/s) and on a 90 degree pivot (150 mm/s wheel speed), and also at 100 and 400 mm/s straights.
- [ ] At a stop, measured wheel speed does not reverse by more than 5% of the cruise speed it came from, and is within +/-5 mm/s of zero within 150 ms of the reference reaching zero.
- [ ] Tracking: during the constant-acceleration ramp the measured speed lags the reference by no more than 25 ms equivalent; steady-state cruise error <= 2% (mean).
- [ ] Robustness: the above hold (overshoot limit relaxed to 10%) across a plant sweep: motor time constant x0.6 to x1.6, motor gain x0.8 to x1.2, battery 6.5 V to 8.5 V, left/right mismatch up to 8%, dead band 0 to 2x default. The sweep is a parameterised test; the worst case per criterion is reported in this ticket.
- [ ] No regression: landing accuracy, heading hold with wheel mismatch (gyro on), blocked-segment TIMEOUT behaviour, and every existing test in `scripts/test-all.sh cpp`, `python` and `pi-logic` keep passing.
- [ ] Square tour re-run through ROS: straight and square charts regenerated; overshoot <= 5% asserted by the square-tour test; final-pose tolerances unchanged.
- [ ] Still fixed-point only (no float, no 64-bit), same source for sim and AVR; `scripts/test-all.sh avr` passes; flash and RAM reported (flash is 27,696 of 28,672 B at the start of this ticket: 976 B headroom).
- [ ] Control structure and every gain documented in `firmware/core/src/motion/` (what each term does, units, how it was chosen) with a note on how to re-tune on the bench; gains are named constants in one place.
- [ ] Nothing on the wire changes. Record in this ticket whether a runtime gain-setting command would fit, with its measured flash cost, as input for the bench issue.

## Implementation Plan

1. Add instrumented step, ramp and stop tests; record the baseline curves.
2. Identify the overshoot sources from the list above; fix structurally.
3. Add the parameterised plant-sweep test and iterate until all criteria hold
   at the worst case.
4. Re-run everything, then the square tour once 017 has merged; record numbers.

## Testing

- **Existing tests to run**: `scripts/test-all.sh cpp`, `python`, `pi-logic`.
- **New tests to write**: step/ramp/stop quality tests; plant-sweep test.
- **Verification command**: `scripts/test-all.sh cpp && scripts/test-all.sh avr && scripts/test-all.sh python && scripts/test-all.sh pi-logic`, plus `scripts/square-tour.sh` once 017 is merged.
