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

- [x] Ramp-up overshoot <= 5% of the commanded cruise on a straight (200 mm/s) and on a 90 degree pivot (150 mm/s wheel speed), and also at 100 and 400 mm/s straights.
- [x] At a stop, measured wheel speed does not reverse by more than 5% of the cruise speed it came from, and is within +/-5 mm/s of zero within 150 ms of the reference reaching zero.
- [x] Tracking: during the constant-acceleration ramp the measured speed lags the reference by no more than 25 ms equivalent; steady-state cruise error <= 2% (mean).
- [ ] Robustness: the above hold (overshoot limit relaxed to 10%) across a plant sweep: motor time constant x0.6 to x1.6, motor gain x0.8 to x1.2, battery 6.5 V to 8.5 V, left/right mismatch up to 8%, dead band 0 to 2x default. The sweep is a parameterised test; the worst case per criterion is reported in this ticket.
- [x] No regression: landing accuracy, heading hold with wheel mismatch (gyro on), blocked-segment TIMEOUT behaviour, and every existing test in `scripts/test-all.sh cpp`, `python` and `pi-logic` keep passing.
- [ ] Square tour re-run through ROS: straight and square charts regenerated; overshoot <= 5% asserted by the square-tour test; final-pose tolerances unchanged.
- [ ] Still fixed-point only (no float, no 64-bit), same source for sim and AVR; `scripts/test-all.sh avr` passes; flash and RAM reported (flash is 27,696 of 28,672 B at the start of this ticket: 976 B headroom).
- [x] Control structure and every gain documented in `firmware/core/src/motion/` (what each term does, units, how it was chosen) with a note on how to re-tune on the bench; gains are named constants in one place.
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

## Results (programmer, 2026-11-27)

Status: firmware and stepped tests done; three items are open and are not
ticked: the plant sweep (extreme corners miss the criteria, numbers below), the
AVR size check and the ROS square tour. The Docker daemon (OrbStack) has been
unresponsive for everybody since about 22:45 (every `docker` command, mine and
other agents', hangs), so `scripts/test-all.sh avr` could not run, and the
square tour needs ticket 017 on the branch anyway.

### Diagnosis (evidence: `firmware/core/src/motion/README.md`, section "Where the overshoot and swing-back came from")

Measured on the simulator's plant, 200 mm/s straight, 100 Hz, true wheel speed:
old loop 29.7% overshoot, 24.4% reversal, 471 ms settle, 51 ms lag (telemetry 71 ms).

* Overshoot: (a) the speed estimate lagged the wheel by 20 ms (0.35 low pass on a
  backward difference), so PI was driven by a phantom error during every ramp;
  (b) the position loop integrated the tracking lag (reference minus measured
  travel, 10 mm at the end of the ramp) into extra speed at K = 8/s, 18 of the 29
  points (position loop off alone: 11.1%); (c) no acceleration feedforward.
  The zero-order hold of a 100 Hz loop adds `a*T` = 10 mm/s on top (10% of a
  100 mm/s cruise) unless the feedforward looks one period ahead.
* Swing-back: the motor dead band (60 duty) means a duty in +-60 only coasts; the
  old feedforward (`1.3 v`, dead band ignored) never asked for the negative duty
  beyond it that braking needs, the wheel arrived at zero 10 to 20 mm/s late and
  coasted ~1 mm past, then the hold (K = 30/s) reversed it through the dead band
  and the wound-up integrator kept pushing: -40 .. -78 mm/s, ringing 0.5 s.
* Not in the list: the yaw loop's integral wound up unseen inside the dead band
  and kicked a wheel 0.5 s after every pivot stop.
* Step by step (200 mm/s, 100 Hz): ff + estimator 11.4% / 5.8%; + accel-aided
  estimator 6.4% / 13%; + one period of look-ahead 0.4% / 11.8%; + dead band by
  the sign of `v + tau a` 0.3% / 3.7% / 129 ms; + dead zone and driving the last
  period 0.2% / 0.0% / 5 ms (overshoot / reversal / settle).

### Control structure (all in `firmware/core/src/motion/`, documented there)

Loop one period behind the generator so the feedforward is taken over exactly
the coming period; feedforward = inverse motor model (`x = v + tau a`,
`duty = x/G + sign(x) db`, battery scaled); alpha-beta speed estimator on wheel
position aided by the reference acceleration; PI with conditional integration,
integrator clamp and drop at rest; position loop with a dead zone and a hold
gain once the reference stopped; yaw loop now a PI on the heading error giving a
differential speed (slew limited to twice the wheel acceleration limit, target
shift kept in the position error, frozen at rest) so its authority no longer
depends on the position loop gain. Gains: one place, `wheel_tuning.h`, one set
per rate. Nothing on the wire changed.

### The rate experiment (stakeholder direction: try 200 and 250 Hz)

The loop rate is ONE constant: `kControlHz` in `motion_params.h`
(`-DROMI_CONTROL_HZ=n`); the period, the cycle counts (gyro calibration 0.5 s,
idle release 1.5 s, flag hold 100 ms), the fusion weight, the estimator gains and
the facade's overrun budget (2 periods) are derived from it. Each rate got its own
tuning set by a random-restart hill climb over (Kp, Ki, estimator bandwidth,
position gains, dead zone, integrator clamp, feedforward gain/tau/dead band) with
the plant sweep as the objective (the method is described in the README; the
scratch harness itself is not in the repo); the structure is identical, the gains are not
scaled. Results with the final code (true wheel speed; "est" = what telemetry
shows; worst of both wheels; lag is behind the published reference and includes
the one period of latency):

| | 100 Hz | 200 Hz (chosen) | 250 Hz |
|---|---|---|---|
| nominal overshoot, straight 200 / 100 / 400, pivot | 2.0 / 3.1 / 1.4 / 2.8% | 1.8 / 3.9 / 1.2 / 4.0% | 1.1 / 1.5 / 0.6 / 3.2% |
| nominal overshoot as telemetry shows it (worst) | 4.0% | 4.7% | 4.7% |
| nominal stop reversal true (est), worst | 0.5% (1.5%) | 0.3% (2.5%) | 0.3% (1.2%) |
| nominal settle to +-5 mm/s after ref = 0, worst | 67 ms | 56 ms | 77 ms |
| nominal ramp lag true (est), worst | 16 (18) ms | 11 (14) ms | 10 (13) ms |
| nominal cruise error true (est), worst | 0.63% (2.54%) | 0.96% (1.57%) | 0.86% (1.32%) |
| sweep worst overshoot true / est | 23.4 / 21.0% | 15.8 / 16.0% | 15.5 / 19.0% |
| sweep worst reversal true / est | 9.9 / 12.0% | 8.1 / 8.0% | 6.2 / 8.0% |
| sweep worst settle | 1031 ms | 261 ms | 238 ms |
| sweep worst ramp lag | 41 ms | 29 ms | 29 ms |
| sweep worst cruise error | 2.42% | 2.11% | 1.94% |
| quantisation: speed step per encoder count per period | 15 mm/s | 31 mm/s | 38 mm/s |
| operation count per cycle (UNMEASURED on hardware) | 29 mulshr + ~14 divisions, ~1.0-1.8 ms | same | same |
| share of the 32U4 (unmeasured; ticket 018's 1.5-2.5 ms estimate in brackets) | 10-18% (15-25%) | 20-36% (30-50%) | 25-45% (38-62%) |

Choice: **200 Hz**. 100 Hz is clearly worse (sweep worst cases 1.5 to 4x, nominal
telemetry cruise error over 2% at 100 mm/s); 250 Hz has the same sweep worst cases
as 200 Hz (the search converged to the same score, 1.65 of the limit, from several
starts), only a few milliseconds less latency and a small nominal gain, for 25% more
CPU on a part whose cycle was already estimated at up to half the period. The plateau
at ~1.6x the sweep limits is structural (below), not sample-rate limited.
The model-aided estimator (predicting the speed from the applied duty and the
motor model) was tried as well and was not better (1.85 vs 1.65).

Estimator and quantisation: one count is 0.153 mm, so differencing over a period
is 15 to 38 mm/s per count. The speed estimate is an alpha-beta tracker on the
wheel *position* (not a difference), aided by the reference acceleration; its
single parameter is a bandwidth in rad/s, re-derived per rate (62 / 86 / 95 rad/s).
The HAL still provides counts only (no change). At 100 mm/s the telemetry speed
ripples by about 4% peak (1.6% mean error) at 200 Hz.

CPU budget: see the table row; the operation count is 29 `mulshr` (about 400 AVR
cycles each by reading the code) and about 14 32-bit divisions (two sin/cos,
pose accumulators, battery scale), all UNMEASURED on hardware. If 200 Hz does not
fit when measured, the cuts in order: pose update (13 of the divisions) every second
cycle from accumulated distance and heading; reference generator + yaw + position
loops every second cycle with interpolation (the fast part is 17 `mulshr`);
`mulshr` -> `mul` where operands fit 16 bits. A multi-rate split was not built:
the evidence does not call for 250 Hz.

IMU and I2C: the gyro makes 1.66 kHz and each facade step reads it (~0.5 ms), so
a fresh sample exists every cycle; the wheel loop does not use the gyro at all (it
enters only the yaw fusion, which integrates rate * dt); a new test holds the gyro
sample for 10 ms (two cycles) and the wheel metrics still meet the criteria.

Sim cadence: stepped mode ticks 1 ms (divides 5 ms; tests assert the loop runs at
`kControlHz`, within 10%, and never faster than the period). Real-time mode:
`romi_sim` slept `poll(1 ms)` per firmware step, which really sleeps 1.26 ms on
macOS and would turn a 4 ms period into ~5 ms; changed (additive, `sim/app/main.cpp`)
to `poll(0)` + `usleep(250)`, measured step interval 0.39 ms; a test with ticks of
250..750 us checks the cadence within one tick.

### Per-criterion results (200 Hz, sim plant)

* Overshoot <= 5% nominal: true 1.8 / 3.9 / 1.2 / 4.0% (straight 200 / 100 / 400,
  90 degree pivot at 150 mm/s), telemetry 2.5 / 4.0 / 1.2 / 4.7%. Met.
* Stop: reversal <= 0.3% true (2.5% telemetry), within +-5 mm/s of zero at 56 ms
  worst. Met.
* Tracking: ramp lag <= 11 ms true (14 ms telemetry; includes the one period of
  latency); cruise error <= 0.96% true, 1.57% telemetry. Met. Also met: 500 and
  2000 mm/s^2 and an arc.
* Robustness (243 plants per scenario; the five axes of the ticket): NOT met in the
  extreme corners. Worst case per criterion, with the plant that caused it:
  overshoot 15.8% (limit 10%; straight 100, tau x1.6, gain x0.8, 8.5 V, mismatch
  -8%, dead band x2); reversal 8.1% (limit 5%; straight 100, tau x0.6, gain x1.2,
  8.5 V, mismatch +8%, dead band 0); settle 261 ms (limit 150 ms; straight 400,
  tau x0.6, gain x1.2, 7.5 V, mismatch +8%, dead band 0); ramp lag 29 ms (limit
  25 ms; tau x1.6, gain x0.8, 6.5 V, mismatch -8%, dead band x2); cruise error
  2.11% (limit 2%; pivot, tau x0.6, gain x1.2, 8.5 V, mismatch +8%, dead band x2).
  Most plants of the sweep meet every criterion; the misses are the two opposite
  corners (slow and weak: under-driven, the integrator catches up and overshoots;
  fast and strong: poorly damped at the stop) where the plant's loop gain differs
  4x between them, which a fixed PI cannot serve. Closing the gap needs
  adaptation or gain scheduling (identify tau and G in the first 50 ms of a move);
  not attempted. The test is a regression guard at the measured worst case.
* No regression: landing accuracy (5.2 within 0.5 mm, UC-003), heading hold with a
  3% wheel mismatch with the gyro on, blocked-segment TIMEOUT, skid/impact
  detection: all existing tests pass unchanged.
* Fixed point only: no float or 64-bit types added; same source for sim and AVR.
  The fixed-point constants of the default rate are pinned by `static_assert`s.

### Tests

* `scripts/test-all.sh cpp`: 172 test cases pass (new: `test_wheel_control.cpp`
  nominal, extra accelerations, stop, stale gyro, plant sweep;
  `test_control_rate.cpp`; the WheelPid unit test rewritten for the new API).
* `scripts/test-all.sh python`: 1 passed. `scripts/test-all.sh pi-logic`: 45 passed.
* `scripts/test-all.sh avr`: NOT RUN (Docker daemon unresponsive).

### Flash and RAM

Flash: NOT MEASURED (see above); the budget is 27,696 of 28,672 B at the start of
the ticket. The change adds code (estimator, feedforward, yaw PI, slew) and removes
some (old filter, one division); I expect a net increase of a few hundred bytes
but cannot say whether it fits in the 976 B headroom without the build. If it
does not fit, what I would cut: the yaw slew limiter and the dead-zone expression
(~100 B), the per-rate tuning sets are constants and cost nothing, then the
`yint_` clamp; do not relax the size check. RAM: +32 B of MotionCore state
(`eps_`, `refc_`, `rdp_`, `yint_`, `yvp_`: 344 -> 376 B on the host, 8 B pointer),
inside `Firmware::kStorageBytes`.

### Runtime gain-setting command (input for the bench issue)

Not measured (needs the AVR build). A ready prototype of the engine side exists
outside the repo: `scratchpad/rt/make.sh` makes a copy of the repo whose 9 derived
gain constants are RAM variables (36 B) with a setter reachable from `apply()`;
run `repo/firmware/arduino/build-size-check.sh` in it and subtract the baseline.
By estimate: each use of a constant becomes a 4-byte RAM load instead of an
immediate (about 25 uses, +100 to 150 B), the setter ~100 B, plus the command
handler in the link layer (a wire change, out of scope here) 150 to 300 B:
roughly 350 to 550 B all told, i.e. it would fit the 976 B headroom only if the
rest of this change costs under ~400 B.

### Open

1. `scripts/test-all.sh avr` and the flash/RAM numbers (Docker down).
2. Square tour: merge `sprint/001-simulated-robot-end-to-end` after ticket 017,
   add the <= 5% overshoot assertion to `tests/e2e/square_tour`, run
   `scripts/square-tour.sh`, record the chart paths. The tour runs the real-time
   sim, so expect the telemetry-side numbers (est column) rather than the true ones.
3. Sweep criteria in the extreme corners (above).
