# Motion engine: control structure and tuning (ticket 019)

Everything here is fixed point (see `fixed.h`), the same source on the host
(simulation, tests) and on the 32U4. Units: speed `vq` = mm/s * 4096, distance
nm, time us, duty -1000..1000 (internally Q8). The gains are named constants
in ONE file, `wheel_tuning.h`; derived fixed-point constants and the other
limits are in `motion_params.h`.

## Loop rate

`kControlHz` in `motion_params.h` is the only place the rate is set
(`-DROMI_CONTROL_HZ=<n>` overrides it for experiments). `kControlPeriodUs`,
the cycle counts (gyro calibration, idle release, flag hold), the fusion
weight, the estimator gains and the facade's loop-overrun budget are all
derived from it. A cycle runs on the first `step()` at or after the period, so
the rate is only met if the caller steps faster than the period (the
Arduino `loop()` and the sim do, at 1 to 4 kHz).

The default is **200 Hz** (period 5 ms), chosen from a side-by-side comparison
of 100, 200 and 250 Hz with the gains re-derived for each (ticket 019, rate
experiment): 100 Hz is clearly worse (every plant-sweep worst case 1.5 to 4x
the 200 Hz one), 250 Hz is no better than 200 Hz (same sweep worst cases, a few
milliseconds less latency) and costs 25% more of a CPU that is already the
tightest resource. A tuning set per rate is kept in `wheel_tuning.h`
(`#if ROMI_CONTROL_HZ == ...`), so the experiment can be repeated:
`cmake -DCMAKE_CXX_FLAGS=-DROMI_CONTROL_HZ=250 ...` and
`ROMI_CTL_REPORT=1 ROMI_CTL_SWEEP=1 romi_fw_tests -tc="control report*"`.

CPU, by operation count (UNMEASURED on hardware): one cycle is 29 `mulshr`
(a 32x32 -> 64 bit multiply with a variable shift, about 400 AVR cycles each by
reading the code) and about 14 32-bit divisions (two sin/cos, the pose
accumulators, the battery scale; about 500 cycles each), about 1.0 to 1.8 ms at
16 MHz; ticket 018 estimated 1.5 to 2.5 ms for its cycle. That is 10 to 25% of the
CPU at 100 Hz, 20 to 50% at 200 Hz and 25 to 62% at 250 Hz, on top of the
IMU read (about 0.5 ms per facade step) and the link. The sensors are read on
every facade step, not per cycle, and nothing in the wheel loop needs a fresh
gyro sample per cycle (the gyro only enters the yaw fusion, which integrates
rate * dt; the part makes 1.66 kHz). If a measurement shows 200 Hz does not
fit, the cheap cuts are, in this order: update the pose (sin/cos, 13 of the 14
divisions' worth) every second cycle from accumulated distance and heading
change; run the reference generator and yaw/position loops every second cycle
and interpolate (the fast part, estimator + feedforward + PI, is 17 `mulshr`);
rewrite the hot `mulshr` calls whose operands fit 16 bits as single `mul`s.


## Structure of one cycle

```
 generator (profile.cpp, segments/jog/ramps)           position loop        speed loop (per wheel)
 ref(t) ---------------------------------+---> e = sum(ref travel - measured travel)
   |                                      |        |   dead zone, K 1/s
   |  one period AHEAD of the loop        |        v
   +--> r_k, r_k+1 --> feedforward --------+--> cmd = r_k + corr --> PI (anti-windup) --> duty
                         x = mean(r) + tau * a                          ^
                         duty = x / G + sign(x) * deadband              |  err = cmd - v_est
                                                                         |
 encoder counts --> estimator (alpha-beta on position, aided by dref) --> v_est
```

1. **Reference generator** (unchanged from tickets 003/018): segments, jog and
   ramps produce the wheel reference `ref_` (published as `ref_l/ref_r`).
2. **One period of look-ahead.** The loop works one period behind the
   generator: `rk` is the reference now, `ref_` (after `advance_ref`) is the
   reference one period later. The duty computed now acts for the next period,
   so the feedforward uses exactly the profile over that period. Without this
   (the old ten-millisecond zero-order hold) the acceleration term stayed on for
   a whole period after a ramp ended and the wheel overshot by `a * T`
   (10 mm/s at 1000 mm/s^2 and 100 Hz, 10% of a 100 mm/s cruise). The price is
   one period of latency between the published reference and the wheel.
3. **Feedforward = inverse motor model.** The motor is modelled as a first-order
   lag (`tau`) with a dead band: `v' = (G * (duty - sign(duty) * db) - v) / tau`.
   To make the wheel follow the reference the duty must drive it toward
   `x = v_mean + tau * a` (`a` = reference acceleration over the period), so
   `duty = x / G + sign(x) * db`. The dead-band term fades in over 8 mm/s
   around zero; the `1/G` term is scaled by nominal/actual battery voltage. The sign of `x`, not of `v`, decides
   the dead-band term: braking from a low speed needs a *negative* duty beyond
   the dead band, which the old loop never produced (the wheels coasted and
   swung back at every stop).
4. **Speed estimate.** An alpha-beta tracker on the wheel position (counts are
   0.153 mm, so differencing over one period gives 15 to 38 mm/s per count). It
   predicts the travel of the period from its speed plus the reference
   acceleration, and corrects position and speed from the innovation. The gains
   come from one bandwidth `kEstW` (rad/s): `g = 2 w T`, `h = (w T)^2`. The
   reference-acceleration aid removes the ramp lag of the tracker without a
   higher bandwidth.
5. **Speed loop.** PI on `cmd - v_est` added to the feedforward, with
   conditional integration (no integration into saturation) and an integrator
   clamp; the integrator is dropped when the reference is at rest (the
   feedforward is zero duty there by construction, a leftover integral would
   push the wheel backwards through the stop).
6. **Position loop** (unchanged idea): the wheel position error (reference
   travel minus measured travel, one period apart) times `kPosLoopHz` becomes a
   speed correction. It has a dead zone (`kPosDeadNm`): a residual below it is
   not worth reversing a wheel through its dead band for, which limit-cycled at
   every stop. Once the reference has stopped the gain is `kPosHoldHz` (breaks
   out of the dead band).
7. **Yaw loop** (unchanged except it is frozen at rest): the gyro-fused heading
   error shifts the position targets differentially. It integrates, so inside a
   motor dead band it used to wind up unseen and kick a wheel half a second after
   every stop.

## How the tuning sets were found

Not by hand. The gains of each rate were found by a random-restart hill climb
(about 300 evaluations of 0.4 s each) over ten numbers (Kp, Ki, estimator
bandwidth, the two position gains, the dead zone, the integrator clamp, and the
feedforward's G, tau and dead band), scoring the worst of (a) the nominal plant
metrics of `test_wheel_control.cpp` weighted 1.5x and (b) the worst case over the
243-plant sweep, each as a ratio to the ticket's criterion. The scorer was the
test file itself with the derived constants turned into runtime variables in a
scratch copy of the tree (firmware unchanged otherwise). The search converges to
the same score from different starting points (1.65 at 200 and 250 Hz, 2.4 at
100 Hz): the plateau is a property of a fixed PI against a plant whose loop gain
varies 4x across the sweep, not of the search. A bench re-tune can use the same
method with logged plant data instead of the simulator.

## Where the overshoot and swing-back came from

Measured with the simulator's plant (`tests/cpp/motion/test_wheel_control.cpp`,
200 mm/s straight, accel 1000 mm/s^2, 100 Hz, true wheel speed; the old loop in
the first row):

| step | overshoot | reversal at the stop | settle | lag behind ref |
|---|---|---|---|---|
| old loop | 29.7% | 24.4% | 471 ms | 51 ms (telemetry 71 ms) |
| old loop, position loop off | 11.1% | 27.2% | 376 ms | 62 ms |
| feedforward (speed + accel + dead band), estimator without aid | 11.4% | 5.8% | 263 ms | 1 ms |
| + estimator aided by the reference acceleration | 6.4% | 13.0% | 330 ms | 5 ms |
| + one period of look-ahead (feedforward over the coming period) | 0.4% | 11.8% | 442 ms | 1 ms |
| + inverse model: dead band by the sign of `x = v + tau * a` | 0.3% | 3.7% | 129 ms | 0 ms |
| + position dead zone, and the last period still driven | 0.2% | 0.0% | 5 ms | 0 ms |

(Rows 3 to 7 are the same code with each fix added in turn; the first
measurements of a row were taken before the next fix existed, so the columns
that a later fix cures are not meaningful in earlier rows.) What each number
meant:

* **Overshoot 29.7%.** Three causes, all structural. (a) The speed loop saw the
  wheel through a velocity estimate that lagged the true speed by 20 ms (the 0.35
  low pass on a backward difference), so during a ramp the proportional and
  integral terms were driven by a phantom error and wound up. (b) The position
  loop integrated the tracking lag (reference travel minus measured travel is
  `v * lag`, 10 mm at the end of the ramp) and turned it into extra speed
  (K = 8/s): 18 of the 29 points (switching the position loop off alone gives
  11.1%). (c) There was no acceleration feedforward, so every ramp was tracked by
  the feedback alone, 50 ms late.
* **Swing-back to -40 .. -78 mm/s.** At the end of the stop ramp the wheel was
  still 10 to 20 mm/s above the reference; the motor dead band (60 duty) means a
  duty between -60 and +60 only coasts, so it cannot brake, and the feedforward
  (`1.3 * v`, dead band ignored) never asked for a negative duty beyond it. The
  wheel coasted past the target by ~1 mm; the hold (K = 30/s on that 1 mm) then
  reversed it through the dead band, and the integrator, wound up to brake during
  the ramp, kept pushing. It rang for up to 0.5 s as the integral unwound.
* **Zero-order hold.** Even with a good feedforward a 100 Hz loop applies the
  acceleration term for a whole period after the ramp has ended: `a * T` =
  10 mm/s of overshoot, 10% of a 100 mm/s cruise. Hence the look-ahead.
* **Creep after a pivot** (not in the ticket list, found on the way): the yaw
  loop integrates heading error into position targets; with the wheels inside
  their dead band the integral grew unseen and kicked a wheel 0.5 s after every
  stop. It is now frozen at rest.


## Constants

All in `wheel_tuning.h` (per-rate sets) or `motion_params.h`; the values below
are the 200 Hz set. The model constants are NOT the nominal plant (G =
0.745 mm/s per duty, tau = 80 ms, dead band 60): they are the minimax choice of
the plant-sweep search, which prefers to under-drive a high-gain plant
(overshoot) over over-driving it; the integrator makes up the difference.

| constant | value | meaning |
|---|---|---|
| `kFfDutyPerMmps` | 1.136 | feedforward: duty per mm/s (1/G) |
| `kTauFfS` | 0.1295 s | motor time constant of the feedforward's acceleration term |
| `kDeadbandDuty` | 40.9 | dead band of the feedforward (duty), sign of `x` |
| `kKpDutyPerMmps` | 5.149 | speed loop proportional gain, duty per mm/s |
| `kKiDutyPerMmpsS` | 122.4 | speed loop integral gain, duty per mm/s per s |
| `kIntegralMaxDuty` | 321 | integrator clamp, duty |
| `kEstW` | 86.45 rad/s | speed estimator bandwidth (g = 2wT, h = (wT)^2) |
| `kPosLoopHz` | 0.568 /s | position error -> speed while the reference moves |
| `kPosHoldHz` | 6.36 /s | the same once the reference has stopped |
| `kPosDeadNm` | 68120 nm | position error dead zone (0.45 count) |
| `kYawKpHz`, `kYawKiHz2` | 4 /s, 12 /s^2 | yaw loop: differential speed = Kp err + Ki int(err) |
| `kControlHz` | 200 | loop rate (the only place) |

Fixed by the structure, not tuned: the dead-band fade-in (8 mm/s), the battery
scale clamp 0.25 to 4, the correction cap 150 mm/s, the yaw slew limit (twice the
wheel acceleration limit).


## Re-tuning on the bench

1. **Motor model.** Drive the wheel with a few constant duties (say 100, 200,
   400, 800) and log the steady speed. The slope is `G` (mm/s per duty) and the
   duty axis intercept is the dead band: `kFfDutyPerMmps = 1/G`,
   `kDeadbandDuty`. A duty step gives `tau` (time to 63% of the final speed):
   `kTauFfS`. Do this at the nominal battery voltage; the loop rescales by
   `7500 mV / battery`.
2. **Feedforward alone.** Set `kKpDutyPerMmps = kKiDutyPerMmpsS = 0` and run a
   400 mm/s SEG: the wheel should follow the reference within 10 to 20%. If it
   leads, lower `kFfDutyPerMmps`; if it lags in the ramp, raise `kTauFfS`.
   Round numbers measured at the plant's centre are fine: the search that gave the
   simulator values deliberately under-drives.
3. **Speed estimator.** `kEstW` about 0.4 to 0.5 / T (T = the period in s):
   high enough that the estimate lags a ramp by under ~15 ms, low enough that
   one encoder count (0.153 mm, 30 mm/s per period at 200 Hz) does not show as
   ripple in telemetry `vel_l`/`vel_r`.
4. **Speed loop.** Raise `kKpDutyPerMmps` until a 100 mm/s step rings, back off to
   60%; `kKiDutyPerMmpsS` about `kKp / 40 ms`; `kIntegralMaxDuty` about the
   largest duty error the model leaves (dead band + a gain error: 100 to 300).
5. **Position loop.** `kPosLoopHz` 0.5 to 2 /s (it only has to close the last
   millimetres of a segment), `kPosHoldHz` 5 to 8 /s, `kPosDeadNm` one to two
   counts. A bigger dead zone stops limit-cycling in the dead band but lands less
   accurately.
6. **Check** with the simulator's sweep after changing anything:
   `ROMI_CTL_REPORT=1 ROMI_CTL_SWEEP=1 romi_fw_tests -tc="control report*"`
   prints the nominal table and the worst case of 243 plants per scenario;
   `ROMI_CTL_DUMP=200 ROMI_CTL_VAR=1.6,0.8,7500,-0.08,2` prints one move on a
   chosen plant. Replace the plant in `tests/cpp/motion/support/control_bench.h`
   by logged bench data when there is some.
7. **Other rates.** Add an `#elif ROMI_CONTROL_HZ == n` set; re-derive `kEstW`
   (about 0.4 to 0.5 / T) and re-tune 4 and 5: the loop's delay budget changes,
   the numbers are not scalable.

The simulator's plant is a first-order motor with a dead band, so these gains are
starting values for the bench (spec 15.4), not final ones.

