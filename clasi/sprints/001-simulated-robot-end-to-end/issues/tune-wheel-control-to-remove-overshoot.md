---
status: in-progress
sprint: '001'
tickets:
- 001-019
---

# Tune the wheel control loops to remove speed overshoot and swing-back

Stakeholder request, 2026-11-27, after seeing the square-tour charts: "those
overshoots on your charts are terrible, so we're going to have to add an
extra ticket for tuning your PIDs to get rid of those overshoots."

What the charts show today (simulated robot, real firmware, through ROS):

- Ramp-up overshoot of about 28% on a straight (257 mm/s measured on a
  200 mm/s command), up to about 275 mm/s on later sides of the square, and
  about 210 mm/s on 150 mm/s pivots.
- At each stop the wheels reverse (about -40 to -78 mm/s) and ring for up to
  half a second before resting.
- The measured speed lags the commanded ramp by roughly 40 to 50 ms.

Wanted:

- Measured wheel speed follows the commanded trapezoid without visible
  overshoot on ramp-up, on straights and on pivots, and comes to rest
  without reversing.
- Distance and heading accuracy no worse than today.
- The result must hold across a range of plant parameters, not only the
  simulator's defaults, because the real motor constants are unknown until
  the bench.
- The square-tour charts regenerated and shown to the stakeholder.

Constraints: fixed-point only, the firmware must still fit the 32U4, and
the simulator and the 32U4 run the same source.
