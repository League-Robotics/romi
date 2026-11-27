# Technic deck for the Romi

Printed replacements for the Pololu Romi Chassis Expansion Plate (product 3560):
a front and a rear half-round deck on the Romi's own #2-56 standoffs, with a full
8 mm LEGO Technic pin-hole grid. Third draft 2026-11-27. Nothing printed yet.

Follows the garage's CAD rules: http://robot-garage.home/cad-design-projects/guidelines

## Files

- `technic_deck.scad`: the part. `part` = `front`, `rear`, `print_front`,
  `print_rear`, `assembly` (with `show`). LEGO hole sizes come from
  `../../../cad-cam-models/scad/lego.scad` (League-Robotics/cad-cam-models, checked
  out next to this repo); none are typed in here.
- `ref/`: Pololu's drawings and STEP models (3560 plate, 3500 chassis kit).
- `tools/build.sh`: rebuilds everything in `out/` (STLs, fit check, drawings,
  `views.png`, 3D viewer). Needs `openscad` (the snapshot build, for
  `--backend=manifold`) and `uv`.
- `tools/serve.sh`: serves `out/` on http://127.0.0.1:8772/
- `tools/check.py`: decks are closed solids, right size, and clear the Romi both
  mounted and on the way down onto the standoffs.
- `tools/pics.py`: `plan.png`, `heights.png`, `detail.png`.
- `tools/ref_meshes.py`: Pololu's STEP models as STLs in the deck's frame.

## Where the numbers come from

No real part has been measured. Every Pololu size was read from Pololu's STEP
models on 2026-11-27 and is under `/* [Measured: from Pololu's STEP ...] */` in
the source.

| What | Value | Source |
|---|---|---|
| Outline: arc radius, half width | 82.0, 72.73 | plate STEP |
| Wheel notch: 62 from centre, out to 19.6 from the axle line, 2 mm corners | | plate STEP |
| Front mounts (beside the motors) | x ±53, y 19, stud 3.4 tall | plate and kit STEP |
| Rear mounts (on the control board) | x ±45, y 17, stud 4.53 tall | plate and kit STEP |
| Rim mounts, both halves | x ±24.081, y 71.205, stud 3.4 tall | plate and kit STEP |
| Pololu's underside above the chassis deck | 41.5 (1.5 in standoff + 3.4 stud); ours is 2.0 higher | derived |
| Motor housings' top | 39.0 above the chassis deck | kit STEP |
| Wheel top | 45.0 above the chassis deck | kit STEP |

The rear numbers agree if the control board is 1.6 thick: battery box top 10.0
+ 1.6 + 25.4 (1 in standoff) = 37.0, and 41.5 - 4.53 = 36.97.

Our picks: 7.6 thick (one Technic cell), grid with a column on the centre line
and the first row 4 from the axle line (so the grid runs across the seam), 0.6
least wall, Ø2.7 thread holes, Ø6.3 standoff pockets, hex nut pockets 5.21
across flats.

Guesses to check on real hardware: the standoff's male thread is 4.76 long, the
#2-56 nut is 4.76 across flats and 1.6 thick.

## Decisions

From Eric, 2026-11-27:

- The underside as mounted is the underside as printed, so the pin holes' cone
  is on the underside. A cone on the top face makes pins sit sloppily. So no
  bosses: the standoffs come up into pockets in the underside.
- No standoff thread may end above the top face. So the deck sits 2.0 higher
  than Pololu's plate (`deck_lift`), which also puts the motor housings 4.5
  below it.
- Along the seam the first row alternates between a hole down through the deck
  and a hole in from the seam face, so 2L pins join the halves edge to edge.

Ours, not yet confirmed:

- The lift is 2.0: the underside is 43.5 above the chassis deck. The standoffs
  come 1.4 up into the deck (2.53 for the rear pair on the control board),
  through a 2.0 floor into a nut dropped in from the top. With a 4.76 thread
  (a guess) the thread ends 1.44 below the top, 0.31 at the rear pair.
- The seam face is 0.2 from the axle line (a LEGO face) where Pololu's is 0.05.
- The odd columns (x = 8, 24, 40, 56 each side) are the seam pin holes: 8 pins.
- Front and rear are separate parts, each with only the mounts it uses. Front:
  124 holes down through, 8 in from the seam. Rear: 122 and 8.

## Open

- The thread length (4.76) is a guess and the rear pair has only 0.31 to
  spare. Measure a standoff; if the thread is longer, raise `deck_lift`.

- Does a Raspberry Pi on the control board fit under the rear deck (1 in
  standoffs)? Not checked: there is no Pi or control board in Pololu's models.
