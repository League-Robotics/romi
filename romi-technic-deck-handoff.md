# Handoff: Lego Technic decks for the Pololu Romi chassis

Written 2026-11-27 for the agent picking this up in a local Claude Code project. Nothing has been designed yet. This records the request, what was found, and what went wrong so it isn't repeated.

## What Eric asked for

3D-printable replacements for the Pololu Romi Chassis Expansion Plate (Pololu product 3560): two semicircular halves that together make the round deck, mounting to the Romi chassis the same way the originals do, but carrying a Lego Technic hole pattern.

Hard requirement, in his words: "we always replace the step in the lego technic holes on the print plate with a cone slope, so the step overhang doesn't print badly." He said the details are in the robot-garage.home wiki, and that if they can't be found, tell him before designing. They were found (next section).

Repo for the work: `/Users/eric/proj/robot-projects/romi` (the robot's software repo; no CAD in it yet). Suggested location: `cad/technic_deck/`.

## The cone-hole spec (found)

The wiki does not hold the numbers. Its guidelines page says: never type LEGO dimensions yourself; printed holes use the League's Part Designer fits (lego3d.jointheleague.org), everything else uses Technic.scad, and both are behind `scad/lego.scad` in the cad-cam-models repo.

- Repo: `League-Robotics/cad-cam-models` (public). On Eric's Mac: `/Users/eric/proj/robot-projects/cad-cam-models` (the wiki also gives `/Volumes/Proj/proj/CAD/gears`). Commit read: see the hash at the bottom of this file.
- File: `scad/lego.scad`, with `scad/lib/Technic.scad/Technic.scad`.
- Modules to use: `pd_pin_hole(h = pd_cell, taper = true, ext = 1)` for through holes with the bed face at z = 0, `pd_blind_pin_hole(depth, taper)`, `pd_axle_hole(h)`.
- Values in that file (quoted so you can check you have the right one, not to retype):
  - `pd_unit = 8` (pitch), `pd_edge = 0.2` (each outside face sits 0.2 in from the cell, so one cell is `pd_cell` = 7.6 thick)
  - `pd_cb_r = 3.2` counterbore radius, `pd_cb_depth = 0.89` counterbore depth
  - `pd_pin_r = 2.475` bore radius
  - `pd_taper = 1.0`: the cone from counterbore to bore on the bed face, 1.0 mm tall, about 35.9 degrees from the hole axis
  - `pd_fn = 32`
- The taper goes only on the face that prints on the bed. The far face keeps the flat step.
- Worked examples in the same repo: `scad/caster_drop_plate.scad`, `scad/tilt_table.scad`, `scad/brick_frame.scad`, `scad/battery_frame.scad`.

## Eric's standing CAD rules (from the wiki)

Read these first, with curl from the Mac (LAN only):
- http://robot-garage.home/cad-design-projects/guidelines
- http://robot-garage.home/cad-design-projects/lego-robot-parts
- http://robot-garage.home/agents (how to add a project page; every design project gets a page `cad-design-projects/<project>.md` and a row in the table)

The ones that bear on this job:
- Every change or question gets a labelled picture. Never ask about dimensions or report geometry in numbers alone. Look at the picture yourself first.
- Each part folder keeps a dimensioned four-view `views.png`: front, left, top, plus iso.
- Show things through a local web server as a plain `http://127.0.0.1:<port>/...` link. No claude.ai artifacts, no /private/tmp paths. Ports 8768 to 8770 are taken by other projects.
- Assemblies get a three.js viewer built from the wiki's 3D Viewer Reference (`/cad-design-projects/3d-viewer`), with the parts sidebar and explode slider.
- Keep Eric's measured numbers exactly. Mark every other number as a guess or our pick, in the source and on the drawing. He measures holes from an edge to the near side of the hole, not the centre.
- OpenSCAD: mm, Z up, origin at a stated datum. One file per part family with a `part` parameter (as mounted, "print", "assembly" with `show`). Key sizes are commented top-level variables under `/* [Measured] */`, `/* [Guessed] */`, `/* [Our picks] */`. Cutters overlap by eps = 0.01 and run past both faces. `echo()` derived sizes, `assert()` what must hold, verify with trimesh. Export with `openscad --backend=manifold`, `$fn = 64`. Render views with OpenSCAD itself, not matplotlib 3D.
- Full hole grid: a hole in every cell. Leave holes out only where something else must go.
- Check that the thing can be assembled, not only that it fits once assembled.
- Printing (PLA, Bambu A1, 0.4 nozzle): big flat face down, part lies flat. Holes print small. Slice only with the repo's `bambu_slice.py`. "Plate and print" means do it all without checking in; he has not said that here, so don't print.
- `openscad` and `uv` are in `/opt/homebrew/bin`; some agent shells need `export PATH=/opt/homebrew/bin:$PATH`.

## Pololu source material

Resources page Eric gave: https://www.pololu.com/product/3560/resources. It lists four files, all for the expansion plate:
- Dimension diagram: https://www.pololu.com/file/0J1586/romi-chassis-expansion-plate-dimensions.pdf
- Mounting and wire pass-through locations: https://www.pololu.com/file/0J1590/cha02d-diagram.pdf
- Front, top and side views, measurable: https://www.pololu.com/file/0J1587/romi-chassis-expansion-plate.dxf (5 MB)
- 3D model: https://www.pololu.com/file/0J1588/romi-chassis-expansion-plate.step (3 MB)

The base chassis is product 3500 (https://www.pololu.com/product/3500/resources). Not fetched. Get its drawings too, to confirm where the standoffs sit on the chassis.

From the product page (read, not measured):
- The plate is a half circle with the same diameter as the chassis. Black ABS.
- It has built-in mounting studs with nut captures for #2-56 M-F standoffs. Front half: four 1.5 in standoffs. Rear half: two 1.5 in and two 1 in, the 1 in ones allowing about 1 mm for a PCB between chassis and standoff. Each standoff takes a #2-56 nut and a 1/4 in #2-56 screw. Those lengths are the minimum to clear the motors.
- Other holes line up with the chassis if the studs aren't used. Holes and slots suit #2-56, #4-40, M2, M3.
- Two plates lock together with screws and nuts through side-facing holes.

From the dimension PDF's text layer only (labels not readable as text, so these are unassigned numbers; render the PDF and read it, and take coordinates from the DXF or STEP): 145.5, 124.0, 106.0, 90.0, 81.6, 80.1, 51.0, 48.2, 46.2, 40.1, 26.4, 22.0, 19.6, 19.0, 17.3, 17.0, 13.0, 12.25, 10.4, 10.0, 8.0, 5.0, 2.8 mm; "98x 2.4" and "62x 3.2" (likely hole counts and diameters, for #2/M2 and #4/M3 screws); a 60 degree detail. Drawing code cha02d, 26 September 2018.

Nothing has been verified against the DXF or STEP yet. Treat every Pololu number above as unconfirmed.

## Open design decisions (not yet put to Eric)

Each needs a picture when you raise it.
- How the 8 mm grid registers to the chassis centre and the seam, so both halves share one continuous grid.
- Thickness: one Part Designer cell (7.6) is the natural pick. The original plate is much thinner, so check standoff length, screw reach and motor clearance.
- Mounting: the original uses studs with nut captures. Decide between copying that and a plain #2-56 clearance hole with a counterbore, and which Technic holes get dropped where a mount lands.
- Whether front and rear halves differ (the standoff lengths do), and whether one file makes both.
- Joining the halves: Technic pins across the seam, or the original's side-facing screws.
- Wheel and motor cutouts as on the original.

## What went wrong here

- The work started as a cloud session. pololu.com is blocked from that cloud environment and OpenSCAD isn't installed there, and robot-garage.home is LAN only.
- The wiki was read through the desktop app's browser pane. It treats the site as high risk and asked Eric to approve every single page load; "always allow" would not save.
- A Remote Control session was then requested for `~/proj/robot-projects/romi`, but the Mac was only serving Remote Control from `~/proj/scratch/monthly-pill`, and the session started there. It was told not to touch monthly-pill and was stopped after about 90 seconds. Whether it wrote anything was not confirmed: check `git status` in `~/proj/scratch/monthly-pill` and look for a stray `cad/` there or in the romi repo.

Run the new project directly in `/Users/eric/proj/robot-projects/romi` on the Mac.

cad-cam-models commit read: b2831f956ef88c923a81d1018ce87a4064772420
