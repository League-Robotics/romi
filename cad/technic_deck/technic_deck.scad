// Technic deck for the Pololu Romi chassis (second draft, 2026-11-27).
// A printed replacement for the Romi Chassis Expansion Plate (Pololu 3560):
// two half-round decks, front and rear, on the same #2-56 standoffs as the
// original, with a full 8 mm Technic pin-hole grid instead of Pololu's holes.
//
// Datum (as mounted): X to the robot's right, Y out from the seam between the
// two halves (the axle line), Z up from the deck's underside. The origin is the
// chassis centre. Each half is modelled with +Y outward; the rear half is
// turned 180 degrees about Z in "assembly".
//
// Prints as mounted: the flat underside on the bed (Eric, 2026-11-27), so the
// Technic holes' cone (pd_taper) is on the underside. No bosses: the standoffs
// come up into pockets in the underside instead.
//
// Along the seam the first row alternates: a vertical hole, then a hole in from
// the seam face (Eric, 2026-11-27), so 2L pins join the two halves edge to edge.
//
// LEGO sizes come from the League's lego.scad; none are typed in here.
include <../../../cad-cam-models/scad/lego.scad>

/* [Show] */
part = "front";            // "front", "rear" (as mounted), "print_front", "print_rear", "assembly"
show = "all";              // in "assembly": "all", "front", "rear", "standoffs", "nuts"
$fn = 64;

/* [Measured: from Pololu's STEP of the 3560 plate, not from a real part] */
plate_r = 82.0;            // outline arc, centred on the chassis centre
half_w = 72.73;            // half the overall width (145.5 on Pololu's drawing)
notch_x = 62.0;            // wheel notch: the deck is only this wide (each side) next to the seam...
notch_y = 19.6;            // ...out to here, then steps out to half_w
notch_fillet = 2.0;        // both corners of that step
stud_floor = 2.0;          // plastic between the standoff and the nut, at most (Pololu's)
// Mounts, [x, y, how far the standoff's top is below Pololu's underside = how far it comes up into ours]. Mirrored in x.
mount_wheel_front = [53.0, 19.0, 3.4];     // front half: beside the motor, 1.5 in standoff
mount_wheel_rear = [45.0, 17.0, 4.53];     // rear half: on the control board, 1 in standoff
mount_rim = [24.081, 71.205, 3.4];         // both halves: near the rim, 1.5 in standoff

/* [Guessed] */
standoff_thread = 4.76;    // male #2-56 thread on the standoff, 3/16 in (not measured)
nut_af = 4.76;             // #2-56 hex nut across flats, 3/16 in (not measured)
nut_t = 1.6;               // nut thickness, 1/16 in (not measured)
standoff_af = 4.76;        // standoff hex across flats, 3/16 in (not measured)
standoff_long = 38.1;      // 1.5 in standoffs (Pololu's product page), front and rim
standoff_short = 25.4;     // 1 in standoffs (Pololu's product page), rear, on the control board

/* [Our picks] */
deck_t = pd_cell;          // 7.6: one Technic cell thick
grid_x0 = 0;               // 0: a column of holes on the centre line. 4: the centre line between two columns
grid_y0 = pd_unit / 2;     // first row 4 from the axle line, so the grid carries on across the seam
deck_lift = 2.0;           // the underside sits this far above Pololu's, so no standoff thread ends above the top face (Eric, 2026-11-27)
seam_y = pd_edge;          // 0.2: the seam face, as a LEGO part's face (Pololu's is 0.05), so pins across the seam seat properly
edge_wall = 0.6;           // least plastic between a hole's counterbore and the outline (as on a LEGO beam)
mount_wall = 0.6;          // least plastic between a hole's counterbore and a standoff or nut pocket
standoff_clear = 0.8;      // added to the standoff's hex across corners for its pocket
seam_pin_odd = 1;          // 1: the odd columns (8, 24, 40, 56 each side) are the holes in from the seam. 0: the even ones (0, 16, 32, 48)
seam_pin_depth = pd_unit;  // 8: half a 2L pin, from the seam face
screw_d = 2.7;             // #2-56 clearance (Pololu's is 2.4; printed holes come out small)
nut_clear = 0.45;          // added to nut_af for the pocket (printed holes come out small)

eps = 0.01;
nut_pocket_af = nut_af + nut_clear;
nut_pocket_r = nut_pocket_af / 2 / cos(30);          // across corners / 2
standoff_pocket_d = standoff_af / cos(30) + standoff_clear;
mount_keepout = max(nut_pocket_r, standoff_pocket_d / 2) + pd_cb_r + mount_wall; // hole centre to mount centre, at least
edge_keepout = pd_cb_r + edge_wall;                  // hole centre to outline, at least

function mounts(end) = [end == "rear" ? mount_wheel_rear : mount_wheel_front, mount_rim];
function rec(m) = m[2] - deck_lift;                              // how far the standoff comes up into the deck
function floor_t(m) = min(stud_floor, deck_t - rec(m) - nut_t);   // thinner where the standoff comes up further, so the nut still sits below the top

// ---- outline ---------------------------------------------------------------
module outline_2d() difference() {
    intersection() {
        circle(r = plate_r, $fn = 256);
        translate([-half_w, seam_y]) square([2 * half_w, plate_r]);
    }
    for (s = [-1, 1]) scale([s, 1]) {
        // wheel notch, with its rounded inside corner
        translate([notch_x, -1]) square([half_w, notch_y - notch_fillet + 1]);
        translate([notch_x + notch_fillet, -1]) square([half_w, notch_y + 1]);
        translate([notch_x + notch_fillet, notch_y - notch_fillet]) circle(r = notch_fillet);
        // rounded outside corner where the notch meets the full width
        translate([half_w - notch_fillet, notch_y]) difference() {
            translate([0, -eps]) square([notch_fillet + 1, notch_fillet + eps]);
            translate([0, notch_fillet]) circle(r = notch_fillet);
        }
    }
}

// Is a point at least m inside the outline? (The notch corner is treated as square: slightly cautious.)
function inside(x, y, m) =
    y >= seam_y + m - eps && abs(x) <= half_w - m && norm([x, y]) <= plate_r - m
    && !(abs(x) > notch_x - m && y < notch_y + m);

function clear_of_mounts(x, y, end) =
    min([for (m = mounts(end)) norm([abs(x) - m[0], y - m[1]])]) >= mount_keepout;

n_cols = ceil(half_w / pd_unit);
n_rows = ceil(plate_r / pd_unit);
function cells() = [for (i = [-n_cols : n_cols], j = [0 : n_rows]) [grid_x0 + i * pd_unit, grid_y0 + j * pd_unit]];
function usable(end) = [for (c = cells()) if (inside(c[0], c[1], edge_keepout) && clear_of_mounts(c[0], c[1], end)) c];
function is_seam_pin(c) = c[1] == grid_y0 && abs(round((c[0] - grid_x0) / pd_unit)) % 2 == seam_pin_odd;
function holes(end) = [for (c = usable(end)) if (!is_seam_pin(c)) c];          // vertical
function seam_pins(end) = [for (c = usable(end)) if (is_seam_pin(c)) c];       // in from the seam face
function dropped(end) = [for (c = cells()) if (inside(c[0], c[1], edge_keepout) && !clear_of_mounts(c[0], c[1], end)) c];

// ---- the part, as mounted ----------------------------------------------------
module mount_cut(m) translate([m[0], m[1], 0]) {
    translate([0, 0, -1]) cylinder(d = standoff_pocket_d, h = rec(m) + 1);                          // the standoff comes up into the underside
    translate([0, 0, -1]) cylinder(d = screw_d, h = deck_t + 2, $fn = 32);                        // its thread
    translate([0, 0, rec(m) + floor_t(m)]) cylinder(r = nut_pocket_r, h = deck_t, $fn = 6);         // nut, dropped in from the top
}

module deck(end = "front") difference() {
    linear_extrude(deck_t) outline_2d();
    for (m = mounts(end), s = [-1, 1]) scale([s, 1, 1]) mount_cut(m);
    // vertical Technic holes: the cone on the underside, the bed face
    for (h = holes(end)) translate([h[0], h[1], 0]) pd_pin_hole(deck_t, taper = true);
    // holes in from the seam face, for pins across to the other half (no cone: not a bed face)
    for (h = seam_pins(end)) translate([h[0], seam_y, deck_t / 2]) rotate([-90, 0, 0]) pd_blind_pin_hole(seam_pin_depth, taper = false);
}

module print(end) translate([0, -plate_r / 2, 0]) deck(end);

for (end = ["front", "rear"]) {
    echo(end = end, vertical_holes = len(holes(end)), seam_pin_holes = len(seam_pins(end)), dropped_for_mounts = dropped(end));
    for (m = mounts(end)) {
        assert(floor_t(m) >= 1.2, "too little plastic between the standoff and the nut");
        assert(standoff_thread > floor_t(m) + nut_t * 0.75, "the standoff's thread must reach most of the nut");
        assert(inside(m[0], m[1], standoff_pocket_d / 2 + edge_wall), "a standoff pocket is too near the outline");
        assert(rec(m) >= 1, "the standoff needs a pocket to sit in");
        assert(rec(m) + standoff_thread <= deck_t - 0.2, "a standoff's thread ends above the top face");
        echo(mount = m, comes_up = rec(m), floor = floor_t(m), nut_pocket_depth = deck_t - rec(m) - floor_t(m), thread_below_top = deck_t - rec(m) - standoff_thread);
    }
}
assert(grid_y0 + pd_unit - pd_cb_r - (seam_y + seam_pin_depth) >= edge_wall - eps, "a seam pin hole runs into the second row");
assert(pd_cb_r + edge_wall <= deck_t / 2 + eps, "a seam pin hole breaks out of the top or bottom");
echo(deck_t = deck_t, nut_pocket_af = nut_pocket_af, mount_keepout = mount_keepout, edge_keepout = edge_keepout,
     standoff_pocket_d = standoff_pocket_d);

if (part == "front" || part == "rear") deck(part);
else if (part == "print_front") print("front");
else if (part == "print_rear") print("rear");
else if (part == "assembly") {
    if (show == "all" || show == "front") color("gold") deck("front");
    if (show == "all" || show == "rear") color("orange") rotate([0, 0, 180]) deck("rear");
    if (show == "all" || show == "standoffs") color("silver") hardware() standoff($len);
    if (show == "all" || show == "nuts") color("dimgray") hardware() translate([0, 0, $len + $floor]) nut();
}

// ---- hardware, for the assembly picture only ----------------------------------
// Puts its child at the foot of every standoff, with $len set to that standoff's length.
module hardware() {
    for (s = [-1, 1]) scale([s, 1, 1]) {
        for (m = mounts("front")) translate([m[0], m[1], rec(m) - standoff_long]) { $len = standoff_long; $floor = floor_t(m); children(); }
        for (m = mounts("rear")) { $len = m == mount_rim ? standoff_long : standoff_short; $floor = floor_t(m);
            translate([m[0], -m[1], rec(m) - $len]) children(); }
    }
}
module standoff(len) { cylinder(d = standoff_af / cos(30), h = len, $fn = 6); cylinder(d = 2.18, h = len + standoff_thread, $fn = 24); }
module nut() difference() { cylinder(d = nut_af / cos(30), h = nut_t, $fn = 6); translate([0, 0, -1]) cylinder(d = 2.18, h = nut_t + 2, $fn = 24); }

// For tools/pics.py, which draws from these and types no sizes of its own.
echo(pics_sizes = [plate_r, half_w, seam_y, notch_x, notch_y, notch_fillet, standoff_pocket_d, stud_floor, deck_t, nut_pocket_af,
                   screw_d, pd_cb_r, pd_pin_r, pd_cb_depth, pd_taper, standoff_thread, nut_t, standoff_long, standoff_short, pd_unit, grid_y0, seam_pin_depth, deck_lift]);
echo(pics_front = [mounts("front"), holes("front"), dropped("front"), seam_pins("front")]);
echo(pics_rear = [mounts("rear"), holes("rear"), dropped("rear"), seam_pins("rear")]);
