#!/usr/bin/env -S uv run --script
# /// script
# requires-python = ">=3.10"
# dependencies = ["matplotlib", "numpy"]
# ///
"""Labelled drawings of the Technic deck -> out/plan.png, out/heights.png.
Every size is read from technic_deck.scad's echo output; the Romi's own heights
(chassis, motors, wheels) were read from Pololu's kit STEP and are listed below."""
import ast, re, subprocess, tempfile
from pathlib import Path
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Circle, Polygon, Rectangle, RegularPolygon

here = Path(__file__).resolve().parent.parent
with tempfile.TemporaryDirectory() as tmp:
    subprocess.run(["openscad", "-o", f"{tmp}/e.echo", str(here / "technic_deck.scad")], check=True, capture_output=True)
    echo = open(f"{tmp}/e.echo").read()
get = lambda k: ast.literal_eval(re.search(rf"{k} = (\[.*\])", echo).group(1))
(R, HW, SEAM, NX, NY, NF, POCKET_D, FLOOR, T, NUT_AF, SCREW_D, CB_R, PIN_R, CB_D, TAPER, THREAD, NUT_T, SO_LONG, SO_SHORT, U, Y0, PIN_DEPTH, LIFT) = get("pics_sizes")
ENDS = {"front": get("pics_front"), "rear": get("pics_rear")}

# The Romi, from Pololu's kit STEP (ref/romi-chassis-kit.step), in mm above the chassis deck's top face
UNDER_P = SO_LONG + 3.4        # Pololu's underside: a 1.5 in standoff plus the 3.4 stud
UNDER = UNDER_P + LIFT         # ours
MOTOR_TOP = 39.0               # top of the motor housings
MOTOR_BOX = (35.0, 62.5, 13.0) # motor housings: x from, x to, half length in y
BATTERY_TOP = 10.0             # battery box top, where the control board sits
PCB_T = 1.6                    # control board (Pololu says "about 1 mm"; 1.6 makes the stud heights agree)
WHEEL = (63.39, 74.39, 35.0, 10.0)   # x from, x to, radius, axle height
POLOLU_T = 2.5                 # Pololu plate thickness
MEAS, PICK, GUESS = "#1f4fbf", "#1a7f37", "#c0392b"
STUD_R = 3.85                  # Pololu's stud radius (their plate only)
floor_t = lambda rec: min(FLOOR, T - rec - NUT_T)

def dim(ax, p, q, text, off=(0, 0), color=MEAS, fs=10):
    ax.annotate("", p, q, arrowprops=dict(arrowstyle="<->", color=color, lw=1, shrinkA=0, shrinkB=0))
    ax.text((p[0] + q[0]) / 2 + off[0], (p[1] + q[1]) / 2 + off[1], text, color=color, ha="center", va="center", fontsize=fs,
            bbox=dict(fc="white", ec="none", pad=1))

def note(ax, xy, text, at, color="#222", fs=10):
    ax.annotate(text, xy, at, fontsize=fs, color=color, ha="center", va="center",
                arrowprops=dict(arrowstyle="-|>", color=color, lw=0.9), bbox=dict(fc="white", ec=color, lw=0.6, pad=3))

def outline(sign=1):
    """One half's outline, +y outward (sign = -1: the rear half, turned round)."""
    a_edge = np.arcsin((HW) / R)                       # where the arc meets the straight side
    ang = np.linspace(np.pi / 2 - a_edge, np.pi / 2 + a_edge, 200)
    f = np.linspace(0, np.pi / 2, 12)
    right = ([(NX, SEAM)] + [(NX + NF - NF * np.cos(t), NY - NF + NF * np.sin(t)) for t in f]
             + [(HW - NF + NF * np.sin(t), NY + NF - NF * np.cos(t)) for t in f])
    arc = [(R * np.cos(t), R * np.sin(t)) for t in ang]
    left = [(-x, y) for x, y in reversed(right)]
    return np.array(right + arc + left) * sign

# ---------------------------------------------------------------- plan
fig, ax = plt.subplots(figsize=(17, 17))
for sign, end, fc in ((1, "front", "#f6e3a1"), (-1, "rear", "#f6cfa1")):
    mounts, holes, dropped, seam = ENDS[end]
    ax.add_patch(Polygon(outline(sign), closed=True, fc=fc, ec="black", lw=1.6, zorder=1))
    for x, y in holes:
        ax.add_patch(Circle((x * sign, y * sign), CB_R, fc="white", ec="#555", lw=0.6, zorder=2))
        ax.add_patch(Circle((x * sign, y * sign), PIN_R, fc="white", ec="#555", lw=0.6, zorder=2))
    for x, y in seam:
        ax.add_patch(Rectangle((x * sign - PIN_R, SEAM * sign), 2 * PIN_R, PIN_DEPTH * sign, fc="#9fd3a8", ec=PICK, lw=1.2, zorder=2))
    for x, y in dropped:
        ax.plot(x * sign, y * sign, marker="x", color=GUESS, ms=11, mew=2, zorder=4)
    for mx, my, mh in mounts:
        for s in (-1, 1):
            c = (s * mx * sign, my * sign)
            ax.add_patch(Circle(c, POCKET_D / 2, fc="none", ec=MEAS, lw=1.4, ls="--", zorder=7))
            ax.add_patch(RegularPolygon(c, 6, radius=NUT_AF / 2 / np.cos(np.pi / 6), fc="#bbb", ec="black", lw=1, zorder=5))
            ax.add_patch(Circle(c, SCREW_D / 2, fc="white", ec="black", lw=0.8, zorder=6))
# what is underneath
for s in (-1, 1):
    ax.add_patch(Rectangle((s * MOTOR_BOX[0], -MOTOR_BOX[2]), s * (MOTOR_BOX[1] - MOTOR_BOX[0]), 2 * MOTOR_BOX[2], fc="none", ec="#7a3fb0", lw=1.2, ls=":", zorder=7))
    ax.add_patch(Rectangle((s * WHEEL[0], -WHEEL[2]), s * (WHEEL[1] - WHEEL[0]), 2 * WHEEL[2], fc="#ddd", ec="#444", lw=1, zorder=0.5))
ax.axhline(0, color="#888", lw=0.8, ls="-.", zorder=3); ax.axvline(0, color="#888", lw=0.8, ls="-.", zorder=3)
ax.text(-97, 1.5, "axle line = the seam between the halves", fontsize=9, color="#555")
ax.text(0, 97, "FRONT (caster end; no battery box)", ha="center", fontsize=14, weight="bold")
ax.text(0, -103, "REAR (battery box and control board)", ha="center", fontsize=14, weight="bold")
ax.text(-93, 60, "FRONT DECK\n%d holes down through\n%d in from the seam" % (len(ENDS["front"][1]), len(ENDS["front"][3])), fontsize=12, ha="center")
ax.text(-93, -60, "REAR DECK\n%d holes down through\n%d in from the seam" % (len(ENDS["rear"][1]), len(ENDS["rear"][3])), fontsize=12, ha="center")
# dimensions
dim(ax, (-HW, -90), (HW, -90), f"{2 * HW:.1f} wide", off=(0, 2.2))
dim(ax, (0, 0), (R * np.cos(np.radians(60)), R * np.sin(np.radians(60))), f"R {R:g}", off=(5, -3))
dim(ax, (-NX, -4.5), (NX, -4.5), f"{2 * NX:g} between the wheel notches", off=(0, -2.2))
dim(ax, (-HW - 8, 0), (-HW - 8, NY), f"notch {NY:g}", off=(-9, 0))
dim(ax, (0, 28), (8, 28), "8", off=(0, 2.2), color=PICK); dim(ax, (-4, 36), (-4, 44), "8", off=(-2.5, 0), color=PICK)
dim(ax, (20, 0), (20, Y0), f"{Y0:g}", off=(2.5, 0), color=PICK); dim(ax, (28, -Y0), (28, Y0), "8", off=(2.5, 0), color=PICK)
mf, mr, rim = ENDS["front"][0][0], ENDS["rear"][0][0], ENDS["front"][0][1]
note(ax, (mf[0], mf[1]), f"front mount x ±{mf[0]:g}, y {mf[1]:g}\n1.5 in standoff on the chassis deck,\ncomes {mf[2] - LIFT:g} up into the deck", (104, 44), MEAS)
note(ax, (mr[0], -mr[1]), f"rear mount x ±{mr[0]:g}, y {mr[1]:g} behind the axle\n1 in standoff on the control board,\ncomes {mr[2] - LIFT:g} up into the deck", (106, -46), MEAS)
note(ax, (rim[0], rim[1]), f"rim mounts x ±{rim[0]:.2f}, y ±{rim[1]:.2f}\n1.5 in standoff, {rim[2] - LIFT:g} up into the deck\n(same on both halves)", (62, 92), MEAS)
note(ax, (-MOTOR_BOX[1] + 6, 10), f"motor housings underneath (dotted)\ntop {UNDER - MOTOR_TOP:g} below the deck", (-104, 30), "#7a3fb0")
note(ax, (-(WHEEL[0] + 5), -22), "wheel, comes up\nthrough the notch", (-104, -30), "#444")
d0 = ENDS["front"][2][-1]
note(ax, (d0[0], d0[1]), "red ×: a grid cell left without a hole,\nbecause a nut pocket is there", (100, 68), GUESS)
note(ax, (0, 44), "column of holes on the centre line", (-70, 100), PICK)
sp = ENDS["front"][3][-1]
note(ax, (sp[0], 5), f"green bars: pin holes in from the seam face, {PIN_DEPTH:g} deep,\nevery other column, facing each other across the seam.\nA 2L pin in each joins the halves ({len(ENDS['front'][3])} pins)", (102, 12), PICK)
ax.text(-112, -112, "Blue: read from Pololu's STEP models (not measured on a real part).   Green: our picks.   "
        "Grey hexes: nut pockets, open at the top.   Dashed blue circles: standoff pockets in the underside.", fontsize=10)
ax.set_xlim(-125, 125); ax.set_ylim(-116, 110); ax.set_aspect("equal"); ax.grid(True, lw=0.3, alpha=0.4)
ax.set_title("Romi Technic deck, plan from above (third draft): both halves on the 8 mm grid", fontsize=16)
ax.set_xlabel("x (mm), robot's right →"); ax.set_ylabel("y (mm), forward ↑")
fig.tight_layout(); fig.savefig(here / "out" / "plan.png", dpi=80); plt.close(fig)

# ---------------------------------------------------------------- heights: Pololu's plate and the deck, same scale
fig, axs = plt.subplots(1, 2, figsize=(20, 6.6), sharey=True)
for ax, new in zip(axs, (False, True)):
    UNDER = (UNDER_P + LIFT) if new else UNDER_P
    top = UNDER + (T if new else POLOLU_T)
    ax.add_patch(Rectangle((-80, -2), 160, 2, fc="#3a3f45", ec="black"))                            # chassis deck
    ax.add_patch(Rectangle((-58, 0), 55, BATTERY_TOP, fc="#555b62", ec="black"))                     # battery box (rear, left of the picture)
    ax.add_patch(Rectangle((-58, BATTERY_TOP), 55, PCB_T, fc="#2e8b57", ec="black"))                 # control board
    ax.add_patch(Rectangle((-13, 0), 26, MOTOR_TOP, fc="#8d6bb5", ec="black", alpha=0.85))           # motor housing
    ax.add_patch(Circle((0, WHEEL[3]), WHEEL[2], fc="none", ec="#444", lw=1.3, ls="--"))             # wheel
    # standoffs: rear inner (on the board), front inner, rim both ends
    for x, base, length, lab in ((-17, BATTERY_TOP + PCB_T, SO_SHORT, "1 in"), (19, 0, SO_LONG, "1.5 in"), (71.2, 0, SO_LONG, "1.5 in"), (-71.2, 0, SO_LONG, "1.5 in")):
        ax.add_patch(Rectangle((x - 2.4, base), 4.8, length, fc="#c9ced3", ec="black"))
        ax.text(x, base + length / 2, lab, rotation=90, ha="center", va="center", fontsize=8)
        stud = UNDER_P - (base + length)
        if not new: ax.add_patch(Rectangle((x - STUD_R, base + length), 2 * STUD_R, stud, fc="#4a6fa5", ec="black"))
    col = "#e8c547" if new else "#4a6fa5"
    for x0, x1 in ((-81.6, -0.05), (0.05, 81.6)):
        ax.add_patch(Rectangle((x0, UNDER), x1 - x0, top - UNDER, fc=col, ec="black", alpha=0.9, zorder=0.5 if new else 1))
    if new:
        for x, tp in ((-17, BATTERY_TOP + PCB_T + SO_SHORT), (19, SO_LONG), (71.2, SO_LONG), (-71.2, SO_LONG)):
            ax.add_patch(Rectangle((x - 3.15, tp), 6.3, UNDER - tp, fc="white", ec="black", lw=0.8, zorder=0.7))
    dim(ax, (88, 0), (88, UNDER), f"{UNDER:g}", off=(5, 0)); dim(ax, (100, 0), (100, top), f"{top:g}", off=(5.5, 0), color=PICK if new else MEAS)
    note(ax, (-6, (MOTOR_TOP + UNDER) / 2), f"{UNDER - MOTOR_TOP:g} gap over\nthe motor housings", (-42, 30), MEAS)
    note(ax, (-78, (UNDER + top) / 2), f"{top - UNDER:g} thick", (-94, 58), PICK if new else MEAS)
    note(ax, (5, WHEEL[3] + WHEEL[2]), f"wheel top {WHEEL[3] + WHEEL[2]:g}:\nthrough the notch", (40, 60), "#444")
    note(ax, (-17, UNDER - 2), (f"standoff {4.53 - LIFT:g} up\ninto the deck" if new else "stud 4.53\n(rear, on the board)"), (-48, 58), MEAS); note(ax, (19, UNDER - 1.5), (f"{3.4 - LIFT:g} up into the deck" if new else "stud 3.4"), (38, 30), MEAS)
    ax.text(-70, -9, "REAR", fontsize=12, weight="bold", ha="center"); ax.text(70, -9, "FRONT", fontsize=12, weight="bold", ha="center")
    ax.set_title((f"Technic deck: flat underside {LIFT:g} higher than Pololu's, standoffs come up into it, 7.6 thick" if new else "Pololu's expansion plates (3560) today"), fontsize=14)
    ax.set_xlim(-108, 112); ax.set_ylim(-14, 68); ax.set_aspect("equal"); ax.grid(True, lw=0.3, alpha=0.4)
    ax.set_xlabel("y (mm): rear ← → front"); ax.axhline(UNDER, color="#999", lw=0.7, ls=":")
axs[0].set_ylabel("height above the chassis deck (mm)")
fig.suptitle("Side view (from the robot's left), same scale. Heights are from Pololu's STEP models, not a real robot. "
             "Parts are drawn at their heights, simplified in outline.", fontsize=12)
fig.tight_layout(); fig.savefig(here / "out" / "heights.png", dpi=80); plt.close(fig)

# ---------------------------------------------------------------- mount and hole detail (section)
fig, ax = plt.subplots(figsize=(18, 8))
def poly(pts, **k): ax.add_patch(Polygon(pts, closed=True, **k))
body = "#e8c547"
ax.add_patch(Rectangle((-30, 0), 72, T, fc=body, ec="black"))
def mount(x0, rec, name):
    fl = floor_t(rec)
    ax.add_patch(Rectangle((x0 - POCKET_D / 2, -0.05), POCKET_D, rec + 0.05, fc="white", ec="black"))              # standoff pocket
    ax.add_patch(Rectangle((x0 - NUT_AF / 2, rec + fl), NUT_AF, T - rec - fl + 0.05, fc="white", ec="black"))       # nut pocket
    ax.add_patch(Rectangle((x0 - SCREW_D / 2, rec - 0.05), SCREW_D, fl + 0.1, fc="white", ec="black"))
    ax.add_patch(Rectangle((x0 - 2.38, -9), 4.76, 9 + rec, fc="#c9ced3", ec="black")); ax.text(x0, -5, "standoff", ha="center", fontsize=9)
    ax.add_patch(Rectangle((x0 - 1.09, rec), 2.18, THREAD, fc="#9aa0a6", ec="black"))
    ax.add_patch(Rectangle((x0 - 2.38, rec + fl), 4.76, NUT_T, fc="#6f767d", ec="black", alpha=0.9))
    ax.text(x0, -11, name, ha="center", fontsize=11, weight="bold")
    dim(ax, (x0 - 5.5, 0), (x0 - 5.5, rec), f"{rec:g}", off=(-1.8, 0))
    dim(ax, (x0 + 5.5, rec), (x0 + 5.5, rec + fl), f"floor {fl:g}", off=(3.6, 0), color=MEAS if fl == FLOOR else PICK)
    note(ax, (x0 + 0.6, rec + THREAD - 0.2), f"thread ends {T - rec - THREAD:.2f}\nbelow the top (guess)", (x0 + 2, T + 4.2), GUESS)
mount(-18, 4.53 - LIFT, "rear mount, on the control board"); mount(4, 3.4 - LIFT, "front and rim mounts")
hx = 30
prof = [(CB_R, -0.05), (CB_R, CB_D), (PIN_R, CB_D + TAPER), (PIN_R, T - CB_D), (CB_R, T - CB_D), (CB_R, T + 0.05)]
poly([(hx + x, z) for x, z in prof] + [(hx - x, z) for x, z in reversed(prof)], fc="white", ec="black")
ax.text(hx, -11, "Technic pin hole", ha="center", fontsize=11, weight="bold")
dim(ax, (-31, 0), (-31, T), f"{T:g}", off=(-1.8, 0), color=PICK)
dim(ax, (4 - POCKET_D / 2, -1.6), (4 + POCKET_D / 2, -1.6), f"Ø{POCKET_D:.1f} pocket", off=(8.5, 0), color=PICK)
dim(ax, (-18 - NUT_AF / 2, T + 1.2), (-18 + NUT_AF / 2, T + 1.2), f"hex {NUT_AF:.2f}", off=(-7, 0), color=GUESS)
dim(ax, (hx - CB_R, T + 1.2), (hx + CB_R, T + 1.2), f"Ø{2 * CB_R:g}", off=(0, 0.9), color=PICK)
dim(ax, (hx - PIN_R, 4.4), (hx + PIN_R, 4.4), f"Ø{2 * PIN_R:g}", off=(0, 0.8), color=PICK)
note(ax, (hx + (CB_R + PIN_R) / 2, CB_D + TAPER / 2), f"cone {TAPER:g} tall on the UNDERSIDE:\nthe face that prints on the bed", (hx + 6, -4), PICK)
note(ax, (hx + CB_R, T - CB_D / 2), f"flat step {CB_D:g} deep on top", (hx + 9, T + 3.5), PICK)
ax.axhline(0, color="#999", lw=0.8, ls=":"); ax.text(-33, -0.9, "bed / underside", fontsize=9, color="#555")
ax.text(-33, -13.6, "Blue: from Pololu's STEP.  Green: our picks (hole shape from the League's lego.scad).  Red: guesses to check on real hardware "
        "(thread 4.76 long, nut 4.76 across flats, 1.6 thick).", fontsize=10)
ax.set_xlim(-36, 46); ax.set_ylim(-15, 14); ax.set_aspect("equal"); ax.grid(True, lw=0.3, alpha=0.4)
ax.set_title("Sections, as mounted and as printed: the standoff comes up into a pocket in the flat underside; the nut drops in from the top", fontsize=13)
ax.set_xlabel("mm"); ax.set_ylabel("z (mm), up from the underside")
fig.tight_layout(); fig.savefig(here / "out" / "detail.png", dpi=80); plt.close(fig)
print("out/plan.png out/heights.png out/detail.png")
