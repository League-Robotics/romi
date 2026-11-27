#!/usr/bin/env -S uv run --script
# /// script
# requires-python = ">=3.10"
# dependencies = ["trimesh", "numpy", "manifold3d", "scipy", "networkx", "shapely", "rtree"]
# ///
"""Check out/stl: the decks are solid, the right size, and neither touch the Romi
(chassis, motors, wheels, caster from Pololu's STEP) when mounted nor on the way
down onto the standoffs (the deck lifted 0 to 40 mm in steps)."""
import sys
from pathlib import Path
import numpy as np, trimesh

stl = Path(__file__).resolve().parent.parent / "out" / "stl"
load = lambda n: trimesh.load(stl / f"{n}.stl")
ok = True
def check(cond, msg):
    global ok
    print(("ok   " if cond else "FAIL ") + msg); ok = ok and cond

romi = {n: load(n) for n in ("ref_chassis", "ref_wheels", "ref_caster", "ref_contacts")}
# Pololu's meshes are not closed solids, so no boolean: sample their surfaces
# densely and count the points that fall inside the (closed) deck.
rng = np.random.default_rng(1)
pts = {n: trimesh.sample.sample_surface(r, 1_500_000, seed=1)[0] for n, r in romi.items()}
def inside_count(deck, lift):
    lo, hi = deck.bounds
    worst = (0, "")
    for n, p in pts.items():
        q = p - [0, 0, lift]
        q = q[np.all((q > lo) & (q < hi), axis=1)]
        k = int(deck.contains(q).sum()) if len(q) else 0
        worst = max(worst, (k, n))
    return worst
for name in ("deck_front", "deck_rear"):
    d = load(name)
    lo, hi = d.bounds
    check(d.is_watertight, f"{name}: watertight, volume {d.volume / 1000:.1f} cm3, about {d.volume / 1000 * 1.24:.0f} g of PLA solid")
    check(abs(hi[2] - 7.6) < 1e-3, f"{name}: top at z = {hi[2]:.2f} (7.6)")
    check(abs(lo[2]) < 1e-3, f"{name}: flat underside at z = {lo[2]:.2f}, nothing below it")
    check(abs(hi[0] - 72.73) < 0.01 and abs(lo[0] + 72.73) < 0.01, f"{name}: x {lo[0]:.2f} .. {hi[0]:.2f}")
    print(f"     {name}: y {lo[1]:.2f} .. {hi[1]:.2f}")
    for lift in (0, 1, 2, 5, 10, 20, 40):
        k, n = inside_count(d, lift)
        check(k == 0, f"{name} lifted {lift:2d}: {k} sampled Romi surface points inside it" + (f" (worst: {n})" if k else ""))
# clearance under the flat underside: highest point of the Romi (no wheels) under each deck's footprint
ch = romi["ref_chassis"]
top = ch.vertices[:, 2].max()
check(top < -2.4, f"motor housings top out {-top:.2f} below the deck underside (z = {top:.2f})")
w = romi["ref_wheels"]
print(f"     wheels top out at z = {w.vertices[:, 2].max():.2f}; they pass through the notches (deck top is 7.6)")
for name in ("print_front", "print_rear"):
    p = load(name); lo, hi = p.bounds
    check(abs(lo[2]) < 1e-3, f"{name}: sits on the bed, {hi[0] - lo[0]:.1f} x {hi[1] - lo[1]:.1f} x {hi[2] - lo[2]:.2f} (bed 256 x 256)")
sys.exit(0 if ok else 1)
