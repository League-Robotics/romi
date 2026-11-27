#!/usr/bin/env -S uv run --script
# /// script
# requires-python = ">=3.10"
# dependencies = ["cadquery-ocp", "trimesh", "numpy"]
# ///
"""Pololu's STEP models -> STLs in the deck's frame (see technic_deck.scad), for the viewer and the fit check.

    uv run tools/ref_meshes.py OUT_DIR

Frame: X right, Y forward from the axle line, Z up from the deck's underside.
Numbers below were read from the two STEP files (ref/), 2026-11-27.
"""
import sys, tempfile
from pathlib import Path
import numpy as np, trimesh
from OCP.STEPControl import STEPControl_Reader
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_SOLID
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.StlAPI import StlAPI_Writer

REF = Path(__file__).resolve().parent.parent / "ref"
CHASSIS_C = (101.405, 93.34)   # chassis centre in the kit STEP (x, z)
CHASSIS_TOP = 80.96            # the kit STEP's y of the chassis deck's top face
UNDERSIDE = 43.5               # deck underside above the chassis deck: 38.1 standoff + 3.4 stud (Pololu's) + deck_lift 2.0

def solids(step):
    r = STEPControl_Reader(); r.ReadFile(str(step)); r.TransferRoots(); sh = r.OneShape()
    ex = TopExp_Explorer(sh, TopAbs_SOLID); out = []
    with tempfile.TemporaryDirectory() as tmp:
        while ex.More():
            s = ex.Current(); BRepMesh_IncrementalMesh(s, 0.05, False, 0.3, True)
            f = f"{tmp}/s{len(out)}.stl"; w = StlAPI_Writer(); w.ASCIIMode = False; w.Write(s, f)
            out.append(trimesh.load(f)); ex.Next()
    return out

def kit_to_deck(m):       # kit: x across, y up, z along. A rotation, not a mirror: X = -x, Y = z, Z = y
    v = m.vertices
    m.vertices = np.c_[-(v[:, 0] - CHASSIS_C[0]), v[:, 2] - CHASSIS_C[1], v[:, 1] - CHASSIS_TOP - UNDERSIDE]
    return m

def plate_to_deck(m, rear=False):   # plate: x across, y up from its underside, z out from the seam
    v = m.vertices
    m.vertices = np.c_[-v[:, 0], v[:, 2], v[:, 1]] * ([-1, -1, 1] if rear else [1, 1, 1])
    return m

out = Path(sys.argv[1]); out.mkdir(parents=True, exist_ok=True)
kit = [kit_to_deck(m) for m in solids(REF / "romi-chassis-kit.step")]
by_vol = sorted(kit, key=lambda m: -abs(m.volume))
names = {}
for m in kit:
    lo, hi = m.bounds
    if abs(m.volume) > 50000: n = "ref_chassis"
    elif hi[0] - lo[0] < 15: n = "ref_wheels"
    elif lo[1] > 20 and hi[0] - lo[0] < 40: n = "ref_caster"
    else: n = "ref_contacts"
    names.setdefault(n, []).append(m)
for n, ms in names.items():
    trimesh.util.concatenate(ms).export(out / f"{n}.stl"); print(n, np.round(trimesh.util.concatenate(ms).bounds, 2).tolist())
plate = solids(REF / "romi-chassis-expansion-plate.step")[0]
trimesh.util.concatenate([plate_to_deck(plate.copy()), plate_to_deck(plate.copy(), rear=True)]).export(out / "ref_pololu_plates.stl")
print("ref_pololu_plates")
