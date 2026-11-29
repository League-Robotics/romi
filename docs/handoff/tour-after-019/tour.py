"""Straight trapezoid, then square tour, through the real link client + planner
against the real firmware in romi_sim. Records fast telemetry + ground truth."""
import json, math, sys, time
sys.path.insert(0, "/Users/eric/proj/robot-projects/worktree-001-019/tests/integration/pi_logic")
from romi_simtools.sim import SimProcess, find_sim_binary
from pi_logic_rig import Rig
from romi_planner.api import MoveX, Reason

def run(name, requests, out):
    sim = SimProcess(binary=find_sim_binary()).start()
    rig = Rig(sim).start()
    try:
        rig.wait_connected(); rig.wait_calibrated()
        truth = []
        n0 = len(rig.fast); t0 = time.monotonic()
        for r in requests: rig.submit(r)
        done = 0
        while done < len(requests) and time.monotonic() - t0 < 120:
            s = sim.state(); truth.append((time.monotonic() - t0, s["vl"], s["vr"], s["x"], s["y"], s["yaw"]))
            done = len(rig.finished); time.sleep(0.02)
        tend = time.monotonic() + 1.0
        while time.monotonic() < tend:
            s = sim.state(); truth.append((time.monotonic() - t0, s["vl"], s["vr"], s["x"], s["y"], s["yaw"])); time.sleep(0.02)
        fast = rig.fast[n0:]
        segs = [(c.vl, c.vr, c.s, c.time, c.flags, int(a.status) if hasattr(a, "status") else str(a))
                for c, a in rig.sent if type(c).__name__ == "Seg"]
        res = dict(name=name, reasons=[r.name for r, _ in rig.finished], messages=[m for _, m in rig.finished],
                   segs=segs, seg_done=[(d.seg_id, int(d.reason), d.flags, d.time_diff_ms, d.overshoot, getattr(d, "inferred", False)) for d in rig.seg_done],
                   fast=[(f.rx_time - t0, f.vel_l, f.vel_r, f.ref_l, f.ref_r, f.x, f.y, f.yaw, f.seg_id, f.queue, f.flags, f.report_seq) for f in fast],
                   truth=truth, final=sim.state(), lost=getattr(rig.link.status, "lost_frames", None))
        json.dump(res, open(out, "w"))
        f = res["final"]
        print(name, res["reasons"], "segs", len(segs), "fast frames", len(fast),
              "truth x=%.1f mm y=%.1f mm yaw=%.2f deg" % (f["x"]*1000, f["y"]*1000, math.degrees(f["yaw"])))
        for s in segs: print("   SEG vl=%d vr=%d s=%d(0.1mm) t=%dms flags=%d ack=%s" % s)
    finally:
        rig.stop(); sim.cleanup()

D = sys.argv[1]
run("straight", [MoveX(distance_mm=500, rotation_rad=0, cruise_mm_s=200, timeout_ms=20000)], D + "/straight.json")
sq = []
for _ in range(4):
    sq += [MoveX(distance_mm=400, rotation_rad=0, cruise_mm_s=200, timeout_ms=20000),
           MoveX(distance_mm=0, rotation_rad=math.pi/2, cruise_mm_s=150, timeout_ms=20000)]
run("square", sq, D + "/square.json")
