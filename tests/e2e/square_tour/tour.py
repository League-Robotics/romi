"""The square tour (ticket 017): a straight trapezoid and a 400 mm square driven
through the ROS interface (``/romi/move`` action goals from a ROS client holding a
claim), judged against the simulator's ground truth, with the wheel speeds the
robot reported recorded and charted.

Runs inside the test-client container (needs rclpy and matplotlib):

    scripts/square-tour.sh            # against a running scripts/sim-up.sh --test

Wheel speeds come from ``/romi/encoders`` (what romi_base republishes from the
32U4's fast telemetry): ``left_velocity``/``right_velocity`` are the MEASURED
speeds and ``left_reference``/``right_reference`` the COMMANDED reference of the
firmware's trapezoid. Ground truth (pose, true wheel speeds) comes from the
simulator's truth feed. Output: build/e2e/square-tour/{straight,square}.csv,
*_truth.csv, *.png and summary.json.

The firmware's wheel gains are untuned (a known state): the measured speed
overshoots the 200 mm/s command by about a quarter on the way up and swings
back below zero at the stop. The chart shows that; nothing here hides it.
"""
from __future__ import annotations

import csv
import json
import math
import os
import sys
import threading
import time
from pathlib import Path
from typing import Any, Dict, List

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "lib"))

from rclpy.qos import qos_profile_sensor_data  # noqa: E402
from e2e import (DONE, STATUS_SUCCEEDED, Stack, move_goal, wait_for, wrap_pi)  # noqa: E402
from romi_interfaces.action import Move  # noqa: E402
from romi_interfaces.msg import Encoders  # noqa: E402

OUT_DIR = Path(os.environ.get("ROMI_TOUR_OUT", "/work/build/e2e/square-tour"))
STRAIGHT_MM, CRUISE_MS = 500.0, 0.200
SIDE_M, PIVOT_CRUISE = 0.400, 0.150


class Recorder:
    """Records /romi/encoders (measured and commanded wheel speeds, stamped by
    romi_base on receipt) and the truth feed while a part of the tour runs."""

    def __init__(self, stack: Stack):
        self.stack = stack
        self.t0_wall = 0.0
        self.enc: List[tuple] = []
        self.truth: List[tuple] = []
        self._feed = stack.sim.truth_feed(rate_hz=50)
        self._run = False
        self._thread = None
        stack.client.create_subscription(Encoders, "/romi/encoders", self._on_enc,
                                         qos_profile_sensor_data)

    def _on_enc(self, m: Encoders) -> None:
        if self._run:
            self.enc.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9,
                             m.left_velocity, m.right_velocity,
                             m.left_reference, m.right_reference))

    def _pump(self) -> None:
        while self._run:
            m = self._feed.read(0.5)
            if m is not None and self._run:
                self.truth.append((time.time(), m["vl"], m["vr"], m["x"], m["y"], m["yaw"]))

    def start(self) -> None:
        self.enc, self.truth = [], []
        self.t0_wall = time.time()
        self._run = True
        self._thread = threading.Thread(target=self._pump, daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._run = False
        if self._thread:
            self._thread.join(2)

    def close(self) -> None:
        self.stop()
        self._feed.close()


def _write_csv(path: Path, header: List[str], rows: List[tuple]) -> None:
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(header)
        w.writerows(rows)


def chart(path: Path, title: str, enc: List[tuple], marks: List[float]) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    t = [r[0] for r in enc]
    fig, ax = plt.subplots(figsize=(11, 4.8), dpi=110)
    ax.plot(t, [r[3] * 1000 for r in enc], "--", color="#1b6ca8", lw=1.2, label="left commanded")
    ax.plot(t, [r[4] * 1000 for r in enc], "--", color="#c4541a", lw=1.2, label="right commanded")
    ax.plot(t, [r[1] * 1000 for r in enc], "-", color="#1b6ca8", lw=1.6, label="left measured")
    ax.plot(t, [r[2] * 1000 for r in enc], "-", color="#c4541a", lw=1.6, label="right measured")
    for m in marks:
        ax.axvline(m, color="#999999", lw=0.6, ls=":")
    ax.axhline(0, color="#444444", lw=0.6)
    ax.set_xlabel("seconds from start")
    ax.set_ylabel("wheel speed, mm/s")
    ax.set_title(title)
    ax.grid(alpha=0.25)
    ax.legend(ncol=4, loc="upper center", bbox_to_anchor=(0.5, -0.16), frameon=False)
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def _frame(a: Dict[str, Any], b: Dict[str, Any]) -> tuple:
    """(forward, lateral) displacement of truth b from a, in a's heading frame."""
    dx, dy = b["x"] - a["x"], b["y"] - a["y"]
    c, s = math.cos(a["yaw"]), math.sin(a["yaw"])
    return dx * c + dy * s, -dx * s + dy * c


def _run_moves(stack: Stack, rec: Recorder, name: str, moves: List[Dict[str, float]]) -> Dict[str, Any]:
    stack.wait_connected()
    a = stack.settle()
    token = stack.keep_claim("square-tour", lease=4.0)
    wait_for(lambda: stack.status.last is not None, 5, "status")
    lost0 = stack.status.last.lost_frames
    rec.start()
    marks, reasons, statuses = [], [], []
    try:
        for kw in moves:
            marks.append(time.time() - rec.t0_wall)
            gh, _ = stack.goal(Move, "/romi/move", move_goal(token, timeout=40.0, **kw))
            status, res = stack.result(gh, 90)
            reasons.append(int(res.reason))
            statuses.append(int(status))
        b = stack.settle()
        time.sleep(0.8)            # let status (2 Hz) and the last telemetry arrive
    finally:
        rec.stop()
        stack.drop_claims()
    lost = stack.status.last.lost_frames - lost0
    enc = [(r[0] - rec.t0_wall, r[1], r[2], r[3], r[4]) for r in rec.enc]
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    _write_csv(OUT_DIR / f"{name}.csv",
               ["t_s", "left_measured_m_s", "right_measured_m_s", "left_commanded_m_s", "right_commanded_m_s"],
               [(round(r[0], 4), r[1], r[2], r[3], r[4]) for r in enc])
    _write_csv(OUT_DIR / f"{name}_truth.csv",
               ["t_s", "left_true_m_s", "right_true_m_s", "x_m", "y_m", "yaw_rad"],
               [(round(r[0] - rec.t0_wall, 4), *r[1:]) for r in rec.truth])
    fwd, lat = _frame(a, b)
    peak = max([max(r[1], r[2]) for r in enc] or [0.0])
    low = min([min(r[1], r[2]) for r in enc] or [0.0])
    ref_peak = max([max(r[3], r[4]) for r in enc] or [0.0])
    out = {
        "name": name, "reasons": reasons, "statuses": statuses, "telemetry_frames_lost": lost,
        "forward_m": fwd, "lateral_m": lat, "yaw_turned_rad": b["yaw"] - a["yaw"],
        "return_error_m": math.hypot(b["x"] - a["x"], b["y"] - a["y"]),
        "telemetry_samples": len(enc), "marks_s": marks,
        "peak_measured_m_s": peak, "lowest_measured_m_s": low, "peak_commanded_m_s": ref_peak,
        "overshoot_pct": (peak / CRUISE_MS - 1.0) * 100.0 if name == "straight" else None,
        "csv": str(OUT_DIR / f"{name}.csv"), "chart": str(OUT_DIR / f"{name}.png"),
    }
    chart(OUT_DIR / f"{name}.png",
          {"straight": "Straight trapezoid: 500 mm at 200 mm/s cruise",
           "square": "Square tour: 4 x (400 mm at 200 mm/s, then 90 degree pivot at 150 mm/s)"}[name],
          enc, marks)
    return out


def run_straight(stack: Stack, rec: Recorder) -> Dict[str, Any]:
    return _run_moves(stack, rec, "straight",
                      [dict(distance=STRAIGHT_MM / 1000.0, cruise=CRUISE_MS)])


def run_square(stack: Stack, rec: Recorder) -> Dict[str, Any]:
    moves: List[Dict[str, float]] = []
    for _ in range(4):
        moves.append(dict(distance=SIDE_M, cruise=CRUISE_MS))
        moves.append(dict(rotation=math.pi / 2, cruise=PIVOT_CRUISE))
    return _run_moves(stack, rec, "square", moves)


def judge(straight: Dict[str, Any], square: Dict[str, Any]) -> List[str]:
    """The acceptance bounds of the ticket; returns the list of failures."""
    bad = []
    for r in (straight, square):
        if any(x != DONE for x in r["reasons"]):
            bad.append(f"{r['name']}: not every move ended done: {r['reasons']}")
        if any(x != STATUS_SUCCEEDED for x in r["statuses"]):
            bad.append(f"{r['name']}: not every goal succeeded: {r['statuses']}")
        if r["telemetry_frames_lost"] != 0:
            bad.append(f"{r['name']}: {r['telemetry_frames_lost']} telemetry frames lost")
    if abs(straight["forward_m"] - 0.5) > 0.010:
        bad.append(f"straight: final position {straight['forward_m']*1000:.1f} mm, want 500 +- 10")
    if abs(straight["lateral_m"]) > 0.008:
        bad.append(f"straight: lateral error {straight['lateral_m']*1000:.1f} mm, want < 8")
    if square["return_error_m"] > 0.015:
        bad.append(f"square: ends {square['return_error_m']*1000:.1f} mm from the start, want < 15")
    if abs(math.degrees(square["yaw_turned_rad"]) - 360.0) > 3.0:
        bad.append(f"square: heading changed {math.degrees(square['yaw_turned_rad']):.2f} deg, want 360 +- 3")
    return bad


def main() -> int:
    import rclpy
    rclpy.init()
    stack = Stack("romi_square_tour")
    rec = Recorder(stack)
    try:
        straight = run_straight(stack, rec)
        square = run_square(stack, rec)
    finally:
        rec.close()
        stack.close()
        rclpy.shutdown()
    summary = {"straight": straight, "square": square}
    (OUT_DIR / "summary.json").write_text(json.dumps(summary, indent=2))
    for r in (straight, square):
        print(f"{r['name']}: reasons={r['reasons']} lost_frames={r['telemetry_frames_lost']} "
              f"forward={r['forward_m']*1000:.1f} mm lateral={r['lateral_m']*1000:.1f} mm "
              f"yaw={math.degrees(r['yaw_turned_rad']):.2f} deg return={r['return_error_m']*1000:.1f} mm")
        print(f"   peak measured {r['peak_measured_m_s']*1000:.0f} mm/s, lowest {r['lowest_measured_m_s']*1000:.0f} mm/s, "
              f"peak commanded {r['peak_commanded_m_s']*1000:.0f} mm/s")
        print(f"   csv   {r['csv']}\n   chart {r['chart']}")
    bad = judge(straight, square)
    for b in bad:
        print("FAIL:", b)
    print("square tour:", "PASS" if not bad else "FAIL")
    return 0 if not bad else 1


if __name__ == "__main__":
    sys.exit(main())
