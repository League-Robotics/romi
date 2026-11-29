"""UC-015 / UC-016 / UC-017 through a real browser: headless Chromium (Playwright,
in its own container on the compose network) opens the gateway's drive page, clicks
its on-screen buttons and plays a synthetic gamepad (navigator.getGamepads is
replaced by a page script whose axes this script sets). The robot's true motion is
read from the simulator's control channel (stdlib TCP, no repo imports).

  browser_flow.py drive     UC-015 buttons, UC-016 gamepad; asserts and prints JSON
  browser_flow.py wpilib    UC-017: "pass to WPILib program" mode, gamepad axes ->
                            /romi/joy -> the WPILib program (the HOST test reads the
                            program's log); prints the truth the browser run produced

Environment: ROMI_GATEWAY_URL (http://gateway:8080), ROMI_SIM_CONTROL (robot:7777).
"""
import json
import math
import os
import socket
import sys
import time

from playwright.sync_api import sync_playwright

GATEWAY = os.environ.get("ROMI_GATEWAY_URL", "http://gateway:8080")
SIM_HOST, _, SIM_PORT = os.environ.get("ROMI_SIM_CONTROL", "robot:7777").rpartition(":")

PAD_SCRIPT = """
// A synthetic gamepad: the page reads it through navigator.getGamepads(), exactly
// as it would a real one. window.__axes is set by the test.
window.__axes = [0, 0, 0, 0];
window.__padOn = false;
navigator.getGamepads = () => window.__padOn ? [{
  id: 'synthetic', index: 0, connected: true, mapping: 'standard',
  axes: window.__axes.slice(), buttons: [{pressed: false, value: 0}, {pressed: true, value: 1}]
}] : [null, null, null, null];
"""


class Sim:
    def __init__(self):
        self.s = socket.create_connection((SIM_HOST, int(SIM_PORT)), timeout=5)
        self.f = self.s.makefile("rwb")
        self.i = 0

    def state(self):
        self.i += 1
        self.f.write(json.dumps({"id": self.i, "cmd": "state"}).encode() + b"\n")
        self.f.flush()
        while True:
            m = json.loads(self.f.readline())
            if m.get("id") == self.i:
                return m["state"]

    def settle(self, timeout=20.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            s = self.state()
            if abs(s["vl"]) < 0.003 and abs(s["vr"]) < 0.003:
                time.sleep(0.5)
                s = self.state()
                if abs(s["vl"]) < 0.003 and abs(s["vr"]) < 0.003:
                    return s
            time.sleep(0.1)
        raise AssertionError("wheels did not come to rest")


def rel(a, b):
    dx, dy = b["x"] - a["x"], b["y"] - a["y"]
    c, s = math.cos(a["yaw"]), math.sin(a["yaw"])
    return dx * c + dy * s, -dx * s + dy * c, math.atan2(math.sin(b["yaw"] - a["yaw"]), math.cos(b["yaw"] - a["yaw"]))


def sample(sim, seconds, period=0.1):
    """Truth samples while a control is held. The page streams jogs at 15 Hz with
    a 200 ms expiry, so on a loaded machine a late timer tick lets the jog lapse for
    a moment; judge the fastest wheel seen, not one instant."""
    out, end = [], time.monotonic() + seconds
    while time.monotonic() < end:
        out.append(sim.state())
        time.sleep(period)
    return out


def check(cond, msg):
    if not cond:
        raise AssertionError(msg)


def open_page(p):
    browser = p.chromium.launch(args=["--no-sandbox"])
    page = browser.new_page(viewport={"width": 1000, "height": 1300})   # the whole page is in view
    page.add_init_script(PAD_SCRIPT)
    page.goto(GATEWAY + "/drive.html", wait_until="load")
    page.click("#connect")
    page.wait_for_function("document.getElementById('conn').textContent === 'connected'", timeout=15000)
    return browser, page


def drive(sim):
    out = {}
    with sync_playwright() as p:
        browser, page = open_page(p)
        try:
            # The camera box shows the synthetic camera frames (UC-014 on the page).
            page.wait_for_function("document.getElementById('cam').naturalWidth > 0", timeout=15000)
            out["camera_px"] = page.evaluate("[cam.naturalWidth, cam.naturalHeight]")
            # UC-015: hold the forward button (pointerdown ... pointerup).
            sim.settle()
            a = sim.state()
            box = page.locator("#pad button[data-vx='1']").bounding_box()
            page.mouse.move(box["x"] + box["width"] / 2, box["y"] + box["height"] / 2)
            page.mouse.down()
            held = max(sample(sim, 1.5), key=lambda x: x["vl"])
            page.mouse.up()
            b = sim.settle()
            fwd, lat, yaw = rel(a, b)
            out["button_forward_m"] = fwd
            check(held["vl"] > 0.1 and held["vr"] > 0.1, f"wheels not driven while the button was held: {held}")
            check(fwd > 0.15 and abs(lat) < 0.04, f"button forward moved {fwd:.3f} m (lat {lat:.3f})")
            # The left button turns counter-clockwise.
            a = sim.state()
            box = page.locator("#pad button[data-om='1']").bounding_box()
            page.mouse.move(box["x"] + box["width"] / 2, box["y"] + box["height"] / 2)
            page.mouse.down()
            sample(sim, 1.2)
            page.mouse.up()
            fwd, lat, yaw = rel(a, sim.settle())
            out["button_left_rad"] = yaw
            check(yaw > 0.3, f"left button turned {yaw:.3f} rad")
            # STOP button while a button is held cannot be pressed at once with one
            # mouse; releasing is the stop. After release nothing moves any more:
            s1 = sim.state()
            time.sleep(1.0)
            check(abs(sim.state()["x"] - s1["x"]) < 0.005, "robot kept moving after the button was released")

            # UC-016: the synthetic gamepad: stick forward (axis 1 = -1 is up).
            a = sim.state()
            page.evaluate("window.__padOn = true; window.__axes = [0, -1, 0, 0]; "
                          "window.dispatchEvent(new Event('gamepadconnected'))")
            held = max(sample(sim, 1.5), key=lambda x: x["vl"])
            page.evaluate("window.__axes = [0, 0, 0, 0]")          # sticks centred: stop
            t0 = time.monotonic()
            b = sim.settle()
            fwd, lat, yaw = rel(a, b)
            out["gamepad_forward_m"] = fwd
            out["gamepad_stop_s"] = time.monotonic() - t0
            check(held["vl"] > 0.1 and fwd > 0.15 and abs(lat) < 0.05, f"gamepad forward moved {fwd:.3f} m")
            # Unplugging the pad while the stick is held stops the robot (UC-016 error flow).
            page.evaluate("window.__axes = [0, -1, 0, 0]")
            check(max(x["vl"] for x in sample(sim, 1.0)) > 0.1, "robot did not move on the second stick push")
            page.evaluate("window.__padOn = false; window.dispatchEvent(new Event('gamepaddisconnected'))")
            t0 = time.monotonic()
            b = sim.settle()
            out["unplug_stop_s"] = time.monotonic() - t0
            s1 = sim.state()
            time.sleep(1.0)
            check(abs(sim.state()["x"] - s1["x"]) < 0.005, "robot kept moving after the gamepad was unplugged")
            # Closing the page while driving stops the robot.
            page.evaluate("window.__padOn = true; window.__axes = [0, -1, 0, 0]")
            check(max(x["vl"] for x in sample(sim, 1.0)) > 0.1, "robot did not move on the third stick push")
            page.close()
            t0 = time.monotonic()
            sim.settle()
            out["page_close_stop_s"] = time.monotonic() - t0
        finally:
            browser.close()
    return out


def wpilib(sim):
    out = {}
    with sync_playwright() as p:
        browser, page = open_page(p)
        try:
            page.check("input[name=mode][value=wpilib]")
            page.evaluate("window.__padOn = true; window.__axes = [0.0, -0.4, 0, 0]; "
                          "window.dispatchEvent(new Event('gamepadconnected'))")
            # The program drives at a fixed output of its own when the stick is centred and
            # follows the stick otherwise, so there is no rest to wait for here: the host
            # test reads the program's printed axes, and kills the program afterwards.
            smp = sample(sim, 4.0)                          # joy frames: browser -> gateway -> /romi/joy -> bridge -> program
            out["top_wheel_m_s"] = max(x["vl"] for x in smp)
            page.evaluate("window.__axes = [0, 0, 0, 0]")
            time.sleep(0.5)
        finally:
            browser.close()
    return out


if __name__ == "__main__":
    mode = sys.argv[1] if len(sys.argv) > 1 else "drive"
    sim = Sim()
    result = {"drive": drive, "wpilib": wpilib}[mode](sim)
    print("RESULT " + json.dumps(result))
