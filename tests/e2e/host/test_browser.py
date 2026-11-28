"""UC-015 (on-screen buttons) and UC-016 (gamepad) through a real browser: headless
Chromium in its own container (docker/e2e-browser, Playwright) loads the gateway's
drive page over the compose network and is driven by a script that presses the page's
buttons and plays a synthetic gamepad; the robot's motion is judged against ground
truth inside that script (tests/e2e/programs/browser_flow.py), which prints a RESULT
line. UC-014 on the page: the camera image loads."""
import json
import subprocess

import stackenv


def test_uc015_uc016_page_driven_by_buttons_and_a_synthetic_gamepad(sim):
    p = subprocess.run(["docker", "run", "--rm", "--network", stackenv.NETWORK, "-v", f"{stackenv.ROOT}:/work",
                        "-e", "ROMI_GATEWAY_URL=http://gateway:8080", "-e", "ROMI_SIM_CONTROL=robot:7777",
                        stackenv.BROWSER_IMAGE, "python3", "/work/tests/e2e/programs/browser_flow.py", "drive"],
                       capture_output=True, text=True, timeout=300)
    assert p.returncode == 0, p.stdout + p.stderr
    res = json.loads(p.stdout.split("RESULT ", 1)[1])
    print(res)
    assert res["camera_px"] == [320, 240]                     # UC-014 on the page
    assert res["button_forward_m"] > 0.15                     # UC-015
    assert res["button_left_rad"] > 0.3
    assert res["gamepad_forward_m"] > 0.15                    # UC-016
    # stop latency from the moment the sticks are centred / the pad unplugged / the page closed:
    # jog expiry 200 ms + ramp down + swing-back + the script's polling and settle time (0.5 s + load)
    for k in ("gamepad_stop_s", "unplug_stop_s", "page_close_stop_s"):
        assert res[k] < 4.0, (k, res[k])
