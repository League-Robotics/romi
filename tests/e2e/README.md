# Level 70: end-to-end tests

`scripts/test-all.sh e2e` (needs docker, compose and uv). It starts its own copy of
the whole simulated robot (`scripts/sim-up.sh --test`; project `romi-e2e`, ROS domain
203, host ports from 39100, all overridable, see `scripts/tests.d/70-e2e.sh`), runs the
tests below and always tears the stack down. How to run the stack by hand:
`docs/running-the-simulation.md`.

Every use case is driven through its real entry point and judged against the
simulator's ground truth (the true pose and wheel speeds from the simulator's TCP
control channel), never against what `romi_base` reports.

| Directory | Runs | What |
|---|---|---|
| `stack/` | pytest inside the `tester` container (a second container on the ROS domain) | ROS, HTTP/WebSocket, camera, faults, square tour |
| `host/` | pytest on the host, driving Docker | RobotPy program, scripted browser, programs inside the robot container |
| `programs/` | inside containers, started by the host tests | `autonomous.py` (UC-009), `discovery.py` (UC-018, UC-020), `provision_flow.py` (UC-020), `browser_flow.py` (UC-015, 016, 017, in the Playwright container) |
| `square_tour/` | inside the `tester` container | the square tour (also `scripts/square-tour.sh`) |
| `lib/e2e.py` | inside the `tester` container | the ROS client and simulator control used by the tests |

## Use case coverage

| Use case | Test |
|---|---|
| UC-001 bounded velocity, UC-002 wheel speeds | `stack/test_motion.py` `test_uc001_*`, `test_uc002_*` |
| UC-003 relative move, UC-004 chain, UC-005 replace, UC-006 go to | `test_uc003_*` ... `test_uc006_*` |
| UC-007 stop, UC-008 estop | `test_uc007_stop`, `test_uc008_estop_and_clear` |
| UC-009 program on the robot | `host/test_robot_container.py` `test_uc009_*` |
| UC-010 ROS client in a second container | all of `stack/` (the tester is that container); `test_uc010_*` checks the topics |
| UC-011 HTTP/WebSocket client | `stack/test_gateway.py` `test_uc011_*` |
| UC-012 WPILib program on the robot, UC-013 from a second container | `host/test_wpilib.py` |
| UC-014 camera frames | `stack/test_gateway.py` `test_uc014_*`, and the camera image on the page (`host/test_browser.py`) |
| UC-015 buttons, UC-016 gamepad | `host/test_browser.py` (`programs/browser_flow.py`, Playwright, synthetic `navigator.getGamepads`) |
| UC-017 gamepad as the WPILib joystick | `host/test_wpilib.py` `test_uc017_*` (**expected failure**, bridge defect, see the marker) |
| UC-018 discovery on either port | `host/test_robot_container.py` `test_uc018_*` |
| UC-019 CONFIG at connect | `stack/test_motion.py` `test_uc019_*` (power cycle, reconnect, correct move) |
| UC-020 provisioning | `host/test_robot_container.py` `test_uc020_*` |
| UC-022 stop when commands stop | `test_uc022_*`, and `test_uc011_websocket_jog_and_uc022_socket_close_stops` |
| UC-023 competing programs | `test_uc023_*` (ROS claim), `stack/test_gateway.py` `test_uc023_*` |
| Fault runs | `stack/test_faults.py`: corrupted link (0.1%; 0.3% is an expected failure, ticket 006), dropped link mid-move and reconnect, USB-to-UART failover, stalled wheel ends `timeout`, push gives a bump |
| Square tour | `stack/test_square_tour.py` and `scripts/square-tour.sh` |

UC-021 (flashing) and UC-024 (external I/O) need hardware and are not here.

## Tolerances

Real-time tests on a shared machine: generous timeouts, polling not sleeping, and
bands wide enough for the plant's lag and the untuned control gains. Each file
states its tolerances where they are used. In short: a straight move lands within
20 mm of 0.3 m (7%), headings within 0.07 rad, speeds within 40% (the wheel
overshoots about 25% on ramp-up), stop latencies within a few seconds. The square
tour uses the ticket's own bounds (10 mm, 8 mm, 15 mm, 3 degrees).

Expected failures are `xfail(strict=False)` with the reason in the marker; they turn
into passes without further edits when the defect is fixed (`-rxs` prints them).
