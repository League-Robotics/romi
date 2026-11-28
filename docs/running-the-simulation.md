# Running the simulated robot

The whole robot runs in containers on a laptop: the real 32U4 firmware in the
simulator, `romi_base`, the WPILib bridge, the web gateway and a synthetic
camera. This document says how to start it, drive it, run each test level, use
the decoder tool, inject faults by hand, and what the simulation does not prove.
The design is in `docs/design/specification.md` section 15; the test levels are
section 16.

## Prerequisites

- Docker with Compose v2 (Docker Desktop on Apple Silicon; containers are arm64,
  the Pi's architecture). Nothing else is installed on the host for the
  simulation itself.
- For the test levels that run on the host: `uv` (Python), plus `cmake` and a C++
  compiler for the host C++ tests (`scripts/test-all.sh cpp`).
- Disk: about 6 GB of images (ROS Kilted, RobotPy, the browser image). The first
  `sim-up` also builds `romi_sim` and the ROS packages in the container, which
  takes a few minutes; later runs only rebuild what changed.
- Free ports on the host (all configurable, see below): 38080 web, 37777
  simulator control, 33300 WPILib bridge, 38090 camera.

## One-command start

```sh
scripts/sim-up.sh            # prints the web URL when the robot is connected
scripts/sim-down.sh          # stops and removes everything
```

`sim-up.sh` builds `romi_sim` (Linux, in the ROS container) and the ROS packages,
starts four services on one compose network and one ROS 2 domain, waits until the
gateway reports the robot connected, and prints:

```
Simulated Romi is up.
  web:     http://localhost:38080/   (drive page: http://localhost:38080/drive.html)
  sim control (faults, truth): localhost:37777
  WPILib bridge: ws://localhost:33300/wpilibws
  stop with: scripts/sim-down.sh
```

Open the URL in a browser on the host: the home page, and the drive page with
buttons, a camera view (the synthetic camera draws the simulator's true pose,
top-down) and gamepad support.

| Service | What it runs |
|---|---|
| `robot` | `romi_sim` (the real firmware core) **and** `romi_base`, in one container |
| `bridge` | `romi_wpilib_bridge`: HALSim WebSocket server for a WPILib program, port 3300 |
| `synthcam` | `tools/synthcam`, `--source truth`: MJPEG of the robot's true pose |
| `gateway` | `romi_web_gateway`: pages, `/ws/drive`, `/api/*`, `/camera.mjpg`, port 8080 |

Options: `--wpilib` also starts the sample RobotPy program (`examples/wpilib_sample`;
it drives the robot forward, so it is opt-in); `--test` also starts the ROS
test-client container (needed by `scripts/square-tour.sh` and the end-to-end
tests); `--no-build` skips the build step.

Environment (all optional): `COMPOSE_PROJECT_NAME` (default `romi-sim`),
`ROS_DOMAIN_ID` (200), `ROMI_WEB_PORT`, `ROMI_SIM_PORT`, `ROMI_BRIDGE_PORT`,
`ROMI_CAMERA_PORT`. Several stacks can run side by side if each has its own project
name, ROS domain and ports.

Use it from the host: `docker compose -f compose/docker-compose.yml logs -f robot`
shows the simulator and `romi_base`; a ROS client is any container on the compose
network with the same `ROS_DOMAIN_ID` (the `tester` service of `--test`), for example

```sh
scripts/sim-up.sh --test
docker compose -f compose/docker-compose.yml --profile test exec tester \
  /work/compose/ros-entry.sh ros2 topic echo /romi/status --once
```

### The WPILib bridge's heartbeat

The bridge drops a program whose WebSocket pong is more than half of
`heartbeat_s` late. Its default is 1 s, which is tight on a laptop that is also
running Docker; the compose file sets 3 s (`ROMI_BRIDGE_HEARTBEAT_S`). On the
robot itself the default is fine.

## Test levels

```sh
scripts/test-all.sh            # every level, in order
scripts/test-all.sh cpp        # one level, by name or number (also: python, web, avr,
                               #   ros, wpilib, pi-logic, ros-sim, e2e)
```

A level exits 0 (pass), 77 (skipped, with the reason printed) or non-zero (fail).
Levels that need Docker skip themselves without it.

| Level | Script | What it proves |
|---|---|---|
| 10 cpp | `10-cpp.sh` | codec vectors, firmware core stepped, simulator (host, CMake + doctest) |
| 20 python | `20-python.sh` | pure Python packages: codec, link client, planner, tools |
| 30 web | `30-web.sh` | browser page logic under node |
| 40 avr | `40-avr-size.sh` | the sketch compiles for the 32U4 in a container; flash and RAM budget |
| 50 ros | `50-ros.sh` | ROS packages in the Kilted container against fakes |
| 55 wpilib | `55-wpilib.sh` | RobotPy 2026.2.2 container proof against the bridge |
| 60 pi-logic | `60-pi-logic.sh` | link client and planner against the real-time simulator, faults |
| 65 ros-sim | `65-ros-sim.sh` | `romi_base` against the simulated robot, judged by ground truth |
| 70 e2e | `70-e2e.sh` | everything below |

### Level 70: end to end

`scripts/test-all.sh e2e` starts its own stack (project `romi-e2e`, ROS domain 203,
host ports from 39100; override with `ROMI_E2E_PROJECT`, `ROMI_E2E_DOMAIN`,
`ROMI_E2E_PORT_BASE`), runs two groups of tests and always tears the stack down:

- `tests/e2e/stack`, pytest **inside the test-client container** (a second
  container on the ROS domain): UC-001 to UC-008, UC-010, UC-019, UC-022, UC-023 over
  ROS; UC-011 and UC-014 over HTTP/WebSocket; the fault runs; the square tour.
- `tests/e2e/host`, pytest on the host, driving Docker: UC-012 and UC-013 (the sample
  RobotPy program on the bridge's host and from a second container), UC-015 and
  UC-016 (a scripted headless Chromium in its own container presses the page's
  buttons and plays a synthetic gamepad), UC-017 (that gamepad reaching the WPILib
  program), UC-009, UC-018 and UC-020 (programs run inside the robot container).

Every outcome is judged against the simulator's ground truth over its TCP control
channel, not against what the software believes. See `tests/e2e/README.md` for the
list of tests and the tolerances. To run the in-container group by hand against a
stack you started:

```sh
scripts/sim-up.sh --test
docker compose -f compose/docker-compose.yml --profile test exec tester \
  /work/compose/ros-entry.sh bash -c 'cd /work/tests/e2e/stack && python3 -m pytest -c pytest.ini . -v'
```

## Square tour

`scripts/square-tour.sh` runs on its own against a running `scripts/sim-up.sh --test`
(same project name and ports). A ROS client in the test container claims the robot
and sends `/romi/move` action goals:

- part (a): one straight trapezoid, 500 mm at 200 mm/s cruise (accelerate, cruise,
  decelerate: three segments on the wire);
- part (b): a square with 400 mm sides: four times a 400 mm straight at 200 mm/s,
  each followed by a 90 degree pivot at 150 mm/s wheel cruise.

It asserts that every move ends `done`, that no telemetry frames were lost
(`/romi/status` `lost_frames` does not grow), and ground truth: (a) final position
within 10 mm of 500 mm with under 8 mm sideways; (b) the robot ends within 15 mm of
where it started with its heading within 3 degrees of 360. It records left and right
wheel speed, **measured** (`/romi/encoders` `left_velocity`/`right_velocity`) and
**commanded** (`left_reference`/`right_reference`, the firmware's trapezoid), and
writes under `build/e2e/square-tour/`: `straight.csv`, `square.csv` (seconds from
start, four speeds in m/s), `*_truth.csv` (the simulator's true wheel speeds and pose),
`straight.png`, `square.png` (two wheel speeds against seconds; measured solid,
commanded dashed) and `summary.json`. The paths are printed. The chart is drawn in
the test container (matplotlib is in `docker/e2e`, not in the robot image).

**The overshoot on the chart is real and is not tuned away.** The firmware's wheel
gains are untuned starting values. The measured speed overshoots a 200 mm/s command
by about a quarter on the way up (see "Results" for this tree's numbers), and swings
back below zero for a fraction of a second at the stop. Gains are settled on the
bench (spec 15.4), not in the simulator.

## Decoder tool

`python -m romi_proto.decode_cli <file | - | port>` (`python/romi_proto`) prints every
frame and text line of a captured byte stream or a serial device or pty: frame type,
sequence number, CRC check and fields. It never opens a port at 1200 baud (which would
reset a real 32U4 into its bootloader).

```sh
uv run python -m romi_proto.decode_cli capture.bin          # a capture file (or - for stdin)
# a live look at the simulated robot's link (the active port is /sim/usb):
docker compose -f compose/docker-compose.yml exec robot /work/compose/ros-entry.sh \
  timeout 5 python3 -m romi_proto.decode_cli /sim/usb
```

Reading the live port is a look, not a capture: the decoder and `romi_base` read the
same pty and split the bytes between them, so `romi_base` loses frames while you watch
(sequence numbers jump). For a clean capture run a private simulator
(`build/linux/sim/romi_sim --usb-pty /tmp/x --control-port 0` in the robot container)
and decode that.

## Injecting faults by hand

The simulator's control channel (docs/design/sim-control-protocol.md) is JSON lines
over TCP, published on the host at `localhost:$ROMI_SIM_PORT` (37777). Any
line-oriented client works:

```sh
printf '%s\n' '{"cmd":"state"}' | nc localhost 37777            # ground truth now
printf '%s\n' '{"cmd":"corrupt","port":"usb","dir":"both","rate":0.001}' | nc -q1 localhost 37777
printf '%s\n' '{"cmd":"faults_clear"}' | nc -q1 localhost 37777
```

Commands: `corrupt`, `drop` (bytes on a link), `link_close` / `link_open` (hang up a
port), `stall` and `slip` (a wheel), `push` (a shove the wheels did not cause),
`battery`, `buttons`, `imu_fail`, `loop_delay`, `loop_hang`, `reset` (power cycle the
32U4), `faults_clear`, `shutdown`. `subscribe` streams the truth at up to 50 Hz.

Notes from the end-to-end runs:

- The stack runs `romi_base` in `link_mode: auto`, as on the robot, and the simulator
  has both ports. Closing only the USB port makes `romi_base` fail over to the UART
  within seconds (the link never reads as down); close both ports to see a lost link.
- `romi_base` treats one second without telemetry as a lost link (`dead_link_ms`).
- Corruption at 0.1% of the bytes is survived (a few telemetry frames are lost and
  counted). At 0.3% a known planner defect (ticket 006, stale-queue resync) can
  finish a move early; see "Known limits".

## Container and pty notes

- The simulated serial ports are ptys, kernel objects of one machine. A symlink on
  a shared volume **dangles** in another container. So `romi_sim` and `romi_base`
  run in the **same container** (`robot`). Everything else (bridge, gateway, camera,
  RobotPy, test clients, the browser) is a separate container on the compose
  network, reaching `romi_base` over ROS 2 and the simulator over TCP.
- ROS 2 discovery and data cross containers on a compose network (Fast DDS over
  UDP; shared memory is not used between containers). All containers of a stack
  share `ROS_DOMAIN_ID`; ROS tests of different levels must not share a domain or
  they hear each other (level 70 uses 203; levels 50 to 65 use 20-79 and 90-179).
- The RobotPy HALSim client needs the bridge's **IP address** in `HALSIMWS_HOST`,
  not a host name (`docker/robotpy/README.md`). `sim-up.sh --wpilib` looks it up.
- RobotPy 2026.2.2 needs `libatomic1` (in `docker/robotpy`).
- On macOS a pty cannot be set to 250000 baud, so the simulated UART runs at 115200
  (the simulator ignores baud settings; the real UART stays at 250000).
- On the host (macOS) the simulator also runs natively for host tests; a container
  cannot see host ptys and the reverse.
- Repository builds go to separate directories per OS (`build/cpp` host,
  `build/linux` containers); ROS packages build into `ros/build`, `ros/install`.
- All containers mount the repository at `/work`; the stack runs what `sim-up.sh`
  built there, so after editing ROS code run `sim-up.sh` again (it rebuilds).

## Results of the last full run

(Recorded at the end of sprint 001.)

Tree: ticket 017, with every other ticket of the sprint merged.

- `scripts/test-all.sh avr`: **flash 27,696 of 28,672 bytes (96.6%), RAM 1,272 of
  2,000 bytes (63.6%)**, no floating point in the image.
- `scripts/test-all.sh` (all nine levels): about 9 min 40 s on an Apple Silicon laptop
  with Docker Desktop (the end-to-end level alone about 3 min 30 s, of which the
  stack comes up in under 10 s once the images and the build exist).
- End to end (`scripts/test-all.sh e2e`): 37 tests; 36 pass (one of them an XPASS), 1 expected
  failure: UC-017 (the bridge defect above). The 0.3% corruption run is an expected
  failure by marker (ticket 006) and passed (XPASS) in these runs: the defect is
  load- and seed-dependent, so it can also fail.
- Square tour (`scripts/square-tour.sh`, one run): straight: ends 500.2 mm along,
  0.1 mm sideways; square: ends 2.1 mm from the start, heading 359.91 degrees (change
  of 6.2816 rad). Every move `done`, no telemetry frames lost. Peak measured wheel
  speed 257 mm/s on a 200 mm/s command (+28%) on the straight and 275 mm/s in the
  square; lowest speed -47 mm/s after the straight stop and -197 mm/s after the
  pivots (the swing-back). Files: `build/e2e/square-tour/{straight,square}.{csv,png}`,
  `*_truth.csv`, `summary.json`. Untuned gains: recorded, not hidden.

## Known limits: what simulation does not retire

These need the bench (spec 15.4); none can be shown in simulation.

- **The IMU on a shared bus** (task 2): the 32U4 as I2C master with the Pi attached
  and silent. The firmware reads the IMU through a hand-written TWI master and a
  vendored subset of the Pololu motor and encoder code; both compile and link but
  are unverified on hardware.
- **Motor constants**: dead band, speed per duty, left/right mismatch, battery
  scaling. The simulator uses Romi-ish placeholders (and `max_wheel_speed` 0.5 m/s is
  one).
- **Control gains**: the wheel loop's gains are untuned, hence the roughly 25%
  overshoot and swing-back; also bump thresholds (skid 60 deg/s) and the control-cycle
  time on the 32U4 (not measured; by operation count 1.5 to 2.5 ms of a 10 ms cycle).
- **UART wiring and baud** (250000) and the real USB CDC behaviour.
- **One confirming RobotPy run on the Pi** (task 1 is proven in an arm64 Ubuntu
  24.04 container, the same OS and architecture).
- **Flashing** (UC-021) and anything with real hardware I/O (UC-024).

Open software items found while building the end-to-end tests:

- The WPILib bridge does not make joystick data visible to the program
  (UC-017): a `DriverStation` `>new_data` frame must follow each `Joystick` frame.
  The end-to-end test is an expected failure until it is fixed (spec 3.8).
- The planner's stale-queue resync mis-finishes moves under 0.3% or more byte
  corruption (reopened ticket 006); the 0.3% end-to-end run is an expected failure
  that turns green when the fix merges.
- Chained moves stop between them (tracked as a separate issue); the path is right.
- `/romi/play` is ignored: the wire format has no buzzer command.
- The bench-verification issue stays pending: `clasi/issues/` (bench verification of
  the IMU, motor constants, gains and the UART).
