# romi_sim: the simulated robot

Spec 15.2. A host C++ program that runs the firmware core (`romi_fw::Firmware`)
against a plant model through a simulated `romi_fw::Hal`. Command line, control
channel and truth feed: [docs/design/sim-control-protocol.md](../docs/design/sim-control-protocol.md).

| Path | Contents |
|---|---|
| `include/romi_sim/plant.h`, `src/plant.cpp` | The physics: motors (dead band, first-order lag, battery scaling, L/R mismatch), quantised encoders, differential-drive pose, gyro and accelerometer. No I/O. |
| `include/romi_sim/sim_robot.h`, `src/sim_robot.cpp` | `SimRobot`: the `Hal` implementation around the plant, serial queues, EEPROM file, fault state, and the stepped (virtual time) API. |
| `include/romi_sim/control.h`, `src/control.cpp`, `src/json.cpp` | The control channel: command handler and TCP line server, truth feed. |
| `include/romi_sim/pty_link.h`, `src/pty_link.cpp` | One serial port as a pty with a symlink at a chosen path. |
| `include/romi_sim/bench_program.h` | `--program bench`: a Hal probe (echo, motors on request) used by tests instead of the firmware. |
| `app/main.cpp` | The real-time process. |

CMake: `sim/CMakeLists.txt` builds `romi_sim_lib` (everything but `main`) and
`romi_sim`. Run `scripts/test-all.sh cpp`, then `build/cpp/sim/romi_sim`.

## Two ways to run

**Stepped** (unit tests, virtual time, deterministic):

```cpp
romi_sim::SimRobot robot;          // SimConfig: plant parameters, seed, EEPROM file
robot.start();                     // builds romi_fw::Firmware(robot) and begin()s it
robot.host_write(romi_fw::Port::Usb, bytes, n);   // the host side of the link
robot.run_for(0.5);                // 500 virtual ms, 1 ms per firmware iteration
size_t got = robot.host_read(romi_fw::Port::Usb, buf, sizeof buf);
robot.truth();                     // ground-truth pose and wheel speeds
```

`set_program(&p)` replaces the firmware by a test `Program` (a class with
`begin(Hal&)` and `step(Hal&)`). Faults are methods on the same object
(`link(port).corrupt[0] = 0.1`, `plant().set_stall(true, false)`,
`set_imu_fail(true)`, `set_loop_delay_us(...)`, `loop_hang_us(...)`, ...).
Each `tick(dt)` advances the plant by `dt`, then runs one firmware iteration, so
`micros()` is exactly the sum of the ticks.

**Real time** (`romi_sim`): the same object advanced by the wall clock at about
1 kHz, ptys for the ports, TCP for control. Python drives it through
`python/romi_simtools` (`SimProcess`, pytest fixtures `romi_sim`,
`romi_sim_bench`, `romi_sim_factory`).

## Model notes

- Body axes and signs follow `romi_fw/hal.h`: x forward, y left, yaw
  counter-clockwise; gyro z is positive in a left turn. Pitch is nose-up
  positive, roll is left-side-up positive; at rest the accelerometer reads
  +1 g on z.
- Wheel speed: `target = (|duty| - dead_band) / (1000 - dead_band) * max_speed
  * gain * battery/nominal`, followed by a first-order lag. Defaults are Romi-ish
  (70 mm wheels, 141 mm track, 1440 counts per wheel revolution) and are
  starting points only: motor constants need the bench (spec 15.4).
- A pushed velocity decays with a 150 ms time constant (friction); the encoders
  never see it. A slipping wheel counts encoder ticks for its full motion but the
  robot gains only `factor` of it.
- Noise comes from a private xorshift generator, so a given `--seed` gives the
  same numbers on macOS and Linux.

## ptys and containers

- Ports are pseudo-terminals created with `posix_openpt`. `--usb-pty` and
  `--uart-pty` are **symlinks** to the slave device (`/dev/pts/N` on Linux,
  `/dev/ttysNNN` on macOS); an existing file at that path is replaced. They are
  put in raw mode; the host's baud and termios settings are accepted and ignored.
- ptys are kernel objects of the machine that runs `romi_sim`. The symlink
  and the `/dev/pts` device it points to must be visible to whoever opens it:
  - Everything in one container (or all on the host): any path works.
  - `romi_sim` in one container and a client in another: they would need to share
    the pty device nodes, not just the symlink on a volume. Share the
    `/dev/pts` namespace (`--device`/`--pid`/the same container) or, preferably,
    run the simulator and its clients in the same container; the compose
    layout of ticket 017 decides this. A symlink on a shared volume alone
    **dangles** in the other container.
  - On macOS the native process works for host tests (`romi_simtools`), but a
    container cannot see host ptys, and host serial tools cannot see a
    container's.
- Inside a container use `--control-host 0.0.0.0` (and publish the port or use the
  compose network); the default `127.0.0.1` is only reachable from that
  container. `--control-port 0` picks a free port, reported in the `READY` line.
- A port nobody has open never blocks the process: the master is non-blocking
  and bytes the host does not take are dropped, as on the real USB/UART.
  (Linux may keep bytes that were written while a client was attached and not
  yet read, for the next client that opens the port; read and discard after
  opening if that matters.)
- The EEPROM file (default `/tmp/romi_eeprom.bin`, 1024 bytes) must be on a
  writable path; put it on a volume if it should survive container restarts.
- The repository is bind-mounted into the ROS container, so the host and
  Linux builds use separate CMake directories: `build/cpp` (host) and
  `build/linux` (container). `romi_simtools` picks the executable for its own OS.

Linux check from the host:

```sh
docker run --rm -v "$PWD":/work -w /work -e PYTHONPATH=/work/python/romi_simtools/src \
  romi-ros-kilted bash -c 'cmake -S . -B build/linux && cmake --build build/linux -j4 \
  && ctest --test-dir build/linux && python3 -m pytest python/romi_simtools -p no:cacheprovider'
```

## Test hooks (additive to the control protocol)

`romi_sim --program bench` replaces the firmware by a Hal probe: it echoes every
byte back on the port it came from, drives the motors from the `motors` command
and reports what the Hal returned in the `state` reply (`bench` object). This
is how every fault is observed over the real pty/TCP path before the firmware
exists, and it stays useful afterwards. See the control-protocol doc.
