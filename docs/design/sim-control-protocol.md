# Simulated robot: command line and control protocol

CONTRACT (sprint 001, ticket 001). Implemented by ticket 005 (`sim/`,
`python/romi_simtools`) and consumed by tickets 008 (`tools/synthcam`), 011,
015, 016 and 017. Additive clarifications by ticket 005 are allowed; anything
else goes through a ticket exception. Spec 15.2 describes what is modelled.

`romi_sim` is the real-time process: it links the same firmware core
(`romi_fw::Firmware`) with a simulated `romi_fw::Hal`, advances the plant in
real time and exposes the two serial ports as pseudo-terminals. (The stepped,
virtual-time mode is a C++ API, `SimRobot`, used by unit tests; it is not
described here.)

## Command line

```
romi_sim [--usb-pty PATH] [--uart-pty PATH] [--control-port N]
         [--control-host ADDR] [--eeprom FILE] [--seed N]
         [--no-usb] [--no-uart] [--truth-rate HZ] [--no-ready-line]
         [--program firmware|bench]
```

| Option | Default | Meaning |
|---|---|---|
| `--usb-pty PATH` | `/tmp/romi_usb` | Path at which the USB serial port appears: a symlink to the pty slave device. |
| `--uart-pty PATH` | `/tmp/romi_uart` | Same for the UART. |
| `--control-host ADDR` | `127.0.0.1` | Control channel bind address (`0.0.0.0` inside containers that need it). |
| `--control-port N` | `7777` | TCP port of the control channel. `0` = pick a free port (reported in the ready line). |
| `--eeprom FILE` | `/tmp/romi_eeprom.bin` | File backing the 1024-byte EEPROM; created filled with 0xFF; written on every EEPROM write. |
| `--seed N` | 1 | Seed for noise and fault randomness (runs are repeatable). |
| `--no-usb`, `--no-uart` | | Do not create that port (the robot then answers on the other only). |
| `--truth-rate HZ` | 50 | Default rate of the truth feed once subscribed. |
| `--program NAME` | `firmware` | (ticket 005 clarification) `firmware` runs the firmware core; `bench` runs a Hal probe for tests: it echoes each byte back on the port it came from and drives the motors from the `motors` command. |

Behaviour:

- The ports are created before the ready line. If a path exists it is replaced.
  Both are standard ptys, opened by the host side exactly like a real serial
  device (baud settings are accepted and ignored).
- **Ready line**: one line on stdout, flushed, after ports and control channel
  are up: `READY usb=<path> uart=<path> control=<host>:<port>` (a disabled port
  prints `-`). Other log output goes to stderr.
- A port with no host-side listener never blocks the process: bytes written by
  the firmware are dropped when the pty buffer is full.
- `SIGTERM`/`SIGINT` or a `shutdown` command exits cleanly, flushing the EEPROM.
- Exit codes: 0 normal, 2 bad arguments, 3 could not create a port or bind the
  control channel.

Running in Docker: ptys are Linux kernel objects, so the real-time process runs
in a Linux container. Put the pty paths on a volume shared with the containers
that open them (for example `--usb-pty /sim/usb`), and use `--control-host
0.0.0.0` with the port published or on the compose network. On macOS hosts the
process also runs natively (for `romi_simtools` tests), but host serial tools
cannot reach a container's ptys.

## Control channel

TCP, UTF-8, **one JSON object per line** in both directions (`\n` terminated).
Any number of clients may connect.

### Client to simulator

Every request has `cmd` and an optional `id` (any JSON value, echoed back).

```json
{"id": 1, "cmd": "corrupt", "port": "usb", "dir": "rx", "rate": 0.01}
```

The simulator answers each request with exactly one reply line:

```json
{"id": 1, "ok": true}
{"id": 1, "ok": false, "error": "unknown command 'foo'"}
```

`state` also returns data: `{"id": 2, "ok": true, "state": {truth object}}`.

| `cmd` | Parameters | Effect |
|---|---|---|
| `subscribe` | `truth` (bool), optional `rate_hz` | Turn the truth feed on or off for THIS connection. |
| `state` | | Reply with one truth object. |
| `reset` | optional `eeprom` (bool, default false: keep) | Reset plant (pose 0,0,0, wheels at rest, battery full) and restart the firmware, as a power cycle. `eeprom: true` also erases the EEPROM file. |
| `shutdown` | | Reply, then exit. |
| `corrupt` | `port` (`usb`/`uart`/`both`), `dir` (`rx` host-to-robot, `tx` robot-to-host, `both`), `rate` (0..1, probability per byte; 0 = off) | Flip random bits in bytes crossing the link. |
| `drop` | `port`, `dir`, `rate` | Drop bytes crossing the link with the given probability. |
| `link_close` | `port` | Close the pty master: the host side sees hangup or I/O errors. Bytes in flight are lost. |
| `link_open` | `port` | Re-create the pty at the same path. |
| `stall` | `wheel` (`left`/`right`/`both`), `on` (bool) | The wheel is physically blocked: it does not turn whatever the motor output (encoder does not count). |
| `slip` | `wheel`, `factor` (0..1; 1 = no slip) | The wheel spins and the encoder counts, but the robot only gains `factor` of that wheel's motion. Produces odometry/gyro disagreement (skid). |
| `push` | `vx`, `vy`, `omega` (m/s, m/s, rad/s, body frame, default 0), optional `duration_ms` (default 30) | Change the body velocity by an impulse the wheels did not cause, with a matching acceleration pulse on the accelerometer and gyro. Encoders do not see it. |
| `battery` | `mv` | Set the battery voltage the robot sees (scales motor output; reported in TLM_SLOW). |
| `buttons` | `mask` (bit 0 A, 1 B, 2 C) | Set which buttons are pressed. |
| `imu_fail` | `on` (bool) | `Hal::read_imu` returns false while on. |
| `loop_delay` | `ms` (float; 0 = off) | Insert this much extra delay into every firmware iteration (loop overrun). |
| `loop_hang` | `ms` | Stop calling the firmware once, for this long. |
| `faults_clear` | | Switch every fault off. |

Unknown `port`, `wheel` or parameter values reply `ok: false`.

Clarifications (ticket 005):

- `state` returns the truth fields plus `battery_mv`, `buttons`, `leds`,
  `duty_l`, `duty_r` (the last motor command), `steps` (firmware iterations
  since start/reset), `imu_fail` and `loop_delay_ms`. With `--program bench` it
  also has a `bench` object: what the Hal returned on the last iteration
  (`enc_l`, `enc_r`, `imu_ok`, `gyro`, `accel`, `battery_mv`, `buttons`).
- `{"cmd": "motors", "left": N, "right": N}` (duty, bench program only; an error
  otherwise) sets the motor duty the bench program applies.
- `loop_hang` stops calling the firmware, but time and the plant keep running
  (the motors keep their last duty) and the truth feed continues.
- `reset` also clears `steps` and the clock (`t` restarts at 0); active faults
  stay until `faults_clear`.
- `link_close` also discards bytes queued in both directions; `faults_clear`
  re-opens a closed link (with a `link` event).
- A request that is not valid JSON gets `{"ok": false, "error": "bad JSON: ..."}`.

### Simulator to client: events

Event lines have an `event` field and no `id`. Clients ignore events they do
not use.

**Truth feed** (after `subscribe`):

```json
{"event": "truth", "t": 12.345, "x": 0.502, "y": -0.003, "yaw": 0.0121, "vl": 0.200, "vr": 0.198}
```

| Field | Unit | Meaning |
|---|---|---|
| `t` | s | Simulated time since start/reset (real time in this mode). |
| `x`, `y` | m | Ground-truth position in the world frame; origin = start pose, x forward at start, y left. |
| `yaw` | rad | Ground-truth heading, counter-clockwise positive, not wrapped. |
| `vl`, `vr` | m/s | True wheel surface speeds (forward positive). |

The truth pose is the plant's true pose, not the firmware's estimate: it
moves when the robot is pushed or a wheel slips, which odometry does not see.

**Other events**: `{"event": "link", "port": "usb", "state": "closed"|"open"}`
when a link is closed or re-opened by a fault command.
