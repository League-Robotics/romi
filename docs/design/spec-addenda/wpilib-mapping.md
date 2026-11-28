# Addendum: WPILib bridge mapping and the RobotPy container proof

Sprint 001, ticket 013. Settles the two OPEN questions of specification 3.8
and replaces its UNVERIFIED note. Ticket 017 folds this into the specification.

## 1. Task 1 proof: RobotPy runs on arm64 Ubuntu 24.04

Proven by `scripts/test-all.sh wpilib` (`scripts/tests.d/55-wpilib.sh`) using the
image `docker/robotpy`. Everything below was observed, not assumed.

Working versions (from `build/wpilib-proof/versions.txt` of the passing run):

| Item | Version |
|---|---|
| OS / arch | Ubuntu 24.04.5 LTS, aarch64 (docker on Apple Silicon; same OS and CPU architecture as the Pi) |
| Python | 3.12.3 (system python3, in a venv) |
| `robotpy` (meta package) | 2026.2.2 |
| `wpilib`, `robotpy-hal`, `robotpy-wpimath`, `robotpy-wpiutil`, `robotpy-wpinet`, `pyntcore`, `robotpy-native-*` | 2026.2.2 |
| `robotpy-halsim-ws` (the HALSim WebSocket extension) | 2026.2.2 |
| `robotpy-romi` (RomiGyro, OnBoardIO, RomiMotor) | 2026.2.2 |
| `robotpy-cli` / `pyfrc` / `robotpy-halsim-gui` | 2026.0.1 / 2026.0.3 / 2026.2.2 (pulled in by `robotpy`) |
| `websockets` (only for the recorder tool) | 17.4 |
| apt: `libatomic1` | required, see below |

Findings that cost time and are not in the RobotPy docs we looked at:

1. **`libatomic1` is required.** On a bare `ubuntu:24.04`, `import wpilib` fails
   with `OSError: libatomic.so.1: cannot open shared object file`. Install it
   with apt (`docker/robotpy/Dockerfile` does).
2. Wheels exist for aarch64 (manylinux); no compiler is needed. `pip install
   robotpy robotpy-halsim-ws` in a venv is enough.
3. **Run command** (2026 CLI; `wpilib.run()` and `python robot.py sim` no longer
   work): `robotpy sim --nogui --ws-client` in the directory of `robot.py`,
   which must define a class named `MyRobot`. `robotpy sim` without
   `--ws-client` would load the GUI extension instead. `robotpy run-romi` also
   exists (client to 10.0.0.2:3300, the upstream Romi address).
4. The extension is configured by environment variables: `HALSIMWS_HOST`
   (default 127.0.0.1), `HALSIMWS_PORT` (3300), `HALSIMWS_URI` (`/wpilibws`).
5. **`HALSIMWS_HOST` must be an IP address.** With a host name (`bridge`, which
   resolved fine in the same container) the client printed `Connection Attempt
   N` forever. For a program on another host (UC-013) use the bridge's IP.
6. The client reconnects by itself (`Connection Attempt N`) if the bridge is not
   up yet; start order does not matter.
7. Importing the program and starting the HAL takes about 2 s on the test
   machine; the first frames arrive immediately after connecting.

### HALSim WebSocket frames, as recorded

One JSON object per text frame: `{"type": T, "device": D, "data": {...}}`.
Keys starting with `<` are sent by the robot program, `>` are sent to it,
`<>` go both ways. A real recording (RobotPy 2026.2.2 running
`examples/wpilib_sample/robot.py`) is in
`ros/romi_wpilib_bridge/test/pure/data/recorded_robotpy_2026.2.2.jsonl` and
drives the pure tests. Observed:

* On connect the program dumps the state of **every** channel (AI, AO,
  AddressableLED, CTREPCM, DIO 0-25, Encoder 0-7, PWM 0-19, Relay, Solenoid,
  dPWM, RoboRIO, Accel, ...) with `<init: false`. Only channels with
  `<init: true` are in use; the bridge ignores the rest (and ignores unknown
  types).
* Motor: `{"type":"PWM","device":"0","data":{"<init":true}}`, then
  `{"<speed": 0.5}` (also `<position`, `<raw`, `<period_scale`, `<zero_latch`).
* DIO: `<init`, `<input` (false = output), `<>value`. A `DigitalOutput` is
  `<input: false`; its value defaults to true.
* Encoder: `{"device":"0","data":{"<init":true,"<channel_a":4,"<channel_b":5}}`,
  `<reverse_direction`, `<samples_to_avg`; the bridge answers with `>count` and
  `>period` (period is `1.7976931348623157e+308` when not moving).
  `Encoder.reset()` produced **no frame** from the program in sim, so the
  bridge cannot see a reset: counts reported to the program are relative to the
  moment the program registered the encoder, and a program that wants a
  zero point must keep its own offset.
* Gyro (`robotpy-romi` `RomiGyro`): `type "Gyro"`, `device "RomiGyro"`, answered
  with `>rate_x/y/z` and `>angle_x/y/z` (degrees, deg/s).
* Accelerometer (`wpilib.BuiltInAccelerometer`): `type "Accel"`, `device
  "BuiltInAccel"`, `<range`, answered with `>x`, `>y`, `>z` (g).
* Driver station, sent by the bridge: `type "DriverStation"`, `device ""`, keys
  `>enabled`, `>autonomous`, `>test`, `>estop`, `>fms`, `>ds`, `>new_data`
  (`>new_data: true` is required for the program to see the change).
* Joystick, sent by the bridge: `type "Joystick"`, `device "0"`, `>axes`
  (floats), `>buttons` (bools), `>povs`. Reading a missing axis with
  `Joystick.getRawAxis` raises in the program, so the sample checks
  `getAxisCount()` first.

## 2. Decisions

**Motor output to wheel speed.** A PWM output in -1..1 (clamped) becomes a
fraction of the parameter `max_wheel_speed` (m/s, default 0.5, still an
unmeasured placeholder): `wheel_cmd.left/right = output * max_wheel_speed`.
Open loop in the program's eyes, closed loop on the 32U4 (`wheels_v`).

**Right motor polarity.** Standard WPILib Romi programs call
`setInverted(True)` on the right motor, because the upstream firmware writes
the output raw to the right motor. To run unchanged programs, the bridge
negates PWM 1 by default (`right_motor_inverted: true`) so that a program
driving both outputs "forward" through `DifferentialDrive` moves the robot
forward. Encoder counts are not negated (forward is positive on both).

**Resend.** A motor output holds until changed; a jog expires. While the
program is **enabled** the bridge resends the current mapped speeds as
`WheelCommand` at `resend_hz` (default 20 Hz, period 50 ms) with
`expiry_ms = expiry_factor * period` (default 3 x, so 150 ms). If the bridge
dies, the 32U4 stops by itself within 150 ms.

**Enabled.** The bridge is the driver station. It reports `>enabled: true` only
while all of: a program is connected, the claim is held, `romi_base` reports
link `CONNECTED`, no estop, and the operator has not disabled it (service
`/romi_wpilib_bridge/enable`, `std_srvs/SetBool`; parameter `auto_enable`).
Mode is teleop unless parameters `autonomous` or `test` are set.

**Stop.** A single `/romi/stop` call and a zero `WheelCommand` are sent when
enabled turns false for any reason, when the program disconnects (clean close
or process kill: TCP closes), and when the program goes silent. Silence is
detected with WebSocket ping/pong (aiohttp heartbeat, parameter `heartbeat_s`,
default 1 s) because HALSim programs only send frames on change, so message
silence is not a fault. Motor outputs are cleared on disable: a program must
write its motors again after a re-enable. `/romi/stop` is only called while the
bridge holds the claim (it must not stop another driver).

**Claim.** On program connect the bridge calls `claim` (owner `wpilib`, lease
`claim_lease_s`, default 3 s), renews at a third of the lease, and calls
`release` on disconnect. A refusal reports the program disabled and is retried
every second until the other driver lets go. A renewal failure disables the
program the same way.

**Single program.** A second concurrent WebSocket connection is refused (HTTP
409).

**Listen address.** Parameters `host` (default `0.0.0.0`) and `port` (3300),
path `/wpilibws`; the program may run on another host (UC-013, proven with a
second container). The claim protocol, not the listen address, is the safety
mechanism; use `host:=127.0.0.1` to restrict to the Pi.

**Sensor mapping details (from upstream, see table).** Gyro: rates in deg/s,
Y and Z negated, angle integrated by the bridge from the rate (starts at 0 for
each program; `RomiGyro.reset()` is a program-side offset). Accelerometer: X
negated, in g. Encoder channel pairs 4/5 and 5/4 are the left wheel, 6/7 and
7/6 the right; a swapped pair or `setReverseDirection` negates the count (the
upstream reverses only the 5/4 pair; reversing 7/6 as well looks like what the
program intends). Other pin pairs are ignored. Encoder period is computed from
count deltas; it is reported as max-float after 0.25 s without movement.

## 3. HALSim channels used

Upstream source files are relative to `reference/wpilib-ws-robot-romi/`
(ticket 009, upstream commit 8948c99). Ideas only; no upstream code is copied.

| HALSim channel | Direction | Romi side | Upstream source |
|---|---|---|---|
| `PWM` 0 (left), 1 (right): `<speed` | program to bridge | `/romi/wheel_cmd` (`left`, `right`) | `src/robot/romi-robot.ts` `setPWMValue`, `ROMI_ONBOARD_PWM` |
| `Encoder` 0..7 on DIO 4/5 (left), 6/7 (right): `<channel_a/b`, `>count`, `>period` | both | `/romi/encoders` `left_count`, `right_count` | `romi-robot.ts` `registerEncoder`, `getEncoderCount`, `getEncoderPeriod`, `_bulkEncoderRead` |
| `Gyro` `RomiGyro`: `>rate_*`, `>angle_*` | to program | `/romi/imu` `angular_velocity` | `src/robot/romi-gyro.ts`; LSM6 driver `src/robot/devices/core/lsm6/lsm6.ts` |
| `Accel` `BuiltInAccel`: `>x/y/z` | to program | `/romi/imu` `linear_acceleration` | `src/robot/romi-accelerometer.ts` |
| `DIO` 0 (button A), 1 (B), 2 (C) as inputs: `<>value` | to program | `/romi/buttons` `[A, B, C]` | `romi-robot.ts` `ROMI_ONBOARD_DIO`, `setDIOChannelMode` comments |
| `DIO` 3 (yellow), 2 (red), 1 (green) as outputs: `<input: false`, `<>value` | program to bridge | `/romi/leds` (bits 0 yellow, 1 red, 2 green) | `romi-robot.ts` `setDIOValue`; `firmware/src/main.cpp` LED handling |
| `DriverStation`: `>enabled`, `>autonomous`, `>test`, `>estop`, `>ds`, `>fms`, `>new_data` | to program | claim and `/romi/status` (link, estop) | `romi-robot.ts` `_dsEnabled` handling; frame format from the RobotPy recording |
| `Joystick` 0: `>axes`, `>buttons`, `>povs` | to program | `/romi/joy` (`sensor_msgs/Joy`) | not in upstream (UC-017); frame format from the recording |

Not mapped in this ticket: analog inputs and outputs, servo and external IO
pins, `Relay`, `Solenoid`, `AddressableLED` (the program's startup dump of
them is ignored), battery and RoboRIO power fields, `Encoder` reset.

## 4. Bridge parameters

`host` 0.0.0.0, `port` 3300, `uri` /wpilibws, `max_wheel_speed` 0.5,
`resend_hz` 20, `expiry_factor` 3, `right_motor_inverted` true, `claim_lease_s`
3, `owner` wpilib, `heartbeat_s` 1, `auto_enable` true, `autonomous` false,
`test` false.
