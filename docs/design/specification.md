# Romi robot software: specification

Status: initial, 2026-11-27. Assembled from the stakeholder design
conversation of that date. Items are tagged where they are not settled:

- **UNVERIFIED**: an assumption that must be proven on the bench.
- **OPEN**: the stakeholder has not decided.
- **PROPOSED**: suggested by the team-lead, not yet confirmed.
- **PROVISIONAL**: a working value or name expected to change.

Summary: [overview.md](overview.md). Use cases: [usecases.md](usecases.md).

## 1. Goals

1. Programs that drive the robot run on the robot.
2. The robot can also be driven by an external program over an HTTP or
   WebSocket interface.
3. The robot has a web interface with a viewer for cameras. It may also have
   a driving interface with on-screen direction buttons, and may read
   joysticks so the robot can be driven with a joystick.
4. The Raspberry Pi programming interface is WPILib in Python.
5. An external program can send motion messages to `romi_base` and drive the
   robot "just as you would normally do with ROS", and a ROS node on the Pi
   can issue the same commands to run an autonomous program.

## 2. Hardware and starting point

- Pololu Romi chassis, Romi 32U4 Control Board (ATmega32U4, 16 MHz, about
  28 KB usable flash, 2.5 KB RAM), Raspberry Pi 4.
- On the control board: two motor drivers, a quadrature encoder per wheel,
  buttons A/B/C, three LEDs, a buzzer, battery voltage sensing, and an
  LSM6DS33 gyro/accelerometer.
- Today the Pi runs Ubuntu 24.04 arm64 with ROS 2 Kilted and the `romi_base`
  node (see the repository README). `romi_base` talks to the `romi_ros_fw`
  firmware through an I2C shared buffer, commands the motors open loop, and
  publishes odometry, battery and buttons.

### 2.1 The I2C bus

- The 32U4's pins 2 (SDA) and 3 (SCL), the Pi's I2C bus 1 and the IMU share
  one bus. The 32U4 is at 5 V; the IMU and the Pi sit on the 3.3 V side,
  joined through on-board level shifters.
- With Pololu's Pi-slave library the Pi is the bus master, and the 32U4
  cannot read the IMU. Pololu staff confirm this and offer no workaround
  (<https://forum.pololu.com/t/pololurpislave-lsm6/16116>; board guide
  sections <https://www.pololu.com/docs/0J69/3.4>, `/3.7`, `/3.8`).
- The IMU can be detached by cutting the jumpers "IMU SDA Jmp" and "IMU SCL
  Jmp". This design does not need that.
- IMU address: 0x6B per the upstream WPILib code. **UNVERIFIED** against the
  datasheet.

## 3. Architecture decisions

### 3.1 ROS 2 and WPILib both run

WPILib is the programming interface for robot code; ROS 2 is the
communication layer to other machines. There is no choice to make between
them.

### 3.2 `romi_base` is the single coordination point

`romi_base` is the only process that talks to the 32U4. The WPILib program,
the web gateway, external programs and autonomous ROS nodes are its clients.

### 3.3 The 32U4 is the I2C master and reads the IMU

The firmware uses I2C as master and reads the gyro inside its control loop.
The Pi stays wired to the bus through the 40-pin header, but no software on
it opens bus 1; the SD-card image must not probe or use it.

**UNVERIFIED**: the 32U4 reads the IMU reliably while the Pi is attached and
silent. This is an early bench task.

The sketch reads the IMU through a small hand-written polled TWI master, not
the Arduino `Wire` library (dropping `Wire` saved about 2 KB of flash and
216 bytes of RAM, which the firmware needed to fit; 15.4). Every wait in it
is bounded at about 2 ms, so a dead bus sets the IMU-fault flag and the yaw
loop falls back to the encoders; it cannot stall the control loop. The TWI
master is **UNVERIFIED** on hardware, like the rest of this item.

Consequence: any other sensor on that bus is read by the 32U4 and forwarded,
since the Pi is no longer master there.

### 3.4 The control link is serial, USB or UART

- **USB serial**: a cable from a Pi USB port to the 32U4's micro-USB port.
  This is the cable used for flashing; it becomes a permanent part of the
  robot. No hardware change.
- **UART**: 32U4 pins 0 (receive) and 1 (transmit) to the Pi's UART through
  the board's spare level shifters LS1 to LS3. Not wired by default; needs
  jumper wires. The level shifters are required because the 32U4 is at 5 V
  and the Pi's pins are 3.3 V. The Pi's UART must be enabled in its boot
  configuration. Where the pads are physically accessible has not been
  checked.
- UART speed is fixed at **250,000 baud**, which the 16 MHz clock produces
  exactly.
- `romi_base` has a link setting: `usb`, `uart` or `auto` (default).

USB details the implementation must handle:

- The firmware must not block when nothing on the Pi has the USB port open.
- The Pi must never open the port at 1,200 baud, which drops the 32U4 into
  its bootloader.
- The flash script must stop `romi_base` first, because it holds the port.

### 3.5 Link discovery

Discovery uses the radio-robot-lib device announcement
(`protocol.md` section 2.4).

- At start-up the 32U4 writes the announcement line on **both** serial ports:
  `DEVICE:<role>:<common_name>:<device_name>:<serial>`.
- The role is `ROMI`, for example `DEVICE:ROMI:robot:<name>:<serial>`. This
  role is new; the library's examples use `NEZHA2` and `RADIOBRIDGE`. The
  library itself lists emitting this banner format as an open task.
- The 32U4 answers `HELLO` with the same line, on the port `HELLO` arrived
  on. The Pi boots more slowly than the 32U4 and will usually miss the
  start-up announcement, so it asks.
- The port that sent the latest `HELLO` is the active link: commands are
  accepted from it and telemetry is sent to it. `HELLO` already resets the
  command sequence, so changing links is a clean restart.
- In `auto`, `romi_base` sends `HELLO` on each candidate port and uses the
  one that answers with a `DEVICE:` line, preferring USB if both answer. It
  logs the chosen link and the announced name.
- The device name and a made-up random UID are stored in the 32U4's EEPROM,
  written once per robot by a provisioning command (`SET_IDENTITY`). The
  tool is `romi-provision` (`python/romi_link`), a command-line program that
  opens the serial port itself, so `romi_base` must be stopped while it runs
  (only one process can talk to the 32U4). It sends `SET_IDENTITY`, then
  re-reads the `DEVICE:` line on a fresh connection and fails unless the
  stored name and UID match. Proven in simulation across a power cycle of the
  simulated 32U4 on the same EEPROM file. (Settled in sprint 001.)

### 3.6 Wire protocol

The link carries **binary frames**: COBS framing with a CRC-16 on each
frame. This replaces the earlier plan to use radio-robot-lib's ASCII line
protocol; reusing that library's protocol handler is not a goal. The motion
concepts and vocabulary still come from the radio-robot-lib wiki.

- **Framing.** Each frame is COBS-encoded and ends in a zero byte. The
  payload is a frame type, a sequence number, the fields, and a CRC-16.
  A frame whose CRC fails is dropped.
- **Discovery stays text.** `HELLO` and the `DEVICE:` announcement of 3.5
  remain ASCII lines. Text never contains a zero byte and COBS frames end
  in one, so the two cannot be confused on the same port.
- **Reliability.** Every command frame carries a sequence number. Every
  telemetry frame carries the last sequence number the 32U4 accepted. Move
  segments are resent until acknowledged and are executed once, in order.
  Jogs are a stream and are never resent.
- **Tooling.** The stream is not readable in a terminal, so the project
  needs a small decoder for logging and debugging.

The firmware (I2C master, two serial ports, control loops, IMU fusion, pose
estimate, segment queue, frame codec and EEPROM identity) fits the 32U4,
checked by compiling the sketch for it (numbers in 15.4). Reaching that
needed a fixed-point motion engine and the size trims listed in 15.4.

### 3.7 What runs where

On the 32U4:

- closed-loop wheel speed on the encoders;
- yaw closed with the gyro fused with the encoders;
- segment execution, interpolating at its own loop rate;
- a small segment queue;
- expiry and timeout behaviour;
- gyro bias calibration at start-up;
- distance and heading references, integrated from the commanded profile, so
  that moves land on their commanded distance and not merely follow a
  velocity.

On the Pi, in `romi_base`:

- the planner, which decomposes trapezoidal velocity profiles into segments;
- limit checking before anything is sent;
- twist-to-wheel conversion;
- odometry;
- the motion API of section 4, exposed to ROS clients.

At connect, the Pi sends the acceleration limits and the track width to the
32U4, so there is one set of numbers and both sides compute from it. The
32U4 needs the limits for jogs and for computing segment timing, and the
track width to relate the gyro to the wheel difference.

Jerk limiting is a later addition. Because the 32U4 computes each segment's
profile itself, it can be added inside the firmware without changing the
wire format.

### 3.8 WPILib

A Python WPILib (RobotPy) program runs on the Pi in simulation mode and
speaks the HALSim WebSocket protocol. A bridge node (`romi_wpilib_bridge`)
hosts the WebSocket server and translates to `romi_base`'s ROS interface.
Because the link is a WebSocket, the same robot program can also run on a
laptop.

WPILib commands each motor directly and reads raw encoder counts, so
`romi_base` needs wheel-level interfaces as well as body-level ones
(`/romi/wheel_cmd`, `/romi/encoders`).

**RobotPy runs on arm64 Ubuntu 24.04 (proven in a container; the Pi itself
still needs one run, 15.4).** Working versions: Ubuntu 24.04.5, aarch64,
Python 3.12.3; `robotpy`, `wpilib`, `robotpy-halsim-ws` and `robotpy-romi`
all 2026.2.2 (`docker/robotpy`). Findings that are not in the RobotPy
documentation:

1. `libatomic1` must be installed (apt); without it `import wpilib` fails with
   `libatomic.so.1: cannot open shared object file`.
2. aarch64 wheels exist; no compiler is needed.
3. The run command is `robotpy sim --nogui --ws-client` in the directory of
   `robot.py` (the class must be called `MyRobot`). Without `--ws-client` it
   loads the GUI extension. `wpilib.run()` and `python robot.py sim` no
   longer work.
4. The extension is configured by the environment variables `HALSIMWS_HOST`,
   `HALSIMWS_PORT` (3300) and `HALSIMWS_URI` (`/wpilibws`).
5. **`HALSIMWS_HOST` must be an IP address.** A host name (even one that
   resolves in the same container) makes the client print `Connection Attempt
   N` forever.
6. The client reconnects by itself, so start order does not matter.
7. Importing the program and starting the HAL takes about 2 s.

**HALSim frames.** One JSON object per text frame, `{"type", "device",
"data"}`; keys starting with `<` are sent by the program, `>` to it, `<>` both
ways. On connect the program dumps the state of every channel with `<init:
false`; only channels with `<init: true` are in use and the bridge ignores the
rest. `Encoder.reset()` sends no frame in simulation, so counts reported to
the program are relative to the moment it registered the encoder; a program
that wants a zero point keeps its own offset. Reading a missing joystick axis
raises in the program, so a program checks `getAxisCount()` first. The
bridge sends driver-station state as `DriverStation` frames with `>new_data:
true`, which the program needs to see a change.

**Decisions.**

- **Motor output to wheel speed.** A PWM output in -1..1 (clamped) becomes a
  fraction of the parameter `max_wheel_speed` (m/s, default 0.5, an
  unmeasured placeholder): `wheel_cmd = output * max_wheel_speed`. Open loop
  in the program's eyes, closed loop on the 32U4.
- **Right motor polarity.** Standard Romi programs call `setInverted(True)` on
  the right motor because the upstream firmware writes the output raw. To run
  them unchanged the bridge negates PWM 1 by default (`right_motor_inverted`).
  Encoder counts are not negated.
- **Resend.** A motor output holds until changed; a jog expires. While the
  program is enabled the bridge resends the mapped speeds as `WheelCommand` at
  `resend_hz` (20 Hz) with `expiry_ms` three periods (150 ms), so if the bridge
  dies the 32U4 stops by itself within 150 ms.
- **Enabled.** The bridge is the driver station. It reports `>enabled: true`
  only while a program is connected, the claim is held, `romi_base` reports
  the link connected, there is no estop and the operator has not disabled it
  (service `/romi_wpilib_bridge/enable`, `std_srvs/SetBool`; parameter
  `auto_enable`). The mode is teleop unless the parameters `autonomous` or
  `test` are set.
- **Stop.** A `/romi/stop` call and a zero `WheelCommand` are sent when enabled
  turns false for any reason, when the program disconnects (clean close or
  process kill) and when it goes silent. Silence is detected with WebSocket
  ping/pong (parameter `heartbeat_s`, default 1 s; a pong more than half that
  late drops the program), because HALSim programs only send frames on change.
  The 1 s default is tight on a loaded machine; the simulation compose file
  uses 3 s. Motor outputs are cleared on disable: a program must write its
  motors again after a re-enable. `/romi/stop` is only called while the bridge
  holds the claim.
- **Claim.** On program connect the bridge claims the robot (owner `wpilib`,
  lease 3 s), renews at a third of the lease and releases on disconnect. A
  refusal reports the program disabled and is retried every second. A
  renewal failure disables the program the same way.
- **Single program.** A second concurrent connection is refused (HTTP 409).
- **Listen address.** Parameters `host` (default `0.0.0.0`) and `port` (3300),
  path `/wpilibws`; use `host:=127.0.0.1` to restrict to the Pi. The claim
  protocol, not the listen address, is the safety mechanism.
- **Sensors.** Gyro rates in deg/s with Y and Z negated, angle integrated by
  the bridge from the rate (zero for each program); accelerometer X negated,
  in g. Encoder channel pairs 4/5 and 5/4 are the left wheel, 6/7 and 7/6 the
  right; a swapped pair or `setReverseDirection` negates the count. The
  encoder period is computed from count deltas and reported as max-float
  after 0.25 s without movement.

| HALSim channel | Direction | Romi side |
|---|---|---|
| `PWM` 0 (left), 1 (right): `<speed` | program to bridge | `/romi/wheel_cmd` |
| `Encoder` on DIO 4/5 (left), 6/7 (right): `>count`, `>period` | both | `/romi/encoders` |
| `Gyro` `RomiGyro`: `>rate_*`, `>angle_*` | to program | `/romi/imu` angular velocity |
| `Accel` `BuiltInAccel`: `>x`, `>y`, `>z` | to program | `/romi/imu` linear acceleration |
| `DIO` 0, 1, 2 as inputs (buttons A, B, C) | to program | `/romi/buttons` |
| `DIO` 3 (yellow), 2 (red), 1 (green) as outputs | program to bridge | `/romi/leds` |
| `DriverStation`: `>enabled`, `>autonomous`, `>test`, `>estop`, `>ds`, `>fms`, `>new_data` | to program | claim and `/romi/status` |
| `Joystick` 0: `>axes`, `>buttons`, `>povs` | to program | `/romi/joy` |

Not mapped: analog inputs and outputs, servo and external IO pins, `Relay`,
`Solenoid`, `AddressableLED`, battery and RoboRIO power fields, `Encoder`
reset. The upstream sources of each channel are in
`reference/wpilib-ws-robot-romi/` (3.9); only ideas were taken from them.

Bridge parameters: `host` 0.0.0.0, `port` 3300, `uri` /wpilibws,
`max_wheel_speed` 0.5, `resend_hz` 20, `expiry_factor` 3,
`right_motor_inverted` true, `claim_lease_s` 3, `owner` wpilib,
`heartbeat_s` 1, `auto_enable` true, `autonomous` false, `test` false.

**KNOWN DEFECT** (found by the end-to-end test of UC-017, not yet fixed): the
bridge sends the `Joystick` frame but the program only sees new joystick data
after a `DriverStation` frame with `>new_data: true`, and the bridge's change
filter sends that frame only once, so a program's `getRawAxis` stays at 0.
The fix is to send `DriverStation {">new_data": true}` after every changed
`Joystick` frame; with that change the end-to-end test passes (verified, then
reverted: the bridge is outside the ticket that found it).

### 3.9 The upstream WPILib Romi repository

<https://github.com/wpilibsuite/wpilib-ws-robot-romi> (TypeScript/Node,
v1.4.0, commit `8948c99`, last commit December 2022) is a **reference**, not
code this project runs. It is useful for the HALSim channel mapping, the LSM6
IMU driver, the configurable-pin firmware pattern and the low-voltage cutoff.

- Vendor a copy into the repository for reference and record the upstream
  commit. It does not need to build.
- Licence: `package.json` says ISC; there is no LICENSE file. The bundled
  `ServoT3` library has its own terms, not yet checked.
- The HALSim WebSocket protocol implementation is not in that repository; it
  lives in the npm dependencies `@wpilib/wpilib-ws-robot` and
  `node-wpilib-ws`.

## 4. Motion API at `romi_base`

Programs command motion through the six operations of the radio-robot-lib
motion API (`motion-api.md`), plus stopping:

| Operation | Arguments | Bounded by |
|---|---|---|
| `wheels_v` | left, right, duration | time |
| `wheels_x` | left, right, cruise, timeout | per-wheel distance |
| `move_v` | v_x, omega, duration | time |
| `move_x` | distance, rotation, cruise, timeout | body displacement and heading |
| `go_to_r` | x, y, speed, arrive, timeout | arrival, robot frame |
| `go_to_w` | x, y, speed, arrive, timeout | arrival, world frame |
| `stop`, `estop` | | |

The stakeholder's three layers map onto these:

1. **Raw wheel speeds**, still closed loop on each wheel: `wheels_v`.
2. **Twist**, body forward velocity and yaw rate, closed with encoders and
   IMU together: `move_v`. This is the normal way to command the robot;
   wheel speeds exist "because sometimes you want to do that".
3. **Relative go-to**, a trapezoidal velocity profile producing a
   displacement in body distance and in yaw, "commanding it to take a
   curve": `move_x`.

Commands either **chain** or **replace**:

- Chaining links velocities so acceleration limits are maintained, and lets a
  complex motion be built from several moves.
- Replace removes everything queued and proceeds from the current velocity.
- Joystick driving is a stream of replace messages. When they stop, the last
  one expires and the robot stops.

The Pi checks body and yaw limits before sending anything.

Rules carried over from the wiki:

- No unbounded command exists.
- `stop` acts on the current motion; it is not queued behind it.
- `estop` latches and clears the queue. It is for faults, not ordinary
  control flow.

## 5. Wire primitives: two verbs, one argument list

Working names `JOG` and `SEG` (**PROVISIONAL**; the stakeholder agreed to two
verbs but has not named them). On the wire each is a frame type (3.6).

Arguments, the same for both:

| Field | Meaning |
|---|---|
| end left velocity | left wheel velocity at the end of the segment |
| end right velocity | right wheel velocity at the end of the segment |
| distance `s` | total wheel travel, defined in 5.1 |
| time | expiry for a jog; advisory duration for a move segment |
| id | identifies the segment in telemetry |

`SEG` also says whether it chains or replaces.

- End velocities are **wheel** velocities. This makes the wheel layer and the
  twist layer the same primitive; `romi_base` converts twists to wheel
  velocities.
- Start velocities are never sent. They are the commanded (reference)
  velocities at the moment the segment begins, not the measured ones: the end
  of the previous segment when chaining, the current reference when
  replacing.
- Units: **PROVISIONAL**, following the wiki: mm, mm/s and ms, as binary
  integers.
- **PROPOSED**: the segment id is the frame's sequence number, so there is
  one number to track, not two.

### 5.1 The distance bound

`s = |left wheel distance| + |right wheel distance|`

| Motion | `s` |
|---|---|
| Straight of length `d` | `2d` |
| Arc wider than the robot, centre-line length `d` | `2d` |
| Pivot in place through `theta`, track width `b` | `b * theta` |
| Tight arc, wheels turning opposite ways | `b * theta` |

In general `s = max(2d, b * theta)`. It is never zero while the robot moves
and, with the no-reversal rule below, only increases. Pivots need no special
case.

### 5.2 Timing

Each wheel ramps linearly from its start velocity to its end velocity. With
`sigma = |vL| + |vR|`:

`T = 2s / (sigma_start + sigma_end)`

Each wheel's distance is its average velocity times `T`. From those two
distances the Pi computes body distance and heading change in closed form,
including for segments whose curvature changes.

The firmware runs the ramp on its clock, using the acceleration derived from
the start velocities, the end velocities and `s`. It does not set speed from
measured distance, because a segment starting from rest would then never
start.

### 5.3 `JOG`

- Always replaces the queue.
- Ramps from the current velocity to the target at the acceleration limits,
  with both wheels scaled to arrive together so the curve keeps its shape.
- Ignores `s`. How long the ramp takes and how far it travels are not
  constrained.
- `time` is the expiry. After it, the robot ramps to zero.

### 5.4 `SEG` (move segment)

- `s` is binding.
- `time` is advisory: it is the duration the Pi computed.
- The 32U4 computes the profile itself. If the Pi and the 32U4 disagree, the
  distance is kept and the difference appears in time.
- The 32U4 reports the difference between the advisory time and its own
  computed duration in telemetry.
- The advisory time plus a margin is the timeout backstop. A segment that
  has not finished by then ends with reason `timeout`. An advisory time of 0
  is not "no timeout": the backstop then uses the planned duration of the
  segment, so no segment is unbounded.
- **A segment is done when it has landed, not when its clock ends.** When
  the reference finishes, the loop keeps working until the measured travel of
  both wheels is within 3 mm of the commanded distance (20 encoder counts),
  for a segment that ends at rest. A segment that ends moving (the next one
  follows) hands over once the following error is within 30 mm (normal lag is
  a few mm); beyond that it waits. A blocked robot therefore ends the
  segment with `timeout`, not `done`. The backstop is the advisory time plus
  margin, plus a further 0.5 s once the reference has finished (the position
  loop needs about 0.43 s to bring 30 mm to 1 mm). 3 mm is the tolerance
  because 1 mm failed on arcs in the simulator: the yaw loop's differential
  shift (gyro against encoder heading, about 1.2 mm per wheel per degree)
  never settles to zero.
- After `timeout` the queue is cleared (no events for the dropped segments,
  as with `STOP`), the position error is forgotten, the robot ramps to rest
  and holds no position until the next `JOG` or `SEG`, so it does not lurch
  when the block clears. Wheel slip (the encoders turn, the robot does not
  move) still ends `done`; only the IMU or the Pi can notice that.
- A full straight trapezoid is three segments: accelerate, cruise, decelerate
  to zero. Segments are sent far less often than the control loop runs.

### 5.5 Edge and error rules

1. **Required acceleration exceeds the limit.** Accelerate at the limit, end
   the segment at the commanded distance, and carry the velocity actually
   reached into the next segment. Flag it in telemetry. Distance is kept; the
   error appears in velocity and time.
2. **The same case with an end velocity of zero.** Brake at the limit and
   overshoot. Report the overshoot in telemetry so the Pi can correct it.
3. **Rest to rest in one segment** (`sigma_start + sigma_end = 0`):
   rejected.
4. **No reversal within a segment, per wheel.** A wheel's start and end
   velocities may not have opposite signs. Going from a straight into a pivot
   therefore needs an intermediate segment ending with that wheel stopped.
   The Pi's planner arranges this; the 32U4 only rejects violations.
5. **Empty queue at non-zero velocity** is a normal case. The 32U4
   immediately inserts and runs a segment that ramps to zero.
6. **Full queue.** The queue is small: 4 segments including the one in
   progress (settled; `romi_base` takes the depth from the firmware). A full
   queue rejects the command.

The 32U4 does not otherwise check limits; it trusts what the Pi sends.

### 5.6 Status reported for segments

Telemetry (section 9) reports at least:

- the id of the segment in progress;
- queue depth;
- the acceleration-limited flag, overshoot amount and timing difference from
  5.4 and 5.5;
- a saturation flag when the motors cannot follow the reference.

The yaw rate ramps over whatever duration the distance dictates, so it can
exceed the yaw acceleration limit on its own. Rule 1 applies to it as well.

## 6. ROS interface on `romi_base` (SETTLED)

Settled in sprint 001 ticket 001; the definitions are the package
`ros/romi_interfaces` and are frozen (changes go through a ticket exception).
Units on the ROS side are SI: metres, m/s, radians, rad/s, seconds. Fields whose
name ends in `_ms` are milliseconds. `romi_base` converts to the wire units of
section 14. All names are absolute, under `/romi/`.

Commands:

| Name | Type | Purpose |
|---|---|---|
| `/romi/cmd_vel` | `geometry_msgs/Twist` | velocity driving; becomes a jog with a short expiry. Accepted ONLY while no claim lease is held. |
| `/romi/drive` | `romi_interfaces/DriveCommand` (`vx`, `omega`, `expiry_ms`, `claim_token`) | body-velocity jog for a bounded time (`move_v`); the claim token must match the lease holder |
| `/romi/wheel_cmd` | `romi_interfaces/WheelCommand` (`left`, `right` m/s, `expiry_ms`, `claim_token`) | raw wheel speeds, closed loop (`wheels_v`); for the WPILib bridge |
| `/romi/move` | action `romi_interfaces/Move` | `move_x` (body mode: `distance`, `rotation`) and `wheels_x` (wheel mode: `left_distance`, `right_distance`); `cruise`, `timeout`, `replace` (false = chain), `claim_token`. Result `reason`: `done`, `stop`, `timeout`, `estop`, `aborted` or `rejected`, plus distance and rotation achieved. Feedback: distance and rotation done, queue depth. |
| `/romi/go_to` | action `romi_interfaces/GoTo` | `go_to_r` / `go_to_w` (`frame` robot or world), `x`, `y`, `speed`, `arrive`, `timeout`, `replace`, `claim_token`; same result reasons |
| `/romi/claim` | service `romi_interfaces/Claim` (`owner`, `lease_s`, `token` in; `granted`, `token`, `lease_expires`, `holder`, `message` out) | take control (section 10); renew by repeating the request with the token |
| `/romi/release` | service `romi_interfaces/Release` | give the claim back |
| `/romi/stop`, `/romi/estop`, `/romi/estop_clear` | service `std_srvs/Trigger` | stop, emergency stop, clear the latch. Accepted from anyone, claimed or not (safety). |
| `/romi/set_pose` | service `romi_interfaces/SetPose` | overwrite the 32U4 pose estimate |
| `/romi/leds` | `romi_interfaces/Leds` (`mask`, `values`) | the three LEDs; no claim needed |
| `/romi/play` | `std_msgs/String` | buzzer notes. **UNSUPPORTED**: the wire format (section 14) has no buzzer command; `romi_base` logs the message once and ignores it. The buzzer and pushbutton library code was dropped from the 32U4 build to fit flash (15.4). |
| `/romi/joy` | `sensor_msgs/Joy` | gamepad pass-through: the gateway publishes it, the WPILib bridge consumes it as the driver-station joystick |

Claim rules. The Claim `token` is chosen by `romi_base` and is the secret a
driver puts into `DriveCommand`, `WheelCommand`, `Move` and `GoTo`. While a lease
is held, `cmd_vel` and commands with another token are refused (service errors
and rejected goals say why). A lease that is not renewed before `lease_expires`
lapses; the robot is then stopped and may be claimed again. `Move`/`GoTo` goals
with a `replace` flag act on the queue as section 4 describes.

State, republished from the 32U4's telemetry (sensor data uses best-effort QoS,
`status` is transient-local):

| Name | Type | Content |
|---|---|---|
| `/romi/odom`, TF | `nav_msgs/Odometry`, `romi/odom` to `romi/base_link` | the 32U4's pose estimate |
| `/romi/imu` | `sensor_msgs/Imu` | raw gyro and accelerometer scaled with the constants of `romi_fw/hal.h` (gyro 8.75 mdps/count, accel 0.061 mg/count) |
| `/romi/joint_states` | `sensor_msgs/JointState` | wheel positions (rad) and velocities (rad/s) |
| `/romi/encoders` | `romi_interfaces/Encoders` | raw counts, measured and reference wheel velocities (m/s) |
| `/romi/battery` | `sensor_msgs/BatteryState` | |
| `/romi/buttons` | `std_msgs/UInt8MultiArray` | `[A, B, C]`, each 0 or 1 (as before) |
| `/romi/bump` | `romi_interfaces/Bump` | one message per impact or skid event (kind, cumulative count, raw peak) |
| `/romi/status` | `romi_interfaces/RomiStatus` | link state, port, device name and uid, estop, claimed and owner, raw flags, lost frames |

- A non-ROS external program uses an HTTP/WebSocket gateway that translates
  to the same calls (`docs/design/gateway-api.md`). `rosbridge_suite` and
  `web_video_server` remain candidates, **UNVERIFIED** for ROS 2 Kilted
  (checked in the gateway ticket).

Decisions made while settling this section: a normal completion is reason
`done` (the original list `stop`, `timeout`, `estop`, `aborted` had no value for
it), and `rejected` reports a goal refused before anything was sent;
`WheelCommand` speeds are m/s (SI) and not mm/s; `cruise` is the peak wheel
speed in both `Move` modes.

## 7. Web interface

- A camera viewer.
- A drive page with on-screen direction buttons.
- Browser gamepad support. A gamepad may either drive directly, as jogs, or
  be passed to the WPILib program as its driver-station joystick.

## 8. Candidate scope, lower priority

- LED control and analog readings exposed in ROS. The firmware has both
  today; the node exposes neither.
- Configurable general pins (digital in or out, analog, servo), following
  the upstream firmware's pattern.
- Encoder reset.
- Low-battery motor cutoff.
- Additional I2C sensors, read by the 32U4.

## 9. Telemetry from the 32U4

What the stakeholder asked for: accumulated encoder counts, wheel velocities
and positions, current yaw, the IMU readings including all acceleration axes
(to see a slope, a tilt or jostling), an indication of being bumped, and the
32U4's own position estimate synthesised from its odometry.

**Fast frame**, 50 Hz, about 50 bytes (roughly a tenth of the UART's
capacity at 250,000 baud):

- timestamp;
- last accepted command sequence number;
- id of the segment in progress, queue depth, status flags (5.5);
- accumulated encoder counts and velocity, each wheel;
- fused yaw;
- pose estimate: x, y, heading;
- raw gyro, three axes; raw accelerometer, three axes.

**Slow frame**, about 1 Hz: battery voltage, buttons, fault counters.

**Bump detection.** A hard hit that moves or skids the robot changes its
position in a way odometry does not account for. A hit is shorter than a
telemetry period, so the 32U4 detects it and latches it until reported:

- *impact*: acceleration beyond a threshold that the commanded motion does
  not explain;
- *skid*: gyro yaw rate disagreeing with the yaw rate implied by the wheels
  by more than 60 degrees per second, with hysteresis before it re-arms (40
  degrees per second raised a false skid every time a pivot jog stopped,
  because the filtered wheel velocity lags the gyro).

Each sets a flag and a counter and records the peak magnitude. Tilt and
slope are derived on the Pi from the accelerometer axes. The counters travel
in the slow frame, so `romi_base` publishes a `/romi/bump` message up to 1 s
after the hit (one per increase; the first slow frame only sets the
baseline).

Rates, frame sizes and thresholds are **PROVISIONAL**.

## 10. Arbitration

Arbitration happens in `romi_base`, on the messages sent to it.

- **Programs exclude one another.** If two programs command motion, one has
  the robot and the other is refused.
- **Claim with a lease (to be tried).** A program asks `romi_base` for
  control and receives a lease that it must keep renewing. While the lease
  is held, commands from anyone else are refused. If the program stops
  renewing, because it exited or crashed, the lease lapses and the robot is
  free to be claimed again. The stakeholder agreed to try this.
- **Joystick with a program: deferred.** The usual case is to stop the
  program and then drive with the joystick. Mixing a joystick into a running
  program is not designed now. If it is wanted later, the likely approach is
  an autonomous program that itself sends jogs and tracks where the robot
  is. For now, assume the higher level can select which source's messages
  are passed on.

## 11. Greenfield

There is no migration. Nothing in the existing I2C shared-buffer link
(`a_star.py`, `romi_ros_fw`) has to keep working while the new design is
built.

## 12. Open items and settled decisions

**Settled in sprint 001:**

- **Verb names**: `JOG` and `SEG` are what the wire format (section 14) and both
  codecs use.
- **Provisioning tool** for the EEPROM name and UID: `romi-provision`, with
  `romi_base` stopped (3.5).
- **WPILib output mapping and resend** (3.8): output times `max_wheel_speed`,
  resent at 20 Hz while enabled, stop on disable, disconnect and silence.
- **ROS interface details** (6): message definitions and topic names are in
  `ros/romi_interfaces` and implemented in `romi_base`.
- **Segment queue depth**: 4, including the segment in progress (5.5).
- **Landing and stalls** (5.4): a segment ends `done` only when the measured
  travel of both wheels is within 3 mm of the commanded distance (a chained
  segment hands over within a 30 mm following error); a blocked segment ends
  `timeout` and the queue is cleared.
- **Advisory time 0** gets the planned duration plus margin as its backstop,
  so no segment is unbounded (5.4).
- **Skid detection** fires above 60 degrees per second of gyro/wheel
  disagreement and re-arms with hysteresis (9).
- **No buzzer command** in the wire format: `/romi/play` is logged once and
  ignored (6). The buzzer and pushbutton library code was dropped from the
  32U4 build to fit flash (15.4).
- **IMU access** is a hand-written polled TWI master, and motors, encoders,
  buttons and LEDs use a vendored subset of the Pololu Romi32U4 library, not
  the whole library or Arduino `Wire`; both are **UNVERIFIED** on hardware (3.3).
- **Simulated UART baud**: 115200. A pty on macOS cannot be set to 250000
  (pyserial fails with ENOTTY), and the simulator ignores baud settings; the
  real UART stays at 250000 (3.4).
- **Telemetry staleness**: `romi_base` treats 1 s without telemetry as a lost
  link (`dead_link_ms`; the link library's own default of 200 ms aborted
  motion on a loaded machine).

**Still open:**

- **Wire units and field widths** (5, 9): provisional values chosen in
  section 14; the stakeholder has not reviewed them.
- **Bench verification** (13, 15.4): the IMU on a shared bus, motor constants,
  control gains, bump thresholds, the UART wiring and one RobotPy run on the
  Pi. Tracked in `clasi/issues/bench-verification-and-pi-image.md`.
- **Chained moves stop between them**: the planner brings the robot to rest
  between chained moves instead of blending (tracked as a separate issue;
  `clasi/issues/chained-moves-should-not-stop-between-them.md`).
- **Planner resync under heavy corruption** (reopened ticket 006): at 0.3% or
  more corrupted bytes a segment still waiting for its acknowledgement can be
  taken for one whose completion report was lost, ending a move early.
- **WPILib joystick** (3.8, UC-017): the bridge must send a `DriverStation`
  `>new_data` frame after each `Joystick` frame.

## 13. Early verification tasks

1. RobotPy with the HALSim WebSocket extension runs on the Pi (3.8). Proven
   in an arm64 Ubuntu 24.04 container; one run on the Pi remains.
2. The 32U4 reads the IMU as master with the Pi attached and silent (3.3).
   Needs the bench.
3. The firmware fits in flash and RAM (3.6). Done: it fits (15.4).


## 14. Wire format (PROVISIONAL, chosen so work can start)

These numbers settle "wire units and field widths" well enough to build
against. They were chosen by the team lead, not the stakeholder, and can be
changed in one place: the protocol definition is a single table that the C++
and Python codecs are both generated from or tested against (shared test
vectors).

Implemented in sprint 001 ticket 001 as `protocol/protocol.json` (the table),
`firmware/core/include/romi_fw/messages.h` and
`python/romi_proto/src/romi_proto/messages.py` (the mirrors), and
`protocol/vectors/frames.json` (shared test vectors, ticket 002). Details the
section left open and the contract decided: `usb_baud` 115200 (never 1200);
`SEG_DONE.flags` bits 0 acceleration-limited, 1 overshoot non-zero, 2 saturated;
`ACK` for a rejected command carries the status in its payload and echoes
`seq`; status code 1 is reserved; the report counter in `TLM_*` and `SEG_DONE`
is the frame `seq`.

### 14.1 Frame

Before encoding, a frame is:

`type:u8  seq:u8  payload[0..58]  crc:u16`

- CRC is CRC-16/CCITT-FALSE (polynomial 0x1021, initial value 0xFFFF, no
  reflection), over `type`, `seq` and `payload`, stored little-endian.
- The frame is COBS-encoded and followed by one 0x00 byte.
- All multi-byte fields are little-endian, packed, no padding.
- Largest frame before encoding: 62 bytes. Encoded with delimiter: 64 bytes.

Text lines share the stream. `HELLO\n` (Pi to 32U4) and
`DEVICE:ROMI:robot:<name>:<uid as 8 hex digits>\n` (32U4 to Pi). A receiver
collects bytes until 0x00 (a frame) or until `\n` when the collected bytes
are exactly `HELLO` or start with `DEVICE:` (a text line). A valid encoded
frame cannot begin with `H` or `D`: as a COBS code byte each would promise
more bytes than the largest frame holds.

### 14.2 Sequence and acknowledgement

- The Pi numbers command frames 1 to 255, wrapping to 1. 0 means "nothing
  accepted yet"; `HELLO` resets the 32U4 to 0.
- The 32U4 processes a command frame whose `seq` differs from the last one
  it processed, and ignores (but re-acknowledges) a repeat.
- For every command except `JOG` the 32U4 sends an `ACK` frame at once,
  echoing `seq` with a status code. The fast telemetry frame repeats the
  last processed `seq` and status, so a lost `ACK` is recovered within one
  telemetry period.
- The Pi sends one reliable command at a time and resends it, with the same
  `seq`, until acknowledged. A command that is rejected (for example
  `QUEUE_FULL`) is retried with a new `seq`.
- A segment's id is the `seq` of the frame that carried it.

Status codes: 0 `OK`, 2 `QUEUE_FULL`, 3 `REST_TO_REST`, 4 `REVERSAL`,
5 `ESTOPPED`, 6 `NOT_CONFIGURED`, 7 `UNKNOWN_TYPE`, 8 `BAD_ARGUMENT`.

### 14.3 Commands, Pi to 32U4

| Type | Name | Payload |
|---|---|---|
| 0x01 | `JOG` | `vl:i16 vr:i16 s:u32 time:u16 flags:u8` |
| 0x02 | `SEG` | same layout; `flags` bit 0 set means replace, clear means chain |
| 0x03 | `STOP` | none. Ramp to zero at the limit, clear the queue |
| 0x04 | `ESTOP` | none. Zero output now, clear the queue, latch |
| 0x05 | `ESTOP_CLEAR` | none |
| 0x10 | `CONFIG` | `wheel_accel:u16 track_width:u32 count_len:u32 tlm_period:u8 timeout_margin:u8` |
| 0x11 | `SET_IDENTITY` | `uid:u32 name_len:u8 name[0..16]` |
| 0x12 | `SET_POSE` | `x:i32 y:i32 yaw:i32` |
| 0x20 | `SET_LEDS` | `mask:u8 values:u8` |

Units: velocities mm/s; `s`, `x`, `y` in 0.1 mm; `time` in ms; `yaw` in
0.01 degree, counter-clockwise positive, not wrapped; `wheel_accel` in
mm/s²; `track_width` in micrometres; `count_len` in nanometres of wheel
travel per encoder count; `tlm_period` in ms; `timeout_margin` in percent of
the advisory time.

The 32U4 refuses motion (`NOT_CONFIGURED`) until it has a `CONFIG`.

### 14.4 Reports, 32U4 to Pi

| Type | Name | Payload |
|---|---|---|
| 0x80 | `ACK` | `status:u8`; `seq` echoes the command |
| 0x81 | `TLM_FAST` | `t:u32 ack_seq:u8 ack_status:u8 seg_id:u8 queue:u8 flags:u16 enc_l:i32 enc_r:i32 vel_l:i16 vel_r:i16 ref_l:i16 ref_r:i16 yaw:i32 x:i32 y:i32 gyro[3]:i16 accel[3]:i16` (50 bytes) |
| 0x82 | `TLM_SLOW` | `battery_mv:u16 buttons:u8 crc_errors:u16 rx_overruns:u16 i2c_errors:u16 loop_overruns:u16 impact_count:u8 impact_peak:i16 skid_count:u8 skid_peak:i16 uptime_s:u32` |
| 0x83 | `SEG_DONE` | `seg_id:u8 reason:u8 flags:u8 time_diff:i16 overshoot:u16` |

`t` is ms since boot. `enc` are raw accumulated counts. `vel` is measured
and `ref` is the commanded reference, mm/s. Gyro and accelerometer are the
sensor's raw counts; scale factors live on the Pi. Reports carry their own
`seq` counter so the Pi can count lost frames.

`flags` bits: 0 estop latched, 1 moving, 2 acceleration-limited, 3 motor
saturated, 4 impact latched, 5 skid latched, 6 gyro calibrating,
7 configured, 8 jog active, 9 IMU fault, 10 low battery. Impact and skid
clear once a frame carrying them has been sent.

`SEG_DONE` reasons: 0 done, 1 replaced, 2 timeout, 3 stopped, 4 estop,
5 expired (jog). It is sent once and not acknowledged; if it is lost, the
Pi infers completion from `seg_id` and `queue` in the fast frame and treats
the reason as done.

## 15. Simulation harness

Hardware is not always on the bench, and most of this system can be proved
without it. The harness runs the real firmware logic and the real Pi
software against a simulated robot.

### 15.1 Firmware is split so it can run on a host

- **Firmware core**: portable C++ with no Arduino includes and no heap. It
  holds everything in section 3.7's 32U4 list plus the frame codec,
  discovery, telemetry and identity. It reaches hardware only through one
  small hardware interface: set motor outputs, read encoder counts, read
  raw IMU, read the clock, read and write each of two serial ports, read
  and write EEPROM bytes, read battery and buttons, set LEDs.
- **Arduino sketch**: the 32U4 implementation of that interface and the
  main loop. This is the only part that cannot be tested without hardware,
  and it is kept thin for that reason.
- **Simulated robot (`romi_sim`)**: a host program linking the same core
  with a simulated implementation of the interface.

### 15.2 What the simulated robot models

- Each motor: output to wheel speed with a time constant, a dead band,
  battery-voltage scaling and a left/right mismatch.
- Encoders quantised to whole counts.
- Differential-drive motion with a ground-truth pose.
- Gyro with bias and noise; accelerometer with gravity, linear
  acceleration and tilt.
- Battery voltage, buttons, EEPROM contents (kept in a file).
- Two serial ports, presented as pseudo-terminals at configurable paths,
  standing in for the USB port and the UART. The simulated UART runs at
  115200, not the real 250000: a pty on macOS cannot be set to 250000, and
  the simulator ignores baud settings anyway.

Faults it can inject on request: corrupt or drop bytes on a link, close a
link, stall a wheel, slip a wheel, push or hit the robot, sag the battery,
fail the IMU, and delay or hang the control loop.

It has two ways of running:

- **Stepped**, in virtual time, inside unit tests of the firmware core. No
  serial ports, no waiting; fully repeatable.
- **Real time**, as a process with pseudo-terminals, a control channel for
  injecting faults and a ground-truth feed. `romi_base` connects to it
  exactly as it would to the 32U4.

### 15.3 The Pi side in simulation

The Pi's hardware, from the software's point of view, is two serial devices
and a camera. In simulation the serial devices are the simulated robot's
pseudo-terminals and the camera is a synthetic image source (a test pattern,
or a top-down drawing of the simulated robot's true pose). Everything else,
ROS 2 Kilted on Ubuntu 24.04, runs unchanged in a container. On an Apple
Silicon Mac the container is arm64, the same architecture as the Pi.

One command brings up the whole simulated robot: simulated 32U4,
`romi_base`, the WPILib bridge, the web gateway and a synthetic camera, with
the web page reachable from the host's browser (`scripts/sim-up.sh`, which
prints the URL; `scripts/sim-down.sh` stops it; `compose/docker-compose.yml`).
`docs/running-the-simulation.md` is the run document.

Layout of the containers, and why:

- **`romi_sim` and `romi_base` share one container.** The simulated serial
  ports are ptys, kernel objects of one machine; a symlink on a shared volume
  dangles in another container.
- The bridge, the gateway, the camera, a RobotPy program, test clients and
  the scripted browser are separate containers on a compose network that
  share one ROS 2 domain. ROS 2 discovery and data cross containers over UDP
  (Fast DDS shared memory is not used between containers). The simulator's
  control and truth channel is TCP.
- The RobotPy HALSim client needs the bridge's IP address (3.8).
- ROS tests of different levels use different domains so that they do not
  hear each other; the end-to-end level has its own.

### 15.4 What simulation retires, and what it does not

Results of sprint 001:

- **Verification task 3 (firmware size): retired.** The sketch (the 9 core
  files plus the Arduino HAL) compiles for the 32U4 in a container
  (`scripts/test-all.sh avr`): **flash 27,696 of 28,672 bytes (96.6%), RAM
  1,272 of 2,000 bytes (63.6%)**, with no floating point in the image. (Static RAM only: the
  2,000-byte budget leaves part of the 32U4's RAM for the stack.)
  Getting there took a fixed-point motion engine (no `float`, no 64-bit
  arithmetic), a vendored subset of the Pololu Romi32U4 library for motors and
  encoders instead of the whole library (the buzzer and pushbutton classes
  came with it and were dropped, so there is no buzzer command), and a bare
  polled TWI master for the IMU instead of `Wire` (3.3, 12). Control-cycle
  time on the 32U4 is not measured; by operation count a 10 ms cycle costs
  about 1.5 to 2.5 ms. The 64-byte serial receive buffer holds 2.5 ms of
  traffic at 250,000 baud, so if the bench shows receive overruns, raise
  `SERIAL_RX_BUFFER_SIZE` (about 700 bytes of RAM are free).
- **Verification task 1 (RobotPy): mostly retired.** RobotPy 2026.2.2 with the
  HALSim WebSocket extension runs in an arm64 Ubuntu 24.04 container (the Pi's
  OS and architecture) against the bridge: connect, claim and refusal, enable,
  motor output reaching `wheel_cmd`, encoders and gyro coming back, stop on
  disable, on process kill and on silence, the program on the same host and
  in a second container (3.8; `scripts/test-all.sh wpilib` and the end-to-end
  level). **The Pi itself still needs one confirming run.**
- **End to end:** every use case that needs no hardware passes through its real
  entry point against ground truth (16, `tests/e2e`), except that a gamepad
  reaching a WPILib program (UC-017) fails until the bridge defect in 3.8 is
  fixed. The square tour (a 500 mm straight at 200 mm/s and a 400 mm square
  with 90 degree pivots, through `/romi/move` goals) lands within 0.3 mm of 500
  mm and within 2.1 mm and 0.1 degrees of its start. Its chart shows what is
  **not** tuned: the measured wheel speed overshoots a 200 mm/s command by
  about 28% on the way up (peak about 257 mm/s) and swings back to about
  -47 mm/s at a stop (-197 mm/s at the pivots' stops).

What simulation does not retire, and needs the bench:

- Verification task 2 (the IMU on a shared bus), and the hand-written TWI master
  and vendored motor and encoder code, which compile and link but are
  unverified on hardware.
- Motor constants, control gains (the overshoot above is the visible symptom),
  bump thresholds, the control-cycle time and the UART wiring. Gains tuned in
  simulation are starting points only.
- One RobotPy run on the Pi.

## 16. Test levels

1. Codec: shared test vectors, C++ and Python must agree byte for byte.
2. Firmware core, stepped: segment timing and distance, every rule of 5.5,
   expiry, estop, discovery on both ports, telemetry content.
3. Pi logic without ROS: planner output against closed-form expectations;
   link client against the real-time simulated robot, including injected
   corruption and loss.
4. ROS: `romi_base` against the simulated robot in the container; claim
   and lease behaviour.
5. End to end: each use case that does not need hardware, driven through
   its real entry point (ROS client, HTTP/WebSocket, WPILib program, web
   page) and judged against the simulated robot's ground truth. Run by
   `scripts/test-all.sh e2e` on the whole container stack of 15.3, with
   faults injected over the simulator's control channel (corrupted link,
   dropped link, stalled wheel, push) and the square tour of 15.4.
