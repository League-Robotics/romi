---
id: '013'
title: WPILib bridge and RobotPy container proof
status: in-progress
use-cases:
- SUC-006
depends-on:
- '001'
- 009
github-issue: ''
issue: wpilib-bridge.md
completes_issue: true
---
<!-- CLASI: Before changing code or making plans, review the SE process in CLAUDE.md -->

# WPILib bridge and RobotPy container proof

## Description

Spec 3.8; UC-012, UC-013, UC-017. A ROS node hosting a HALSim WebSocket
server that a RobotPy program in simulation mode connects to, translating to
`romi_interfaces` and back. Channel mapping follows the upstream reference
(`reference/wpilib-ws-robot-romi`, ticket 009). Settles the two open questions
and records them.

## Owned paths

`ros/romi_wpilib_bridge/**`, `docker/robotpy/**` (Ubuntu 24.04 arm64 image with
RobotPy + HALSim WS extension), `examples/wpilib_sample/**` (sample robot
program), `docs/design/spec-addenda/wpilib-mapping.md` (decisions; ticket 017
folds it into the spec). Must NOT edit `specification.md`, `romi_interfaces`.

## Acceptance Criteria

- [ ] Decisions recorded in the addendum: motor output -1..1 maps to a fraction of configured `max_wheel_speed`; the bridge resends `wheel_cmd` at a fixed rate (with expiry about 3x the period) while the program is enabled and sends stop on disable, disconnect or silence; a table of HALSim channels used (PWM/motor, encoder, gyro, accel, DIO buttons, LEDs, joystick) with the upstream source file for each.
- [ ] Bridge claims the robot through `claim` while a program is connected, renews the lease, releases on disconnect; handles refusal (another driver) by reporting disabled to the program.
- [ ] Encoder counts, gyro, accelerometer, buttons returned from `encoders`, `imu`, `buttons`; LEDs via the interfaces; `joy` topic forwarded as the driver-station joystick (UC-017).
- [ ] Pure-Python protocol layer (`romi_wpilib_bridge/halsim.py`, message encode/decode, mapping, resend policy) unit-tested without ROS and without RobotPy using recorded HALSim JSON; ROS node tested in the ROS container against a fake `romi_base` (publishes state, records commands).
- [ ] `docker/robotpy` image builds on arm64; `examples/wpilib_sample` runs in simulation mode in it and connects to the bridge; a test in the container proves connect, enable, motor output reaching `wheel_cmd`, encoder values returning, and stop on disable and on process kill (task 1 proof recorded in the addendum with versions).
- [ ] Works with the program on another host: bridge listens on a configurable address (UC-013); tested via a second container on the docker network.
- [ ] `scripts/tests.d/55-wpilib.sh` (new) runs the container tests.

## Testing

- **Verification command**: `uv run pytest ros/romi_wpilib_bridge/test/pure && scripts/test-all.sh wpilib`
