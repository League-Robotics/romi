# Romi robot software: overview

Status: initial, 2026-11-27. The full detail is in
[specification.md](specification.md); use cases are in
[usecases.md](usecases.md).

## What this project is

Software for a Pololu Romi: a Raspberry Pi 4 mounted on a Romi 32U4 Control
Board. The robot should be drivable three ways with the same motion commands:

- by a program running on the robot (a ROS 2 node, or a Python WPILib robot
  program);
- by a program running elsewhere, over ROS 2 or over HTTP/WebSocket;
- by a person, through a web page with a camera view, on-screen drive buttons
  and a gamepad.

## Shape of the system

```
browser / external program ──HTTP, WebSocket──┐
other ROS 2 machines ─────────DDS─────────────┤
autonomous ROS node (on the Pi) ──────────────┼─► romi_base ──serial──► 32U4 firmware ──► motors, encoders
Python WPILib program ──HALSim WS──► bridge ──┘   (ROS 2 node)  USB or UART     │
                                                                                └─I2C─► IMU (gyro, accel)
```

- **`romi_base`** is the one process on the Pi that talks to the 32U4. It
  plans motion, enforces limits, keeps odometry and exposes the motion API to
  ROS. Every other program is its client.
- **The 32U4 firmware** closes the loop: wheel speed on the encoders, yaw on
  the gyro fused with the encoders. It executes short motion *segments* from a
  small queue and stops the robot when commands stop arriving.
- **The Pi and the 32U4 talk over serial**, either USB or UART, using the
  binary frames (COBS framing, CRC-16) that carry two segment verbs. The
  32U4 is the only I2C master, so it can read the on-board IMU directly.
- **ROS 2 and WPILib both run.** WPILib is a programming interface for robot
  code; ROS 2 is the communication layer. A bridge node connects a Python
  WPILib program to `romi_base`.

## Motion model in one paragraph

Programs call the six operations from the radio-robot-lib motion API
(wheel-level, body-level and go-to forms). `romi_base` turns each call into
segments. A segment names the left and right wheel velocities to end at and
how far the wheels travel in total; the 32U4 works out the ramp itself. A
*jog* is the joystick form: it replaces whatever is queued, ramps to a target
velocity, and expires. Moves can be chained, so a complex path is several
segments whose velocities join without a step.

## What exists today

A working ROS 2 stack: the `romi_base` node, an I2C shared-buffer link to the
`romi_ros_fw` firmware, open-loop motor commands, encoder odometry, SD-card
image tooling and a deploy script. This project replaces the I2C link and the
open-loop firmware, and adds the planner, the WPILib bridge and the web side.

## Proven first

Three assumptions carry the design and none is verified yet:

1. Python WPILib and its WebSocket simulation extension install and run on the
   Pi.
2. The 32U4 can read the IMU reliably while the Pi is attached to the same
   bus but never drives it.
3. The control loops, segment queue and protocol handler fit in the 32U4's
   flash (about 28 KB) and RAM (2.5 KB).

## Not decided

- Final names for the two segment verbs (working names `JOG` and `SEG`).
- Wire units and field widths.
- The ROS interface details (proposed, not confirmed).
- How a WPILib motor output maps onto closed-loop wheel speed.

Decided since the first draft: programs exclude one another through a claim
with a lease; mixing a joystick into a running program is deferred; and this
is a greenfield build with no migration from the I2C link.
