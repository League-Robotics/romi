# Romi robot software: use cases

Status: initial, 2026-11-27. Section numbers refer to
[specification.md](specification.md). Use cases that depend on an open or
proposed item say so.

## Motion commands

### UC-001 Drive at a body velocity for a bounded time
- **Actor:** a ROS client (autonomous node on the Pi, or another machine).
- **Preconditions:** `romi_base` is connected to the 32U4; no estop latched.
- **Main flow:**
  1. The client commands `move_v` with forward velocity, yaw rate and
     duration.
  2. `romi_base` checks limits, converts to wheel velocities and sends a jog.
  3. The 32U4 ramps to the target with both wheels arriving together, holding
     yaw with the gyro.
  4. When the duration expires the 32U4 ramps to zero.
- **Postconditions:** the robot is at rest; odometry reflects the motion.
- **Error flows:** limits exceeded: `romi_base` rejects the command before
  sending. Link lost: the jog expires and the robot stops.

### UC-002 Drive at raw wheel speeds
- **Actor:** a ROS client.
- **Preconditions:** as UC-001.
- **Main flow:** the client commands `wheels_v` with left and right
  velocities and a duration; the flow is UC-001 without the twist
  conversion. Each wheel is still closed loop.
- **Postconditions:** as UC-001.
- **Error flows:** as UC-001.

### UC-003 Make a relative move
- **Actor:** a ROS client.
- **Preconditions:** as UC-001; the robot is at rest or the move chains.
- **Main flow:**
  1. The client commands `move_x` with a distance, a rotation and a cruise
     speed.
  2. `romi_base` plans a trapezoidal profile and decomposes it into move
     segments (accelerate, cruise, decelerate).
  3. It sends the segments, keeping ahead of the 32U4's queue.
  4. The 32U4 executes each segment to its commanded distance and reports
     progress.
  5. `romi_base` reports completion with a reason.
- **Postconditions:** the robot has covered the distance and heading change
  and is at rest.
- **Error flows:** blocked robot: the segment times out and the move ends
  with `timeout`. Acceleration-limited segment: distance is kept, the flag is
  reported (5.5 rule 1). Overshoot on the final segment: reported for
  correction (5.5 rule 2).

### UC-004 Chain several moves into one path
- **Actor:** a ROS client.
- **Preconditions:** as UC-003.
- **Main flow:**
  1. The client sends several moves, each marked to chain.
  2. `romi_base` plans them so each segment's end velocity is the next one's
     start, inserting intermediate segments where a wheel must stop before
     reversing.
  3. The 32U4 runs them back to back without stopping between them.
- **Postconditions:** the robot has followed the whole path within its
  acceleration limits.
- **Error flows:** queue full: the 32U4 rejects the segment and `romi_base`
  resends when there is room. Queue runs dry at speed: the 32U4 inserts a
  ramp to zero (5.5 rule 5).

### UC-005 Replace the current motion
- **Actor:** a ROS client.
- **Preconditions:** a motion is in progress.
- **Main flow:** the client sends a move marked to replace. The 32U4 discards
  its queue and starts the new segment from the current commanded velocity.
- **Postconditions:** only the new motion is queued.
- **Error flows:** the new segment would reverse a wheel: rejected; the
  planner must route through zero.

### UC-006 Drive to a point
- **Actor:** a ROS client.
- **Preconditions:** as UC-003; for the world-frame form, a pose estimate
  exists.
- **Main flow:** the client commands `go_to_r` or `go_to_w`. `romi_base`
  solves the arc, issues moves, and re-solves as the robot proceeds until it
  is within the arrival tolerance.
- **Postconditions:** the robot is within tolerance of the point; final
  heading is a consequence of the arc.
- **Error flows:** timeout before arrival: ends with `timeout`.

### UC-007 Stop normally
- **Actor:** any client.
- **Preconditions:** a motion is in progress.
- **Main flow:** the client calls `stop`. It acts on the current motion, not
  behind it; the robot ramps to rest and the queue is cleared.
- **Postconditions:** the robot is at rest and accepts new commands.
- **Error flows:** none specific.

### UC-008 Emergency stop
- **Actor:** any client, or a fault handler.
- **Preconditions:** none.
- **Main flow:** the client calls `estop`. Motor output goes to zero at once,
  the queue is cleared and the latch is set.
- **Postconditions:** motion commands are refused until the estop is cleared.
- **Error flows:** the client must confirm the robot stopped, and re-issue if
  not.

## Ways of driving

### UC-009 Run an autonomous program on the robot
- **Actor:** a developer.
- **Preconditions:** `romi_base` is running.
- **Main flow:** the developer writes a ROS node that calls the motion API
  and runs it on the Pi.
- **Postconditions:** the robot carries out the program with no external
  machine involved.
- **Error flows:** the node crashes: time-bounded commands expire and queued
  moves finish or time out.

### UC-010 Drive from another ROS 2 machine
- **Actor:** a developer or operator on the garage network.
- **Preconditions:** both machines share the ROS domain.
- **Main flow:** the remote node uses the same topics and actions as UC-009.
- **Postconditions:** as UC-009.
- **Error flows:** network loss: the last jog expires and the robot stops.

### UC-011 Drive from an external program without ROS
- **Actor:** a developer.
- **Preconditions:** the HTTP/WebSocket gateway is running (PROPOSED, 6).
- **Main flow:** the program sends motion commands over HTTP or WebSocket;
  the gateway translates them to the ROS interface.
- **Postconditions:** as UC-009.
- **Error flows:** connection drops: as UC-010.

### UC-012 Run a Python WPILib robot program on the robot
- **Actor:** a student or developer.
- **Preconditions:** RobotPy runs on the Pi (UNVERIFIED, 3.8); the bridge
  node is running.
- **Main flow:**
  1. The program runs in simulation mode and connects to the bridge over the
     HALSim WebSocket on localhost.
  2. The bridge forwards motor outputs as wheel commands and returns encoder
     counts and sensor values.
- **Postconditions:** the WPILib program drives the robot.
- **Error flows:** the program exits or is disabled: the bridge stops
  resending and the robot stops. Depends on the open mapping and resend
  questions in 3.8.

### UC-013 Run the same WPILib program from a laptop
- **Actor:** a student or developer.
- **Preconditions:** as UC-012, with the bridge reachable on the network.
- **Main flow:** as UC-012, with the program on the laptop.
- **Postconditions:** as UC-012.
- **Error flows:** network loss: the robot stops.

## Web interface

### UC-014 Watch the camera
- **Actor:** an operator with a browser.
- **Preconditions:** a camera is attached and the web interface is running.
- **Main flow:** the operator opens the robot's page and sees live video.
- **Postconditions:** none.
- **Error flows:** no camera: the page says so.

### UC-015 Drive with on-screen buttons
- **Actor:** an operator with a browser.
- **Preconditions:** the web interface is running.
- **Main flow:** the operator holds a direction button; the page sends a
  stream of jogs; releasing the button stops the stream and the robot stops
  when the last jog expires.
- **Postconditions:** the robot is at rest.
- **Error flows:** browser closed or network lost mid-drive: the last jog
  expires and the robot stops.

### UC-016 Drive with a gamepad through the browser
- **Actor:** an operator with a gamepad.
- **Preconditions:** as UC-015; the browser can read the gamepad.
- **Main flow:** the page reads the sticks and sends jogs, as UC-015.
- **Postconditions:** as UC-015.
- **Error flows:** as UC-015; gamepad disconnected: the stream stops.

### UC-017 Use the browser gamepad as the WPILib joystick
- **Actor:** an operator, with a WPILib program running.
- **Preconditions:** UC-012 is working.
- **Main flow:** the page forwards gamepad state to the WPILib program as its
  driver-station joystick; the program decides how to drive.
- **Postconditions:** the WPILib program receives joystick input.
- **Error flows:** as UC-016.

## Link and device

### UC-018 Find the active link at start-up
- **Actor:** `romi_base`.
- **Preconditions:** the 32U4 is powered; at least one serial link is wired.
- **Main flow:** in `auto`, `romi_base` sends `HELLO` on each candidate port,
  takes the port that answers with a `DEVICE:ROMI:` line (USB if both), and
  logs the choice and the announced name.
- **Postconditions:** that port is the active link; the 32U4 sends telemetry
  to it.
- **Error flows:** no port answers: `romi_base` reports no robot and keeps
  retrying. A non-`ROMI` device answers: ignored.

### UC-019 Send configuration at connect
- **Actor:** `romi_base`.
- **Preconditions:** UC-018 has completed.
- **Main flow:** `romi_base` sends the acceleration limits and track width to
  the 32U4.
- **Postconditions:** both sides compute segment timing from the same
  numbers.
- **Error flows:** the 32U4 rejects a value: `romi_base` refuses to drive and
  reports it.

### UC-020 Provision a robot's identity
- **Actor:** a maintainer.
- **Preconditions:** firmware is flashed.
- **Main flow:** the maintainer runs a provisioning command that writes a
  name and a random UID to the 32U4's EEPROM.
- **Postconditions:** the robot announces that name and UID.
- **Error flows:** which tool sends the command is open (3.5).

### UC-021 Flash new firmware
- **Actor:** a maintainer.
- **Preconditions:** the USB cable is fitted.
- **Main flow:** the flash script stops `romi_base`, flashes the 32U4 over
  USB, and restarts `romi_base`, which rediscovers the link.
- **Postconditions:** the new firmware is running and announced.
- **Error flows:** flash fails: the script reports it and leaves
  `romi_base` stopped.

## Safety

### UC-022 Stop when commands stop
- **Actor:** the 32U4 firmware.
- **Preconditions:** the robot is moving.
- **Main flow:** the Pi crashes, the link drops or the client goes quiet. The
  jog expires, or the queue runs dry, and the firmware ramps to zero.
- **Postconditions:** the robot is at rest without any command from the Pi.
- **Error flows:** none; this is the fallback.

### UC-023 Resolve competing drivers
- **Actor:** `romi_base`.
- **Preconditions:** two sources command motion at once.
- **Main flow:** a program claims the robot and renews its lease while it
  runs. A second program's commands are refused while the lease is held
  (specification section 10).
- **Postconditions:** one program owns the motion.
- **Error flows:** the owning program crashes: its lease lapses and the
  robot can be claimed again. Mixing a joystick into a running program is
  deferred.

## Lower-priority capabilities

### UC-024 Use on-board and external I/O
- **Actor:** a ROS client or WPILib program.
- **Preconditions:** the capability is implemented (candidate scope, 8).
- **Main flow:** the client sets LEDs, plays buzzer notes, reads buttons and
  analog inputs, and configures and uses general pins as digital, analog or
  servo.
- **Postconditions:** the I/O state matches the request.
- **Error flows:** a pin does not support the requested mode: rejected.
