---
status: in-progress
sprint: '001'
tickets:
- 001-013
---

# WPILib bridge node

Specification section 3.8; use cases UC-012, UC-013 and UC-017.

- A HALSim WebSocket server that a RobotPy program in simulation mode
  connects to, translating motor outputs to wheel commands and returning
  encoder counts, gyro, accelerometer, buttons and LEDs. Channel mapping
  follows the upstream Romi reference.
- Settle and record the two open questions: motor output -1..1 maps to a
  fraction of a configured maximum wheel speed; the bridge resends jogs
  while the program is enabled and stops when it is disabled or
  disconnects.
- Joystick data passed through to the program.
- Proof that RobotPy with the WebSocket extension installs and runs in an
  arm64 Ubuntu 24.04 container (most of verification task 1), with a
  sample robot program driving the simulated robot.

No hardware needed. One confirming run on the Pi remains for the bench.
