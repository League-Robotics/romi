---
status: in-progress
sprint: '001'
tickets:
- 001-005
---

# Simulated robot (`romi_sim`)

Specification section 15. A host program that links the real firmware core
with a simulated implementation of the hardware interface.

- Plant model: motors, encoders, differential-drive motion with ground
  truth, gyro and accelerometer, battery, buttons, EEPROM file (15.2).
- Stepped mode in virtual time for unit tests.
- Real-time mode: two pseudo-terminals standing in for USB and UART, a
  control channel for fault injection, and a ground-truth feed.
- Fault injection: byte corruption and loss, link closed, wheel stall and
  slip, push or hit, battery sag, IMU failure, loop delay.
- A Python helper that starts and stops the simulated robot from tests and
  exposes fault injection and ground truth.

No hardware needed.
