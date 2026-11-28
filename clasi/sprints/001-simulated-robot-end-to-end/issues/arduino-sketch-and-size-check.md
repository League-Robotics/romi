---
status: in-progress
sprint: '001'
tickets:
- 001-010
---

# Arduino sketch and firmware size check

Specification sections 15.1 and 15.4.

- The thin 32U4 implementation of the hardware interface: motors,
  encoders, LSM6DS33 as I2C master, USB serial and UART at 250,000 baud,
  EEPROM, battery, buttons, LEDs; and the main loop.
- A container build with the Arduino toolchain that compiles the sketch
  for the Romi 32U4 board and reports flash and RAM use, failing if it
  exceeds the budget (verification task 3). Report the numbers.
- Cannot be run until the bench; it must at least compile and fit.

Compiles without hardware; proving it needs the robot.
