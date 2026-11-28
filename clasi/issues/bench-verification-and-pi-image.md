---
status: pending
---

# Bench verification, tuning and Pi image (needs hardware)

Deferred until the robot is on the bench.

- 32U4 reads the IMU as I2C master with the Pi attached and silent
  (verification task 2).
- RobotPy confirming run on the Pi itself (verification task 1).
- Flash the sketch; measure motor constants; tune gains and bump
  thresholds; feed measured constants back into the simulated robot.
- UART wiring through the level shifters, and `auto` link selection on the
  real ports.
- Image and deploy updates: serial setup, Pi UART enabled, I2C off on the
  Pi, flash script that stops `romi_base` first (use case UC-021).
