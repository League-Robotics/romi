---
status: in-progress
sprint: '001'
tickets:
- 001-001
---

# Repository layout, build and test scaffold

Everything else builds on this, so it lands first and alone.

- Lay out the repository for the design in `docs/design/specification.md`
  sections 15 and 16: firmware core (portable C++), Arduino sketch,
  simulated robot, Python packages, ROS packages (`romi_base`, an interfaces
  package, the WPILib bridge, the web gateway).
- Host build for the C++ parts (CMake) with a unit-test runner.
- Python test setup (`uv`, `pytest`) for the parts that do not need ROS.
- A container image with ROS 2 Kilted on Ubuntu 24.04 (arm64) that builds
  the workspace and runs the ROS tests, and one script that runs every test
  level.
- Commit the hardware interface header (specification 15.1) and the
  protocol definition table (section 14) as the shared contracts, with
  empty or stub implementations, so later work can proceed in parallel
  without colliding.
- The old I2C link (`a_star.py`, `romi_ros_fw`) may be removed or parked;
  this is greenfield (section 11).

No hardware needed.
