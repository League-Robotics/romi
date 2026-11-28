---
id: "005"
title: "Simulated robot (plant, real-time pty process, Python helper)"
status: in-progress
use-cases: [SUC-001, SUC-008]
depends-on: ["001"]
github-issue: ""
issue: simulated-robot.md
completes_issue: true
---
<!-- CLASI: Before changing code or making plans, review the SE process in CLAUDE.md -->

# Simulated robot (plant, real-time pty process, Python helper)

## Description

Spec 15.2. A host C++ program `romi_sim` implementing `romi_fw::Hal` with a
plant model and linking the `Firmware` facade (the stub until ticket 011).
Built and tested against the stub plus a tiny in-test firmware.

- Plant: motor output -> wheel speed (time constant, dead band, battery
  scaling, L/R mismatch), quantised encoders, differential-drive ground-truth
  pose, gyro (bias, noise) and accelerometer (gravity, linear accel, tilt),
  battery voltage, buttons, EEPROM backed by a file.
- Stepped mode: C++ API `SimRobot` advanced by virtual time for unit tests
  (used by ticket 011).
- Real-time mode: process with two ptys at configurable paths (USB, UART),
  control channel and truth feed per `docs/design/sim-control-protocol.md`.
- Faults: corrupt/drop bytes on a link, close/reopen a link, stall wheel, slip
  wheel, push/hit, battery sag, IMU fail, loop delay/hang.
- Python helper `romi_simtools`: start/stop `romi_sim` (subprocess), wait ready,
  expose pty paths, `inject_*` fault methods, ground-truth reader, pytest fixture.

## Owned paths

`sim/**` (including `sim/CMakeLists.txt`), `tests/cpp/sim/**`,
`python/romi_simtools/**`. Must NOT edit `hal.h`, `firmware.h`, `firmware/core/**`,
or the control-protocol doc other than additive clarifications.

## Acceptance Criteria

- [ ] Plant unit tests: first-order step response, dead band, encoder quantisation, differential-drive pose after known wheel speeds, gyro bias/noise statistics, accel gravity/tilt.
- [ ] Stepped mode with a test firmware (in `tests/cpp/sim/`) driving motors: wheel speed and pose match closed-form to tolerance; virtual time is deterministic.
- [ ] Real-time mode on the host (macOS) and in the ROS container (Linux): two ptys exist at the requested paths; bytes written to a pty reach `Hal::serial_read`, `serial_write` bytes appear on the pty; no listener never blocks the process.
- [ ] Each fault has a test via the control channel (byte corruption rate, drop, link close, stall, slip, push, sag, IMU fail, loop delay); truth feed rate and fields per the control doc.
- [ ] EEPROM persists in its file across restarts.
- [ ] `romi_simtools` pytest fixture starts/stops the process (build located via CMake build dir or env `ROMI_SIM_BIN`) and passes an end-to-end smoke test using the stub firmware.
- [ ] Docs: pty/volume behaviour in containers noted in `sim/README.md`.

## Testing

- **Verification command**: `scripts/test-all.sh cpp && uv run pytest python/romi_simtools`
