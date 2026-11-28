---
id: '001'
title: Scaffold and contracts
status: done
use-cases:
- SUC-001
- SUC-010
depends-on: []
github-issue: ''
issue: repo-layout-and-build-scaffold.md
completes_issue: true
---
<!-- CLASI: Before changing code or making plans, review the SE process in CLAUDE.md -->

# Scaffold and contracts

## Description

Solo first ticket. Commit everything the other 16 tickets must agree on, so
that afterwards every ticket only ADDS files in directories it owns. Nothing
here implements behaviour: stubs compile/import and fail loudly
(`NotImplementedError` / unimplemented) where behaviour belongs to a later
ticket. Spec sections: 3.7, 6, 14, 15, 16.

## Owned paths (this ticket owns all of these; after it merges they are frozen except where another ticket "owns" them)

`CMakeLists.txt`, `firmware/core/**` (contract headers + stub sources),
`sim/CMakeLists.txt` + placeholder, `tests/cpp/**` runner + `third_party/doctest`,
`protocol/**` (schema, README; NOT vectors), `pyproject.toml` (uv workspace),
`python/*/pyproject.toml` + package skeletons (`romi_proto`, `romi_link`,
`romi_planner`, `romi_simtools`), `ros/romi_interfaces/**`, package skeletons
`ros/romi_base`, `ros/romi_wpilib_bridge`, `ros/romi_web_gateway` (package.xml,
setup.py/cfg, resource, empty module), `docker/ros-kilted/**`, `scripts/**`,
`docs/design/gateway-api.md`, `docs/design/sim-control-protocol.md`,
`docs/design/specification.md` (sections 6 and 14 only), `legacy/**`,
`.gitignore`, `.dockerignore`, `README.md` (layout section).

## Deliverables

1. **Layout.** `firmware/{core,arduino}`, `sim`, `python/{romi_proto,romi_link,romi_planner,romi_simtools}`,
   `ros/{romi_interfaces,romi_base,romi_wpilib_bridge,romi_web_gateway}`, `web`, `tools`,
   `reference`, `docker`, `scripts`, `tests/{cpp,integration,e2e}`, `docs`, `legacy`.
   Move the old `romi_base/` (I2C driver) and its firmware to
   `legacy/romi_base_i2c/` with a `COLCON_IGNORE`; leave `image/`, `deploy.sh` alone.
2. **C++ host build.** Root CMake (C++11, `-Wall -Wextra`), library `romi_fw_core`
   built from `file(GLOB_RECURSE ... CONFIGURE_DEPENDS firmware/core/src/*.cpp)`,
   subdirectory `sim` (globbing its own sources), test executable `romi_fw_tests`
   from `tests/cpp/*/test_*.cpp` (globbed), vendored header-only doctest in
   `tests/cpp/third_party/`. `ctest` runs it. Per-area dirs exist:
   `tests/cpp/{codec,motion,link,sim,integration}/` each with one passing placeholder test.
3. **Firmware contract headers** in `firmware/core/include/romi_fw/` (portable
   C++11, no heap, no Arduino includes):
   - `hal.h`: abstract `romi_fw::Hal` per spec 15.1: set motor outputs
     (signed duty, -1000..1000), read encoder counts (i32 l/r), read raw IMU
     (gyro[3], accel[3], returns ok flag), `micros()`/`millis()`, per port
     (`Port::Usb`, `Port::Uart`) non-blocking `serial_read` / `serial_write`
     (write returns bytes accepted, never blocks), EEPROM byte read/write,
     battery mV, buttons bitmask, set LEDs.
   - `messages.h`: plain structs for every frame type in spec 14.3/14.4,
     the status codes, flag bits, SEG_DONE reasons, plus declared (not
     implemented) `pack`/`unpack` and `encode_frame`/`StreamParser` API that
     ticket 002 implements.
   - `engine.h`: declarations of `MotionEngine` (apply command struct ->
     status, `step(now_us, Hal inputs)`, `state()`, drain of `SegDoneEvent`s),
     `MotionState` (everything TLM_FAST/SLOW need from motion) and
     `LinkLayer` (consumes decoded commands per port, produces reports and text
     lines to per-port output sinks, reads `MotionState`). Tickets 003/004 implement these.
   - `firmware.h`: `romi_fw::Firmware(Hal&)` with `begin()` and `step()`
     (one polling iteration). `firmware/core/src/firmware.cpp` is a STUB
     (does nothing) so `sim` can link before the real core exists.
4. **Protocol definition**: `protocol/protocol.json`, a single machine-readable
   table of frame types, names, fields (name, type, units), status codes,
   flag bits, reasons, constants (CRC poly/init, max payload), exactly per spec
   14. `protocol/vectors/` exists (empty + README stating the vector file
   schema, `frames.json`); ticket 002 fills it.
5. **Python contract stubs** (importable, typed dataclasses, no logic):
   - `romi_proto/messages.py`: dataclasses for every frame (mirror of messages.h).
   - `romi_link/telemetry.py`: `FastTelemetry`, `SlowTelemetry`, `SegDone`,
     `Ack`, `DeviceAnnounce`, `LinkStatus`.
   - `romi_link/api.py`: `LinkClient` Protocol (`start/stop`, `send_jog`,
     `send_seg` returning an awaitable/handle resolved on ACK, `send_stop/estop/estop_clear/set_leds/set_pose`,
     callbacks `on_fast/on_slow/on_seg_done/on_status`), and `MessageTransport` Protocol
     (message-level send / poll).
   - `romi_planner/api.py`: request dataclasses (`MoveV`, `WheelsV`, `MoveX`,
     `WheelsX`, `GoToR`, `GoToW`, `Stop`, `EStop`, `Limits`) and a `Planner`
     Protocol: `submit(request)`, `update(telemetry, now) -> PlannerOutput(commands, finished: Optional[Reason])`.
6. **ROS interfaces package** `ros/romi_interfaces` (ament_cmake +
   rosidl) — settles the PROPOSED names of spec 6 and records them in
   spec section 6 (mark SETTLED). Required: topics under `/romi/`: `cmd_vel`
   (geometry_msgs/Twist, accepted only while no lease is held), `drive`
   (`DriveCommand`: vx, omega, expiry_ms, claim_token), `wheel_cmd`
   (`WheelCommand`: left, right mm/s, expiry_ms, claim_token), actions `move`
   (`Move.action`: body or wheel mode, chain/replace, cruise, timeout,
   claim_token; result reason stop/timeout/estop/aborted) and `go_to`
   (`GoTo.action`, frame robot/world), services `claim` (`Claim.srv`: owner,
   lease_s -> granted, token, lease_expires; renewal by repeating with token),
   `release`, `stop`, `estop`, `estop_clear` (std_srvs/Trigger), state topics
   `odom` (nav_msgs/Odometry + TF), `imu`, `joint_states`, `battery`,
   `encoders` (`Encoders.msg`: raw counts, velocities), `buttons`,
   `bump` (`Bump.msg`), `status` (`RomiStatus.msg`: link, estop, claimed, flags),
   `joy` (sensor_msgs/Joy, gamepad pass-through), `play` (existing buzzer).
   Units: SI on the ROS side (m, rad, s); mm/ms conversions happen in romi_base.
7. **Contract docs**: `docs/design/gateway-api.md` (WebSocket `/ws/drive`
   JSON messages: jog{vx,omega,expiry_ms}, stop, estop, joy{axes,buttons},
   state frames from server; HTTP `/api/state`, `/api/claim`, `/api/move`,
   `/camera.mjpg` proxy, static pages at `/`) and
   `docs/design/sim-control-protocol.md` (romi_sim command line, pty path
   flags, TCP JSON-lines control channel: fault commands, `truth` feed
   {t,x,y,yaw,vl,vr}, `reset`, `shutdown`; default port 7777).
8. **Docker image** `docker/ros-kilted/Dockerfile` (Ubuntu 24.04 arm64 base,
   ROS 2 Kilted, colcon, rosidl, pytest, plus pip: aiohttp, websockets,
   pyserial, numpy, pillow, `python/*` installed editable) and
   `scripts/ros-container.sh <cmd>` that mounts the repo, builds `ros/` with
   colcon and runs the command.
9. **Test runner**: `scripts/test-all.sh [level|name]` runs every executable
   `scripts/tests.d/NN-name.sh` in order (levels: 10 cpp, 20 python, 30 web (node, skipped if no tests),
   40 avr (added by 010), 50 ros (docker), 60 integration, 70 e2e). Provide 10, 20, 50
   scripts; later tickets add only new scripts.
10. **Python workspace**: root `pyproject.toml` (uv workspace, members
    `python/*`), `uv run pytest` discovers `python/*/tests`; each package has a placeholder test.

## Acceptance Criteria

- [x] `scripts/test-all.sh cpp` configures, builds and runs ctest green (placeholder tests in each area dir).
- [x] `uv run pytest` green; `python -c "import romi_proto.messages, romi_link.api, romi_link.telemetry, romi_planner.api"` works.
- [x] `scripts/ros-container.sh colcon test --packages-select romi_interfaces` builds the interfaces and a skeleton `romi_base`, `romi_wpilib_bridge`, `romi_web_gateway` in the container.
- [x] A scratch file added to each of `firmware/core/src/codec`, `.../motion`, `.../link`, `sim/`, `tests/cpp/<area>/`, `scripts/tests.d/` is picked up with no edit to any shared file (proves registration points); scratch files removed.
- [x] `hal.h`, `messages.h`, `engine.h`, `firmware.h`, `protocol.json` agree with spec 14 (a short checklist in the PR/ticket notes) and compile with `-std=c++11 -fno-exceptions -fno-rtti`.
- [x] Spec section 6 records the settled interface names; `docs/design/gateway-api.md` and `sim-control-protocol.md` exist.
- [x] Old I2C package parked under `legacy/` and excluded from colcon.

## Implementation Plan

Approach: layout and CMake first, then headers, Python stubs, interfaces,
Docker/scripts, docs. Keep every stub minimal. Risk: contracts are frozen
after this ticket, so review each header against spec 14 and the ticket
descriptions of 002-017 (read them) before finishing.

## Testing

- **Existing tests to run**: none.
- **New tests to write**: placeholder ctest/pytest per area; header compile check; import check.
- **Verification command**: `scripts/test-all.sh cpp && uv run pytest && scripts/ros-container.sh colcon build`

## Completion notes

Spec 14 agreement checklist (hal.h, messages.h, engine.h, firmware.h,
protocol.json, messages.py): frame = type:u8 seq:u8 payload[0..58] crc:u16 LE,
CRC-16/CCITT-FALSE, COBS + 0x00 (constants in all three); command types
0x01-0x05, 0x10-0x12, 0x20 and reports 0x80-0x83 with the field lists, widths
and units of 14.3/14.4 (TLM_FAST payload 50 bytes, TLM_SLOW 21, SEG_DONE 7);
status codes 0,2-8; flag bits 0-10; SEG_DONE reasons 0-5; all compile under
`-std=c++11 -fno-exceptions -fno-rtti` (clang on host; g++ -pedantic in the
Kilted container).

Decisions the spec left open (recorded in the contract files):
- Concrete classes: `MotionCore` (src/motion/motion_core.h, ticket 003) and
  `LinkCore` (src/link/link_core.h, ticket 004); engine.h has only abstract
  `MotionEngine`, `LinkLayer`, `LinkOutput`.
- `MotionEngine::step(now_us, MotionInputs, MotionOutputs*)` takes plain inputs
  (no Hal); the facade reads the Hal once per step. `MotionState` includes raw
  gyro/accel, i2c_errors and track_width for the link layer.
- `LinkOutput::send_report/send_text` return false when dropped.
- Firmware facade holds sub-modules in `storage_[kStorageBytes]` (ticket 011 may
  resize).
- `usb_baud` 115200; SEG_DONE flag bits; IMU scale constants in hal.h.
- ROS: WheelCommand in m/s, Move/GoTo result `reason` includes `done` and
  `rejected`, extra `/romi/leds` and `/romi/set_pose`, `Release.srv`.
- Planner API units carry suffixes (`_mm`, `_mm_s`, `_rad`, `_ms`); `submit` takes
  only the request; `on_seg_done` and `on_rejected` added.
- `LinkClient`: futures (`concurrent.futures.Future[Ack]`), I/O thread, entry
  point `romi_link.client.create_link_client` (stub); planner entry point
  `romi_planner.planner.create_planner` (stub).
- Python tests use pytest importlib mode; tests dirs are on pythonpath.
- test exe compiles every .cpp under tests/cpp/<area>/ (including support/).
- The Kilted image is built FROM ros:kilted-ros-base; pure Python packages are
  on PYTHONPATH in the container instead of pip -e.
