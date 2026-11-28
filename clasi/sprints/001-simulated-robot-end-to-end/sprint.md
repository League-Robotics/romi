---
id: '001'
title: Simulated robot end to end
status: planning-docs
branch: sprint/001-simulated-robot-end-to-end
worktree: true
use-cases:
- SUC-001
- SUC-002
- SUC-003
- SUC-004
- SUC-005
- SUC-006
- SUC-007
- SUC-008
- SUC-009
- SUC-010
issues:
- repo-layout-and-build-scaffold.md
- frame-codec.md
- firmware-core-motion.md
- firmware-core-link-and-telemetry.md
- simulated-robot.md
- romi-base-link-client.md
- romi-base-planner.md
- romi-base-ros-node.md
- wpilib-bridge.md
- web-gateway-and-pages.md
- sim-bring-up-and-end-to-end-tests.md
- arduino-sketch-and-size-check.md
- vendor-upstream-wpilib-romi-reference.md
- tune-wheel-control-to-remove-overshoot.md
---
<!-- CLASI: Before changing code or making plans, review the SE process in CLAUDE.md -->

# Sprint 001: Simulated robot end to end

## Goals

Build and test, with no robot hardware, everything in
`docs/design/specification.md` that does not need the bench: the portable
firmware core, the frame codec, a simulated robot, the Pi-side Python logic
(link client, planner), the `romi_base` ROS node, the WPILib bridge, the web
gateway and pages, and a one-command containerised bring-up with end-to-end
tests per use case. Maximise parallel programmer work: one solo contracts
ticket, then wide groups of tickets with disjoint file ownership.

## Problem

The robot hardware arrives in about 30 hours. The design (spec sections 3-16)
is complete enough to build against, and sections 15 and 16 define a
simulation harness and five test levels, but there is no code for any of it
(the existing I2C-link ROS node and firmware are being replaced, spec 11).

## Solution

1. A solo scaffold ticket commits every shared contract: the firmware
   hardware-interface header (15.1), message/engine/firmware facade headers,
   the protocol table (14), Python message and telemetry stubs, the ROS
   interfaces package, the gateway and simulator-control documents, the build
   and test harness, and the ROS Kilted container.
2. Nine tickets then proceed in parallel against those contracts using fakes
   (codec, firmware motion, firmware link/telemetry, simulated robot, planner,
   link client, web pages, vendored reference, Arduino sketch plus AVR size
   check).
3. Four tickets then integrate or build on them (firmware core integration,
   `romi_base` node, WPILib bridge, web gateway).
4. Two tickets run the real-time simulated robot against the Pi-side logic
   and the ROS node, including fault injection.
5. A last ticket delivers one-command compose bring-up, per-use-case
   end-to-end tests and a run document.

## Success Criteria

- `scripts/test-all.sh` passes every level that is possible without hardware
  (spec 16 levels 1-5).
- `scripts/sim-up.sh` brings up simulated 32U4, `romi_base`, bridge and
  gateway; the web page is reachable from the host browser.
- The AVR size check compiles the integrated firmware core with the sketch
  and reports flash and RAM within budget (verification task 3), or records
  by how much it misses.
- RobotPy plus the HALSim WebSocket extension run in an arm64 Ubuntu 24.04
  container and a sample program drives the simulated robot (task 1, mostly).

## Scope

### In Scope

All 13 linked issues. Spec items that are OPEN or PROPOSED and settled here:
ROS interface names and definitions (settled by ticket 001, because every
Group 3 ticket consumes them; recorded in spec section 6), WPILib output
mapping and resend (ticket 013, recorded in spec 3.8 via ticket 017),
provisioning tool (the link client's CLI, ticket 007, per the issue).

### Out of Scope

`bench-verification-and-pi-image.md` (needs hardware; stays pending). Lower
priority spec section 8 items (general pins, analog, encoder reset), jerk
limiting, mixing a joystick into a running program (spec 10). Gains, motor
constants and bump thresholds are starting values only (spec 15.4).

## Test Strategy

Spec section 16 levels map to tickets: level 1 codec vectors (002); level 2
firmware core stepped (003, 004, 011); level 3 planner (006), link client
against a scripted fake peer (007) then against the real-time simulated robot
with fault injection (015); level 4 `romi_base` in the ROS container (012
against fakes, 016 against the simulated robot); level 5 end to end (017).
C++ uses a vendored header-only test framework via CMake/ctest. Python uses
`uv` + `pytest`. ROS and AVR work run in Docker. Every ticket names its test
command and the test runner registers it by dropping a script into
`scripts/tests.d/`.

## Architecture

**Sizing: Substantial.** 3+ modules, new cross-module contracts, a new
external integration (ROS, RobotPy, AVR toolchain). Everything here is new
(greenfield, spec 11); the component choices below follow the specification
and decide nothing it already decides. A single component diagram is
included because the sprint composes new modules; a data-model ERD is not
(no persistent data model beyond the 14.x frame tables and the sim EEPROM
file).

### Architecture Overview

```mermaid
graph LR
  subgraph Contracts[Ticket 001 contracts]
    HAL[hal.h + messages.h + engine.h + firmware.h]
    PT[protocol/protocol.json + vectors]
    PM[romi_proto.messages, romi_link.telemetry/api, romi_planner.api]
    RI[romi_interfaces]
  end
  FW[firmware core: codec, motion, link, firmware.cpp] --> HAL
  CODEC[romi_proto codec C++ and Py] --> PT
  SIM[romi_sim plant, pty process, control channel] --> HAL
  SIM -->|links| FW
  ARD[Arduino sketch HAL, AVR size check] --> HAL
  PLAN[romi_planner] --> PM
  LINK[romi_link client] --> PM
  LINK --> CODEC
  NODE[romi_base ROS node] --> PLAN
  NODE --> LINK
  NODE --> RI
  BRIDGE[WPILib bridge] --> RI
  GW[web gateway] --> RI
  PAGES[web pages + synthcam] -->|gateway-api.md| GW
  E2E[compose + e2e] --> NODE
  E2E --> BRIDGE
  E2E --> GW
  E2E --> SIM
```

Modules (one-sentence purpose each; boundaries are the file/dir ownership in
the ticket list):

- **Firmware core** (`firmware/core`): all 32U4 logic reachable only through
  `romi_fw::Hal`, composed of three sub-modules with separate directories:
  codec (bytes to message structs, `src/codec`), motion engine
  (control loops, queue, segment execution, `src/motion`), link layer
  (discovery, sequencing, identity, telemetry, bump detection, `src/link`),
  and a thin `Firmware` facade (`src/firmware.cpp`) wiring them to the Hal.
  Public contract headers (`hal.h`, `messages.h`, `engine.h`, `firmware.h`)
  are frozen after ticket 001. Motion and link exchange only
  `messages.h` structs plus the `MotionState`/`SegDoneEvent` types in
  `engine.h`.
- **Simulated robot** (`sim/`, `python/romi_simtools`): plant model plus a
  Hal implementation; stepped mode for tests and a real-time process with
  two pty serial ports, a JSON-lines control channel and ground-truth feed
  (spec 15.2, documented in `docs/design/sim-control-protocol.md`). It links
  only the `Firmware` facade, so it is built and tested before the real core
  exists (against a stub facade) and picks the real core up unchanged.
- **Python protocol** (`python/romi_proto`): message dataclasses
  (frozen contract) and codec/stream parser/decoder tool, checked against the
  same `protocol/protocol.json` and `protocol/vectors/` as the C++ codec.
- **Planner** (`python/romi_planner`): pure logic from motion requests and
  telemetry to message objects (`romi_proto.messages`); no ROS, no IO.
- **Link client** (`python/romi_link`): serial or any transport to message
  stream, discovery, config, reliable send, decoded telemetry callbacks,
  provisioning CLI; the message-level `MessageTransport` seam lets it be
  tested before the codec lands.
- **ROS packages** (`ros/`): thin `rclpy` layers. `romi_interfaces` (frozen
  definitions), `romi_base` (node + claim + republish over planner and link
  client), `romi_wpilib_bridge` (HALSim WS server over the interfaces),
  `romi_web_gateway` (HTTP/WS to the interfaces). Dependency direction is
  strictly toward `romi_interfaces` and the pure Python packages; no ROS
  package imports another ROS package's code.
- **Web front end** (`web/`, `tools/synthcam`): static pages and a synthetic
  camera, coupled to the gateway only through `docs/design/gateway-api.md`.
- **Dependency direction**: pages/ROS nodes -> pure Python packages and
  interfaces -> codec/messages; firmware: facade -> motion, link, codec ->
  Hal; sim -> facade, Hal. No cycles.

Ticket 011 is the only place where firmware modules are wired together; this
is what lets motion, link and codec be developed in parallel without
shared mutable files.

### Design Rationale

- **Decision: freeze contracts in one solo ticket.** Context: 9 parallel
  tickets must agree on structs, message names and file layout. Alternative:
  let each ticket define its piece and reconcile later (merge conflicts,
  drift). Consequence: ticket 001 is larger and gates everything, but all
  later tickets only add files. Contract changes after 001 require a
  `throw_ticket_exception`, not a silent edit.
- **Decision: message-level seams inside the firmware core and the link
  client.** Motion and link consume/produce `messages.h` structs; bytes only
  appear in the codec and the facade. Alternative: build the codec first.
  Consequence: codec, motion and link run in parallel; byte-level agreement
  is proven in ticket 011 (C++) and 015 (Python vs real sim).
- **Decision: simulator links the `Firmware` facade, stub first.** Lets the
  sim ship in Group 2. Consequence: stepped/real-time behaviour tests of
  actual firmware move to ticket 011 and later.
- **Decision: ROS interface names settled in ticket 001** (spec 12 assigns
  them to the ROS node ticket; settled earlier because Groups 3's bridge and
  gateway depend on them). Ticket 012 verifies and may only propose changes
  via exception. Claim tokens ride in command messages; plain `cmd_vel`
  Twist is accepted only while no lease is held.
- **Decision: file-registered test runner.** `scripts/tests.d/NN-name.sh`
  scripts and per-directory CMake globbing mean tickets add files but never
  edit a shared registration list.
- **Decision: spec edits are serialised.** Only ticket 001 (sections 6, 14
  pointers) and ticket 017 (3.8 fold-in, 15 notes) edit
  `specification.md`; ticket 013 writes
  `docs/design/spec-addenda/wpilib-mapping.md`, which 017 folds in.

### Migration Concerns

None for users (greenfield). The old `romi_base` I2C package and
`romi_ros_fw` are parked under `legacy/` with `COLCON_IGNORE` by ticket 001;
`image/` and `deploy.sh` are untouched (bench issue). Group 3 and later
tickets are blocked on 001 and, where listed, on their Group 2 inputs;
merge order within a group is irrelevant because owned paths are disjoint.

## Revision

**Ticket 011 exception: the integrated firmware does not fit the ATmega32U4.**
Measured on the integrated core: flash 34,668 B vs the 28,672 B budget (5,996 B
over); static RAM 1,556 B vs 2,000 B (fits). Stub baseline 12,826 B, so the
core costs about 21.8 KB (motion about 10.6 KB on single-precision soft-float,
codec and receive path about 3.9 KB, link about 3.3 KB, static construction
about 1.4 KB, soft-float library about 1.8 KB). `-mcall-prologues` saves 1.06
KB and replacing `fmodf/sinf/cosf` in `pose.h` saves 0.63 KB; per-direction
codec and lighter static construction are estimated at about 1.5 KB; about
2.5 KB would remain.

Decision (team lead): no feature cuts, the budget is physical. Ticket 011's
functional integration is accepted now so the simulation tickets (015, 016) are
unblocked. The AVR size acceptance criterion moves from ticket 011 to new
**ticket 018**, which:

- moves the motion engine to integer/fixed-point arithmetic (no float in the
  AVR build if achievable);
- limits codec pack/unpack to the direction the 32U4 uses on AVR (thin `#if`
  exposure only);
- lightens static construction and applies size-oriented compiler flags
  (`-mcall-prologues`, section GC, `-fno-threadsafe-statics`);
- keeps behaviour identical within stated tolerances, with all stepped tests
  (motion, link, integration) still passing;
- keeps the host/sim build and the AVR build on the SAME source: the fixed-point
  engine is what the simulated robot runs, so there are no forked
  implementations.

Architectural effects: the module structure and frozen contract headers are
unchanged (fixed-point is internal to `firmware/core/src/motion`);
`firmware.h` `kStorageBytes` may change. Ticket 018 owns `firmware/core/src/**`
and depends on 011; 015 and 016 depend on 011 only, run concurrently with 018,
and treat `firmware/core` as read-only. Ticket 017 now also depends on 018
because it records the final size numbers. If fixed-point still does not fit,
018 throws an exception with numbers and the options (feature cuts).
Risk update: risk (1) below materialised and is now tracked in ticket 018.

**Revision (stakeholder request, 2026-11-27): ticket 019.** Square-tour charts
show wheel-speed overshoot and swing-back at stops, so ticket 019 tunes the
firmware wheel control loops inside `firmware/core/src/motion` (no wire or
contract change); it depends on 003 and 018 and its square-tour thresholds are
sequenced after 017 merges.

### Architecture Review (self, full)

- **Consistency**: sections match the ticket ownership table; spec sections
  cited agree with 14-16. Verdict item: ok.
- **Codebase alignment**: existing code is the I2C driver, which is parked,
  not extended. ok.
- **Design quality**: each module passes the one-sentence cohesion test;
  fan-out of `romi_base` is 4 (planner, link, interfaces, ROS). Facade is the
  only wiring point. ok.
- **Anti-patterns**: possible shotgun surgery if contracts change (mitigated:
  frozen + exception protocol); speculative generality avoided (no plugin
  layers beyond Hal, `MessageTransport`).
- **Risks**: (1) AVR size may fail once motion+link+codec are integrated,
  surfaced by ticket 011/017 rather than at the bench; (2) RobotPy arm64
  availability; (3) Docker pty behaviour: the sim real-time process runs in
  Linux containers, pty paths shared via a volume, noted in 005/017;
  (4) contracts written solo may be wrong: ticket 001's acceptance includes
  compiling and importing every stub from each consuming package.
- **Verdict: APPROVE WITH CHANGES** (the risks above are tracked in the
  named tickets).

## Use Cases

### SUC-001: Firmware core runs against a simulated robot
Parent: spec 15; supports UC-001..UC-008, UC-022

- **Actor**: Test runner / developer
- **Preconditions**: Core, codec and sim built on the host
- **Main Flow**: stepped tests drive Firmware via the sim Hal in virtual
  time; real-time `romi_sim` exposes two ptys
- **Postconditions**: firmware behaviour is observable with ground truth
- **Acceptance Criteria**:
  - [ ] Stepped integration tests pass for every rule of 5.5
  - [ ] `romi_sim` serves frames on both ptys

### SUC-002: Link discovery and configuration in simulation
Parent: UC-018, UC-019

- **Actor**: link client
- **Main Flow**: `auto` mode sends HELLO to both ptys, picks the ROMI answer
  (USB preferred), sends CONFIG
- **Acceptance Criteria**:
  - [ ] Discovery works with only USB, only UART and both
  - [ ] Non-ROMI device ignored; no-robot case retries

### SUC-003: Motion commands through the planner
Parent: UC-001..UC-008

- **Actor**: ROS client
- **Main Flow**: move_v, wheels_v, move_x, chains, replace, go_to, stop,
  estop produce expected motion judged against ground truth
- **Acceptance Criteria**:
  - [ ] Distances/headings within tolerance in simulation; estop latches

### SUC-004: ROS clients and competing drivers
Parent: UC-009, UC-010, UC-023

- **Actor**: autonomous node, remote node
- **Acceptance Criteria**:
  - [ ] Claim grants, renews, refuses others, lapses on silence
  - [ ] Odometry/Imu/JointState/Battery/Bump republished

### SUC-005: External program over HTTP/WebSocket
Parent: UC-011

- **Acceptance Criteria**:
  - [ ] A WS client drives the simulated robot; drop of connection stops it

### SUC-006: WPILib program drives the robot
Parent: UC-012, UC-013, UC-017

- **Acceptance Criteria**:
  - [ ] RobotPy sample drives the sim from a container, locally and over the
        network; disable/disconnect stops the robot; joystick data arrives

### SUC-007: Web page driving and camera
Parent: UC-014, UC-015, UC-016

- **Acceptance Criteria**:
  - [ ] Camera shown (or "no camera"); buttons and gamepad stream jogs;
        page close stops driving

### SUC-008: Safety and fault handling
Parent: UC-022

- **Acceptance Criteria**:
  - [ ] Corrupted link, dropped link mid-move, stalled wheel, push: robot
        stops or recovers as specified

### SUC-009: Provisioning identity
Parent: UC-020

- **Acceptance Criteria**:
  - [ ] CLI writes name/UID via the link client; sim announces them

### SUC-010: Firmware fits the 32U4
Parent: spec 13 task 3

- **Acceptance Criteria**:
  - [ ] AVR size check reports flash/RAM for the integrated firmware

## GitHub Issues

None.

## Definition of Ready

- [x] Sprint planning document is complete
- [x] Architecture review passed
- [x] Stakeholder has approved the sprint plan (stakeholder message
      directing the team lead to proceed)

## Tickets

| # | Title | Depends On | Group |
|---|-------|------------|-------|
| 001 | Scaffold and contracts | none | 1 (solo) |
| 002 | Frame codec (C++, Python, decoder tool) | 001 | 2 |
| 003 | Firmware core motion engine | 001 | 2 |
| 004 | Firmware core link, identity and telemetry | 001 | 2 |
| 005 | Simulated robot (plant, real-time pty process, Python helper) | 001 | 2 |
| 006 | Motion planner (pure Python) | 001 | 2 |
| 007 | Link client and provisioning CLI (pure Python) | 001 | 2 |
| 008 | Web pages and synthetic camera source | 001 | 2 |
| 009 | Vendor upstream WPILib Romi reference | 001 | 2 |
| 010 | Arduino sketch HAL and containerized AVR size check | 001 | 2 |
| 011 | Firmware core integration and stepped firmware-in-the-loop tests | 002, 003, 004, 005, 010 | 3 |
| 012 | romi_base ROS node, claim and telemetry republish | 001, 006, 007 | 3 |
| 013 | WPILib bridge and RobotPy container proof | 001, 009 | 3 |
| 014 | HTTP/WebSocket web gateway | 001, 008 | 3 |
| 015 | Link client and planner against real-time simulated robot with fault injection | 006, 007, 011 | 4 |
| 016 | romi_base node against the simulated robot in the ROS container | 011, 012 | 4 |
| 018 | Fit the firmware in the 32U4: fixed-point motion engine and size trims | 011 | 4 |
| 019 | Tune the wheel control loops: no overshoot, no swing-back | 003, 018 | 5 |
| 017 | One-command compose bring-up, end-to-end tests and run document | 013, 014, 015, 016, 018 | 5 |

Tickets within a group touch disjoint paths (each ticket lists its owned
paths) and can run in parallel worktrees. Groups 3 tickets 012, 013 and 014
need only Group 2 outputs and can start as soon as their listed
dependencies merge, even while 011 is still running. Contract files created
by ticket 001 (`hal.h`, `messages.h`, `engine.h`, `firmware.h`,
`protocol.json`, `messages.py`, `romi_link/{telemetry,api}.py`,
`romi_planner/api.py`, `romi_interfaces`, the two contract docs) are frozen;
changes go through `throw_ticket_exception`.
