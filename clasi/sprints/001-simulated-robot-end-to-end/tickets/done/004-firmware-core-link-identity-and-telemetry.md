---
id: "004"
title: "Firmware core link, identity and telemetry"
status: done
use-cases: [SUC-001, SUC-002, SUC-008, SUC-009]
depends-on: ["001"]
github-issue: ""
issue: firmware-core-link-and-telemetry.md
completes_issue: false
---
<!-- CLASI: Before changing code or making plans, review the SE process in CLAUDE.md -->

# Firmware core link, identity and telemetry

## Description

Implement `LinkLayer` (declared in `engine.h`) per spec 3.5, 9 and 14.2/14.4:
start-up `DEVICE:ROMI:robot:<name>:<uid8hex>` announcement on both ports;
`HELLO` reply on the port it arrived on; the port of the latest `HELLO` is the
active link and resets the sequence to 0; sequence handling (process when seq
differs from last, re-ack repeats), ACK for every command except JOG;
`SET_IDENTITY` stored in EEPROM via Hal (name, uid; defaults when blank);
TLM_FAST at the configured period (50 Hz default), TLM_SLOW ~1 Hz, SEG_DONE from
motion events, fault counters, impact and skid detection latched until reported
(peak recorded), never blocking on a port with no listener (drop or buffer
bounded, count overruns). Consumes decoded `messages.h` command structs and
text lines; produces report structs and text to per-port sinks; forwards motion
commands to a `MotionEngine` interface (use a test double here). No heap.

## Owned paths

`firmware/core/src/link/**`, `tests/cpp/link/**` (including a fake Hal and fake
`MotionEngine` under `tests/cpp/link/support/`). Must NOT edit `engine.h`,
`messages.h`, `hal.h`, `firmware.cpp`, CMake files.

## Acceptance Criteria

- [x] Announcement appears on both ports at begin(); `HELLO` answered on its own port; telemetry/ACKs go only to the active port; switching ports resets seq and is clean.
- [x] Sequence: repeat seq is not re-executed but re-ACKed; seq wraps 255->1; ACK echoes seq and status; TLM_FAST repeats last seq and status.
- [x] `SET_IDENTITY` persists across a new LinkLayer over the same fake EEPROM; the next announcement shows the new name/uid.
- [x] TLM_FAST field-by-field content test against a scripted `MotionState`/IMU; period follows CONFIG `tlm_period`; TLM_SLOW content (battery, buttons, counters, uptime).
- [x] Impact: acceleration beyond threshold not explained by commanded motion sets flag + count + peak, latched, cleared after a frame carrying it was sent; skid: gyro yaw rate vs wheel-implied rate disagreement likewise.
- [x] A port with a full/never-draining output never blocks `step()` (loop-overrun counter stays 0) and counts drops.
- [x] Reports carry their own report seq counter; SEG_DONE sent once, unacknowledged.
- [x] No heap; compiles under `-std=c++11 -fno-exceptions -fno-rtti`; sizeof(LinkCore) noted (104 bytes, 64-bit host build).

## Testing

- **Verification command**: `scripts/test-all.sh cpp` (doctest filter `link`).
