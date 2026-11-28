---
id: "010"
title: "Arduino sketch HAL and containerized AVR size check"
status: in-progress
use-cases: [SUC-010]
depends-on: ["001"]
github-issue: ""
issue: arduino-sketch-and-size-check.md
completes_issue: true
---
<!-- CLASI: Before changing code or making plans, review the SE process in CLAUDE.md -->

# Arduino sketch HAL and containerized AVR size check

## Description

Spec 15.1 and 15.4, verification task 3. The thin 32U4 implementation of
`romi_fw::Hal` plus main loop, and a Docker build that compiles it for the
Romi 32U4 and reports flash/RAM, failing over budget. Compiles against
whatever `firmware/core` currently contains (the stub facade until 011).

## Owned paths

`firmware/arduino/**` (sketch `romi_fw/romi_fw.ino`, `hal_romi32u4.cpp/.h`,
`size_budget.json`, build script `build-size-check.sh`), `docker/avr/**`,
`scripts/tests.d/40-avr-size.sh` (new). Must NOT edit `firmware/core/**`.

## Acceptance Criteria

- [ ] Hal implementation: motors (Pololu Romi 32U4 pins/direction), quadrature encoders (pin-change interrupts), LSM6DS33 as I2C master (address 0x6B, flagged UNVERIFIED), USB serial (CDC, never blocks without a listener) and hardware UART at 250,000 baud, EEPROM, battery, buttons, LEDs, `micros()/millis()`; the sketch main loop only calls `Firmware::begin()/step()`.
- [ ] Never opens/reacts to 1200 baud beyond the stock bootloader behaviour; no heap use in the sketch.
- [ ] `docker/avr/Dockerfile` (arm64-capable) with the AVR toolchain (arduino-cli with the Pololu A-Star/Romi 32U4 board package, or avr-gcc plus Arduino core; implementer chooses and documents); `firmware/arduino/build-size-check.sh` compiles `-Os -std=gnu++11 -fno-exceptions -fno-rtti`, parses avr-size, prints flash and RAM (data+bss) used vs budget in `size_budget.json` (flash <= 28672 B minus bootloader allowance; static RAM target <= 2000 B leaving stack), exits non-zero if exceeded, writes `build/size-report.json`.
- [ ] `scripts/tests.d/40-avr-size.sh` runs it (skips with a clear message if docker is unavailable).
- [ ] Reports the numbers for the current (stub) core in the ticket; documents how to re-run on the integrated core (ticket 011 requires it passes).

## Testing

- **Verification command**: `scripts/test-all.sh avr` (docker required).
