---
id: "010"
title: "Arduino sketch HAL and containerized AVR size check"
status: done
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

- [x] Hal implementation: motors (Pololu Romi 32U4 pins/direction), quadrature encoders (pin-change interrupts), LSM6DS33 as I2C master (address 0x6B, flagged UNVERIFIED), USB serial (CDC, never blocks without a listener) and hardware UART at 250,000 baud, EEPROM, battery, buttons, LEDs, `micros()/millis()`; the sketch main loop only calls `Firmware::begin()/step()`.
- [x] Never opens/reacts to 1200 baud beyond the stock bootloader behaviour; no heap use in the sketch.
- [x] `docker/avr/Dockerfile` (arm64-capable) with the AVR toolchain (arduino-cli with the Pololu A-Star/Romi 32U4 board package, or avr-gcc plus Arduino core; implementer chooses and documents); `firmware/arduino/build-size-check.sh` compiles `-Os -std=gnu++11 -fno-exceptions -fno-rtti`, parses avr-size, prints flash and RAM (data+bss) used vs budget in `size_budget.json` (flash <= 28672 B minus bootloader allowance; static RAM target <= 2000 B leaving stack), exits non-zero if exceeded, writes `build/size-report.json`.
- [x] `scripts/tests.d/40-avr-size.sh` runs it (skips with a clear message if docker is unavailable).
- [x] Reports the numbers for the current (stub) core in the ticket; documents how to re-run on the integrated core (ticket 011 requires it passes).

## Testing

- **Verification command**: `scripts/test-all.sh avr` (docker required).

## Implementation notes

- Toolchain: `docker/avr/Dockerfile` (debian bookworm, arduino-cli 1.1.1,
  `arduino:avr` + `pololu-a-star:avr@5.1.0`, Romi32U4 library 1.0.3; arm64 native).
  Image `romi-avr` (override `ROMI_AVR_IMAGE`), built on first use.
- Re-run (also on the integrated core, ticket 011): `scripts/test-all.sh avr` or
  `firmware/arduino/build-size-check.sh`; report in `build/size-report.json`,
  budget in `firmware/arduino/size_budget.json`. The script stages sketch + HAL +
  `firmware/core` (headers and all `.cpp` except `contract_check.cpp`) into
  `build/avr/stage` since arduino-cli compiles only inside the sketch folder.
- Numbers for the current STUB core: flash 12826 / 28672 B (44.7%); static RAM
  (data+bss) 2268 / 2000 B: OVER. Cause: the stub's `Firmware::storage_` is
  1536 B and the Arduino/HAL baseline (USB CDC, Serial1, Wire, library) is about
  724 B, so the core's `kStorageBytes` plus the rest must fit in ~1276 B for the
  budget to pass. `40-avr-size.sh` reports but does not fail on over-budget while
  `firmware.cpp` still contains "STUB facade"; enforcement starts automatically
  when ticket 011 replaces it. Ticket 011 must size `kStorageBytes` to <= ~1270 B
  (or trim buffers, e.g. SERIAL_*_BUFFER_SIZE) to pass.
- Motor duty +/-1000 is scaled to the library's +/-300; encoders are extended
  from the library's int16 to int32 in the HAL (call at >= ~100 Hz). IMU is raw
  Wire master at 0x6B (UNVERIFIED), 1.66 kHz, +/-245 dps, +/-2 g, retried every 1 s
  if absent. USB write accepts 0 bytes when no host has the port open (DTR low).
