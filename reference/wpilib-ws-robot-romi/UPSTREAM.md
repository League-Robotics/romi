# Upstream provenance: wpilib-ws-robot-romi

Reference material only. It is not built, run, or linked into any Romi build.
Treat it as untrusted third-party code.

| Item | Value |
|------|-------|
| URL | https://github.com/wpilibsuite/wpilib-ws-robot-romi |
| Commit | `8948c99a28514a021538def4f34e918a5afa1f0d` (short `8948c99`, committed 2022-12-01) |
| Version | 1.4.0 (`package.json`) |
| Retrieved | 2026-11-27 |
| Method | `git clone`, `git checkout 8948c99`, tree copied without `.git` |

## Licence situation

- `package.json` declares `"license": "ISC"`.
- There is **no LICENSE file** anywhere in the upstream tree, so the ISC
  declaration is the only licence statement for the project's own code, and
  no copyright holder or year is recorded.
- Bundled library `firmware/lib/ServoT3` (version 1.1.3, Michael Margolis and
  Arduino): the source headers (`src/ServoT3.h`, `src/*/Servo.cpp`) and
  `README.adoc` carry a **GNU LGPL v2.1 or later** notice (Copyright 2009
  Michael Margolis, 2013 Arduino LLC). This is NOT ISC. Status: resolved as
  LGPL-2.1-or-later per those headers; `library.properties` has no licence
  field. Consequence: do not copy ServoT3 into Romi firmware sources without
  honouring LGPL terms. Romi should not need it (it is a servo timer library).
- Other files (images, docs, `package-lock.json`) have no stated terms beyond
  the repository-level ISC declaration.
- Practical stance: this tree is vendored for reading. Ideas and channel
  mappings may inform ticket 013; avoid verbatim copying of code into the Romi
  codebase without first resolving the missing LICENSE file with the upstream.

## Exclusions and size

- No `.git` directory. Nothing else was excluded: the largest files are
  `package-lock.json` (about 215 KB) and `firmware/romi-pins.jpg`; no
  generated or binary build output exists upstream. Images under `resources/`
  and `firmware/` were kept.
- Size of vendored tree (without `.git`): about 1.5 MB (du -sk: 1528 KB), of which
  `UPSTREAM.md` is a few KB.

## Quick index for ticket 013 (paths relative to this directory)

- **HALSim channel mapping**: `src/robot/romi-robot.ts`. It implements the
  `WPILibWSRobotBase` hooks (`setPWMValue`, `setDIOValue`/`getDIOValue`,
  `registerEncoder`/`getEncoderCount`/`resetEncoder`, `setAnalogOutVoltage`,
  gyro and accelerometer via `RomiGyro` and `RomiAccelerometer`). Onboard DIO
  assignment table `ROMI_ONBOARD_DIO` is near the top (DIO 0 button A, 1 and 2
  buttons B/C with green/red LEDs, 3 yellow LED, 4-7 encoder A/B pairs; left
  encoder 4/5, right 6/7, see `registerEncoder`). `src/robot/romi-gyro.ts` and
  `src/robot/romi-accelerometer.ts` map IMU axes. The HALSim WebSocket JSON
  message encoding itself lives in the external npm package
  `@wpilib/wpilib-ws-robot` (see `package.json`), which is NOT vendored.
  `src/index.ts` and `src/robot/romi-config.ts` show wiring and configuration.
- **LSM6 IMU driver**: `src/robot/devices/core/lsm6/lsm6.ts` (register map,
  `DS33_WHO_ID = 0x69`, init and FIFO reads) and `lsm6-settings.ts`
  (range and data-rate settings); I2C plumbing in `src/device-interfaces/i2c/`.
  Hardware tester: `src/__examples__/lsm6-tester.ts`.
- **Pin-config firmware pattern**: `firmware/src/main.cpp`, functions
  `configureBuiltins()` and `configureIO()` (config registers written by the
  Pi through the shared buffer, bit layouts documented in comments, pin modes
  applied with `pinMode`); buffer layout in `firmware/include/shmem_buffer.h`
  and its JS twin `src/robot/romi-shmem-buffer.ts` (`sharedmem.json`,
  `generate-buffer.js`). Pin diagrams: `firmware/romi-pinout.png`,
  `firmware/romi-pins.jpg`.
- **Low-voltage cutoff**: `firmware/include/low_voltage_helper.h` (threshold
  `kMinOperatingMV = 5550` mV, `kLVCountThreshold = 500` update cycles) and
  `firmware/src/low_voltage_helper.cpp` (four-state hysteresis, buzzer alert);
  used from `firmware/src/main.cpp` (`lvHelper.update(battMV)`, motors held off
  while `isLowVoltage()`, battery reported in `batteryMillivolts`).
