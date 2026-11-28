---
id: 018
title: 'Fit the firmware in the 32U4: fixed-point motion engine and size trims'
status: done
use-cases:
- SUC-010
- SUC-001
depends-on:
- '011'
github-issue: ''
issue: ''
completes_issue: false
---
<!-- CLASI: Before changing code or making plans, review the SE process in CLAUDE.md -->

# Fit the firmware in the 32U4: fixed-point motion engine and size trims

## Description

Ticket 011 integrated the real firmware core and everything behaves correctly
in simulation, but the AVR build does not fit: flash 34,668 B against the
28,672 B budget (5,996 B over); static RAM 1,556 B of 2,000 B (fits). The stub
baseline is 12,826 B, so the core costs about 21.8 KB: motion engine about
10.6 KB (single-precision soft-float), codec and receive path about 3.9 KB,
link layer about 3.3 KB, static construction about 1.4 KB, soft-float library
about 1.8 KB. Measured trims: `-mcall-prologues` saves 1.06 KB; replacing
`fmodf/sinf/cosf` in `pose.h` saves 0.63 KB; limiting codec pack/unpack to the
directions the 32U4 uses plus lighter static construction is estimated at
about 1.5 KB. That is still about 2.5 KB over, so the motion engine moves to
integer/fixed-point arithmetic. No feature cuts: the budget is physical.
The AVR size criterion moved here from ticket 011 (see sprint.md Architecture
revision). Spec 15.4, verification task 3.

Constraints:

- Behaviour identical within stated tolerances: all existing stepped tests
  (motion, link, integration) keep passing; any tolerance that must loosen is
  listed in this ticket with the measured before/after and a reason.
- The host/sim build and the AVR build compile the SAME source: no forked or
  `#ifdef`-duplicated implementations. Fixed-point types are used by both
  builds (host too), so the simulated robot exercises exactly what the 32U4
  runs. Narrow `#if` for per-direction codec exposure is allowed.
- Aim for no float in the AVR build; any remaining float use is listed with its
  flash cost.

## Files to create or modify

Owned (this ticket only, nothing else running touches them except as noted):

- `firmware/core/src/**` (motion engine to fixed-point: `motion/*`,
  including `pose.h` trig via lookup table or CORDIC-style integer routines;
  codec per-direction pack/unpack; link layer and static construction trims)
- `firmware/core/include/romi_fw/firmware.h` -- `kStorageBytes` only (all other
  public contract headers stay frozen; raise an exception if a contract change
  is truly needed)
- `firmware/arduino/**` (compiler flags in the build script, e.g.
  `-mcall-prologues`, `-ffunction-sections -fdata-sections -Wl,--gc-sections`,
  `-fno-threadsafe-statics`; `size_budget.json` is NOT relaxed)
- `tests/cpp/motion/**`, `tests/cpp/link/**`, `tests/cpp/integration/**`
  (adapt tolerances/fixtures only as listed above; add fixed-point unit tests
  for any new arithmetic helper: saturation, rounding, range)

Must NOT edit `sim/**`, `python/**`, `ros/**`, `protocol/**`, `messages.h`,
`hal.h`, `engine.h`, `docs/design/specification.md`. Tickets 015 and 016 run
concurrently and only read `firmware/core`; they must not edit it.

## Acceptance Criteria

- [x] `scripts/test-all.sh avr` passes for real: flash <= 28,672 B (stretch: at least ~1 KB headroom, <= 27,600 B) and static RAM within the 2,000 B budget; `size_budget.json` unchanged.
- [x] `scripts/test-all.sh cpp` passes: all 140 existing C++ cases (including the 33 firmware-in-the-loop integration cases) still green.
- [x] `uv run pytest python/romi_simtools` passes (real-time sim smoke test with the new engine).
- [x] Motion engine arithmetic is integer/fixed-point; the AVR map/`avr-nm` shows no (or a documented, minimal) soft-float library; unit tests cover the fixed-point helpers (range, rounding, saturation, trig table accuracy vs `double` within a stated bound).
- [x] Segment landing accuracy, heading, timing (5.2) and every 5.5 rule test behave as before; any changed tolerance is recorded in this ticket with before/after numbers.
- [x] Host/sim and AVR builds use the same source files; a check (script or CI assertion) confirms no file under `firmware/core/src` is compiled only for one target except documented thin `#if` guards (list them).
- [x] Final flash/RAM numbers and a per-module breakdown (motion, codec, link, static init, libs, sketch HAL) recorded in this ticket, with the size progression after each trim step (call-prologues, pose trig, codec per direction, static construction, fixed-point).
- [x] If it still cannot fit after fixed-point conversion: stop and `throw_ticket_exception` with the numbers, the remaining largest contributors, and the options (feature cuts) instead of relaxing the budget or hiding the failure.

## Implementation Plan

1. Re-measure and record the baseline; apply the cheap measured trims first
   (`-mcall-prologues`, pose trig replacement, per-direction codec, lighter
   static construction) and record each step's size.
2. Convert the motion engine in slices (profile timing, wheel loop, yaw fusion,
   pose, segment accounting), running the stepped motion and integration tests
   after each slice; choose Q-formats per quantity and document ranges and
   overflow handling (use 32-bit intermediates; 64-bit multiplies are costly on
   AVR, avoid in hot paths).
3. Re-run avr size, cpp, simtools; record numbers.

## Testing

- **Existing tests to run**: `scripts/test-all.sh cpp`, `uv run pytest python/romi_simtools`.
- **New tests to write**: fixed-point helper tests under `tests/cpp/motion/`; any added tolerance regression tests.
- **Verification command**: `scripts/test-all.sh avr && scripts/test-all.sh cpp && uv run pytest python/romi_simtools`


## Implementation notes

**Result: flash 26,914 B of 28,672 (1,758 B headroom, stretch goal met), static RAM
1,272 B of 2,000; `size_budget.json` unchanged. No floating point and no malloc in the
image (enforced by the size check, see below).** `scripts/test-all.sh avr`, `scripts/test-all.sh cpp`
(153 cases = the 140 existing + 13 new) and `uv run pytest python/romi_simtools` (28) all pass.

### Size progression (flash bytes, each step measured on the integrated firmware)

| step | flash | delta |
| --- | --- | --- |
| baseline (ticket 011, float engine) | 34,668 | |
| motion engine to integer/fixed-point (pose trig by table, no fmod/sin/cos/sqrt, kStorageBytes 700 -> 712) | 34,488 | -180 |
| `-mcall-prologues` (default in build-size-check.sh) | 33,430 | -1,058 |
| class-specific no-op `operator delete` in MotionCore, LinkCore, HalRomi32U4: the deleting destructors behind the virtual dtors dragged in malloc+free (~0.45 KB) | 32,820 | -610 |
| static construction: all state of MotionCore / LinkCore in a POD base, value-initialised (one zeroing loop instead of a member-by-member initialiser list) | 32,136 | -684 |
| codec per direction: `pack` of commands and `unpack` of reports compiled out on AVR (`#if defined(__AVR__)`) | 30,960 | -1,176 |
| HAL: vendored subset of the Pololu Romi32U4 library (motors, encoders, FastGPIO, USBPause) instead of `#include <Romi32U4.h>`: an Arduino library links as a whole, so the buzzer (Timer4 ISR + note parser, ~1.5 KB) and pushbutton classes came along; buttons/LEDs/battery are now a few lines in the HAL | 28,950 | -2,010 |
| HAL: bare polled TWI master for the IMU instead of the Arduino Wire library (also frees 216 B of RAM) | 26,962 | -1,988 |
| `kStorageBytes` re-measured, minor | 26,914 | -48 |

Findings worth knowing:

- **Fixed point on the 32U4 is not smaller than float by itself.** 32-bit integer code
  (loads/stores of 4-byte members, `__divmodsi4`, 64-bit-safe helpers) is as bulky as the soft-float
  calls: the motion engine is 11.8 KB either way; what the conversion buys is dropping the
  soft-float library (~1.8 KB), net of slightly larger engine code.
  Counterfactual measured in a scratch copy: the old float motion core with ALL the other trims
  above builds to 28,262 B (410 B headroom, RAM 1,372 B); the fixed-point engine is 1,348 B smaller.
- A float-free image is now enforced: `build-size-check.sh` fails if any `__*sf*`/`__*df*`/`__fp_*`,
  `fmod`, `sqrt`, `sin`, `cos` symbol is linked.
- Compiler flag experiments (via `ROMI_AVR_EXTRA_FLAGS`; nothing adopted except `-mcall-prologues`):
  `-fno-tree-dominator-opts` -168, `-fno-tree-fre` -58, everything else within +-100 or worse
  (`-fno-inline` +1,100, `-fno-gcse` +400). LTO, `-ffunction-sections`, `-fdata-sections`,
  `-fno-threadsafe-statics` and linker `--gc-sections` were already applied by the board package
  (verified in compile_commands.json); backend `-f` flags passed at compile time do not reach LTO codegen.

### Final per-module breakdown (flash, bytes, from `build/avr/avr-nm.txt`)

| module | bytes |
| --- | --- |
| motion engine (MotionCore + fixed.cpp + 182 B sine table in PROGMEM) | 11,808 |
| Arduino core: USB CDC, Serial1, timers, ISRs (unavoidable) | 5,055 |
| link layer (LinkCore) | 3,110 |
| facade + codec (pump, send_report, parser, crc, cobs, pack/unpack of the used direction) | 2,960 |
| sketch HAL (hal_romi32u4, vendored motors + encoders ISR, TWI) | 1,986 |
| static construction | 662 |
| libgcc / startup | 430 |
| other | 470 |
| soft-float library | 0 |

RAM 1,272 B (.data 246 + .bss 1,026): the Firmware object is 712 B (MotionCore, LinkCore, two stream
parsers, one tx scratch); the rest is the Arduino core (USB and Serial1 buffers).

### Fixed-point design (firmware/core/src/motion/fixed.h documents the units)

- Velocity "vq" = mm/s x 4096 (int32); distance = nm (exact: encoder counts x count_len_nm);
  time = us; heading change = micro-degrees; pose x, y 0.1 mm and yaw 0.01 deg as on the wire,
  with nm / micro-degree remainders so tiny steps are not lost. Rates are "per 2^20 us".
  Gains are Q-format constants built at compile time by `Q()`; `static_assert`s pin them so the
  AVR (32-bit double) and host (64-bit double) compilers produce identical integers.
- Helpers (fixed.cpp): `mulshr` (32x32->64 via four 16x16 products, rounded, saturating),
  `muldiv` (64/32 restoring division, saturating), `isqrt32`, `sin_q15`/`cos_q15` (91-entry quarter
  wave table in flash, linear interpolation, error < 7e-5 of full scale = 0.07 mm per metre).
  No int64 anywhere (no `__muldi3`/`__divdi3` linked).
- Planner: closed form kept (rule 5.5(1) uses `isqrt32` on a (mm/s)^2 x 64 radicand); the
  float planner is kept in `tests/cpp/motion/test_fixed_engine.cpp` as the reference of a
  6,000-case random sweep (times within 1.5e-3 relative / 2 us, rates 1e-4, overshoot 0.1 mm).
- Saturations documented in motion_params.h: CONFIG count_len capped at 100 mm/count and
  track_width at 4 m internally (physical values are far inside); planned times cap at ~18 min;
  battery scale clamped to 0.25..4x. All other CONFIG echo values are untouched.
- `#if` guards in firmware/core (the complete list, enforced by `firmware/arduino/check-single-source.sh`,
  which `build-size-check.sh` runs): `codec/pack.cpp` (per-direction pack/unpack), `motion/fixed.cpp`
  (PROGMEM sine table), `include/romi_fw/firmware.h` (`kStorageBytes`). The AVR build compiles every
  `firmware/core/src/**/*.cpp` (9 files) except `contract_check.cpp`, which defines nothing; the host
  build compiles all 10.

### Tolerances and tests

- No behavioural assertion was loosened or removed. All 140 existing cases pass unchanged except
  `tests/cpp/motion/test_profile.cpp`, whose API calls were converted to the planner's integer units
  (the assertions keep their meaning). Resolution-driven differences there: the overshoot is an integer in
  0.1 mm units, so `Approx(40 mm)` at epsilon 0.001 became `Approx(400 units)` at epsilon 0.002 (0.8 units);
  float `Approx` defaults became explicit epsilons 1e-5..1e-6.
- New: `tests/cpp/motion/test_fixed.cpp` (mulshr/muldiv vs an exact 128-bit reference over 20,000
  random operands each, rounding and saturation corners, isqrt, sine/cosine accuracy over the full circle
  and wrap, unit conversions) and `tests/cpp/motion/test_fixed_engine.cpp` (planner vs float reference,
  circle pose integration vs double, heading beyond 360 degrees, sub-unit remainders, wheel PI gains,
  saturation, anti-windup, integral clamp).

### Not verified (no hardware or AVR simulator here)

- The bare TWI master and the vendored motor/encoder/button/LED code compile and link but are
  unverified on a real board (the whole HAL was already marked UNVERIFIED in ticket 010). A failing IMU
  degrades to the encoder-only yaw path (FLAG_IMU_FAULT), it cannot stall the loop (every TWI wait is
  bounded at ~2 ms).
- Control-cycle execution time on the 32U4 is not measured. By operation count a 10 ms cycle costs on the
  order of 1.5-2.5 ms (about 18 `mulshr`, 15 32-bit divisions, 2 sin/cos); the float version was similar. The
  64-byte Serial1 receive buffer holds 2.5 ms of traffic at 250 kbaud, so if hardware shows `rx_overruns`
  raise `SERIAL_RX_BUFFER_SIZE` (RAM headroom is about 700 B).
