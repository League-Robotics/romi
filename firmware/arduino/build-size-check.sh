#!/usr/bin/env bash
# Compile the Romi 32U4 sketch (firmware/arduino/romi_fw + firmware/core) in a
# container, report flash and static RAM against size_budget.json, write
# build/size-report.json, exit non-zero if a budget is exceeded.
#
#   firmware/arduino/build-size-check.sh
#
# Toolchain: docker/avr (arduino-cli, pololu-a-star:avr@5.1.0), image romi-avr
# (override with ROMI_AVR_IMAGE; built on first use). The HAL uses a vendored
# subset of the Pololu Romi32U4 library (firmware/arduino/pololu), not the
# library itself, so its buzzer/LCD/pushbutton code is not linked.
# Core sources are whatever firmware/core contains now; re-run after changes.
# Size flags (ticket 018): -mcall-prologues on top of the board's -Os -flto
# -ffunction-sections -fdata-sections -fno-threadsafe-statics (and linker
# --gc-sections). Also enforced here: one source for host and AVR
# (check-single-source.sh) and no floating point in the image.
# Extra compiler flags for experiments: ROMI_AVR_EXTRA_FLAGS='-fno-tree-fre'.
# Per-symbol sizes of the last build: build/avr/avr-nm.txt (avr-nm --size-sort -S -C).
# Exit: 0 ok, 1 over budget, 2 build/usage error, 77 no docker.
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
IMAGE="${ROMI_AVR_IMAGE:-romi-avr}"
command -v docker >/dev/null 2>&1 || { echo "SKIP: docker not available"; exit 77; }
docker info >/dev/null 2>&1 || { echo "SKIP: docker daemon not running"; exit 77; }
if ! docker image inspect "$IMAGE" >/dev/null 2>&1; then
  echo "building image $IMAGE ..." >&2
  docker build -t "$IMAGE" "$ROOT/docker/avr" >&2
fi

"$ROOT/firmware/arduino/check-single-source.sh" >/dev/null || { "$ROOT/firmware/arduino/check-single-source.sh"; exit 2; }
OUT="$ROOT/build/avr"
rm -rf "$OUT"; mkdir -p "$OUT"
# Stage the sketch: arduino-cli only compiles inside the sketch folder, so the
# HAL and the portable core are copied in (core under src/, compiled
# recursively; its headers are put on the include path).
S="$OUT/stage/romi_fw"
mkdir -p "$S/src"
cp "$ROOT"/firmware/arduino/romi_fw/romi_fw.ino "$S/"
cp "$ROOT"/firmware/arduino/hal_romi32u4.h "$ROOT"/firmware/arduino/hal_romi32u4.cpp "$S/"
# Vendored subset of the Pololu Romi32U4 library (motors, encoders, FastGPIO): see
# firmware/arduino/pololu/README.md. Sketch-local, so the library is not linked.
cp "$ROOT"/firmware/arduino/pololu/*.h "$ROOT"/firmware/arduino/pololu/*.cpp "$S/"
cp -R "$ROOT"/firmware/core/include "$S/src/include"
# The core's own files (sources AND private headers: link/, motion/ headers are
# included as "motion/profile.h" etc., so src/core is on the include path),
# minus the host-only contract_check.cpp (no code).
mkdir -p "$S/src/core"
cp -R "$ROOT"/firmware/core/src/. "$S/src/core/"
rm -f "$S/src/core/contract_check.cpp"
cp "$ROOT/firmware/arduino/size_budget.json" "$OUT/"

docker run --rm -e ROMI_AVR_EXTRA_FLAGS -v "$OUT":/out -w /out/stage "$IMAGE" bash -euc '
  arduino-cli compile --fqbn pololu-a-star:avr:a-star32U4 \
    --build-property "compiler.cpp.extra_flags=-I/out/stage/romi_fw/src/include -I/out/stage/romi_fw/src/core -fno-rtti -fno-exceptions -std=gnu++11 -Wall -mcall-prologues ${ROMI_AVR_EXTRA_FLAGS:-}" \
    --build-path /out/build --output-dir /out/bin romi_fw || true
  # arduino-cli refuses to emit output (and exits non-zero) when the image is
  # too big, but the linked ELF is still in the build path: measure that, so an
  # over-budget image is reported with numbers instead of as a build error.
  ELF=/out/build/romi_fw.ino.elf
  [ -s "$ELF" ] || exit 2
  BIN=$(dirname "$(ls /root/.arduino15/packages/arduino/tools/avr-gcc/*/bin/avr-size | head -1)")
  "$BIN/avr-size" -A "$ELF" > /out/avr-size.txt
  "$BIN/avr-nm" --size-sort -S -C "$ELF" > /out/avr-nm.txt || true
  cat /out/avr-size.txt
' 2>&1 | tee "$OUT/build.log" | tail -40
[ -s "$OUT/avr-size.txt" ] || { echo "build failed (see $OUT/build.log)" >&2; exit 2; }

# One source for host/sim and AVR: same file set, only the documented guards.
"$ROOT/firmware/arduino/check-single-source.sh" "$OUT/build/compile_commands.json" || exit 2

# No floating point on the 32U4 (ticket 018): any soft-float or libm routine in
# the image means a float operation crept into firmware/core, and the library
# (about 2 KB) comes with it.
FLOATSYMS="$(awk '$3 ~ /^[TtWw]$/ {print $4}' "$OUT/avr-nm.txt" \
  | grep -E '^(__[a-z]+sf[a-z0-9]*|__[a-z]+df[a-z0-9]*|__fp_[a-z0-9]+|fmod|fmodf|sqrt|sqrtf|sin|sinf|cos|cosf)$' || true)"
if [ -n "$FLOATSYMS" ]; then
  echo "FLOATING POINT in the AVR image (not allowed, see ticket 018):" >&2
  echo "$FLOATSYMS" >&2
  exit 1
fi
echo "no floating point in the AVR image"

mkdir -p "$ROOT/build"
python3 - "$OUT/avr-size.txt" "$ROOT/firmware/arduino/size_budget.json" "$ROOT/build/size-report.json" <<'PY'
import json, re, sys
size_txt, budget_path, report_path = sys.argv[1:4]
sec = {}
for line in open(size_txt):
    m = re.match(r"^(\.\w+)\s+(\d+)\s+(\d+)", line)
    if m:
        sec[m.group(1)] = int(m.group(2))
budget = json.load(open(budget_path))
flash = sec.get(".text", 0) + sec.get(".data", 0)
ram = sec.get(".data", 0) + sec.get(".bss", 0) + sec.get(".noinit", 0)
fb, rb = budget["flash_budget_bytes"], budget["ram_budget_bytes"]
report = {
    "board": budget["board"],
    "flash_used": flash, "flash_budget": fb, "flash_ok": flash <= fb,
    "ram_used": ram, "ram_budget": rb, "ram_ok": ram <= rb,
    "sections": sec,
}
json.dump(report, open(report_path, "w"), indent=2)
print("flash: %d / %d B (%.1f%%)  %s" % (flash, fb, 100.0 * flash / fb, "ok" if flash <= fb else "OVER BUDGET"))
print("RAM  : %d / %d B (%.1f%%)  %s" % (ram, rb, 100.0 * ram / rb, "ok" if ram <= rb else "OVER BUDGET"))
sys.exit(0 if report["flash_ok"] and report["ram_ok"] else 1)
PY
