#!/usr/bin/env bash
# Compile the Romi 32U4 sketch (firmware/arduino/romi_fw + firmware/core) in a
# container, report flash and static RAM against size_budget.json, write
# build/size-report.json, exit non-zero if a budget is exceeded.
#
#   firmware/arduino/build-size-check.sh
#
# Toolchain: docker/avr (arduino-cli, pololu-a-star:avr@5.1.0, Romi32U4 lib),
# image romi-avr (override with ROMI_AVR_IMAGE; built on first use).
# Core sources are whatever firmware/core contains now: re-run this after the
# core changes (ticket 011 requires it to pass on the integrated core).
# Extra compiler flags for experiments: ROMI_AVR_EXTRA_FLAGS='-mcall-prologues'.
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

OUT="$ROOT/build/avr"
rm -rf "$OUT"; mkdir -p "$OUT"
# Stage the sketch: arduino-cli only compiles inside the sketch folder, so the
# HAL and the portable core are copied in (core under src/, compiled
# recursively; its headers are put on the include path).
S="$OUT/stage/romi_fw"
mkdir -p "$S/src"
cp "$ROOT"/firmware/arduino/romi_fw/romi_fw.ino "$S/"
cp "$ROOT"/firmware/arduino/hal_romi32u4.h "$ROOT"/firmware/arduino/hal_romi32u4.cpp "$S/"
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
    --build-property "compiler.cpp.extra_flags=-I/out/stage/romi_fw/src/include -I/out/stage/romi_fw/src/core -fno-rtti -fno-exceptions -std=gnu++11 -Wall ${ROMI_AVR_EXTRA_FLAGS:-}" \
    --build-path /out/build --output-dir /out/bin romi_fw
  AVRSIZE=$(ls /root/.arduino15/packages/arduino/tools/avr-gcc/*/bin/avr-size | head -1)
  "$AVRSIZE" -A /out/bin/romi_fw.ino.elf > /out/avr-size.txt
  cat /out/avr-size.txt
' 2>&1 | tee "$OUT/build.log" | tail -40
[ -s "$OUT/avr-size.txt" ] || { echo "build failed (see $OUT/build.log)" >&2; exit 2; }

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
