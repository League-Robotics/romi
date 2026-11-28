#!/usr/bin/env bash
# One source for host/sim and AVR (ticket 018). Fails if firmware/core has
# target-dependent code outside the documented thin guards.
#
#   firmware/arduino/check-single-source.sh [path/to/compile_commands.json]
#
# 1. Every `__AVR__` / `ARDUINO` conditional under firmware/core must be in a
#    file of the allow-list below (each is a thin guard, listed with why).
# 2. With a compile_commands.json from the AVR build (build-size-check.sh passes
#    it), the .cpp files compiled for the 32U4 must be exactly the files the
#    host build compiles (every firmware/core/src/**/*.cpp, see CMakeLists.txt)
#    except contract_check.cpp, which defines nothing.
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
cd "$ROOT"

# Documented guards:
#   firmware/core/src/codec/pack.cpp   per-direction pack/unpack (32U4 sends reports,
#                                       receives commands: the other direction is compiled out)
#   firmware/core/src/motion/fixed.cpp  PROGMEM placement of the sine table
#   firmware/core/include/romi_fw/firmware.h  kStorageBytes (object size differs: 2-byte pointers)
ALLOWED="firmware/core/src/codec/pack.cpp
firmware/core/src/motion/fixed.cpp
firmware/core/include/romi_fw/firmware.h"

bad=0
while IFS= read -r f; do
  if ! grep -qxF "$f" <<<"$ALLOWED"; then
    echo "check-single-source: target-dependent code in $f (not in the allow-list)" >&2
    grep -nE '__AVR__|ARDUINO' "$f" >&2
    bad=1
  fi
done < <(grep -rlE '__AVR__|ARDUINO' firmware/core || true)
if grep -rnE '(^|[^_[:alnum:]])ROMI_FW_(HOST|SIM)_ONLY' firmware/core >/dev/null 2>&1; then
  echo "check-single-source: host-only conditionals are not allowed in firmware/core" >&2
  bad=1
fi

if [ $# -ge 1 ]; then
  python3 - "$1" "$ROOT" <<'PY' || bad=1
import json, os, sys
cc, root = sys.argv[1], sys.argv[2]
core = set()
for d, _, files in os.walk(os.path.join(root, "firmware/core/src")):
    for f in files:
        if f.endswith(".cpp"):
            core.add(os.path.relpath(os.path.join(d, f), os.path.join(root, "firmware/core/src")))
built = set()
for e in json.load(open(cc)):
    p = e["file"]
    marker = "/src/core/"
    if marker in p:
        built.add(p.split(marker, 1)[1])
missing = core - built - {"contract_check.cpp"}
extra = built - core
if missing or extra or "contract_check.cpp" in built:
    print("check-single-source: AVR build differs from the host build: missing %s extra %s"
          % (sorted(missing), sorted(extra)), file=sys.stderr)
    sys.exit(1)
print("single source: %d core files compiled for the 32U4 = host set minus contract_check.cpp" % len(built))
PY
fi
[ $bad -eq 0 ] || exit 1
echo "single source: ok"
