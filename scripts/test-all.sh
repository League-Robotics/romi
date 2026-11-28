#!/usr/bin/env bash
# scripts/test-all.sh [level|name]
#
# Runs every executable scripts/tests.d/NN-name.sh in order. Registration is by
# file: a ticket adds a script and never edits this runner.
#
#   scripts/test-all.sh            all levels
#   scripts/test-all.sh cpp        by name   (NN-cpp.sh; exact name wins, else
#   scripts/test-all.sh 10         by number  a name prefix up to the next '-',
#                                              so `avr` runs 40-avr-size.sh)
#
# Levels: 10 cpp, 20 python, 30 web (node; skipped without tests), 40 avr,
# 50 ros (docker), 55 wpilib, 60 pi-logic, 65 ros-sim, 70 e2e.
#
# A script exits 0 = pass, 77 = skipped (prints why), anything else = fail.
# Scripts run with the repository root as the working directory.
set -uo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
cd "$ROOT"
sel="${1:-}"

all=(scripts/tests.d/[0-9][0-9]-*.sh)
pick=()
if [ -z "$sel" ]; then
  pick=("${all[@]}")
else
  for f in "${all[@]}"; do   # exact match on number or name
    b="$(basename "$f" .sh)"; n="${b%%-*}"; name="${b#*-}"
    if [ "$sel" = "$n" ] || [ "$sel" = "$name" ] || [ "$sel" = "$b" ]; then pick+=("$f"); fi
  done
  if [ ${#pick[@]} -eq 0 ]; then
    for f in "${all[@]}"; do   # prefix match: avr -> avr-size
      b="$(basename "$f" .sh)"; name="${b#*-}"
      case "$name" in "$sel"-*) pick+=("$f");; esac
    done
  fi
  if [ ${#pick[@]} -eq 0 ]; then echo "test-all: no test script matches '$sel'" >&2; exit 2; fi
fi

failed=(); skipped=(); passed=()
for f in "${pick[@]}"; do
  [ -x "$f" ] || { echo "== skip (not executable): $f"; continue; }
  echo "== $f"
  "$f"; rc=$?
  case $rc in
    0) passed+=("$f");;
    77) skipped+=("$f");;
    *) failed+=("$f");;
  esac
done

echo
echo "passed: ${#passed[@]}  skipped: ${#skipped[@]}  failed: ${#failed[@]}"
for f in "${skipped[@]:-}"; do [ -n "$f" ] && echo "  skipped $f"; done
for f in "${failed[@]:-}"; do [ -n "$f" ] && echo "  FAILED  $f"; done
[ ${#failed[@]} -eq 0 ]
