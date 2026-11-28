#!/usr/bin/env bash
# Level 3b (Pi logic against the simulated robot): the real Python codec, link
# client and planner against `romi_sim` (the real firmware, real time, ptys),
# judged by the simulator's ground truth, with injected faults. No ROS needed.
# Needs a built romi_sim (ROMI_SIM_BIN, or build/cpp on macOS / build/linux in
# the container; it is built on demand when cmake is available). Skipped (77)
# when no romi_sim can be found or built.
set -uo pipefail
cd "$(dirname "$0")/../.."
if command -v uv >/dev/null 2>&1; then
  run=(uv run pytest)
elif python3 -c "import pytest" >/dev/null 2>&1; then
  run=(python3 -m pytest)   # the ROS container: no uv, PYTHONPATH carries the packages
else
  echo "SKIP: neither uv nor pytest available"; exit 77
fi
"${run[@]}" tests/integration/pi_logic -p no:cacheprovider --timeout 180 "$@"
