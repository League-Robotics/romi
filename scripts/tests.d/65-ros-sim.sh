#!/usr/bin/env bash
# Level 4 (ROS + simulated robot, spec 16): the real romi_base node against the
# real firmware core in the real-time romi_sim process (ptys), all in ONE
# container (a pty symlink dangles in another one). Builds romi_sim (build/linux)
# and the ROS packages, then runs tests/integration/ros (pytest) judged against
# the simulator's ground truth. Needs docker; skipped (exit 77) without it.
set -euo pipefail
cd "$(dirname "$0")/../.."
command -v docker >/dev/null 2>&1 || { echo "SKIP: docker not available"; exit 77; }
# LOCALHOST: single-container level; other containers on the docker network must not hear it
ROMI_DOCKER_ARGS="--init -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ${ROMI_DOCKER_ARGS:-}" scripts/ros-container.sh bash -c '
  set -e
  cd /work
  cmake -S . -B build/linux -DCMAKE_BUILD_TYPE=Release >/dev/null
  cmake --build build/linux --target romi_sim -j4 >&2
  # -c /dev/null: no repo pytest config (it targets the pure-Python packages)
  exec python3 -m pytest tests/integration/ros -c /dev/null --rootdir=/work/tests/integration/ros \
    --import-mode=importlib -p no:cacheprovider --timeout=240 -v -rxs "$@"
' ros-sim "$@"
