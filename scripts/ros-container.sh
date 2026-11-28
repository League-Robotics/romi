#!/usr/bin/env bash
# scripts/ros-container.sh <cmd...>
#
# Run a command inside the ROS 2 Kilted container (docker/ros-kilted) with the
# repository mounted at /work. Before the command, ros/ is built with colcon
# (symlink install, incremental) and install/setup.bash is sourced, so the
# command sees romi_interfaces and the other ROS packages.
#
#   scripts/ros-container.sh colcon test --packages-select romi_interfaces
#   scripts/ros-container.sh colcon build
#   scripts/ros-container.sh bash -c 'ros2 interface list | grep romi'
#
# - The command's working directory is /work/ros (colcon's build/, install/ and
#   log/ land in ros/ and are git-ignored). The repo root is /work.
# - /work/python/*/src is on PYTHONPATH (romi_proto, romi_link, romi_planner,
#   romi_simtools importable without installing).
# - Environment: ROMI_SKIP_BUILD=1 skips the colcon build step;
#   ROMI_IMAGE (default romi-ros-kilted); ROMI_DOCKER_ARGS adds `docker run` args.
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
IMAGE="${ROMI_IMAGE:-romi-ros-kilted}"

command -v docker >/dev/null 2>&1 || { echo "docker not found" >&2; exit 1; }
if ! docker image inspect "$IMAGE" >/dev/null 2>&1; then
  echo "building image $IMAGE ..." >&2
  docker build -t "$IMAGE" "$ROOT/docker/ros-kilted" >&2
fi
[ $# -gt 0 ] || { echo "usage: $0 <cmd...>" >&2; exit 2; }

tty_arg=""
[ -t 0 ] && [ -t 1 ] && tty_arg="-t"

# shellcheck disable=SC2086
exec docker run --rm -i $tty_arg \
  -v "$ROOT":/work \
  -w /work/ros \
  -e HOME=/tmp/home \
  -e ROMI_SKIP_BUILD="${ROMI_SKIP_BUILD:-}" \
  -e PYTHONPATH=/work/python/romi_proto/src:/work/python/romi_link/src:/work/python/romi_planner/src:/work/python/romi_simtools/src \
  ${ROMI_DOCKER_ARGS:-} \
  "$IMAGE" \
  bash -c '
    set -e
    mkdir -p "$HOME"
    source /opt/ros/kilted/setup.bash
    if [ -z "$ROMI_SKIP_BUILD" ]; then
      colcon build --symlink-install --event-handlers console_cohesion+ >&2
    fi
    [ -f install/setup.bash ] && source install/setup.bash
    exec "$@"
  ' romi-container "$@"
