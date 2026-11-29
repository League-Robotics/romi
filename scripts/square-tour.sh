#!/usr/bin/env bash
# scripts/square-tour.sh: the square tour on its own, against a running
# `scripts/sim-up.sh --test` (same COMPOSE_PROJECT_NAME and ports as sim-up).
#
# Drives the simulated robot through the ROS interface (/romi/move goals from a
# ROS client in the test container, holding a claim): (a) one 500 mm straight
# trapezoid at 200 mm/s cruise, (b) a square of 400 mm sides, each side followed
# by a 90 degree pivot (150 mm/s wheel cruise). Checks every move ends done, no
# telemetry frames were lost, and the end pose against the simulator's ground
# truth. Writes CSV (left/right wheel speed, measured and commanded, against
# seconds) and a chart image per part, and prints the paths:
#   build/e2e/square-tour/{straight,square}.{csv,png}, *_truth.csv, summary.json
# Exit status 0 = both parts within bounds.
set -euo pipefail
cd "$(dirname "$0")/.."
export COMPOSE_PROJECT_NAME=${COMPOSE_PROJECT_NAME:-romi-sim}
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-200}
export ROMI_BRIDGE_IP=${ROMI_BRIDGE_IP:-bridge}
C="docker compose -f compose/docker-compose.yml --profile test"
if [ -z "$($C ps -q tester 2>/dev/null)" ]; then
  echo "square-tour: no running stack with a test container; start it with: scripts/sim-up.sh --test" >&2
  exit 2
fi
mkdir -p build/e2e/square-tour
rc=0
$C exec -T tester /work/compose/ros-entry.sh python3 /work/tests/e2e/square_tour/tour.py \
  | sed "s#/work/#$PWD/#g" || rc=${PIPESTATUS[0]}
exit "$rc"
