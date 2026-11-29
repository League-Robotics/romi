#!/usr/bin/env bash
# scripts/sim-up.sh [--wpilib] [--test] [--no-build]
#
# Start the whole simulated robot with one command and print the web URL:
#   robot    simulated 32U4 (romi_sim running the real firmware) + romi_base
#   bridge   WPILib HALSim bridge (ws://localhost:$ROMI_BRIDGE_PORT/wpilibws)
#   synthcam synthetic camera (draws the simulator's true pose, top-down)
#   gateway  web gateway: the pages, /ws/drive, /api/*, /camera.mjpg
# Options:
#   --wpilib    also start the sample RobotPy program (it drives the robot!)
#   --test      also start the ROS test-client container used by tests/e2e
#   --no-build  skip building romi_sim and the ROS packages (already built)
# Stop with scripts/sim-down.sh. Needs docker (with compose). Everything runs in
# containers; nothing is installed on the host. Environment (all optional):
#   COMPOSE_PROJECT_NAME (romi-sim)  ROS_DOMAIN_ID (200)  ROMI_WEB_PORT (38080)
#   ROMI_SIM_PORT (37777)  ROMI_BRIDGE_PORT (33300)  ROMI_CAMERA_PORT (38090)
set -euo pipefail
cd "$(dirname "$0")/.."
ROOT=$PWD
wpilib=0; test_c=0; build=1
for a in "$@"; do
  case $a in
    --wpilib) wpilib=1;; --test) test_c=1;; --no-build) build=0;;
    -h|--help) sed -n 2,19p "$0"; exit 0;;
    *) echo "sim-up: unknown option $a" >&2; exit 2;;
  esac
done
command -v docker >/dev/null 2>&1 || { echo "sim-up: docker not found" >&2; exit 1; }
docker compose version >/dev/null 2>&1 || { echo "sim-up: docker compose not found" >&2; exit 1; }

export COMPOSE_PROJECT_NAME=${COMPOSE_PROJECT_NAME:-romi-sim}
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-200}
export ROMI_WEB_PORT=${ROMI_WEB_PORT:-38080}
export ROMI_BRIDGE_IP=${ROMI_BRIDGE_IP:-bridge}
C="docker compose -f $ROOT/compose/docker-compose.yml"

if [ "$build" = 1 ]; then
  echo "== building romi_sim and the ROS packages in the ROS container (first run: minutes)"
  ROMI_DOCKER_ARGS="--init ${ROMI_DOCKER_ARGS:-}" scripts/ros-container.sh bash -c '
    set -e
    cd /work
    cmake -S . -B build/linux -DCMAKE_BUILD_TYPE=Release >/dev/null
    cmake --build build/linux --target romi_sim -j4 >&2' >/dev/null
fi
[ -x build/linux/sim/romi_sim ] || { echo "sim-up: build/linux/sim/romi_sim missing (run without --no-build)" >&2; exit 1; }
[ -f ros/install/setup.bash ] || { echo "sim-up: ros/install missing (run without --no-build)" >&2; exit 1; }

services=(robot bridge synthcam gateway)
profiles=()
if [ "$test_c" = 1 ]; then
  docker image inspect "${ROMI_E2E_IMAGE:-romi-e2e}" >/dev/null 2>&1 || docker build -q -t "${ROMI_E2E_IMAGE:-romi-e2e}" docker/e2e >&2
  profiles+=(--profile test); services+=(tester)
fi
if [ "$wpilib" = 1 ]; then
  docker image inspect "${ROMI_ROBOTPY_IMAGE:-romi-robotpy}" >/dev/null 2>&1 || docker build -q -t "${ROMI_ROBOTPY_IMAGE:-romi-robotpy}" docker/robotpy >&2
fi

echo "== starting containers (project $COMPOSE_PROJECT_NAME, ROS domain $ROS_DOMAIN_ID)"
$C ${profiles[@]+"${profiles[@]}"} up -d "${services[@]}" >&2
if [ "$wpilib" = 1 ]; then
  cid=$($C ps -q bridge)
  ROMI_BRIDGE_IP=$(docker inspect -f '{{range .NetworkSettings.Networks}}{{.IPAddress}}{{end}}' "$cid")
  export ROMI_BRIDGE_IP
  $C --profile wpilib up -d robotpy >&2
fi

URL="http://localhost:$ROMI_WEB_PORT/"
echo "== waiting for the robot to connect"
ok=0
for _ in $(seq 120); do
  st=$(curl -fsS --max-time 2 "${URL}api/state" 2>/dev/null || true)
  case "$st" in *'"link": "connected"'*|*'"link":"connected"'*) ok=1; break;; esac
  sleep 1
done
if [ "$ok" != 1 ]; then
  echo "sim-up: the stack did not come up; logs:" >&2
  $C logs --tail 30 >&2 || true
  exit 1
fi
echo
echo "Simulated Romi is up."
echo "  web:     $URL   (drive page: ${URL}drive.html)"
echo "  sim control (faults, truth): localhost:${ROMI_SIM_PORT:-37777}"
echo "  WPILib bridge: ws://localhost:${ROMI_BRIDGE_PORT:-33300}/wpilibws"
echo "  stop with: scripts/sim-down.sh"
