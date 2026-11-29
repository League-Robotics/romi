#!/usr/bin/env bash
# Level 70 (end to end, spec 16 level 5): the whole simulated robot in containers
# (scripts/sim-up.sh --test: simulated 32U4 + romi_base, WPILib bridge, web gateway,
# synthetic camera, and a ROS test client on a compose network), every use case that
# needs no hardware exercised through its real entry point and judged against the
# simulator's ground truth:
#   tests/e2e/stack  pytest INSIDE the test-client container (a second container):
#                    motion UCs over ROS, fault runs, HTTP/WebSocket and camera,
#                    the square tour (CSV and charts in build/e2e/square-tour/)
#   tests/e2e/host   pytest on the host, driving Docker: the RobotPy program local
#                    and from a second container, the scripted browser (Playwright
#                    container), discovery/provisioning/autonomous program in the
#                    robot container
# Own project name, ROS domain and host ports (all overridable) so it can run next
# to a hand-started sim-up stack. Always torn down. Skipped (77) without docker.
set -uo pipefail
cd "$(dirname "$0")/../.."
command -v docker >/dev/null 2>&1 || { echo "SKIP: docker not available"; exit 77; }
docker compose version >/dev/null 2>&1 || { echo "SKIP: docker compose not available"; exit 77; }
command -v uv >/dev/null 2>&1 || { echo "SKIP: uv not available (host-side e2e tests)"; exit 77; }

export COMPOSE_PROJECT_NAME=${ROMI_E2E_PROJECT:-romi-e2e}
export ROS_DOMAIN_ID=${ROMI_E2E_DOMAIN:-203}              # levels 50-65 use 20-179 (50 and 65 use 20-79 and 90-179)
BASE=${ROMI_E2E_PORT_BASE:-39100}
export ROMI_WEB_PORT=${ROMI_WEB_PORT:-$((BASE + 80))}
export ROMI_SIM_PORT=${ROMI_SIM_PORT:-$((BASE + 77))}
export ROMI_BRIDGE_PORT=${ROMI_BRIDGE_PORT:-$((BASE + 33))}
export ROMI_CAMERA_PORT=${ROMI_CAMERA_PORT:-$((BASE + 91))}
export ROMI_BRIDGE_IP=bridge

cleanup() {
  docker ps -aq --filter "name=^${COMPOSE_PROJECT_NAME}-rp-" | xargs -r docker rm -f >/dev/null 2>&1 || true
  scripts/sim-down.sh >/dev/null 2>&1 || true
}
trap cleanup EXIT
cleanup

# images that are not built by sim-up itself
docker image inspect "${ROMI_ROBOTPY_IMAGE:-romi-robotpy}" >/dev/null 2>&1 || docker build -q -t "${ROMI_ROBOTPY_IMAGE:-romi-robotpy}" docker/robotpy >&2
docker image inspect "${ROMI_BROWSER_IMAGE:-romi-e2e-browser}" >/dev/null 2>&1 || docker build -q -t "${ROMI_BROWSER_IMAGE:-romi-e2e-browser}" docker/e2e-browser >&2

scripts/sim-up.sh --test || { echo "e2e: the stack did not come up"; exit 1; }

rc=0
echo "== e2e: tests inside the test-client container"
docker compose -f compose/docker-compose.yml --profile test exec -T tester /work/compose/ros-entry.sh \
  bash -c 'cd /work/tests/e2e/stack && python3 -m pytest -c pytest.ini . -v -rxs' || rc=1

echo "== e2e: host-side tests (docker orchestration)"
uv run pytest -c tests/e2e/host/pytest.ini tests/e2e/host -v -rxs || rc=1

echo "== e2e: square tour output"
ls -1 build/e2e/square-tour/ 2>/dev/null | sed 's#^#  build/e2e/square-tour/#'
exit $rc
