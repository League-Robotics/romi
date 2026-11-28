#!/usr/bin/env bash
# scripts/sim-down.sh: stop and remove everything scripts/sim-up.sh started
# (all profiles), including the network and the simulator's volume.
# Uses COMPOSE_PROJECT_NAME (default romi-sim), like sim-up.sh.
set -euo pipefail
cd "$(dirname "$0")/.."
export COMPOSE_PROJECT_NAME=${COMPOSE_PROJECT_NAME:-romi-sim}
export ROMI_BRIDGE_IP=${ROMI_BRIDGE_IP:-bridge}
docker compose -f compose/docker-compose.yml --profile wpilib --profile test down -v --remove-orphans -t 3
echo "simulated Romi stopped (project $COMPOSE_PROJECT_NAME)"
