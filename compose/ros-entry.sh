#!/usr/bin/env bash
# Entry point of every ROS-side container of the compose stack: source ROS and
# the colcon install of the repository (built by scripts/sim-up.sh before the
# containers start), then exec the command.
set -e
mkdir -p "$HOME"
source /opt/ros/kilted/setup.bash
source /work/ros/install/setup.bash
exec "$@"
