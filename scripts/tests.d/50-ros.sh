#!/usr/bin/env bash
# Level 4 (ROS): build every package in ros/ and run their colcon tests in the
# ROS 2 Kilted container. Needs docker; skipped (exit 77) without it.
set -euo pipefail
cd "$(dirname "$0")/../.."
command -v docker >/dev/null 2>&1 || { echo "SKIP: docker not available"; exit 77; }
scripts/ros-container.sh bash -c 'colcon test --event-handlers console_direct+ && colcon test-result --verbose'
