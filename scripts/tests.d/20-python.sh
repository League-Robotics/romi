#!/usr/bin/env bash
# Level 3 (pure Python): every package's tests, no ROS needed.
set -euo pipefail
cd "$(dirname "$0")/../.."
uv run pytest
