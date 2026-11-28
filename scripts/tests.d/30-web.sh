#!/usr/bin/env bash
# Level: web front end. node --test unit tests of web/js against a mock
# WebSocket server. Skipped (77) without node.
set -euo pipefail
cd "$(dirname "$0")/../.."
command -v node >/dev/null 2>&1 || { echo "SKIP: node not available"; exit 77; }
cd web
node --test test/
