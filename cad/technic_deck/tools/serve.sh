#!/bin/bash
# Serve out/ on http://127.0.0.1:8772/ (drawings, views, the 3D viewer). Idempotent.
cd "$(dirname "$0")/.." || exit 1
mkdir -p out
if curl -s -o /dev/null http://127.0.0.1:8772/; then echo "already serving on http://127.0.0.1:8772/"; exit 0; fi
nohup python3 -m http.server 8772 --bind 127.0.0.1 --directory out > /dev/null 2>&1 &
disown
sleep 1
curl -s -o /dev/null http://127.0.0.1:8772/ && echo "serving out/ on http://127.0.0.1:8772/"
