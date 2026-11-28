---
id: '014'
title: HTTP/WebSocket web gateway
status: in-progress
use-cases:
- SUC-005
- SUC-007
depends-on:
- '001'
- 008
github-issue: ''
issue: web-gateway-and-pages.md
completes_issue: true
---
<!-- CLASI: Before changing code or making plans, review the SE process in CLAUDE.md -->

# HTTP/WebSocket web gateway

## Description

Spec 6 and 7; UC-011, UC-014 to UC-017. First check (record the result) whether
`rosbridge_suite` and `web_video_server` are available and work on ROS 2 Kilted
in the container (`apt-cache policy`, run a smoke test); use them only if they
satisfy `docs/design/gateway-api.md`, otherwise build the small purpose-built
gateway (rclpy + aiohttp), which is the expected outcome.

## Owned paths

`ros/romi_web_gateway/**` (node, pure `translate.py` mapping WS JSON <-> ROS
message dicts, aiohttp app, static serving of `web/`, camera proxy, tests).
Must NOT edit `web/**` or `gateway-api.md` (ticket 008 owns the client).

## Acceptance Criteria

- [x] Evaluation note `ros/romi_web_gateway/README.md` stating rosbridge/web_video_server availability on Kilted and the decision.
- [x] Implements every endpoint in `gateway-api.md`: `/ws/drive` (jog -> `drive` topic with the gateway's claim token, stop, estop, joy -> `/romi/joy`, state frames from `odom`/`battery`/`status`), `/api/state`, `/api/claim`, `/api/move`, `/camera.mjpg` (proxy to a configurable camera URL, 503 with message when none), static `web/` at `/`.
- [x] Safety: closing the WebSocket or silence for 2x the expiry stops sending (jog expires) and sends `stop`; gateway claim released; two simultaneous drive sockets handled per the API doc.
- [x] Pure translation module tested without ROS (`uv run pytest ros/romi_web_gateway/test/pure`); node + HTTP/WS integration tests in the container using a fake `romi_base` (a WS client drives, assertions on published ROS messages; drop connection -> stop observed).
- [x] Serves ticket 008's pages (HTTP 200 for `/`, `/drive.html`, JS modules).

## Testing

- **Verification command**: `uv run pytest ros/romi_web_gateway/test/pure && scripts/ros-container.sh colcon test --packages-select romi_web_gateway`
