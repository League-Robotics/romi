# romi_web_gateway

HTTP/WebSocket gateway between browsers or scripts and the `romi_interfaces`
of the ROS 2 graph. The contract is `docs/design/gateway-api.md`; the pages it
serves are in `web/`.

## Evaluation: rosbridge_suite and web_video_server

Checked in the project's ROS 2 Kilted container (`apt-cache policy`, then
`apt-get install` and `ros2 pkg executables`):

- `ros-kilted-rosbridge-suite` 3.3.1 and `ros-kilted-web-video-server` 3.1.0
  are available from packages.ros.org for Ubuntu noble arm64; they install in the container and provide `rosbridge_websocket` and `web_video_server`. They were not run further, because the protocol mismatch below decides it.
- **Decision: not used; a small purpose-built gateway (rclpy + aiohttp).**
  - rosbridge speaks the generic rosbridge protocol (topic/service/action
    JSON envelopes). `gateway-api.md` defines a different, higher-level
    protocol (`jog`, `joy`, `hello`, `state`, `bump`, ...) that the pages
    already implement, with SI units and no ROS message types in the browser.
  - The behaviour that matters for safety is gateway logic that rosbridge
    cannot express: the driver-socket rule, the gateway's own claim lease
    and token, stopping and releasing the claim when the socket closes or
    jogs go silent for 2 x expiry, and the 10 Hz `state` composition from
    `status`/`odom`/`battery`. Putting that in a browser (on top of rosbridge)
    would make safety depend on the page.
  - web_video_server serves `/stream?topic=...` from a ROS image topic; the
    contract needs `/camera.mjpg` proxied from any MJPEG URL (the synthetic
    camera, later the Pi camera server) with a plain `503 no camera`.
  - Both would add two more processes and ports to deploy.

## Layout

| Module | Role |
|---|---|
| `translate.py` | pure: WS JSON and HTTP bodies <-> ROS message dicts; state composition; validation (no rclpy) |
| `backend.py` | the interface the web side needs from ROS (`Backend`) |
| `app.py` | aiohttp app: `/ws/drive`, `/api/*`, `/camera.mjpg`, static `web/`; driver rule, claim, watchdog |
| `ros_backend.py` | `Backend` on rclpy (topics, services, actions) |
| `node.py` | `romi_web_gateway` entry point: node + aiohttp in one process |

Run: `ros2 run romi_web_gateway romi_web_gateway --ros-args -p port:=8080 -p camera_url:=http://127.0.0.1:8091/camera.mjpg`
(parameters in `gateway-api.md`). `web_root` defaults to the repository's `web/`
(override with the parameter or `ROMI_WEB_ROOT`).

## Behaviour notes (where the contract leaves room)

- `jog` is refused with `not_connected` when no `/romi/status` has arrived or
  the link is not `connected`, and with `estopped` when the latch is set;
  nothing is published in either case. Repeated errors of one code are sent to
  a socket at most every 0.5 s.
- The gateway renews its claim lease about every `claim_lease_s / 3`, not on
  every jog.
- `POST /api/move` and `/api/go_to` without a token reuse the gateway's lease
  if a socket is driving, otherwise claim as `gateway-http` for the duration
  (renewed while waiting) and release. If the HTTP client disconnects the goal
  is cancelled.
- A `stop` from the driver does not drop the driver role by itself; the
  watchdog (or `release`, or closing the socket) does.
- The stop/release done when a socket closes is shielded from handler
  cancellation (aiohttp may cancel the handler when the TCP connection drops).

## Tests

- Pure (no ROS): `uv run pytest ros/romi_web_gateway/test/pure` (translation
  and the aiohttp app against a fake `Backend`).
- ROS: `scripts/ros-container.sh colcon test --packages-select romi_web_gateway`
  runs the same plus `test/integration`, which starts a fake `romi_base`
  (status/odom/battery/bump publishers, claim/release/stop/estop services,
  move/go_to action servers) and drives the gateway with a WebSocket/HTTP
  client, asserting on the ROS messages the fake receives.
