# Web gateway API

CONTRACT (sprint 001, ticket 001). The browser pages (ticket 008, `web/`) and
the gateway (ticket 014, `ros/romi_web_gateway`) are built against this
document independently. Clarifications are additive and go through a ticket
exception.

The gateway is one process (rclpy + aiohttp) that translates HTTP and
WebSocket into the `romi_interfaces` of specification section 6. Default
listen address `0.0.0.0:8080` (parameters `host`, `port`). All JSON is UTF-8.
**All quantities are SI**: metres, m/s, radians, rad/s, seconds; the only
exceptions are fields whose name ends in `_ms`.

## Static pages

`GET /` serves `web/index.html`; every other path that is not under `/api`,
`/ws` or `/camera.mjpg` is served from the `web/` directory (for example
`/drive.html`, `/js/drive_stream.js`). Unknown path: 404.

## `/ws/drive` (WebSocket, text frames, one JSON object each)

One robot, many sockets. **Driver rule**: the first socket that sends a
motion message (`jog`) becomes the *driver*. Motion messages from any other
socket are answered with `error` code `not_driver` and ignored. The driver
role is released when the driver socket closes or sends `release`. `stop`,
`estop` and `estop_clear` are accepted from every socket (safety).

### Client to server

| `type` | Fields | Effect |
|---|---|---|
| `jog` | `vx` (m/s), `omega` (rad/s), `expiry_ms` (int, 20 to 1000), optional `token` | Publish a `DriveCommand` on `/romi/drive`. Without `token` the gateway claims the robot on behalf of the driver socket (owner `gateway`), renews the lease, and uses its own token. With `token` (obtained from `POST /api/claim`) that token is used verbatim and the gateway does not claim. |
| `stop` | none | Call `/romi/stop`. Always allowed. |
| `estop` | none | Call `/romi/estop`. Always allowed. |
| `estop_clear` | none | Call `/romi/estop_clear`. |
| `release` | none | Give up the driver role and the gateway's claim. |
| `joy` | `axes` (list of float, -1..1), `buttons` (list of 0/1) | Publish `sensor_msgs/Joy` on `/romi/joy` (driver-station joystick for a WPILib program, UC-017). Accepted from any socket; does not move the robot by itself. |

Recommended client behaviour (page and gamepad): send a `jog` at a fixed
rate of 10 to 20 Hz while a drive control is held, with `expiry_ms` about
three periods (150 to 250 ms); on release send `stop`; never resume
automatically after a reconnect.

### Server to client

| `type` | Fields | When |
|---|---|---|
| `hello` | `protocol` (1), `expiry_max_ms`, `camera` (bool: a camera URL is configured) | Immediately after the socket opens. |
| `state` | see below | About 10 Hz while the socket is open. |
| `bump` | `kind` (`impact` or `skid`), `count`, `peak` | Each bump event from `/romi/bump`. |
| `error` | `code`, `message` | A message could not be honoured. Codes: `bad_message`, `not_driver`, `claim_refused`, `not_connected` (link to the 32U4 is down), `estopped`. |

`state` (also the body of `GET /api/state`):

```json
{
  "type": "state",
  "link": "connected",            // no_robot | discovering | configuring | connected | config_rejected
  "device_name": "robot-1",
  "estop": false,
  "claimed": true,
  "claim_owner": "gateway",
  "driver": true,                 // this socket is the driver (always false for /api/state)
  "battery_v": 7.31,
  "odom": {"x": 0.12, "y": 0.0, "yaw": 0.01, "vx": 0.2, "omega": 0.0},
  "t": 1732700000.123             // gateway wall-clock seconds
}
```

Fields are present with `null` values when the data has not arrived yet.

### Safety

- When the driver socket closes, or no `jog` arrives for 2 x the last
  `expiry_ms` (minimum 400 ms), the gateway stops publishing, calls
  `/romi/stop`, releases its claim and drops the driver role. The 32U4 also
  stops by itself when the jog expires.
- If the gateway claim is refused (another program holds the robot) the jog
  is answered with `error` `claim_refused` and nothing is published.

## HTTP

All bodies and responses are JSON. Success is 200 unless stated. Errors are
`{"error": "<code>", "message": "<text>"}` with 400 (bad request), 409 (claim
refused or robot estopped), 503 (`romi_base` or the link unavailable) or 504
(timeout waiting for a result).

| Request | Body | Response |
|---|---|---|
| `GET /api/state` | | the `state` object above |
| `POST /api/claim` | `{"owner": "my-script", "lease_s": 10, "token": ""}` | `{"granted": true, "token": "...", "lease_expires": 1732700010.0, "holder": "my-script", "message": ""}`; renew by repeating with the token. A refusal is HTTP 409 with the same shape (`granted` false). |
| `POST /api/release` | `{"token": "..."}` | `{"success": true, "message": ""}` |
| `POST /api/move` | `{"mode": "body"\|"wheels", "distance": 0.5, "rotation": 0.0, "left_distance": 0, "right_distance": 0, "cruise": 0.2, "timeout": 10, "replace": false, "token": ""}` | Blocks until the `/romi/move` action finishes: `{"reason": "done"\|"stop"\|"timeout"\|"estop"\|"aborted"\|"rejected", "message": "", "distance": 0.5, "rotation": 0.0}`. Omitted fields mean 0. Without `token` the gateway claims for the duration of the request. |
| `POST /api/go_to` | `{"frame": "robot"\|"world", "x": 1.0, "y": 0.0, "speed": 0.2, "arrive": 0.02, "timeout": 20, "replace": false, "token": ""}` | Blocks until `/romi/go_to` finishes: `{"reason": ..., "message": "", "x": ..., "y": ..., "yaw": ...}` |
| `POST /api/stop`, `POST /api/estop`, `POST /api/estop_clear` | none | `{"success": true, "message": ""}` |
| `GET /camera.mjpg` | | `multipart/x-mixed-replace` MJPEG proxied from the configured `camera_url` parameter. With no camera configured, or the source unreachable: HTTP 503, `text/plain`, body `no camera`. |

`/api/stop` and `/api/estop` never need a token. `reason` values are the
`REASON_*` names of the `Move` and `GoTo` actions in lower case.

## Parameters of the gateway node

`host` (0.0.0.0), `port` (8080), `web_root` (path to `web/`), `camera_url`
(empty = no camera), `max_expiry_ms` (1000), `claim_lease_s` (3).
