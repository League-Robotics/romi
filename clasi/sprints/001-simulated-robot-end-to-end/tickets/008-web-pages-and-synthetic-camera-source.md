---
id: "008"
title: "Web pages and synthetic camera source"
status: in-progress
use-cases: [SUC-007]
depends-on: ["001"]
github-issue: ""
issue: web-gateway-and-pages.md
completes_issue: false
---
<!-- CLASI: Before changing code or making plans, review the SE process in CLAUDE.md -->

# Web pages and synthetic camera source

## Description

Spec 7, UC-014 to UC-017, 15.3. Static front end implementing the client side
of `docs/design/gateway-api.md`, plus the synthetic camera used in simulation.
No framework build step required (plain HTML/JS modules).

## Owned paths

`web/**` (pages, JS, tests, `web/package.json`), `tools/synthcam/**`.
Must NOT edit `ros/romi_web_gateway` or the API doc (additive clarifications to
the doc via ticket exception only).

## Acceptance Criteria

- [ ] `web/index.html` (home + camera viewer showing `/camera.mjpg`, with a visible "no camera" state when the stream fails), `web/drive.html` (on-screen direction buttons streaming jogs at a fixed rate while held; release stops the stream and sends `stop`), gamepad support through the Gamepad API (sticks -> jogs; disconnect stops the stream), a mode switch "drive directly" vs "pass to WPILib program" (sends `joy` messages instead of jogs).
- [ ] Stream stops when the page unloads or the WebSocket closes; reconnect is explicit, never auto-resumes driving.
- [ ] JS logic in importable modules (`web/js/drive_stream.js`, `gamepad.js`, `connection.js`) unit-tested with `node --test` against a mock WebSocket server: jog rate, expiry field, stop on release, stop on gamepad disconnect, joy mode payloads, no-camera state.
- [ ] `tools/synthcam`: pure-Python MJPEG HTTP server (pillow) with `--source pattern` (moving test pattern) and `--source truth --truth host:port` (top-down drawing of the simulated robot's pose from the sim truth feed per `sim-control-protocol.md`); tests fetch frames and assert JPEG validity and pose-dependent image change; falls back to pattern if the truth feed is absent.
- [ ] `scripts/tests.d/30-web.sh` (new file) runs the node tests; skipped with a message if node is missing.

## Testing

- **Verification command**: `scripts/test-all.sh web && uv run pytest tools/synthcam`
