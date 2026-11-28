---
id: "007"
title: "Link client and provisioning CLI (pure Python)"
status: in-progress
use-cases: [SUC-002, SUC-008, SUC-009]
depends-on: ["001"]
github-issue: ""
issue: romi-base-link-client.md
completes_issue: false
---
<!-- CLASI: Before changing code or making plans, review the SE process in CLAUDE.md -->

# Link client and provisioning CLI (pure Python)

## Description

Implement `LinkClient` (`romi_link/api.py`) per spec 3.4, 3.5, 14.2; UC-018,
UC-019, UC-020. Pure Python (pyserial allowed, no ROS). Logic works on the
`MessageTransport` seam (message objects in/out) so it is tested before the
codec lands; a `SerialMessageTransport` composes pyserial with
`romi_proto` codec/stream (thin, unit-tested with an injected fake codec;
real byte-level proof happens in ticket 015).

## Owned paths

`python/romi_link/**` except the frozen `telemetry.py` and `api.py`.
Must NOT edit `romi_proto`.

## Acceptance Criteria

- [ ] Modes `usb`, `uart`, `auto`: auto sends `HELLO` on each candidate port, uses the port answering `DEVICE:ROMI:`, prefers USB if both answer, ignores non-ROMI devices, logs chosen link and name; no answer -> reports no robot and keeps retrying with backoff.
- [ ] Never opens a port at 1200 baud (test asserts requested baud: 250000 for UART, a fixed non-1200 value for USB).
- [ ] Sends CONFIG at connect (accel, track width, count length, tlm period, margin); a non-OK status -> state `config_rejected`, driving refused.
- [ ] Reliable send: stop-and-wait with same seq resend until ACK, new seq after `QUEUE_FULL` reject, seq 1..255 wrap; JOG never resent; ACK recovered via fast telemetry `ack_seq/ack_status`.
- [ ] Telemetry decoded into `romi_link.telemetry` objects delivered by callbacks; counts lost frames from report seq; dead-link detection (no telemetry for N periods) triggers reconnect/rediscovery.
- [ ] Scripted fake peer tests (a `FakePeer` in `python/romi_link/tests/`) for all of the above, including delayed, duplicated, dropped and reordered replies.
- [ ] Provisioning CLI `romi-provision --port ... --name ... [--uid]` generates a random UID if absent, sends `SET_IDENTITY`, re-reads `DEVICE:` to confirm; documents that `romi_base` must be stopped (closes the open item in spec 3.5; ticket 017 folds into the spec).
- [ ] Imports without rclpy.

## Testing

- **Verification command**: `uv run pytest python/romi_link`
