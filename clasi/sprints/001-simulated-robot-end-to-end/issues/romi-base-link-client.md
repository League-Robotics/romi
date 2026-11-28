---
status: in-progress
sprint: '001'
tickets:
- 001-007
- 001-015
---

# `romi_base` link client (no ROS)

Specification sections 3.4, 3.5 and 14; use cases UC-018 and UC-019.

- Open USB or UART, or find the active link in `auto` by sending `HELLO`
  on each candidate port; prefer USB; never open at 1,200 baud.
- Send configuration at connect.
- Reliable sending of commands (stop-and-wait, resend, retry on reject);
  jogs sent without resend.
- Decode telemetry into plain Python objects with callbacks; count lost
  frames; detect a dead link and reconnect.
- A provisioning command-line tool for the name and UID (closes the open
  item in 3.5: the tool uses this client and is run with `romi_base`
  stopped).
- Tested against the real-time simulated robot, including injected
  corruption, loss and link changes.

No hardware needed.
