---
status: in-progress
sprint: '001'
tickets:
- 001-017
---

# One-command simulated robot and end-to-end tests

Specification sections 15.3 and 16 (level 5).

- One command that brings up the simulated 32U4, `romi_base`, the WPILib
  bridge and the web gateway in containers, with the web page reachable
  from the host browser.
- End-to-end tests for every use case that does not need hardware, each
  driven through its real entry point and judged against ground truth:
  bounded velocity drive, relative move, chained path, replace, go-to,
  stop, estop, link discovery on either port, stop when commands stop,
  competing programs, WPILib program, HTTP/WebSocket client.
- Fault runs: corrupted link, dropped link mid-move, stalled wheel, push.
- A short document: how to run the simulation and the tests.

No hardware needed.
