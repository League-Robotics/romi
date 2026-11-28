---
status: in-progress
sprint: '001'
tickets:
- 001-008
- 001-014
---

# Web gateway and pages

Specification sections 6 and 7; use cases UC-011 and UC-014 to UC-017.

- HTTP/WebSocket gateway to the ROS interface for programs without ROS.
  Check whether `rosbridge_suite` and `web_video_server` work on Kilted;
  use them or a small purpose-built gateway.
- Web page: camera view, on-screen drive buttons, browser gamepad driving,
  and gamepad pass-through to the WPILib program.
- Synthetic camera source for simulation: a test pattern or a top-down
  drawing of the simulated robot's true pose (15.3).
- Driving stops when the page closes or the connection drops.

No hardware needed.
