---
status: in-progress
sprint: '001'
tickets:
- 001-004
- 001-011
---

# Firmware core: link, discovery, identity and telemetry

Specification sections 3.5, 9 and 14.

- Announcement on both serial ports at start-up; `HELLO` reply; the port of
  the latest `HELLO` becomes the active link and resets the sequence.
- Sequence handling and acknowledgement (14.2).
- Name and UID in EEPROM, written by `SET_IDENTITY`.
- Fast and slow telemetry frames and `SEG_DONE` (14.4), including fault
  counters.
- Impact and skid detection, latched until reported.
- Never blocks when a port has no listener.

No hardware needed.
