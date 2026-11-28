---
status: in-progress
sprint: '001'
tickets:
- 001-002
---

# Frame codec in C++ and Python, with a decoder tool

Specification sections 3.6 and 14.

- COBS and CRC-16/CCITT-FALSE, frame pack and unpack for every frame type
  in section 14, in portable C++ (no heap, usable on the 32U4) and in
  Python.
- Stream parser that separates frames from the `HELLO` and `DEVICE:` text
  lines (14.1), and survives garbage, truncated frames and oversize frames.
- One set of shared test vectors; both implementations must agree byte for
  byte.
- A command-line decoder that reads a serial port or a capture file and
  prints frames readably.

No hardware needed.
