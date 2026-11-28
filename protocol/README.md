# Romi wire protocol definition

`protocol.json` is the single machine-readable table behind specification
section 14 (frame layout, frame types, fields and units, status codes, flag
bits, SEG_DONE reasons, constants). Everything else mirrors it:

| Mirror | File | Checked by |
|---|---|---|
| C++ structs and enums | `firmware/core/include/romi_fw/messages.h` | drift test (ticket 002) |
| Python dataclasses and enums | `python/romi_proto/src/romi_proto/messages.py` | drift test (ticket 002) |
| Byte-level behaviour | `protocol/vectors/frames.json` | C++ and Python codec tests |

Changing the protocol means changing all of these together. After ticket 001
the contract files are frozen; changes go through a ticket exception.

## protocol.json schema

- `constants`: CRC parameters, frame size limits, sequence range, baud rates
  (`uart_baud` 250000 is fixed by the spec; `usb_baud` 115200 is DECIDED in
  ticket 001 and must never be 1200), text-line forms (`HELLO`, `DEVICE:`).
- `frames[]`: `type` (u8), `name` (the spec name, e.g. `TLM_FAST`), `cpp` (C++
  struct name in `messages.h`, null when the frame has no payload), `py` (Python
  class in `messages.py`), `direction` (`command` Pi to 32U4, `report` 32U4 to
  Pi), `acked` (the 32U4 sends an ACK), `fields[]`, `payload_size` (bytes, with
  an empty variable field), `payload_size_max` (only when a field is variable).
- `fields[]` entry: `name`, `type` (`u8 i8 u16 i16 u32 i32`, or `bytes`),
  `units`, optional `count` (fixed array, e.g. `gyro` x3). A `bytes` field has
  `max`, `len_field` (the length byte that precedes it on the wire) and
  `len_type`. In C++ the length is a separate struct field (`name_len`); in
  Python the dataclass holds `name` as `str` and derives the length.
- `status_codes`, `flag_bits` (TLM_FAST `flags`), `seg_reasons`,
  `seg_done_flag_bits` (DECIDED in ticket 001: spec 14.4 names the byte but not
  its bits), `motion_flag_bits` (JOG/SEG `flags`).

Naming rule used by the drift test and by hand: a JSON name `QUEUE_FULL` is the
C++ enumerator `ST_QUEUE_FULL`, the Python `Status.QUEUE_FULL`; flag bit
`ESTOP_LATCHED` is `FLAG_ESTOP_LATCHED` / `FastFlag.ESTOP_LATCHED`; reason
`DONE` is `REASON_DONE` / `SegReason.DONE`; frame `JOG` is `MSG_JOG`.

## Sequence numbers and report counters

`seq` is the frame's second byte. Commands use 1..255 (wrapping to 1; 0 means
none yet). ACK echoes the command's `seq`. TLM_FAST, TLM_SLOW and SEG_DONE carry
the 32U4's own report counter so the Pi can count lost reports.
