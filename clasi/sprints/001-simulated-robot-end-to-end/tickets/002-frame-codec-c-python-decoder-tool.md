---
id: "002"
title: "Frame codec (C++, Python, decoder tool)"
status: in-progress
use-cases: [SUC-001, SUC-002]
depends-on: ["001"]
github-issue: ""
issue: frame-codec.md
completes_issue: true
---
<!-- CLASI: Before changing code or making plans, review the SE process in CLAUDE.md -->

# Frame codec (C++, Python, decoder tool)

## Description

Implement spec 14.1 and 3.6: COBS, CRC-16/CCITT-FALSE, pack/unpack of every
frame type, a stream parser that separates frames from `HELLO` / `DEVICE:`
text lines, in portable C++ (no heap, usable on the 32U4) and in Python, with
one shared vector file both must reproduce byte for byte, and a decoder CLI.

## Owned paths

`firmware/core/src/codec/**`, `tests/cpp/codec/**`,
`python/romi_proto/src/romi_proto/{cobs,crc,codec,stream,decode_cli}.py`
(new files; `messages.py` is frozen), `python/romi_proto/tests/**`,
`protocol/vectors/**`. Must NOT edit `messages.h`, `messages.py`,
`protocol.json` (contract; propose changes via ticket exception).

## Acceptance Criteria

- [ ] C++ implements every `pack`/`unpack`/`encode_frame`/`StreamParser` declared in `messages.h`; no heap, no exceptions, compiles under `-std=c++11 -fno-exceptions -fno-rtti`.
- [ ] `protocol/vectors/frames.json` holds vectors for every frame type (including max-size 62-byte frame, 0x00-containing payloads, wrap of seq) as logical fields + expected encoded hex; C++ and Python both pass them byte for byte.
- [ ] Stream parser: garbage, truncated frames, oversize frames (> 64 encoded), bad CRC dropped (counted); `HELLO\n` and `DEVICE:ROMI:...\n` lines delivered as text; a frame cannot be mistaken for text (property test: random frames never start with `H`/`D`-triggered text mode); resynchronises after garbage on the next 0x00.
- [ ] Drift test: `protocol/protocol.json` is checked against `messages.h` (parsed) and `messages.py`; changing a field in one fails the test.
- [ ] `python -m romi_proto.decode_cli <port|file>` prints frames readably (type name, seq, fields, CRC status) and text lines; works on a capture file and on a pty; never opens a port at 1200 baud.
- [ ] Python codec has no ROS or hardware imports.

## Implementation Plan

Python reference implementation and vector generator first (generate vectors
with an independent hand check of two vectors from spec 14), then C++ against
the vectors. Decoder CLI wraps the stream parser. Files: see owned paths.

## Testing

- **New tests to write**: `tests/cpp/codec/test_*.cpp`, `python/romi_proto/tests/test_{vectors,stream,drift,decode_cli}.py`.
- **Verification command**: `scripts/test-all.sh cpp && uv run pytest python/romi_proto`
