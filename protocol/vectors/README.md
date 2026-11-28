# Shared codec test vectors

Ticket 002 fills this directory. The C++ codec and the Python codec must both
reproduce every vector byte for byte (spec 16, level 1).

## `frames.json` schema

```json
{
  "version": 1,
  "vectors": [
    {
      "name": "jog_basic",
      "frame": "JOG",
      "seq": 1,
      "fields": {"vl": 100, "vr": -100, "s": 0, "time": 200, "flags": 0},
      "payload_hex": "6400 9cff 00000000 c800 00",
      "encoded_hex": "..."
    }
  ],
  "stream": [
    {
      "name": "garbage_then_frame",
      "input_hex": ["ff00", "..."],
      "events": [{"kind": "frame", "vector": "jog_basic"}, {"kind": "text", "text": "HELLO"}, {"kind": "crc_error"}]
    }
  ]
}
```

- `frame` is a `name` from `protocol/protocol.json`; `fields` use its field
  names (arrays as lists, `SET_IDENTITY.name` as a string).
- `payload_hex` is the packed payload, `encoded_hex` the complete wire bytes
  (type, seq, payload, CRC little endian, COBS, trailing 00). Hex may contain
  spaces.
- `stream` cases feed the listed chunks to the stream parser and expect the
  listed events in order (`frame` referencing a vector, `text`, `crc_error`,
  `overrun`).
- Required coverage is listed in ticket 002: every frame type, the 62-byte
  maximum frame, payloads containing 0x00, sequence wrap.
