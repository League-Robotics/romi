"""Shared vectors (protocol/vectors/frames.json): Python reproduces them byte
for byte; two are also hand-checked independently of the codec."""
import json
import struct
from pathlib import Path

import pytest

from romi_proto import messages as m
from romi_proto.cobs import CobsError, cobs_decode, cobs_encode
from romi_proto.codec import FrameError, decode_frame, encode_frame, pack, unpack
from romi_proto.crc import crc16

ROOT = Path(__file__).resolve().parents[3]
DATA = json.loads((ROOT / "protocol" / "vectors" / "frames.json").read_text())
PROTO = json.loads((ROOT / "protocol" / "protocol.json").read_text())
CLASS_OF = {f["name"]: m.MESSAGE_TYPES[f["type"]] for f in PROTO["frames"]}


def build(vec):
    cls = CLASS_OF[vec["frame"]]
    kw = {k: tuple(v) if isinstance(v, list) else v for k, v in vec["fields"].items()}
    return cls(**kw)


def crc_bitwise(data: bytes) -> int:  # independent of crc.py (no table)
    c = 0xFFFF
    for b in data:
        c ^= b << 8
        for _ in range(8):
            c = ((c << 1) ^ 0x1021) & 0xFFFF if c & 0x8000 else (c << 1) & 0xFFFF
    return c


@pytest.mark.parametrize("vec", DATA["vectors"], ids=lambda v: v["name"])
def test_vector_roundtrip(vec):
    msg = build(vec)
    assert pack(msg).hex() == vec["payload_hex"].replace(" ", "")
    enc = encode_frame(msg, vec["seq"])
    assert enc.hex() == vec["encoded_hex"].replace(" ", "")
    frame = decode_frame(enc[:-1])
    assert frame.seq == vec["seq"] and frame.message == msg
    assert unpack(int(msg.TYPE), pack(msg)) == msg


def test_every_frame_type_has_a_vector():
    covered = {v["frame"] for v in DATA["vectors"]}
    assert covered == {f["name"] for f in PROTO["frames"]}


def test_coverage_requirements():
    names = {v["name"] for v in DATA["vectors"]}
    assert {"seq_wrap_255", "seq_wrap_1"} <= names
    # payloads containing 0x00 and the largest real frame
    assert any(b"\x00" in bytes.fromhex(v["payload_hex"]) for v in DATA["vectors"])
    longest = max(len(bytes.fromhex(v["encoded_hex"])) for v in DATA["vectors"])
    assert longest >= 56


def test_crc_check_value():
    assert crc16(b"123456789") == 0x29B1
    assert crc_bitwise(b"123456789") == 0x29B1


def test_hand_checked_ack():
    # ACK seq 1 status 0: raw = 80 01 00 crc_lo crc_hi. The 0x00 payload byte
    # splits COBS into [80 01] and [crc_lo crc_hi].
    crc = crc_bitwise(bytes([0x80, 0x01, 0x00]))
    expect = bytes([0x03, 0x80, 0x01, 0x03, crc & 0xFF, crc >> 8, 0x00])
    assert crc & 0xFF and crc >> 8  # no zero crc bytes, so the COBS above holds
    assert encode_frame(m.Ack(status=0), 1) == expect


def test_hand_checked_stop():
    # STOP seq 3: raw = 03 03 crc_lo crc_hi, no zeros -> one block of 4.
    crc = crc_bitwise(bytes([0x03, 0x03]))
    expect = bytes([0x05, 0x03, 0x03, crc & 0xFF, crc >> 8, 0x00])
    assert encode_frame(m.Stop(), 3) == expect


@pytest.mark.parametrize("c", DATA["cobs"], ids=lambda c: c["name"])
def test_cobs_vectors(c):
    raw = bytes.fromhex(c["raw_hex"])
    enc = cobs_encode(raw)
    assert enc.hex() == c["encoded_hex"]
    assert 0 not in enc
    assert cobs_decode(enc) == raw


def test_max_frame_62_bytes_cobs_length():
    raw = bytes(range(1, 63))
    assert len(cobs_encode(raw)) + 1 == m.MAX_ENCODED_FRAME


@pytest.mark.parametrize("bad", [b"", b"\x00", b"\x05\x01", b"\x02\x00"])
def test_cobs_decode_rejects_malformed(bad):
    with pytest.raises(CobsError):
        cobs_decode(bad)


def test_decode_frame_errors():
    good = encode_frame(m.Jog(1, 2, 3, 4, 0), 1)[:-1]
    bad_crc = bytes([good[0], good[1] ^ 1]) + good[2:]
    for bad in (bad_crc, good[:-1], b"\x01", bytes([0x41] * 64)):
        with pytest.raises(FrameError):
            decode_frame(bad)
    # unknown type with valid CRC
    raw = bytes([0x77, 1])
    raw += struct.pack("<H", crc16(raw))
    with pytest.raises(FrameError):
        decode_frame(cobs_encode(raw))
    # wrong payload length for the type
    raw = bytes([int(m.MsgType.ACK), 1, 0, 0])
    raw += struct.pack("<H", crc16(raw))
    with pytest.raises(FrameError):
        decode_frame(cobs_encode(raw))


def test_set_identity_validation():
    with pytest.raises(FrameError):
        pack(m.SetIdentity(uid=1, name="x" * 17))
    with pytest.raises(FrameError):
        unpack(int(m.MsgType.SET_IDENTITY), struct.pack("<IB", 1, 3) + b"ab")
