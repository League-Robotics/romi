#!/usr/bin/env python3
"""Regenerate protocol/vectors/frames.json from the Python reference codec.

    uv run python protocol/vectors/gen_vectors.py

The expected bytes are produced by romi_proto; python/romi_proto/tests/
test_vectors.py hand-checks two of them independently, and the C++ test
(tests/cpp/codec) must reproduce all of them, so a bug in either codec shows.
The file is committed; regenerate only when the protocol changes.
"""
import dataclasses
import json
from pathlib import Path

from romi_proto import messages as m
from romi_proto.cobs import cobs_encode
from romi_proto.codec import encode_frame, pack

OUT = Path(__file__).resolve().parent / "frames.json"


def hexs(b: bytes) -> str:
    return b.hex()


def fields_of(msg):
    d = {}
    for name in (f.name for f in dataclasses.fields(msg)):
        v = getattr(msg, name)
        d[name] = list(v) if isinstance(v, tuple) else v
    return d


VECTORS = [
    ("jog_basic", 1, m.Jog(vl=100, vr=-100, s=0, time=200, flags=0)),
    ("jog_zero_bytes", 7, m.Jog(vl=0, vr=0, s=0, time=0, flags=0)),
    ("seg_replace", 2, m.Seg(vl=300, vr=300, s=20000, time=1500, flags=1)),
    ("seg_chain_negative", 255, m.Seg(vl=-250, vr=250, s=4294967295, time=65535, flags=0)),
    ("seg_extremes", 128, m.Seg(vl=-32768, vr=32767, s=0x01000100, time=0x0100, flags=1)),
    ("stop", 3, m.Stop()),
    ("estop", 4, m.Estop()),
    ("estop_clear", 5, m.EstopClear()),
    ("config", 6, m.Config(wheel_accel=600, track_width=141000, count_len=4600000,
                           tlm_period=20, timeout_margin=25)),
    ("set_identity", 9, m.SetIdentity(uid=0xDEADBEEF, name="romi-one")),
    ("set_identity_empty_name", 10, m.SetIdentity(uid=0, name="")),
    ("set_identity_max_name", 11, m.SetIdentity(uid=0x00FF00FF, name="0123456789abcdef")),
    ("set_pose", 12, m.SetPose(x=-123456, y=654321, yaw=-9000)),
    ("set_leds", 13, m.SetLeds(mask=0x07, values=0x05)),
    ("ack_ok", 1, m.Ack(status=0)),
    ("ack_queue_full", 200, m.Ack(status=2)),
    ("ack_bad_argument", 77, m.Ack(status=8)),
    ("tlm_fast_typical", 40, m.TlmFast(
        t=123456, ack_seq=5, ack_status=0, seg_id=3, queue=2, flags=0x0082,
        enc_l=-1000, enc_r=1000, vel_l=-120, vel_r=130, ref_l=-125, ref_r=125,
        yaw=-4500, x=100000, y=-250000, gyro=(1, -2, 300), accel=(-10, 20, 1000))),
    ("tlm_fast_max_no_zero", 41, m.TlmFast(
        t=0x01010101, ack_seq=1, ack_status=1, seg_id=1, queue=1, flags=0x0101,
        enc_l=0x01010101, enc_r=0x01010101, vel_l=0x0101, vel_r=0x0101,
        ref_l=0x0101, ref_r=0x0101, yaw=0x01010101, x=0x01010101, y=0x01010101,
        gyro=(0x0101,) * 3, accel=(0x0101,) * 3)),
    ("tlm_fast_all_zero", 0, m.TlmFast(
        t=0, ack_seq=0, ack_status=0, seg_id=0, queue=0, flags=0,
        enc_l=0, enc_r=0, vel_l=0, vel_r=0, ref_l=0, ref_r=0,
        yaw=0, x=0, y=0, gyro=(0, 0, 0), accel=(0, 0, 0))),
    ("tlm_fast_extremes", 255, m.TlmFast(
        t=0xFFFFFFFF, ack_seq=255, ack_status=255, seg_id=255, queue=255, flags=0xFFFF,
        enc_l=-2147483648, enc_r=2147483647, vel_l=-32768, vel_r=32767,
        ref_l=-32768, ref_r=32767, yaw=-2147483648, x=2147483647, y=-1,
        gyro=(-32768, 32767, -1), accel=(32767, -32768, 0))),
    ("tlm_slow", 17, m.TlmSlow(
        battery_mv=7400, buttons=2, crc_errors=3, rx_overruns=1, i2c_errors=0,
        loop_overruns=0, impact_count=4, impact_peak=-1500, skid_count=2,
        skid_peak=800, uptime_s=86400)),
    ("seg_done", 18, m.SegDone(seg_id=3, reason=0, flags=3, time_diff=-35, overshoot=12)),
    ("seg_done_zero", 19, m.SegDone(seg_id=0, reason=5, flags=0, time_diff=0, overshoot=0)),
    ("seq_wrap_255", 255, m.Stop()),
    ("seq_wrap_1", 1, m.Stop()),
    ("seq_zero_report", 0, m.SegDone(seg_id=1, reason=1, flags=0, time_diff=0, overshoot=0)),
]


def build():
    vectors = []
    for name, seq, msg in VECTORS:
        t = m.MsgType(int(msg.TYPE)).name
        payload = pack(msg)
        enc = encode_frame(msg, seq)
        assert enc[-1] == 0 and 0 not in enc[:-1] and len(enc) <= m.MAX_ENCODED_FRAME
        vectors.append({"name": name, "frame": t, "seq": seq, "fields": fields_of(msg),
                        "payload_hex": hexs(payload), "encoded_hex": hexs(enc)})
    by_name = {v["name"]: v for v in vectors}

    # Raw COBS vectors, including the largest frame the format allows (62
    # bytes before encoding: no defined message has a 58-byte payload, so the
    # size limit is exercised at the COBS/stream level).
    raw62 = bytes((i * 7 + 1) % 251 + 1 for i in range(62))
    cobs = []
    for name, raw in [
        ("single_zero", b"\x00"), ("two_zeros", b"\x00\x00"), ("no_zero", b"\x11\x22\x33"),
        ("mixed", b"\x11\x00\x22\x00\x00\x33"), ("trailing_zero", b"\x11\x22\x00"),
        ("max_frame_62_no_zero", raw62), ("max_frame_62_zeros", bytes(62)),
        ("run_254", bytes([1] * 254)), ("run_255", bytes([1] * 255)),
        ("run_254_then_zero", bytes([1] * 254) + b"\x00"),
    ]:
        cobs.append({"name": name, "raw_hex": raw.hex(), "encoded_hex": cobs_encode(raw).hex()})

    def ev(name):
        return {"kind": "frame", "vector": name}

    def good(name):
        return by_name[name]["encoded_hex"]

    def corrupt(name):
        b = bytearray(bytes.fromhex(good(name)))
        b[2] ^= 0x40 if b[2] != 0x40 else 0x01   # flip a payload/type bit, keep non-zero
        assert 0 not in b[:-1]
        return b.hex()

    oversize = (bytes([0x41]) * 70).hex() + "00"            # 70 non-zero bytes then delimiter
    exactly64 = cobs_encode(raw62).hex() + "00"             # 64 encoded bytes, valid COBS, bad CRC/format
    hello = b"HELLO\n".hex()
    device = b"DEVICE:ROMI:robot:romi-one:deadbeef\n".hex()
    stream = [
        {"name": "single_frame", "input_hex": [good("jog_basic")], "events": [ev("jog_basic")]},
        {"name": "byte_at_a_time", "input_hex": [good("set_pose")], "split": 1,
         "events": [ev("set_pose")]},
        {"name": "two_frames_one_chunk", "input_hex": [good("stop") + good("seg_replace")],
         "events": [ev("stop"), ev("seg_replace")]},
        {"name": "hello_then_frame", "input_hex": [hello + good("ack_ok")],
         "events": [{"kind": "text", "text": "HELLO"}, ev("ack_ok")]},
        {"name": "device_line_then_frame", "input_hex": [device + good("tlm_slow")],
         "events": [{"kind": "text", "text": "DEVICE:ROMI:robot:romi-one:deadbeef"},
                    ev("tlm_slow")]},
        {"name": "text_split_across_chunks", "input_hex": [b"HEL".hex(), b"LO\nDEV".hex(),
                                                            b"ICE:x\n".hex()],
         "events": [{"kind": "text", "text": "HELLO"}, {"kind": "text", "text": "DEVICE:x"}]},
        {"name": "frame_with_newline_byte", "input_hex": [good("jog_zero_bytes") + good("set_leds")],
         "events": [ev("jog_zero_bytes"), ev("set_leds")], "note": "0x0a inside frames is data"},
        {"name": "garbage_then_frame", "input_hex": ["ff10aa5b00" + good("estop")],
         "events": [{"kind": "crc_error"}, ev("estop")]},
        {"name": "garbage_no_delimiter_then_frame", "input_hex": ["ff10aa5b", "00" + good("estop")],
         "events": [{"kind": "crc_error"}, ev("estop")]},
        {"name": "truncated_frame_then_frame",
         "input_hex": [good("seg_replace")[:12] + "00" + good("estop_clear")],
         "events": [{"kind": "crc_error"}, ev("estop_clear")]},
        {"name": "bad_crc_dropped", "input_hex": [corrupt("config") + good("config")],
         "events": [{"kind": "crc_error"}, ev("config")]},
        {"name": "oversize_dropped", "input_hex": [oversize + good("ack_ok")],
         "events": [{"kind": "overrun"}, ev("ack_ok")]},
        {"name": "oversize_no_delimiter_resync", "input_hex": [oversize[:-2], "00" + good("ack_ok")],
         "events": [{"kind": "overrun"}, ev("ack_ok")]},
        {"name": "frame_64_encoded_bad_format", "input_hex": [exactly64 + good("stop")],
         "events": [{"kind": "crc_error"}, ev("stop")]},
        {"name": "empty_frames_ignored", "input_hex": ["0000" + good("stop") + "00"],
         "events": [ev("stop")]},
        {"name": "garbage_swallows_text_until_delimiter",
         "input_hex": ["ff10" + hello + "00" + hello],
         "events": [{"kind": "crc_error"}, {"kind": "text", "text": "HELLO"}]},
        {"name": "long_text_line_overrun", "input_hex": [(b"DEVICE:" + b"x" * 80).hex() + "0a"
                                                          + "00" + good("stop")],
         "events": [{"kind": "overrun"}, ev("stop")]},
        {"name": "seq_wrap_sequence", "input_hex": [good("seq_wrap_255") + good("seq_wrap_1")],
         "events": [ev("seq_wrap_255"), ev("seq_wrap_1")]},
    ]
    return {"version": 1, "vectors": vectors, "cobs": cobs, "stream": stream}


if __name__ == "__main__":
    OUT.write_text(json.dumps(build(), indent=1) + "\n")
    print("wrote", OUT)
