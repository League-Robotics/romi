"""Stream parser against the shared stream vectors, plus properties."""
import dataclasses
import json
import random
from pathlib import Path

import pytest

from romi_proto import messages as m
from romi_proto.codec import encode_frame
from romi_proto.messages import Frame, TextLine
from romi_proto.stream import StreamParser

ROOT = Path(__file__).resolve().parents[3]
DATA = json.loads((ROOT / "protocol" / "vectors" / "frames.json").read_text())
VEC = {v["name"]: v for v in DATA["vectors"]}


def expected(case):
    items, crc, over = [], 0, 0
    for ev in case["events"]:
        if ev["kind"] == "frame":
            items.append(("frame", ev["vector"]))
        elif ev["kind"] == "text":
            items.append(("text", ev["text"]))
        elif ev["kind"] == "crc_error":
            crc += 1
        elif ev["kind"] == "overrun":
            over += 1
    return items, crc, over


def run(case, split):
    p = StreamParser()
    data = b"".join(bytes.fromhex(h) for h in case["input_hex"])
    got = []
    if split:
        for b in data:
            got += p.feed(bytes([b]))
    else:
        for h in case["input_hex"]:
            got += p.feed(bytes.fromhex(h))
    return p, got


@pytest.mark.parametrize("split", [False, True], ids=["chunks", "bytes"])
@pytest.mark.parametrize("case", DATA["stream"], ids=lambda c: c["name"])
def test_stream_vectors(case, split):
    items, crc, over = expected(case)
    p, got = run(case, split)
    out = []
    for g in got:
        if isinstance(g, TextLine):
            out.append(("text", g.text))
        else:
            out.append(("frame", g))
    assert len(out) == len(items)
    for (k, v), (ek, ev) in zip(out, items):
        assert k == ek
        if k == "text":
            assert v == ev
        else:
            vec = VEC[ev]
            assert v.seq == vec["seq"]
            assert encode_frame(v.message, v.seq).hex() == vec["encoded_hex"]
    assert p.crc_errors == crc
    assert p.overruns == over


def test_frames_never_start_with_text_markers():
    rng = random.Random(1234)
    for _ in range(3000):
        t = rng.choice(list(m.MESSAGE_TYPES))
        cls = m.MESSAGE_TYPES[t]
        kw = {}
        for f in dataclasses.fields(cls):
            if f.name in ("gyro", "accel"):
                kw[f.name] = tuple(rng.randint(-32768, 32767) for _ in range(3))
            elif f.name == "name":
                kw[f.name] = "".join(rng.choice("abcxyz") for _ in range(rng.randint(0, 16)))
            else:
                kw[f.name] = rng.randint(0, 255)
        if cls is m.TlmFast:
            kw["flags"] = rng.randint(0, 0xFFFF)
        msg = cls(**kw)
        enc = encode_frame(msg, rng.randint(0, 255))
        assert enc[0] not in (ord("H"), ord("D"))
        p = StreamParser()
        out = p.feed(enc)
        assert len(out) == 1 and isinstance(out[0], Frame) and out[0].message == msg
        assert p.crc_errors == 0


def test_random_garbage_resynchronises():
    rng = random.Random(99)
    good = encode_frame(m.Stop(), 9)
    for _ in range(300):
        junk = bytes(rng.randint(1, 255) for _ in range(rng.randint(0, 200)))
        p = StreamParser()
        out = p.feed(junk + b"\x00" + good)
        frames = [o for o in out if isinstance(o, Frame)]
        # a junk run can never swallow the frame that follows its delimiter
        assert frames and frames[-1].message == m.Stop() and frames[-1].seq == 9


def test_counters_accumulate():
    p = StreamParser()
    p.feed(b"\x01\x02\x03\x00" * 3 + b"A" * 80 + b"\x00")
    assert p.crc_errors == 3 and p.overruns == 1
