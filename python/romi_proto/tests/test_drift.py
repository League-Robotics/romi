"""protocol.json vs messages.h (parsed) vs messages.py: any divergence fails."""
import copy
import dataclasses
import json
import re
from pathlib import Path

from romi_proto import messages as m
from romi_proto.codec import _STRUCTS

ROOT = Path(__file__).resolve().parents[3]
HEADER = (ROOT / "firmware/core/include/romi_fw/messages.h").read_text()
TABLE = json.loads((ROOT / "protocol/protocol.json").read_text())

CTYPE = {"u8": "uint8_t", "u16": "uint16_t", "u32": "uint32_t",
         "i8": "int8_t", "i16": "int16_t", "i32": "int32_t"}
SIZE = {"u8": 1, "u16": 2, "u32": 4, "i8": 1, "i16": 2, "i32": 4}


def strip_comments(text):
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.S)
    return re.sub(r"//[^\n]*", "", text)


def header_structs(text):
    text = strip_comments(text)
    out = {}
    for name, body in re.findall(r"\bstruct\s+(\w+)\s*\{(.*?)\n\};", text, flags=re.S):
        fields = []
        for line in body.splitlines():
            mm = re.match(r"\s*(u?int\d+_t)\s+(\w+)(?:\[(\w+)\])?\s*;", line)
            if mm:
                fields.append((mm.group(2), mm.group(1), mm.group(3)))
        out[name] = fields
    return out


def header_enum(text, enum):
    text = strip_comments(text)
    body = re.search(r"enum\s+%s\s*:\s*\w+\s*\{(.*?)\};" % enum, text, flags=re.S).group(1)
    return {n: eval(v.strip().replace("1u", "1"), {}) for n, v in
            re.findall(r"(\w+)\s*=\s*([^,]+?)\s*(?:,|$)", body.strip(), flags=re.M)}


def header_consts(text):
    text = strip_comments(text)
    return {n: int(v, 0) for n, v in re.findall(
        r"static const \w+ (k\w+) = (0x[0-9a-fA-F]+|\d+);", text)}


def check(table, header=HEADER, py=m):
    """Return a list of drift problems (empty = consistent)."""
    problems = []
    structs = header_structs(header)
    consts = header_consts(header)
    c = table["constants"]
    for key, hname in [("max_payload", "kMaxPayload"), ("max_frame", "kMaxFrame"),
                       ("max_encoded_frame", "kMaxEncodedFrame"), ("seq_min", "kSeqMin"),
                       ("seq_max", "kSeqMax"), ("uart_baud", "kUartBaud"),
                       ("max_name", "kMaxName")]:
        if consts.get(hname) != c[key]:
            problems.append("header %s != table %s" % (hname, key))
    if consts.get("kCrcPoly") != int(c["crc"]["poly"], 0):
        problems.append("header poly")
    if consts.get("kCrcInit") != int(c["crc"]["init"], 0):
        problems.append("header crc init")
    if consts.get("kMaxTextLine") != c["text"]["max_line"]:
        problems.append("header max text line")
    py_consts = {"max_payload": py.MAX_PAYLOAD, "max_frame": py.MAX_FRAME,
                 "max_encoded_frame": py.MAX_ENCODED_FRAME, "seq_min": py.SEQ_MIN,
                 "seq_max": py.SEQ_MAX, "uart_baud": py.UART_BAUD, "usb_baud": py.USB_BAUD,
                 "max_name": py.MAX_NAME}
    for key, v in py_consts.items():
        if c[key] != v:
            problems.append("py constant %s" % key)
    if py.CRC_POLY != int(c["crc"]["poly"], 0) or py.CRC_INIT != int(c["crc"]["init"], 0):
        problems.append("py crc constants")
    if py.HELLO != c["text"]["hello"] or py.DEVICE_PREFIX != c["text"]["device_prefix"]:
        problems.append("py text constants")

    enums = header_enum  # alias
    msgs = enums(header, "MsgType")
    for f in table["frames"]:
        n = f["name"]
        if msgs.get("MSG_" + n) != f["type"]:
            problems.append("header MSG_%s value" % n)
        if py.MsgType[n].value != f["type"]:
            problems.append("py MsgType.%s value" % n)
        cls = py.MESSAGE_TYPES.get(f["type"])
        if cls is None or cls.__name__ != f["py"]:
            problems.append("py class for %s" % n)
            continue
        # fields, names and order
        tnames = [x["name"] for x in f["fields"]]
        pynames = [x.name for x in dataclasses.fields(cls)]
        if pynames != tnames:
            problems.append("py fields of %s: %s != %s" % (n, pynames, tnames))
        # wire size
        if f["type"] in _STRUCTS:
            expected = sum(SIZE[x["type"]] * (3 if x["name"] in ("gyro", "accel") else 1)
                           for x in f["fields"])
            if _STRUCTS[f["type"]].size != expected or f["payload_size"] != expected:
                problems.append("payload size of %s" % n)
        # C++ struct
        if f["cpp"] is None:
            if f["fields"]:
                problems.append("%s has fields but no cpp struct" % n)
            continue
        hs = structs.get(f["cpp"])
        if hs is None:
            problems.append("header struct %s missing" % f["cpp"])
            continue
        if n == "SET_IDENTITY":
            want = [("uid", "uint32_t", None), ("name_len", "uint8_t", None),
                    ("name", "uint8_t", "kMaxName")]
        else:
            want = []
            for x in f["fields"]:
                arr = "3" if x["name"] in ("gyro", "accel") else None
                want.append((x["name"], CTYPE[x["type"]], arr))
        if hs != want:
            problems.append("header struct %s: %s != %s" % (f["cpp"], hs, want))

    def check_enum(hname, prefix, items, key, pyenum):
        he = header_enum(header, hname)
        for it in items:
            want = it[key] if key == "value" else 1 << it["bit"]
            if he.get(prefix + it["name"]) != want:
                problems.append("header %s%s" % (prefix, it["name"]))
            if int(pyenum[it["name"]].value) != want:
                problems.append("py %s.%s" % (pyenum.__name__, it["name"]))
        if len(he) != len(items):
            problems.append("header %s has %d members, table %d" % (hname, len(he), len(items)))
        if len(pyenum) != len(items):
            problems.append("py %s member count" % pyenum.__name__)

    check_enum("Status", "ST_", table["status_codes"], "value", py.Status)
    check_enum("FastFlag", "FLAG_", table["flag_bits"], "bit", py.FastFlag)
    check_enum("SegReason", "REASON_", table["seg_reasons"], "value", py.SegReason)
    check_enum("SegDoneFlag", "SEGFLAG_", table["seg_done_flag_bits"], "bit", py.SegDoneFlag)
    return problems


def test_no_drift():
    assert check(TABLE) == []


def test_header_parser_sees_everything():
    # guards the regex parsing itself: all 10 payload structs were found
    assert len(header_structs(HEADER)) >= 10
    assert header_structs(HEADER)["TlmFast"][0] == ("t", "uint32_t", None)


def mutate(fn):
    t = copy.deepcopy(TABLE)
    fn(t)
    return t


def frame(t, name):
    return next(f for f in t["frames"] if f["name"] == name)


def test_changing_a_field_type_is_detected():
    t = mutate(lambda t: frame(t, "JOG")["fields"][0].__setitem__("type", "i32"))
    assert check(t)


def test_changing_a_field_name_is_detected():
    t = mutate(lambda t: frame(t, "TLM_SLOW")["fields"][0].__setitem__("name", "batt"))
    assert check(t)


def test_changing_a_frame_type_is_detected():
    t = mutate(lambda t: frame(t, "ACK").__setitem__("type", 0x90))
    assert check(t)


def test_changing_a_constant_or_enum_is_detected():
    assert check(mutate(lambda t: t["constants"].__setitem__("max_payload", 59)))
    assert check(mutate(lambda t: t["status_codes"][1].__setitem__("value", 9)))
    assert check(mutate(lambda t: t["flag_bits"][0].__setitem__("bit", 15)))


def test_changing_the_header_is_detected():
    broken = HEADER.replace("int16_t vl;\n  int16_t vr;\n  uint32_t s;",
                            "int32_t vl;\n  int16_t vr;\n  uint32_t s;", 1)
    assert broken != HEADER and check(TABLE, header=broken)
    broken = HEADER.replace("ST_QUEUE_FULL = 2", "ST_QUEUE_FULL = 9")
    assert check(TABLE, header=broken)
