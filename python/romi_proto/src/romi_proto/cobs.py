"""Consistent Overhead Byte Stuffing (without the 0x00 delimiter)."""
from __future__ import annotations


class CobsError(ValueError):
    pass


def cobs_encode(data: bytes) -> bytes:
    out = bytearray()
    block = bytearray()
    for b in data:
        if b == 0:
            out.append(len(block) + 1)
            out += block
            block.clear()
        else:
            block.append(b)
            if len(block) == 254:
                out.append(255)
                out += block
                block.clear()
    out.append(len(block) + 1)
    out += block
    return bytes(out)


def cobs_decode(data: bytes) -> bytes:
    """Decode; raises CobsError on malformed input (empty, embedded 0x00,
    code byte running past the end)."""
    if not data:
        raise CobsError("empty COBS input")
    out = bytearray()
    i = 0
    n = len(data)
    while i < n:
        code = data[i]
        if code == 0:
            raise CobsError("zero code byte")
        end = i + code
        if end > n:
            raise CobsError("code byte runs past end")
        chunk = data[i + 1:end]
        if 0 in chunk:
            raise CobsError("zero inside block")
        out += chunk
        i = end
        if code != 255 and i < n:
            out.append(0)
    return bytes(out)
