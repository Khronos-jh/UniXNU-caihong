#!/usr/bin/env python3
"""Wrap the board's small LLVM compute fixture in a single-function Metal library."""
import hashlib
from pathlib import Path
import struct
import subprocess
import sys


def tag(name, data):
    return struct.pack('<4sH', name, len(data)) + data


def build(path):
    fixture = Path(__file__).resolve().parents[1] / "tests/pad_imageblock.ll"
    bc = subprocess.check_output(["llvm-as", fixture, "-o", "-"])
    if bc.startswith(b'BC\xc0\xde'):
        bc = struct.pack('<5I', 0x0b17c0de, 0, 20, len(bc), 0xffffffff) + bc
    record = (tag(b'NAME', b'pad_slices\0') + tag(b'TYPE', b'\x02') +
              tag(b'HASH', hashlib.sha256(bc).digest()) + tag(b'OFFT', bytes(24)) +
              tag(b'VERS', struct.pack('<4H', 2, 9, 3, 0)) +
              tag(b'MDSZ', struct.pack('<Q', len(bc))) + b'ENDT')
    size = len(record) + 4
    entries = struct.pack('<2I', 1, size) + record + b'ENDT'
    empty = struct.pack('<I4s', 8, b'ENDT')
    public = 88 + len(entries)
    private = public + len(empty)
    code = private + len(empty)
    header = struct.pack('<4sHHHBBHH9Q', b'MTLB', 0x8001, 2, 9, 0, 0x81, 27, 3,
                         code + len(bc), 88, size, public, len(empty), private, len(empty), code, len(bc))
    path.write_bytes(header + entries + empty + empty + bc)


if __name__ == "__main__":
    build(Path(sys.argv[1]))
