#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Cross-compile and sign arm64e libunixnu_music_bridge.dylib on Linux for OPD2404."""
from __future__ import annotations

import hashlib
import json
import os
import struct
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
WORK = ROOT / ".cache/pad-metal-linux"
SRC_DIR = ROOT / "package/music-bridge"
OUT = ROOT / "out/power-caihong/music-bridge"
IDENT = "org.unixnu.music-bridge"


def verify_dylib_and_cdhash(binary: Path, expected_ident: str) -> dict:
    data = binary.read_bytes()
    magic, cpu, sub, kind, count = struct.unpack_from("<5I", data)
    # MH_MAGIC_64, CPU_TYPE_ARM64, arm64e subtype, MH_DYLIB (6)
    if (magic, cpu, kind) != (0xFEEDFACF, 0x0100000C, 6) or sub not in (0x80000002, 0x81000002):
        raise ValueError(
            f"Unexpected arm64e dylib header: magic={hex(magic)} cpu={hex(cpu)} sub={hex(sub)} kind={kind}"
        )
    at = 32
    offset = length = 0
    for _ in range(count):
        cmd, size = struct.unpack_from("<2I", data, at)
        if cmd == 0x1D:
            offset, length = struct.unpack_from("<2I", data, at + 8)
        elif cmd == 0x19:  # LC_SEGMENT_64
            nsects = struct.unpack_from("<I", data, at + 64)[0]
            sec_at = at + 72
            for _ in range(nsects):
                sectname = data[sec_at : sec_at + 16].split(b"\0", 1)[0].decode(errors="ignore")
                if sectname in ("__mod_init_func", "__init_offsets"):
                    raise ValueError(f"Forbidden static initializer section {sectname} in music bridge dylib")
                sec_at += 80
        at += size
    if not offset or not length:
        raise ValueError("Missing LC_CODE_SIGNATURE")
    packed = data[offset : offset + length]
    smagic, send, entries = struct.unpack_from(">3I", packed)
    if smagic != 0xFADE0CC0 or send > len(packed):
        raise ValueError("Invalid signature superblob")
    cd = None
    for slot, pos in struct.iter_unpack(">2I", packed[12 : 12 + 8 * entries]):
        limit = pos + struct.unpack_from(">I", packed, pos + 4)[0]
        if slot == 0:
            cd = packed[pos:limit]
            break
    if not cd:
        raise ValueError("Missing CodeDirectory")
    cmagic, csize, _, flags, hashes, ident_off, specials, pages, limit = struct.unpack_from(">9I", cd)
    name = cd[ident_off : cd.index(b"\0", ident_off)].decode()
    page_shift = cd[39]
    page_size = 1 << page_shift
    if (cmagic, csize, limit, name) != (0xFADE0C02, len(cd), offset, expected_ident) or not (flags & 2):
        raise ValueError(f"Unexpected CodeDirectory for {name}")
    for i in range(pages):
        start = hashes + 32 * i
        want = hashlib.sha256(data[i * page_size : min((i + 1) * page_size, limit)]).digest()
        if cd[start : start + 32] != want:
            raise ValueError(f"Code page {i} hash mismatch")
    return {
        "cdhash": hashlib.sha256(cd).hexdigest()[:40],
        "sha256": hashlib.sha256(data).hexdigest(),
        "bytes": len(data),
        "cpu_subtype": hex(sub),
        "code_directory_page_bytes": page_size,
    }


def main() -> None:
    OUT.mkdir(parents=True, exist_ok=True)
    lib_dir = OUT / "lib"
    lib_dir.mkdir(parents=True, exist_ok=True)
    dylib = lib_dir / "libunixnu_music_bridge.dylib"

    llvm = WORK / "llvm-apt/sysroot/usr"
    llvm_bin = llvm / "lib/llvm-24/bin"
    sdk = WORK / "sdk-extract/Library/Developer/CommandLineTools/SDKs/MacOSX27.2.sdk"
    bindir = WORK / "bin"
    tmp_dir = ROOT / ".cache/tmp"
    tmp_dir.mkdir(parents=True, exist_ok=True)
    env = dict(
        os.environ,
        TMPDIR=str(tmp_dir),
        PATH=f"{bindir}:{os.environ['PATH']}",
        PAD_METAL_SDK=str(sdk),
        PAD_METAL_BIN=str(bindir),
        PAD_METAL_LLVM=str(llvm_bin),
        LD_LIBRARY_PATH=f"{llvm}/lib/x86_64-linux-gnu:{llvm}/lib/llvm-24/lib",
    )

    objs: list[Path] = []
    for src in ("MusicBridge.mm", "MusicEmeController.mm", "MusicFairPlayController.mm"):
        obj = OUT / (Path(src).stem + ".o")
        subprocess.run(
            [
                str(llvm_bin / "clang++"),
                "-std=c++17",
                "-target", "arm64e-apple-macos27.0",
                "-isysroot", str(sdk),
                "-Os",
                "-fobjc-arc",
                "-fvisibility=hidden",
                "-fstack-protector-strong",
                "-Wall", "-Wextra", "-Werror",
                "-c",
                "-o", str(obj),
                str(SRC_DIR / src),
            ],
            env=env,
            check=True,
        )
        objs.append(obj)

    subprocess.run(
        [
            str(llvm_bin / "clang++"),
            "-target", "arm64e-apple-macos27.0",
            f"--ld-path={llvm_bin / 'ld64.lld'}",
            "-mlinker-version=1230.0",
            "-isysroot", str(sdk),
            "-dynamiclib",
            "-install_name", "/usr/lib/libunixnu_music_bridge.dylib",
            "-fobjc-arc",
            "-Wl,-fatal_warnings",
            "-framework", "Foundation",
            "-framework", "CoreFoundation",
            "-framework", "AVFoundation",
            "-framework", "CoreMedia",
            *(str(o) for o in objs),
            "-o", str(dylib),
        ],
        env=env,
        check=True,
    )

    subprocess.run(
        [str(bindir / "ldid-metal"), "-S", "-Hsha256", f"-I{IDENT}", str(dylib)],
        env=env,
        check=True,
    )

    meta = verify_dylib_and_cdhash(dylib, IDENT)
    report = {
        "built": True,
        "target": "macos27",
        "arch": "arm64e",
        "cdhash": meta["cdhash"],
        "sha256": meta["sha256"],
        "bytes": meta["bytes"],
        "cpu_subtype": meta["cpu_subtype"],
        "code_directory_page_bytes": meta["code_directory_page_bytes"],
        "files": {
            "lib/libunixnu_music_bridge.dylib": meta["sha256"],
        },
    }
    (OUT / "report.json").write_text(json.dumps(report, indent=2) + "\n")
    print(
        f"SUCCESS: libunixnu_music_bridge.dylib (arm64e, 0 mod_init_func) cdhash={meta['cdhash']} "
        f"bytes={meta['bytes']} cd_page={meta['code_directory_page_bytes']}"
    )


if __name__ == "__main__":
    main()
