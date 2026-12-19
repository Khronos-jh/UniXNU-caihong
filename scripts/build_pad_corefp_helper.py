#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Cross-compile and sign pure-arm64 (non-arm64e) unixnu-corefp-helper on Linux for OPD2404."""
from __future__ import annotations

import hashlib
import json
import os
import plistlib
import struct
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
WORK = ROOT / ".cache/pad-metal-linux"
SRC_DIR = ROOT / "package/corefp-helper"
OUT = ROOT / "out/power-caihong/corefp-helper"
IDENT = "org.unixnu.corefp-helper"

SOURCES = (
    "elf_loader.c",
    "bionic_shim.c",
    "corefp_ipc.c",
    "main.c",
    "x18_trampoline.S",
)

ENTITLEMENTS = {
    "com.apple.security.cs.allow-jit": True,
    "com.apple.security.cs.allow-unsigned-executable-memory": True,
}


def verify_pure_arm64_and_cdhash(binary: Path, expected_ident: str) -> dict:
    data = binary.read_bytes()
    magic, cpu, sub, kind, count = struct.unpack_from("<5I", data)
    # Must be MH_MAGIC_64, CPU_TYPE_ARM64, CPU_SUBTYPE_ARM64_ALL (0), MH_EXECUTE (2)
    if (magic, cpu, sub, kind) != (0xFEEDFACF, 0x0100000C, 0, 2):
        raise ValueError(
            f"Expected pure arm64 MH_EXECUTE (sub=0), got: "
            f"magic={hex(magic)} cpu={hex(cpu)} sub={hex(sub)} kind={kind}"
        )
    at = 32
    offset = length = 0
    for _ in range(count):
        cmd, size = struct.unpack_from("<2I", data, at)
        if cmd == 0x1D:
            offset, length = struct.unpack_from("<2I", data, at + 8)
            break
        at += size
    else:
        raise ValueError("Missing LC_CODE_SIGNATURE")
    packed = data[offset : offset + length]
    smagic, send, entries = struct.unpack_from(">3I", packed)
    if smagic != 0xFADE0CC0 or send > len(packed):
        raise ValueError("Invalid signature superblob")
    cd = None
    ent_blob = None
    for slot, pos in struct.iter_unpack(">2I", packed[12 : 12 + 8 * entries]):
        limit = pos + struct.unpack_from(">I", packed, pos + 4)[0]
        if slot == 0:
            cd = packed[pos:limit]
        elif slot == 5:
            ent_blob = packed[pos + 8 : limit]
    if not cd:
        raise ValueError("Missing CodeDirectory")
    if not ent_blob:
        raise ValueError("Missing embedded entitlements blob")
    actual_ent = plistlib.loads(ent_blob)
    if actual_ent != ENTITLEMENTS:
        raise ValueError(f"Entitlements mismatch: {actual_ent!r}")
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
        "entitlements": actual_ent,
    }


def main() -> None:
    OUT.mkdir(parents=True, exist_ok=True)
    bin_dir = OUT / "bin"
    ld_dir = OUT / "Library/LaunchDaemons"
    bin_dir.mkdir(parents=True, exist_ok=True)
    ld_dir.mkdir(parents=True, exist_ok=True)
    binary = bin_dir / "unixnu-corefp-helper"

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
    for src in SOURCES:
        obj = OUT / (Path(src).stem + ".o")
        cmd = [
            str(llvm_bin / "clang"),
            "-target", "arm64-apple-macos27.0",
            "-isysroot", str(sdk),
            "-Os",
            "-fstack-protector-strong",
            "-Wall", "-Wextra", "-Werror",
            "-c",
        ]
        if src.endswith(".c"):
            cmd.append("-std=c11")
        cmd.extend(["-o", str(obj), str(SRC_DIR / src)])
        subprocess.run(cmd, env=env, check=True)
        objs.append(obj)

    subprocess.run(
        [
            str(llvm_bin / "clang"),
            "-target", "arm64-apple-macos27.0",
            f"--ld-path={llvm_bin / 'ld64.lld'}",
            "-mlinker-version=1230.0",
            "-isysroot", str(sdk),
            "-Wl,-fatal_warnings",
            "-o", str(binary),
            *(str(o) for o in objs),
        ],
        env=env,
        check=True,
    )

    # Verify zero PAC instructions in pure-arm64 binary
    disasm = subprocess.check_output(
        [str(llvm_bin / "llvm-objdump"), "-d", str(binary)],
        env=env,
        text=True,
    )
    for line in disasm.splitlines():
        if any(tok in line for tok in ("\tpac", "\taut", "\tbraa", "\tbrab", "\tblraa", "\tblrab", "\tretaa", "\tretab")):
            raise ValueError(f"Unexpected PAC instruction in pure-arm64 corefp-helper: {line.strip()}")

    ent_path = OUT / "corefp-helper-entitlements.plist"
    ent_path.write_bytes(plistlib.dumps(ENTITLEMENTS, fmt=plistlib.FMT_XML))
    subprocess.run(
        [str(bindir / "ldid-metal"), f"-S{ent_path}", "-Hsha256", f"-I{IDENT}", str(binary)],
        env=env,
        check=True,
    )
    ent_path.unlink(missing_ok=True)

    meta = verify_pure_arm64_and_cdhash(binary, IDENT)

    plist_path = ld_dir / "org.unixnu.corefp-helper.plist"
    plist_data = {
        "Label": IDENT,
        "ProgramArguments": [
            "/private/var/ngpu/bin/unixnu-corefp-helper",
            "--socket",
            "/private/var/run/unixnu-corefp-helper.sock",
            "--adi-root",
            "/private/var/db/unixnu-corefp",
        ],
        "RunAtLoad": True,
        "KeepAlive": {"SuccessfulExit": False},
        "StandardErrorPath": "/private/var/log/unixnu-corefp-helper.log",
    }
    plist_path.write_bytes(plistlib.dumps(plist_data, fmt=plistlib.FMT_XML))

    report = {
        "built": True,
        "target": "macos27",
        "arch": "arm64",
        "cdhash": meta["cdhash"],
        "sha256": meta["sha256"],
        "bytes": meta["bytes"],
        "cpu_subtype": meta["cpu_subtype"],
        "code_directory_page_bytes": meta["code_directory_page_bytes"],
        "entitlements": meta["entitlements"],
        "files": {
            "bin/unixnu-corefp-helper": meta["sha256"],
            "Library/LaunchDaemons/org.unixnu.corefp-helper.plist": hashlib.sha256(plist_path.read_bytes()).hexdigest(),
        },
    }
    (OUT / "report.json").write_text(json.dumps(report, indent=2) + "\n")
    print(
        f"SUCCESS: unixnu-corefp-helper (pure arm64, 0 PAC) cdhash={meta['cdhash']} "
        f"bytes={meta['bytes']} cd_page={meta['code_directory_page_bytes']}"
    )


if __name__ == "__main__":
    main()
