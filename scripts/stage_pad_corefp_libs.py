#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Stage user-provided Android Apple Music AArch64 FairPlay .so libraries for OPD2404.

Proprietary .so binaries are NEVER committed to Git (always stored in gitignored
.cache/corefp-libs/ locally and /private/var/db/unixnu-corefp/lib/ on the tablet).
"""
from __future__ import annotations

import argparse
import hashlib
import io
import json
import struct
import subprocess
import zipfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_OUT = ROOT / ".cache/corefp-libs"
SSH_CONF = ROOT / "private/opd2404-ssh.conf"
REMOTE_DIR = "/Users/Shared/unixnu-corefp/lib"

LIBS = (
    "libCoreFP.so",
    "libCoreADI.so",
    "libFPDIFor3P.so",
    "libCoreLSKD.so",
    "libstoreapi.so",
    "libc++_shared.so",
)
REQUIRED = ("libCoreFP.so", "libCoreLSKD.so", "libstoreapi.so")


def verify_elf64_aarch64(path: Path) -> dict:
    data = path.read_bytes()
    if len(data) < 64 or data[:4] != b"\x7fELF":
        raise SystemExit(f"{path.name}: not an ELF file")
    ei_class, ei_data = data[4], data[5]
    e_type, e_machine = struct.unpack_from("<HH", data, 16)
    if (ei_class, ei_data, e_type, e_machine) != (2, 1, 3, 183):
        raise SystemExit(f"{path.name}: expected ELF64 LSB ET_DYN EM_AARCH64")
    return {"size": len(data), "sha256": hashlib.sha256(data).hexdigest()}


def extract_from_zip(zf: zipfile.ZipFile, out_dir: Path, staged: dict[str, Path]) -> None:
    for name in zf.namelist():
        for lib in LIBS:
            if name.endswith(f"lib/arm64-v8a/{lib}") and lib not in staged:
                dst = out_dir / lib
                dst.write_bytes(zf.read(name))
                staged[lib] = dst
        if name.endswith(".apk") and ("arm64" in name.lower() or "base" in name.lower()):
            with zipfile.ZipFile(io.BytesIO(zf.read(name)), "r") as nested:
                extract_from_zip(nested, out_dir, staged)


def stage_from_apk(apk_path: Path, out_dir: Path) -> dict[str, Path]:
    if not apk_path.is_file():
        raise SystemExit(f"APK/bundle not found: {apk_path}")
    out_dir.mkdir(parents=True, exist_ok=True)
    staged: dict[str, Path] = {}
    with zipfile.ZipFile(apk_path, "r") as zf:
        extract_from_zip(zf, out_dir, staged)
    return staged


def stage_from_adb(serial: str, out_dir: Path) -> dict[str, Path]:
    out_dir.mkdir(parents=True, exist_ok=True)
    adb = ["adb", "-s", serial]
    pm = subprocess.check_output(adb + ["shell", "pm", "path", "com.apple.android.music"], text=True).strip()
    apks = [line.removeprefix("package:").strip() for line in pm.splitlines() if line.startswith("package:")]
    if not apks:
        raise SystemExit("com.apple.android.music is not installed on bound Android device")
    app_dir = str(Path(apks[0]).parent)
    staged: dict[str, Path] = {}
    # 1. Try extracted native lib dir first
    for lib in LIBS:
        dst = out_dir / lib
        res = subprocess.run(adb + ["pull", f"{app_dir}/lib/arm64/{lib}", str(dst)], capture_output=True)
        if res.returncode == 0 and dst.is_file():
            staged[lib] = dst
    # 2. Fall back to pulling split/base APKs if libs are stored uncompressed inside APK
    if not all(r in staged for r in REQUIRED):
        for remote_apk in apks:
            if "arm64" in remote_apk or "base.apk" in remote_apk:
                local_apk = out_dir / Path(remote_apk).name
                subprocess.run(adb + ["pull", remote_apk, str(local_apk)], check=True)
                with zipfile.ZipFile(local_apk, "r") as zf:
                    extract_from_zip(zf, out_dir, staged)
                local_apk.unlink(missing_ok=True)
    return staged


def push_to_macos(out_dir: Path) -> None:
    files = [out_dir / lib for lib in LIBS if (out_dir / lib).is_file()]
    if not all((out_dir / r).is_file() for r in REQUIRED):
        raise SystemExit(f"Missing required libraries in {out_dir}")
    subprocess.run(
        ["ssh", "-F", str(SSH_CONF), "caihong", f"mkdir -p {REMOTE_DIR} && chmod 0755 /Users/Shared/unixnu-corefp {REMOTE_DIR}"],
        check=True,
    )
    subprocess.run(
        ["scp", "-F", str(SSH_CONF), *(str(f) for f in files), f"caihong:{REMOTE_DIR}/"],
        check=True,
    )
    reload_perl = (
        f'chmod 0644 {REMOTE_DIR}/*.so && '
        'perl -e \''
        'use IO::Socket::UNIX;'
        'my $s = IO::Socket::UNIX->new(Type => SOCK_STREAM(), Peer => "/private/var/run/unixnu-corefp-helper.sock") or exit 0;'
        f'my $p = "{REMOTE_DIR}/libCoreFP.so";'
        'syswrite($s, pack("VvvVVVV", 0x43465031, 1, 3, 0, 0, length($p), 0) . $p);'
        'my $h = ""; sysread($s, $h, 24);'
        '\''
    )
    subprocess.run(["ssh", "-F", str(SSH_CONF), "caihong", reload_perl], check=True)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", type=Path, default=DEFAULT_OUT)
    ap.add_argument("--apk", type=Path, default=None, help="Path to Apple Music Android .apk/.apkm/.xapk")
    ap.add_argument("--adb", type=str, default=None, help="ADB target (e.g. 192.168.2.73:<port>)")
    ap.add_argument("--push-macos", action="store_true", help="Push staged .so files to OPD2404 macOS")
    args = ap.parse_args()

    out = args.out.resolve()
    if args.apk:
        staged = stage_from_apk(args.apk, out)
    elif args.adb:
        staged = stage_from_adb(args.adb, out)
    else:
        staged = {lib: out / lib for lib in LIBS if (out / lib).is_file()}

    manifest = {}
    for lib, path in sorted(staged.items()):
        manifest[lib] = verify_elf64_aarch64(path)
    missing = [r for r in REQUIRED if r not in manifest]
    if missing:
        raise SystemExit(f"Missing required libraries: {missing}")

    (out / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    print(f"Staged {len(manifest)} arm64 ELF libraries in {out}:")
    for lib, info in manifest.items():
        print(f"  {lib}: {info['size']} B sha256={info['sha256'][:16]}...")

    if args.push_macos:
        push_to_macos(out)
        print("Pushed libraries to OPD2404 macOS and restarted org.unixnu.corefp-helper")


if __name__ == "__main__":
    main()
