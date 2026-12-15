#!/usr/bin/env python3
"""Generate package/PadSensorsRegistryData.h from complete OPD2404 stock sensor registry + ODM configs."""
from pathlib import Path
import sys

REG_DIR = Path("/root/unixnuPad/out/sensors-opd2404/extracted/mnt/vendor/persist/sensors/registry/registry")
ODM_DIR = Path("/root/unixnuPad/out/sensors-opd2404/odm-config")
META_DIR = Path("/root/unixnuPad/out/sensors-opd2404/persist-meta")
OUT_H = Path("/root/unixnuPad/package/PadSensorsRegistryData.h")


def main() -> int:
    if not REG_DIR.is_dir() or not ODM_DIR.is_dir() or not META_DIR.is_dir():
        print(f"Missing sensor input dir(s): {REG_DIR} / {ODM_DIR} / {META_DIR}", file=sys.stderr)
        return 1

    # Embed ALL 410 stock persist registry files in __DATA,__data (zero __PRELINK_TEXT cost)
    reg_files = sorted(p for p in REG_DIR.iterdir() if p.is_file())

    blob = bytearray()
    reg_entries = []
    for p in reg_files:
        data = p.read_bytes()
        off = len(blob)
        blob.extend(data)
        reg_entries.append((p.name, off, len(data), 1785921179))

    extra_items = []
    # ODM /odm/etc/sensor/config/* (mtime 1785926330 matches stock sns_reg_config)
    for p in sorted(ODM_DIR.iterdir()):
        if p.is_file():
            extra_items.append((p.name, p.read_bytes(), 1785926330))

    # Persist metadata: exact unmodified stock sns_reg_version + parsed_file_list.csv
    ver_path = META_DIR / "sns_reg_version"
    if ver_path.is_file():
        extra_items.append(("sns_reg_version", ver_path.read_bytes(), 1785921179))
    csv_path = META_DIR / "parsed_file_list.csv"
    if csv_path.is_file():
        extra_items.append(("parsed_file_list.csv", csv_path.read_bytes(), 1785926330))

    # Synthesize /vendor/etc/sensors/config/json.lst matching the exact 70 vendor JSONs recorded in sns_reg_config
    import json
    sns_cfg_path = REG_DIR / "sns_reg_config"
    if sns_cfg_path.is_file():
        cfg = json.loads(sns_cfg_path.read_text(encoding="utf-8", errors="ignore")).get("sns_reg_config", {})
        vendor_jsons = [k for k, v in cfg.items() if isinstance(v, dict) and v.get("data") == "1785921179" and k.endswith(".json")]
        extra_items.append(("json.lst", ("\n".join(vendor_jsons) + "\n").encode("utf-8"), 1785921179))

    extra_items.sort(key=lambda x: x[0])
    extra_entries = []
    for name, data, mtime in extra_items:
        off = len(blob)
        blob.extend(data)
        extra_entries.append((name, off, len(data), mtime))

    lines = [
        "// SPDX-License-Identifier: BSD-2-Clause-Patent",
        "// Auto-generated from bound OPD2404 complete sensor registry + /odm/etc/sensor/config + persist metadata",
        f"// Registry files: {len(reg_entries)}, extra files: {len(extra_entries)}, total bytes: {len(blob)}",
        "#pragma once",
        "#include <stdint.h>",
        "",
        "struct PadSensorRegEntry {",
        "    const char *name;",
        "    uint32_t offset;",
        "    uint32_t size;",
        "    int64_t mtime;",
        "};",
        "",
        f"static uint8_t kPadSensorRegBlob[{len(blob)}] __attribute__((section(\"__DATA,__data\"))) = {{",
    ]
    for i in range(0, len(blob), 16):
        chunk = ", ".join(f"0x{b:02x}" for b in blob[i:i+16])
        lines.append(f"    {chunk},")
    lines.append("};")
    lines.append("")
    lines.append(f"static PadSensorRegEntry kPadSensorRegEntries[{len(reg_entries)}] __attribute__((section(\"__DATA,__data\"))) = {{")
    for name, off, sz, mt in reg_entries:
        esc = name.replace("\\", "\\\\").replace('"', '\\"')
        lines.append(f'    {{ "{esc}", {off}u, {sz}u, {mt}LL }},')
    lines.append("};")
    lines.append(f"static constexpr uint32_t kPadSensorRegCount = {len(reg_entries)}u;")
    lines.append("")
    lines.append(f"static PadSensorRegEntry kPadSensorExtraEntries[{len(extra_entries)}] __attribute__((section(\"__DATA,__data\"))) = {{")
    for name, off, sz, mt in extra_entries:
        esc = name.replace("\\", "\\\\").replace('"', '\\"')
        lines.append(f'    {{ "{esc}", {off}u, {sz}u, {mt}LL }},')
    lines.append("};")
    lines.append(f"static constexpr uint32_t kPadSensorExtraCount = {len(extra_entries)}u;")
    lines.append("")
    OUT_H.write_text("\n".join(lines), encoding="utf-8")
    print(f"Wrote {OUT_H} ({len(reg_entries)} reg + {len(extra_entries)} extra files, {len(blob)} payload bytes)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
