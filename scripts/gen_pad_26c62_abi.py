#!/usr/bin/env python3
"""Generate and PAC-verify all 9 OPD2404 ABI fixtures for macOS 27.3 (26C62) from kernelcache.decompressed."""
import copy
import hashlib
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "sources/UniXNU/kits/XnuPrelink"))
from kc_image import Image

KC_OLD = ROOT / "out/build/ipsw/26C5035r/kernelcache.decompressed"
KC_NEW = ROOT / "out/build/ipsw/26C62/kernelcache.decompressed"
OUT_DIR = ROOT / "scripts/abi-26C62"


def load_kc(path: Path):
    raw = path.read_bytes()
    sha = hashlib.sha256(raw).hexdigest()
    img = Image(raw)
    fix = img.fixups()
    by_name = {}
    by_addr = {}
    # Index all entries (kernel + all kexts)
    for eid, (va, off) in img.entries.items():
        sub = Image(raw, off)
        for a, ns in sub.symbols().items():
            names = ns if isinstance(ns, list) else [ns]
            by_addr.setdefault(a, []).extend((eid, n) for n in names)
            for n in names:
                by_name.setdefault(n, []).append((eid, a))
    return raw, sha, img, fix, by_name, by_addr


def main():
    print("Loading 26C5035r and 26C62 kernelcaches...", flush=True)
    raw1, sha1, img1, fix1, name1, addr1 = load_kc(KC_OLD)
    raw2, sha2, img2, fix2, name2, addr2 = load_kc(KC_NEW)
    print(f"  26C5035r sha256={sha1}")
    print(f"  26C62    sha256={sha2}")

    # Helper: map an address from 26C5035r -> 26C62 via its exact (entry, symbol_name)
    def map_addr(va_hex: str, hint_name: str = None) -> str:
        va = int(va_hex, 16)
        if hint_name and hint_name in name2:
            cands = name2[hint_name]
            if len(cands) == 1:
                return hex(cands[0][1])
            # Match entry from old
            old_eids = {eid for eid, n in addr1.get(va, []) if n == hint_name}
            for eid, a2 in cands:
                if eid in old_eids:
                    return hex(a2)
        syms = addr1.get(va, [])
        if not syms:
            raise RuntimeError(f"No symbol at {va_hex} (hint={hint_name}) in 26C5035r")
        for eid, n in syms:
            for eid2, a2 in name2.get(n, []):
                if eid2 == eid:
                    return hex(a2)
        raise RuntimeError(f"Could not map {va_hex} ({syms}) to 26C62")

    # Helper: read vtable slots in 26C62 and verify 100% count + PAC diversity match vs 26C5035r
    def map_vtable(old_vt_hex: str, old_slots: list, label: str):
        old_vt = int(old_vt_hex, 16)
        # old_vt is either __ZTV... or __ZTV... + 16; check both!
        if old_vt in addr1:
            new_vt = int(map_addr(old_vt_hex), 16)
            slot_base = new_vt + 16 if (new_vt not in fix2 and (new_vt + 16) in fix2) else new_vt
        elif (old_vt - 16) in addr1:
            new_sym = int(map_addr(hex(old_vt - 16)), 16)
            new_vt = new_sym + 16
            slot_base = new_vt
        else:
            raise RuntimeError(f"Cannot locate vtable symbol for {label} @ {old_vt_hex}")
        old_slot_base = old_vt + 16 if (old_vt not in fix1 and (old_vt + 16) in fix1) else old_vt
        # Verify slot_base has chained fixups
        new_slots = []
        preserved_overrides = 0
        for idx, (old_t, old_d) in enumerate(old_slots):
            site1 = old_slot_base + 8 * idx
            site2 = slot_base + 8 * idx
            if site2 not in fix2:
                raise RuntimeError(f"{label} slot {idx} @ {hex(site2)} missing fixup in 26C62")
            t1, auth1, _, d1 = fix1[site1][:4]
            t2, auth2, _, d2 = fix2[site2][:4]
            if d1 != d2:
                raise RuntimeError(f"{label} slot {idx} kernelcache PAC diversity DIFF: 26C5035r={hex(d1)} vs 26C62={hex(d2)}")
            # If the 26C5035r fixture deliberately recorded a caller-site diversity on a pure-virtual slot
            # (e.g. setNotifyTagMaskGated from oracle-vma2), preserve it once KC equality is proven.
            if hex(d1) != old_d:
                preserved_overrides += 1
                out_d = old_d
            else:
                out_d = hex(d2)
            new_slots.append([hex(t2), out_d])
        # Ensure next slot is NOT a vtable pointer (i.e. vtable did not grow!)
        next_site = slot_base + 8 * len(old_slots)
        if next_site in fix2 and fix2[next_site][1] == 1:
            raise RuntimeError(f"{label} vtable GREW past {len(old_slots)} slots in 26C62!")
        extra = f" ({preserved_overrides} pure-virtual caller diversities preserved)" if preserved_overrides else ""
        print(f"  [OK] {label}: {len(new_slots)} slots, 100% PAC diversity match{extra} ({hex(old_vt)} -> {hex(new_vt)})")
        return hex(new_vt), new_slots

    def text_range(img, eid):
        _, off = img.entries[eid]
        sub = Image(img.data, off)
        for s in sub.sections:
            if s["segment"] == "__TEXT_EXEC" and s["name"] == "__text":
                return [hex(s["va"]), hex(s["va"] + s["size"])]
        raise RuntimeError(f"No __TEXT_EXEC.__text for {eid}")

    OUT_DIR.mkdir(parents=True, exist_ok=True)

    # 1. ioaccelerator-base-abi-26C62.json
    d = json.loads((ROOT / "sources/UniXNU/scripts/data/ioaccelerator-base-abi-26C5035r.json").read_text())
    d2 = copy.deepcopy(d)
    d2["kernelcache_sha256"] = sha2
    d2["metaclass"] = map_addr(d["metaclass"], "__ZN13IOAccelerator10gMetaClassE")
    d2["protected_compatible_constructor_aliases"] = [map_addr(a) for a in d["protected_compatible_constructor_aliases"]]
    d2["nondeleting_destructor"] = map_addr(d["nondeleting_destructor"])
    # Verify IOAccelerator vtable in 26C62 matches 272 entries
    ioacc_vt1 = int(name1["__ZTV13IOAccelerator"][0][1]) + 16
    ioacc_vt2 = int(name2["__ZTV13IOAccelerator"][0][1]) + 16
    for idx in range(d["virtual_entries"]):
        assert fix1[ioacc_vt1 + 8 * idx][3] == fix2[ioacc_vt2 + 8 * idx][3], f"IOAccelerator slot {idx} PAC diff"
    d2["evidence"] = f"IOGraphicsFamily IOAccelerator of {sha2[:16]}: vtable {hex(ioacc_vt2 - 16)}, 272 entries PAC-verified against 26C5035r."
    (OUT_DIR / "ioaccelerator-base-abi-26C62.json").write_text(json.dumps(d2, indent=2) + "\n")
    print("  [OK] ioaccelerator-base-abi-26C62.json")

    # 2. legacy-display-26C62.json
    d = json.loads((ROOT / "scripts/legacy-display-26C5035r.json").read_text())
    d2 = copy.deepcopy(d)
    d2["kernelcache_sha256"] = sha2
    d2["build"] = "26C62"
    d2["vtable"], d2["slots"] = map_vtable(d["vtable"], d["slots"], "IOMobileFramebufferLegacy")
    d2["pure_target"] = map_addr(d["pure_target"], "___cxa_pure_virtual")
    d2["family_text"] = text_range(img2, "com.apple.iokit.IOMobileGraphicsFamily")
    d2["bindings"] = {k: map_addr(v, k) for k, v in d["bindings"].items()}
    new_checks = []
    for va_hex, insn_hex in d["checks"]:
        new_va_hex = map_addr(va_hex)
        new_va = int(new_va_hex, 16)
        want = bytes.fromhex(insn_hex)
        got = img2.read(new_va, len(want))
        if got != want:
            raise RuntimeError(f"legacy-display check mismatch at {va_hex}->{new_va_hex}: want {insn_hex} got {got.hex()}")
        new_checks.append([new_va_hex, insn_hex])
    d2["checks"] = new_checks
    (OUT_DIR / "legacy-display-26C62.json").write_text(json.dumps(d2, indent=1) + "\n")
    print(f"  [OK] legacy-display-26C62.json ({len(new_checks)} instruction checks matched byte-for-byte)")

    # 3. hid-event-service-26C62.json
    d = json.loads((ROOT / "scripts/hid-event-service-26C5035r.json").read_text())
    d2 = copy.deepcopy(d)
    d2["kernelcache_sha256"] = sha2
    d2["vtable"], d2["slots"] = map_vtable(d["vtable"], d["slots"], "IOHIDEventService")
    d2["bindings"] = {k: map_addr(v, k) for k, v in d["bindings"].items()}
    (OUT_DIR / "hid-event-service-26C62.json").write_text(json.dumps(d2, indent=2) + "\n")

    # 4. usb-uvc-26C62.json
    d = json.loads((ROOT / "scripts/usb-uvc-26C5035r.json").read_text())
    d2 = copy.deepcopy(d)
    d2["kernelcache_sha256"] = sha2
    for subk in ("controller", "port"):
        cls = d[subk]["class"]
        d2[subk]["vtable"], d2[subk]["slots"] = map_vtable(d[subk]["vtable"], d[subk]["slots"], cls)
        if "bindings" in d[subk]:
            d2[subk]["bindings"] = {k: map_addr(v, k) for k, v in d[subk]["bindings"].items()}
    d2["helpers"] = {k: map_addr(v, k) for k, v in d["helpers"].items()}
    (OUT_DIR / "usb-uvc-26C62.json").write_text(json.dumps(d2, indent=2) + "\n")

    # 5..9 sheng fixtures -> scripts/abi-26C62/
    sheng_dir = ROOT / "sources/UniXNU-sheng/scripts"
    for fname, label in [
        ("hid-device-26C5035r.json", "IOHIDDevice"),
        ("usb-xdci-26C5035r.json", "AppleUSBXDCI"),
        ("usb-xhci-26C5035r.json", "AppleUSBXHCI"),
        ("software-aes-26C5035r.json", "IOAESAccelerator"),
        ("net-ether-26C5035r.json", "IOEthernetController"),
    ]:
        d = json.loads((sheng_dir / fname).read_text())
        d2 = copy.deepcopy(d)
        d2["kernelcache_sha256"] = sha2
        d2["vtable"], d2["slots"] = map_vtable(d["vtable"], d["slots"], label)
        if "pure_target" in d:
            d2["pure_target"] = map_addr(d["pure_target"], "___cxa_pure_virtual")
        if "kernel_text" in d:
            d2["kernel_text"] = text_range(img2, "com.apple.kernel")
        if "interface_vtable" in d:
            d2["interface_vtable"], d2["interface_slots"] = map_vtable(
                d["interface_vtable"], d["interface_slots"], "IOEthernetInterface"
            )
        if "bindings" in d:
            d2["bindings"] = {k: map_addr(v, k) for k, v in d["bindings"].items()}
        out_name = fname.replace("26C5035r", "26C62")
        (OUT_DIR / out_name).write_text(json.dumps(d2, indent=2) + "\n")

    print("\nALL 9 ABI FIXTURES GENERATED AND 100% PAC-VERIFIED FOR 26C62!")


if __name__ == "__main__":
    main()
