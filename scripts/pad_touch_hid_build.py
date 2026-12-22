"""Bind the board digitizer, panel pointer and detachable keyboard to the macOS HID family ABI."""
import json
import os


def build_touch_hid(device, tree, reference, namespace, root_image, pointers):
    build = os.environ.get("UNIXNU_IPSW_BUILD", "26C5035r")
    abi_dir = device / f"scripts/abi-{build}"
    hid_path = abi_dir / f"hid-device-{build}.json"
    if not hid_path.is_file():
        hid_path = reference.with_name(f"hid-device-{build}.json")
    fixture = json.loads(hid_path.read_text())
    table = int(fixture["vtable"], 16)
    if "com.apple.iokit.IOHIDFamily" not in root_image.entries:
        raise SystemExit("The selected macOS kernelcache does not contain IOHIDFamily")
    slots = [(int(target, 16), int(diversity, 16)) for target, diversity in fixture["slots"]]
    for i, (target, diversity) in enumerate(slots):
        if pointers.get(table + i * 8) != (target, 1, 0, diversity, 1):
            raise SystemExit(f"IOHIDDevice ABI differs at slot {i}")
    out = tree / "build/opd2404-touch-hid"
    out.mkdir(parents=True, exist_ok=True)
    source = (device / "sources/ShengHidInput/NativeHidInput.cpp").read_text()
    changes = {
        "&& !__has_feature(ptrauth_calls)": "",  # ordinary digitizer reports on macOS
        "xs[i],30480":"xs[i],30000", "ys[i],20320":"ys[i],21200",
        # On macOS a DriverKit client may open IOHIDInterface without a kernel IOHIDEventDriver child.
        "        if(!self->hasEventDriverCached())return;\n        uint32_t before=native_touch_seq;":
            "        uint32_t before=native_touch_seq;",
        "Offline touch digitizer": "OPD2404 NT36532",
        'setProperty("OfflineInputProbe",true);':'',
    }
    for before, after in changes.items():
        if source.count(before) != 1:
            raise SystemExit(f"Review the updated HID component at {before}")
        source = source.replace(before, after)
    es_path = abi_dir / f"hid-event-service-{build}.json"
    if not es_path.is_file():
        es_path = device / f"scripts/hid-event-service-{build}.json"
    es_fixture = json.loads(es_path.read_text())
    es_table = int(es_fixture["vtable"], 16)
    es_slots = [(int(target, 16), int(diversity, 16)) for target, diversity in es_fixture["slots"]]
    for i, (target, diversity) in enumerate(es_slots):
        if pointers.get(es_table + i * 8) != (target, 1, 0, diversity, 1):
            raise SystemExit(f"IOHIDEventService ABI differs at slot {i}")
    src = out / "NativeHidInput.cpp"
    src.write_text("\n".join((source, (device / "package/PadTouchPointer.inc").read_text(),
                              (device / "package/PadTouchDigitizer.inc").read_text(),
                              (device / "package/PadPanelPen.inc").read_text(),
                              (device / "package/PadAlsHid.inc").read_text(),
                              (device / "package/PadPogoHid.inc").read_text(),
                              (device / "package/PadSensorHid.inc").read_text())))
    hid = (tree / "refer/IOHIDFamily").resolve()
    headers = out / "include/IOKit"
    headers.mkdir(parents=True, exist_ok=True)
    for name, path in (("hid", hid / "IOHIDFamily"), ("hidsystem", hid / "IOHIDSystem/IOKit/hidsystem")):
        link = headers / name
        if not link.exists():
            link.symlink_to(path, target_is_directory=True)
    sdk_headers = device / ".cache/pad-metal-linux/sdk-extract/Library/Developer/CommandLineTools/SDKs/MacOSX27.2.sdk/System/Library/Frameworks/Kernel.framework/Versions/A/Headers"
    if not (sdk_headers / "HIDDriverKit/IOHIDDevice.h").is_file():
        raise SystemExit("The generated IOHIDDevice interface is missing from the local Apple SDK")
    namespace["compile_cpp"](src, out / "NativeHidInput.o",
        ("-DNATIVE_HID_SOURCE_API=1", "-I", str(device / "package"), "-I", str(headers.parent), "-idirafter", str(sdk_headers)))
    ns = namespace.copy()
    ns.update(SRC=out, OUT=out, hid_abi=fixture, hid_slots=slots,
              hid_pure={i for i, (target, _) in enumerate(slots) if target == int(fixture["pure_target"], 16)})
    upstream = reference.read_text()
    start = upstream.index("hid_bindings = ")
    end = upstream.index("# The keyboard probe registers", start)
    recipe = upstream[start:end]
    # Filter IOHIDDevice vtable checks so PadSensorHid (IOHIDEventService subclass) is checked separately below.
    recipe = recipe.replace(
        "vtables = [n for n, _, k in hid_found if n.startswith('__ZTV') and k != 1 and '9MetaClassE' not in n]",
        "vtables = [n for n, _, k in hid_found if n.startswith('__ZTV') and k != 1 and '9MetaClassE' not in n and '12PadSensorHid' not in n]"
    )
    objects = "(SRC / 'NativeHidInput.o', KEYBOARD_DIR / 'KeyboardCover.o')"
    if recipe.count(objects) != 1:
        raise SystemExit("Review the selected IOHIDDevice binding recipe")
    exec(compile(recipe.replace(objects, "(SRC / 'NativeHidInput.o',)"), str(reference), "exec"), ns)

    # Verify PadSensorHid (IOHIDEventService subclass) vtable slot-by-slot PAC diversities & bind IOHIDEventService/IOHIDEvent symbols.
    slide = ns["slide"]
    es_bindings = {n: int(v, 16) + slide for n, v in es_fixture["bindings"].items()}
    es_by_div = {}
    for i, (_, d) in enumerate(es_slots):
        es_by_div.setdefault(d, []).append(i)
    hid_raw = (out / "NativeHidInput.o").read_bytes()
    hid_found = ns["object_symbols"](hid_raw)
    es_vtables = [n for n, _, k in hid_found if n.startswith("__ZTV") and k != 1 and "9MetaClassE" not in n and "12PadSensorHid" in n]
    if not es_vtables:
        raise SystemExit("PadSensorHid vtable missing from NativeHidInput.o")
    es_slot_of = {}
    for vt_name in es_vtables:
        for i, entry in enumerate(ns["object_vtable"](hid_raw, hid_found, vt_name, len(es_slots))):
            if entry and "17IOHIDEventService" in entry[0]:
                if es_slot_of.setdefault(entry[0], i) != i:
                    raise SystemExit(f"{entry[0]}: inconsistent IOHIDEventService slot")
    for name in sorted({n for n, _, k in hid_found if k == 1 and ("17IOHIDEventService" in n or "10IOHIDEvent" in n)} - set(es_bindings)):
        if name in es_slot_of:
            slot = es_slot_of[name]
        else:
            matches = es_by_div.get(ns["discriminator"](name[1:]), [])
            if len(matches) != 1:
                raise SystemExit(f"{name}: expected 1 IOHIDEventService slot, got {matches}")
            slot = matches[0]
        es_bindings[name] = es_slots[slot][0] + slide
    for vt_name in es_vtables:
        entries = ns["object_vtable"](hid_raw, hid_found, vt_name, len(es_slots))
        if not all(entries):
            raise SystemExit(f"{vt_name}: missing IOHIDEventService vtable entries")
        for i, (name, word) in enumerate(entries):
            if not (word >> 63 and (word >> 48) & 1 and ((word >> 49) & 3) == 0 and ((word >> 32) & 0xffff) == es_slots[i][1]):
                raise SystemExit(f"{vt_name} slot {i} ({name}) diversity {(word >> 32) & 0xffff:#x} != {es_slots[i][1]:#x}")
            if "17IOHIDEventService" in name and es_bindings.get(name) != es_slots[i][0] + slide:
                raise SystemExit(f"{vt_name} slot {i} ({name}) target mismatch")
    es_data = {"__ZN17IOHIDEventService10gMetaClassE", "__ZTV17IOHIDEventService"}
    es_text, es_addresses = ".text\n.p2align 2\n", ""
    for name, va in sorted(es_bindings.items()):
        if name in es_data:
            es_addresses += f".globl {name}\n.set {name}, {va:#x}\n"
        else:
            es_addresses += f".globl {name}.original\n.set {name}.original, {va:#x}\n"
            es_text += f".globl {name}\n{name}:\n bti c\n b {name}.original\n"
    (out / "hid-es-bindings.S").write_text(es_text)
    (out / "hid-es-addresses.S").write_text(es_addresses)
    for stem in ("hid-es-bindings", "hid-es-addresses"):
        ns["run"](["xcrun", "clang", "-target", ns["TRIPLE"], "-isysroot", ns["sdk"], "-c", out / (stem + ".S"), "-o", out / (stem + ".o")])

    board = out / "PadTouchHid.o"
    namespace["compile_cpp"](device / "package/PadTouchHid.cpp", board)
    return [board, ns["hid_late"], out / "hid-bindings.o", out / "hid-addresses.o",
            out / "hid-es-bindings.o", out / "hid-es-addresses.o"]
