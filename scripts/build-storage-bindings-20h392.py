#!/usr/bin/env python3
"""
Bind a compiled IOBlockStorageDevice subclass (e.g. NativeEmmc or NativeRamBlock)
against the verified iPhone X iOS 16.7.16 (20H392) com.apple.iokit.IOStorageFamily
prelinked at slide -0x1000000.
"""
import argparse
import json
from pathlib import Path
import struct
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "kits/XnuPrelink"))
import native_prelink as np
sys.path.insert(0, str(Path(__file__).resolve().parent))
from kernel_target import TRIPLE

# Verified slided (-0x1000000) 20H392 IOBlockStorageDevice addresses from
# com.apple.iokit.IOStorageFamily (kernelcache.arm64 sha256 = 2ec297bac95bcba0...)
IOBSD_C2        = 0xfffffff0045d9d98
IOBSD_D2        = 0xfffffff0045d9db8
IOBSD_METACLASS = 0xfffffff006a091d0
IOBSD_VTABLE    = 0xfffffff005c73f50

# Verified 12 non-destructor OWN method slots in IOBlockStorageDevice's 190-slot vtable
IOBSD_OWN_SLOTS = {
    7:   0xfffffff0045d9dc4,
    21:  0xfffffff0045d9e30,
    33:  0xfffffff0045d9e88,
    44:  0xfffffff0045d9f38,
    171: 0xfffffff0045da074,
    182: 0xfffffff0045da038,
    183: 0xfffffff0045da044,
    185: 0xfffffff0045da050,
    186: 0xfffffff0045da05c,
    187: 0xfffffff0045da068,
    188: 0xfffffff0045da080,
    189: 0xfffffff0045da08c,
}

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--component", choices=["NativeEmmc", "NativeRamBlock"], required=True)
    parser.add_argument("--directory", type=Path, required=True)
    args = parser.parse_args()

    out = args.directory.resolve()
    component = args.component
    canonical = "NativeEmmc" if component == "NativeEmmc" else "RamBlock"
    mangled = str(len(component)) + component
    obj_path = out / (component + ".o")
    obj = obj_path.read_bytes()
    image = np.macho(obj)

    symcmd = next(at for cmd, at, _ in image["commands"] if cmd == 2)
    symoff, count, stroff, _ = struct.unpack_from("<4I", obj, symcmd + 8)
    symbols = []
    for i in range(count):
        ix, kind, _, _, value = struct.unpack_from("<IBBHQ", obj, symoff + i * 16)
        name = obj[stroff + ix : obj.index(b"\0", stroff + ix)].decode()
        symbols.append((name, value, kind))

    vtable = next(v for name, v, _ in symbols if name == "__ZTV" + mangled)
    relocations = {}
    for seg in image["segments"]:
        for sec in seg["sections"]:
            if sec["va"] <= vtable < sec["va"] + sec["size"]:
                ro, rc = struct.unpack_from("<II", obj, sec["command_offset"] + 56)
                for i in range(rc):
                    address, word = struct.unpack_from("<II", obj, ro + i * 8)
                    if (word >> 27) & 1 and not ((word >> 28) & 1) and ((word >> 25) & 3) == 3:
                        relocations[sec["va"] + address] = symbols[word & 0xffffff][0]

    compiled = [relocations.get(vtable + 16 + i * 8) for i in range(190)]
    if not all(compiled) or (vtable + 16 + 190 * 8) in relocations or "___cxa_pure_virtual" in compiled:
        raise SystemExit(f"{component}: vtable layout mismatch (expected 190 concrete slots, 0 pure virtuals)")

    bindings = {
        "__ZN20IOBlockStorageDeviceC2EPK11OSMetaClass": IOBSD_C2,
        "__ZN20IOBlockStorageDeviceD2Ev": IOBSD_D2,
        "__ZN20IOBlockStorageDevice10gMetaClassE": IOBSD_METACLASS,
        "__ZTV20IOBlockStorageDevice": IOBSD_VTABLE,
    }
    for slot, sym in enumerate(compiled):
        if "IOBlockStorageDevice" in sym:
            if slot not in IOBSD_OWN_SLOTS:
                raise SystemExit(f"{component}: unexpected IOBlockStorageDevice symbol {sym} at slot {slot}")
            bindings[sym] = IOBSD_OWN_SLOTS[slot]

    undefined = [name for name, _, kind in symbols if kind == 1 and "IOBlockStorageDevice" in name]
    missing = [n for n in undefined if n not in bindings]
    if missing:
        raise SystemExit(f"{component}: unresolved IOBlockStorageDevice imports: {missing}")

    used_bindings = {n: bindings[n] for n in sorted(set(undefined))}
    asm = out / "original-bindings-20h392.S"
    asm.write_text("".join(f".globl {n}\n.set {n}, {v:#x}\n" for n, v in used_bindings.items()))
    bindings_obj = out / "original-bindings-20h392.o"
    subprocess.run(["xcrun", "clang", "-target", TRIPLE, "-Werror", "-Wno-incompatible-sysroot",
                    "-c", str(asm), "-o", str(bindings_obj)], check=True)
    archive = out / ("lib" + canonical + ".a")
    archive.unlink(missing_ok=True)
    subprocess.run(["xcrun", "ar", "rcs", str(archive), str(obj_path), str(bindings_obj)], check=True)
    (out / "bindings-20h392.json").write_text(json.dumps(
        {k: hex(v) for k, v in used_bindings.items()}, indent=2) + "\n")
    print(f"PASS: {component} bound against 20H392 IOStorageFamily ({len(used_bindings)} imports, 190 slots verified)")

if __name__ == "__main__":
    main()
