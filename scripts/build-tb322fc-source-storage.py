#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Build TB322FC SM8750P source-storage archive (libTb322fcSourceStorage.a).

Links deferred IOBlockStorageDevice + SM8750P NativeUfs (with runtime/build-time
partition selection) + NativeRamBlock + VerifiedRoot + BootWatchdogPolicy.
"""
from __future__ import annotations

import hashlib
import json
import os
import struct
import subprocess
import sys
import tomllib
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from tb322fc_archive_util import (
    build_compile_cmd,
    defer_constructor,
    load_compile_record,
    load_helper,
    pack_archive_and_invalidate,
    resolve_context,
)

STORAGE_PIN = "7edb88fbae296fb7c8ce2f64e115e116e566d51c"


def prepare_root_anchor(device: Path, tree: Path, framework: Path, output: Path) -> Path:
    """Resolve owner RSA-3072 VROOTKEY anchor from policy dir or Stage-1 CI placeholder."""
    policy_dir = Path(os.environ.get("TB322FC_POLICY_DIR", str(device / "scripts/policies/26C5035r")))
    key_file = policy_dir / "OS/trusted-key.bin"
    anchor = output / "RootAnchor.c"
    if key_file.is_file():
        key = key_file.read_bytes()
        if len(key) != 395 or key[:8] != b"VROOTKEY":
            raise SystemExit(f"Invalid VROOTKEY at {key_file}")
        manifests = []
        for name in ("OS", "SystemOS", "App"):
            hdr = policy_dir / name / "manifest.header.bin"
            if hdr.is_file():
                manifests.append(hdr.read_bytes())
        if manifests:
            cursor = 32 + 16 * len(manifests)
            table = bytearray()
            for data in manifests:
                table += struct.pack("<QQ", cursor, len(data))
                cursor += len(data)
            bundle = struct.pack("<8sQQQ", b"VROOTB01", 1, len(manifests), cursor) + table + b"".join(manifests)
            (output / "root-policies.bin").write_bytes(bundle)
        anchor.write_text(
            "#include <stdint.h>\nconst uint8_t verified_root_key[395] = {"
            + ",".join(str(b) for b in key)
            + "};\n"
        )
        print(f"root-anchor: loaded verified RSA-3072 VROOTKEY from {key_file}")
        return anchor

    if os.environ.get("TB322FC_REQUIRE_VERIFIED_POLICY") == "1":
        raise SystemExit(f"Release build requires verified root policy at {policy_dir}")

    # Stage-1 native/prelink CI build (no IPSW root policies generated yet):
    # emit an inert zeroed key so SourceStorage compiles and links cleanly,
    # while runtime verification fails closed until real policies are supplied.
    placeholder = b"VROOTKEY" + bytes(395 - 8)
    anchor.write_text(
        "#include <stdint.h>\nconst uint8_t verified_root_key[395] = {"
        + ",".join(str(b) for b in placeholder)
        + "};\n"
    )
    print("root-anchor: Stage-1 compile-only inert VROOTKEY (fails closed at runtime)")
    return anchor


def mojito_root_partition(environment) -> str:
    value = environment.get("TB322FC_ROOT_PARTITION", "unixnu")
    if value != "unixnu":
        raise SystemExit("TB522FU requires a dedicated unixnu partition")
    return value


def prepare_mojito_ramblock(source: Path, output: Path) -> Path:
    """Keep upstream untouched. The large seed must never be published without its overlay."""
    hashes = {
        "NativeRamBlock.cpp": "772d47a069c50c9bf92f6c9292668340e005a61d996651033d9af2b6474b897c",
        "PersistOverlay.h": "090b8e97cfc056619ab8621d8f4b5e7e20025753d29f958a42a4cdaf0b832b2d",
        "SeedDisk.h": "d8a654529b5d56703bcf491c3834b407590995eebcb7a26004448990c200e4a0",
        "SparseDisk.h": "5ab6516488b7daaef88e788fffef17195e7d2f74746da2206c6d9ed3a63c8c74",
        "DirectDisk.h": "c6c8b18abc2c9db7a247da8178f7d43d4c21e6333cdcb40086734f2419273ff2",
    }
    private = output / "mojito-ram"
    private.mkdir(exist_ok=True)
    for name, digest in hashes.items():
        blob = (source / name).read_bytes()
        if hashlib.sha256(blob).hexdigest() != digest:
            raise SystemExit(f"Unexpected RamBlock source {name}")
        text = blob.decode("utf-8")
        if name == "NativeRamBlock.cpp":
            marker = "  online = true;\n  native_ram_block_ready = 1;"
            if text.count(marker) != 1:
                raise SystemExit("RamBlock registration changed")
            # Two disjoint DarwinBoot handoffs. Flat memory remains owned by this
            # disk. It must never open the persistent window during later matching.
            before = "  uint64_t logical=bytes;"
            if text.count(before) != 1:
                raise SystemExit("RamBlock input guard source mismatch")
            text = text.replace(before, """  {
    uint32_t mode = ~0u, other = 0;
    if (!PE_parse_boot_argn("data-persist", &mode, sizeof mode) ||
        PE_parse_boot_argn("data-reset", &other, sizeof other) ||
        PE_parse_boot_argn("data-store-replace", &other, sizeof other) ||
        PE_parse_boot_argn("sheng-data-reset", &other, sizeof other) ||
        PE_parse_boot_argn("boot-payload-release", &other, sizeof other) ||
        PE_parse_boot_argn("log", &other, sizeof other) ||
        PE_parse_boot_argn("log-reserve", &other, sizeof other)) return false;
    const bool hasFua = PE_parse_boot_argn("data-fua", &other, sizeof other);
    if (packedInput) {
      if (mode != 2 || !hasFua || other != 1) return false;
    } else {
      if (mode != 0 || hasFua || bytes != (2ULL << 30)) return false;
      storeAttached = true;
    }
  }
""" + before)
            layout = "    if(!ramPackedLayout(memory,bytes,&logical))return false;"
            if text.count(layout) != 1:
                raise SystemExit("RamBlock packed layout changed")
            text = text.replace(layout, layout + "\n    if (logical != (205ULL << 30)) return false;")
            # UFS start and root discovery finish synchronously before the Data service starts.
            # A failed attach must stop here, before APFS gets a chance to cache the seed's old superblock.
            text = text.replace(marker, """  if (!packedInput) {
    if (isBig || !memory || sparse.pages || !storeAttached || direct || writeBack ||
        overlay.active || logical != (2ULL << 30)) return false;
    IOLog("MojitoData: volatile flat 2GiB, persistent store closed\\n");
  } else {
    if (!isBig) return false;
    if (logical != (205ULL << 30) || discardRequested() || !fuaRequested()) return false;
    attachStore();
    if (!direct || directFailed || writeBack || !overlay.active || overlay.readOnly ||
        !overlayBits || !stage || !stageCount || !stageFree ||
        overlay.pages != logical / 4096 || overlay.header != 0 || overlay.generation != 1 ||
        native_data_persist_state != 2 || native_data_persist_first_lba != 69867922ULL ||
        native_data_persist_gpt != 0 || native_data_persist_gpt_after != 0) {
      IOLog("MojitoData: refused before publication state=%u gpt=%u/%u header=%u\\n",
            native_data_persist_state, native_data_persist_gpt, native_data_persist_gpt_after,
            native_data_persist_header);
      return false;
    }
    IOLog("MojitoData: ready before publication pages=%llu present=%llu\\n",
          static_cast<unsigned long long>(overlay.pages), static_cast<unsigned long long>(overlay.present));
  }
""" + marker)
            # Stop I/O and synchronization after a failed store command, including
            # operations that were sleeping on the staging or bitmap locks.
            for before, after in (
                ('    if (!writeBack) return kIOReturnSuccess;',
                 '    if (__atomic_load_n(&directFailed, __ATOMIC_ACQUIRE)) return kIOReturnIOError;\n    if (!writeBack) return kIOReturnSuccess;'),
                ('  if (write && __atomic_load_n(&directFailed, __ATOMIC_ACQUIRE)) return kIOReturnIOError;',
                 '  if (__atomic_load_n(&directFailed, __ATOMIC_ACQUIRE)) return kIOReturnIOError;'),
                ('    if (write) __atomic_store_n(&directFailed, true, __ATOMIC_RELEASE);',
                 '    __atomic_store_n(&directFailed, true, __ATOMIC_RELEASE);'),
                ('      const bool ok = disk->overlay.commitRun(store, index, count);',
                 '      const bool ok = !__atomic_load_n(&disk->directFailed, __ATOMIC_ACQUIRE) &&\n                      disk->overlay.commitRun(store, index, count);\n      if (!ok) __atomic_store_n(&disk->directFailed, true, __ATOMIC_RELEASE);'),
                ('    bool cached = false;',
                 '    bool cached = false;\n    // Only set during normal data I/O, after the store has been verified and published.\n    bool *failure = nullptr;\n    bool failed() const { return failure && __atomic_load_n(failure, __ATOMIC_ACQUIRE); }\n    bool checked(bool ok) {\n      if (!ok && failure) __atomic_store_n(failure, true, __ATOMIC_RELEASE);\n      return ok;\n    }'),
                ('void *d) { __atomic_fetch_add(&native_data_persist_loaded, n, __ATOMIC_RELAXED); return native_ufs_store_read(b, n, d); }',
                 'void *d) {\n      if (failed()) return false;\n      __atomic_fetch_add(&native_data_persist_loaded, n, __ATOMIC_RELAXED);\n      return checked(native_ufs_store_read(b, n, d));\n    }'),
                ('const void *s) { return cached ? native_ufs_store_write_cached(b, n, s) : native_ufs_store_write(b, n, s); }',
                 'const void *s) {\n      if (failed()) return false;\n      return checked(cached ? native_ufs_store_write_cached(b, n, s) : native_ufs_store_write(b, n, s));\n    }'),
                ('  StoreOps store; store.cached = writeBack;',
                 '  StoreOps store; store.cached = writeBack; store.failure = &directFailed;'),
                ('  bool storeError = false;\n  *actual = isBig ?',
                 '  bool storeError = store.failed();\n  if (!storeError) *actual = isBig ?'),
            ):
                if text.count(before) != 1:
                    raise SystemExit("Mojito Data guard source mismatch")
                text = text.replace(before, after)
            # Latch failures across seed reads. Sample the bitmap count under bitLock.
            for before, after in (
                ('    const IOReturn result = directReadWrite(', '    IOReturn result = directReadWrite('),
                ('    if (result) __atomic_fetch_add(&native_ram_block_failures, 1, __ATOMIC_RELAXED);\n    IOLockLock(gate);', '    IOLockLock(gate);\n    // An immutable seed read can have copied bytes without touching the\n    // store while a different request failed. Check at completion as well.\n    // Never return those bytes as valid. Keep confirmed FUA write counts.\n    if (!out && __atomic_load_n(&directFailed, __ATOMIC_ACQUIRE)) {\n      result = kIOReturnIOError;\n      done = 0;\n    }\n    if (result) __atomic_fetch_add(&native_ram_block_failures, 1, __ATOMIC_RELAXED);'),
                ('      IOLockUnlock(disk->bitLock);', '      if (ok) native_data_persist_present = disk->overlay.present;\n      IOLockUnlock(disk->bitLock);'),
                ('    native_data_persist_present = overlay.present;\n    // Write back:', '    // Write back:'),
            ):
                if text.count(before) != 1:
                    raise SystemExit("Mojito direct completion source mismatch")
                text = text.replace(before, after)
            if hashlib.sha256(text.encode()).hexdigest() != "a7e63494266ec81baeedb3c3a79e3b7414893befacf424469201acedffecb41c":
                raise SystemExit("Mojito Data guard digest changed")
        elif name == "PersistOverlay.h":
            old = "      for (uint64_t b = 0; b < bb; ++b) if (!ops.read (1 + b, 1, bitmap + b * kBlock)) return Open::Failed;"
            if text.count(old) != 1:
                raise SystemExit("RamBlock bitmap loading changed")
            # The verified store splits transfers if staging requires a smaller buffer.
            text = text.replace(old, """      for (uint64_t b = 0; b < bb;) {
        const uint32_t take = static_cast<uint32_t> (bb - b > 32 ? 32 : bb - b);
        if (!ops.read (1 + b, take, bitmap + b * kBlock)) return Open::Failed;
        b += take;
      }""")
        (private / name).write_bytes(text.encode("utf-8"))
    return private


def main() -> None:
    root_part = mojito_root_partition(os.environ)
    device, tree, framework, _ = resolve_context()
    headers = load_helper("prepare_storage_headers", framework / "scripts/prepare-storage-headers.py")
    target = load_helper("kernel_target", framework / "scripts/kernel_target.py")

    output = tree / "build/tb322fc-source-storage"
    output.mkdir(parents=True, exist_ok=True)

    storage = tree / "refer/IOStorageFamily"
    headers.prepare(storage, STORAGE_PIN, output / "headers")
    anchor = prepare_root_anchor(device, tree, framework, output)

    verified_root = framework / "kits/VerifiedRoot"
    virtio_block = framework / "drivers/VirtioMmioBlock"
    ram_block = framework / "drivers/RamBlock"
    for d in (verified_root / "include", virtio_block, ram_block):
        if not d.is_dir():
            raise SystemExit(f"Initialize framework submodule before build: {d}")

    ram_block = prepare_mojito_ramblock(ram_block, output)

    original = (storage / "IOBlockStorageDevice.cpp").read_text()
    macro = "OSDefineMetaClassAndAbstractStructors(IOBlockStorageDevice,IOService)"
    if original.count(macro) != 1:
        raise SystemExit("IOBlockStorageDevice.cpp macro changed")
    base_cpp = output / "IOBlockStorageDevice.cpp"
    base_cpp.write_text(
        original.replace(
            macro,
            """
extern "C" const OSMetaClass *native_source_storage_parent(void);
OSDefineMetaClassWithInit(IOBlockStorageDevice, IOService, )
IOBlockStorageDevice::MetaClass::MetaClass()
    : OSMetaClass("UniXNUBlockStorageDevice", native_source_storage_parent(), sizeof(IOBlockStorageDevice)) {}
OSDefineAbstractStructors(IOBlockStorageDevice, IOService)
OSDefineOperatorMethods(IOBlockStorageDevice)
""",
        )
    )

    recipes = {
        "cpp": load_compile_record(tree, "iokit/DEVELOPMENT/IOPlatformExpert.cpo.json"),
        "c": load_compile_record(tree, "osfmk/DEVELOPMENT/startup.o.json"),
        "bsd": load_compile_record(tree, "bsd/DEVELOPMENT/kern_exec.o.json"),
    }

    osx = output / "macos-target.h"
    osx.write_text("#include <TargetConditionals.h>\n#undef TARGET_OS_OSX\n#define TARGET_OS_OSX 1\n")

    ufs_dir = device / "package/Tb322fcUfs"
    ss_dir = device / "package/Tb322fcSourceStorage"

    includes = [
        output,
        output / "headers/include",
        ufs_dir,
        ss_dir,
        verified_root / "include",
        virtio_block,
        tree / ".cache/xnu-work/osfmk",
    ]
    flags = [
        "-DNATIVE_UFS_SM8750=1",
        "-DELDEN_INHERITED_UFS_DMA=1",
        f'-DTB322FC_ROOT_PARTITION="{root_part}"',
        f'-DUFS_ROOT_PARTITION="{root_part}"',
        "-DNATIVE_UFS_SOURCE_API=1",
        "-DNATIVE_VERIFIED_BLOCK=1",
        "-DNATIVE_VERIFIED_BLOCK_MULTI_POLICY=1",
        "-DNATIVE_VERIFIED_POLICY_HANDOFF=1",
        "-DTB322FC_UFS_NO_BOOT_OBSERVER=1",
        "-include",
        str(osx),
    ]

    sources = [
        base_cpp,
        ufs_dir / "NativeUfs.cpp",
        ram_block / "NativeRamBlock.cpp",
        ss_dir / "SourceStorage.cpp",
        ss_dir / "SourceRootPolicies.cpp",
        ss_dir / "SourceRootBinding.cpp",
        ss_dir / "BootWatchdogPolicy.c",
        verified_root / "src/verified_root.c",
        verified_root / "adapters/xnu_crypto.c",
        anchor,
    ]
    deferred_set = {base_cpp, ufs_dir / "NativeUfs.cpp", ram_block / "NativeRamBlock.cpp"}
    objects: list[Path] = []

    for path in sources:
        kind = "bsd" if path.name == "BootWatchdogPolicy.c" else ("c" if path.suffix == ".c" else "cpp")
        rec = recipes[kind]
        obj = output / (path.stem + ".o")
        extra = list(flags)
        if path.name == "NativeUfs.cpp":
            extra.append("-Oz")
        cmd = build_compile_cmd(rec, path, obj, includes, extra, c_only=(path.suffix == ".c"))
        if path.name == "BootWatchdogPolicy.c":
            filtered: list[str] = []
            skip = False
            for idx, tok in enumerate(cmd):
                if skip:
                    skip = False
                    continue
                if tok == "-include" and idx + 1 < len(cmd) and cmd[idx + 1].endswith("owner-data-volume.h"):
                    skip = True
                    continue
                filtered.append(tok)
            cmd = filtered
        if path == base_cpp:
            cmd.append("-Wno-error")
        (output / f"{path.stem}.command.json").write_text(json.dumps(cmd, indent=2) + "\n")
        res = subprocess.run(cmd, cwd=rec["directory"], text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        (output / f"{path.stem}.log").write_text(res.stdout)
        if res.returncode:
            raise SystemExit(f"{path.name} compile failed:\n{res.stdout[-6000:]}")
        target.check_object(obj.read_bytes(), path.name)
        if path in deferred_set:
            late = obj.with_suffix(".late.o")
            defer_constructor(obj, late, "__GLOBAL__sub_I_" + path.name)
            target.check_object(late.read_bytes(), path.name + " deferred")
            obj = late
        objects.append(obj)

    pack_archive_and_invalidate(tree, output / "libTb322fcSourceStorage.a", objects, "source-storage")


if __name__ == "__main__":
    main()
