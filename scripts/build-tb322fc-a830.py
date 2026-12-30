#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Compile SM8750 Adreno 830 for Mojito, using the existing XNU compiler records.

The caller puts the objects in its force-loaded services archive. This changes
neither the XNU sources nor the object-cache key. OEM blobs are local boot
inputs only. The board validates and retains exactly four of them at runtime.
"""
from __future__ import annotations

import concurrent.futures
import os
import struct
import subprocess
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from tb322fc_archive_util import (
    build_compile_cmd,
    defer_constructor,
    load_compile_record,
    load_helper,
    resolve_context,
)

INHERITED = [
    "NativeAdrenoPublish.cpp",
    "NativeAdrenoUserClient.cpp",
    "NativeAdrenoSubmit.cpp",
    "NativeAdrenoRing.cpp",
    "NativeAdrenoVm.cpp",
    "NativeAdrenoMemory.cpp",
    "NativeAdrenoCpu.cpp",
    "NativeAdrenoSmmuMemory.cpp",
    "NativeAdrenoSmmuContext.cpp",
    "NativeAdrenoGmuContext.cpp",
    "NativeAdrenoGpuContext.cpp",
    "NativeAdrenoGmuMemory.cpp",
    "NativeAdrenoTimer.cpp",
    "NativeAdrenoPwrup.cpp",
    "NativeAdrenoFirmware.cpp",
    "NativeAdrenoFirmwareDefaults.cpp",
    "NativeAdrenoSha256.cpp",
    "NativeAdrenoKernelTime.cpp",
]

GEN8 = [
    "Adreno830Status.cpp",
    "Adreno830Start.cpp",
    "A830Smmu.cpp",
    "A830GmuFirmware.cpp",
    "A830Gmu.cpp",
    "A830Votes.cpp",
    "A830Hfi.cpp",
    "A830Cp.cpp",
    "A830Zap.cpp",
    "A830Irq.cpp",
    "A830Fence.cpp",
    "A830SelfTest.cpp",
    "A830PowerState.cpp",
    "A830Recovery.cpp",
    "A830Dcvs.cpp",
]

PLATFORM = [
    "platform/sm8750/Sm8750GpuPower.c",
    "platform/sm8750/Sm8750Rpmh.c",
    "platform/sm8750/Sm8750Scm.c",
    "platform/sm8750/Sm8750SocInfo.c",
    "platform/sm8750/Sm8750AossQmp.c",
    "platform/sm8750/Sm8750Llcc.c",
    "platform/sm8750/Sm8750Tsens.c",
]


def scan_external_strong_symbols(tree: Path, self_dir: Path) -> set[str]:
    """Collect strong external symbols already defined by sibling archives (e.g. libArmCpu.a)."""
    archives = [
        p for p in sorted((tree / "build").glob("*/*.a"))
        if p.parent.resolve() != self_dir.resolve() and p.name != "libTb322fcMacos27Services.a"
    ]
    if not archives:
        return set()
    out = subprocess.check_output(["xcrun", "nm", "-m", *[str(a) for a in archives]], text=True)
    strong: set[str] = set()
    for line in out.splitlines():
        if " weak external " in line or "(undefined)" in line:
            continue
        if " external " in line:
            sym = line.rsplit(" ", 1)[-1].strip()
            if sym:
                strong.add(sym)
    return strong


def coalesce_weak_for_fixup_chains(tree: Path, self_dir: Path, objects: list[Path]) -> None:
    """Clear N_WEAK_DEF on one copy of each unoverridden extern "C" weak default so arm64e
    ld64 -fixup_chains binds it statically (0 chained fixup imports) without mutating LC_DYSYMTAB."""
    N_STAB, N_PEXT, N_TYPE, N_EXT, N_SECT, N_WEAK_DEF = 0xE0, 0x10, 0x0E, 0x01, 0x0E, 0x0080

    external_strong = scan_external_strong_symbols(tree, self_dir)
    # The board's ArmCpu is always force-loaded. Do not promote weak fallbacks
    # even if two driver archives are compiled concurrently.
    external_strong.update("_armcpu_spi_"+name for name in ("attach","disable","enable","count"))
    datas = [bytearray(p.read_bytes()) for p in objects]
    defs: dict[str, list[tuple[int, int, int, bool, bool]]] = {}

    for idx, data in enumerate(datas):
        magic, _, _, kind, ncmds = struct.unpack_from("<5I", data, 0)
        if magic != 0xFEEDFACF or kind != 1:
            continue
        off = 32
        symtab = None
        for _ in range(ncmds):
            cmd, size = struct.unpack_from("<II", data, off)
            if cmd == 2:
                symtab = struct.unpack_from("<4I", data, off + 8)
                break
            off += size
        if not symtab:
            continue
        symoff, nsyms, stroff, strsize = symtab
        strings = bytes(data[stroff : stroff + strsize])
        for s in range(nsyms):
            at = symoff + 16 * s
            strx, n_type, _, n_desc, _ = struct.unpack_from("<IBBHQ", data, at)
            if (n_type & N_STAB) or not (n_type & N_EXT) or (n_type & N_TYPE) != N_SECT:
                continue
            name = strings[strx : strings.index(b"\0", strx)].decode("utf-8", errors="ignore")
            defs.setdefault(name, []).append((idx, at, n_desc, bool(n_desc & N_WEAK_DEF), bool(n_type & N_PEXT)))

    modified: set[int] = set()
    strengthened: list[str] = []
    deferred_external: list[str] = []

    for name, entries in sorted(defs.items()):
        if name.startswith("__Z"):
            continue
        strong = [e for e in entries if not e[3]]
        if len(strong) > 1:
            names = ", ".join(objects[e[0]].name for e in strong)
            raise SystemExit(f"tb322fc-a830: duplicate strong symbol {name} in {names}")
        if strong:
            continue
        if name in external_strong:
            deferred_external.append(name)
            continue
        # All copies are weak and no sibling archive provides a strong definition:
        # strengthen the first copy (in-place N_WEAK_DEF clear, keeping LC_DYSYMTAB valid).
        k_idx, k_at, k_desc, k_weak, k_pext = entries[0]
        if k_weak and not k_pext:
            struct.pack_into("<H", datas[k_idx], k_at + 6, k_desc & ~N_WEAK_DEF)
            modified.add(k_idx)
            strengthened.append(name)

    for idx in modified:
        objects[idx].write_bytes(bytes(datas[idx]))
    print(
        f"tb322fc-a830: strengthened {len(strengthened)} weak C defaults; "
        f"left {len(deferred_external)} to sibling archives ({', '.join(deferred_external[:8])})"
    )


def build_mojito_gpu() -> list[Path]:
    device, tree, framework, lock = resolve_context()
    target = load_helper("kernel_target", framework / "scripts/kernel_target.py")
    cxx_record = load_compile_record(tree, "iokit/DEVELOPMENT/IOPlatformExpert.cpo.json")
    c_record = load_compile_record(tree, "bsd/DEVELOPMENT/bsd_init.o.json")

    piano_repo = device / ".work/UniXNU-xiaomipad8pro"
    piano_pkg = piano_repo / "package/PianoA830"
    a830_dir = piano_pkg / "adreno830"
    kits_dir = piano_pkg / "kits"
    if not a830_dir.is_dir():
        raise SystemExit(
            f"Missing pinned UniXNU-xiaomipad8pro checkout at {piano_repo} "
            f"(expected commit {lock['piano_a830']['commit']})"
        )

    output = tree / "build/tb322fc-a830"
    output.mkdir(parents=True, exist_ok=True)
    if lock["piano_a830"]["commit"]!="5ba8df86d8957842d5f6e7a26b22b492b1e2746e":
        raise SystemExit("Unexpected PianoA830 source revision")
    expected = subprocess.check_output(["git","-C",str(piano_repo),"rev-parse","HEAD"],text=True).strip()
    if expected!=lock["piano_a830"]["commit"]:
        raise SystemExit("PianoA830 checked-out revision differs from upstream.lock.json")

    board_dir = device / "package/Tb322fcA830"
    includes = [
        board_dir,
        a830_dir,
        a830_dir / "platform/sm8750",
        piano_pkg / "board",
        piano_repo / "package/include",
        kits_dir / "AdrenoPM4",
        kits_dir / "ArmSmmu4K",
        tree / ".cache/xnu-work/osfmk",
        tree / ".cache/xnu-work/libkern",
    ]

    common_flags = [
        "-DADRENO830_MACOS=1",
        "-DXNU_TB322FC_A830=1",
        "-Dconstinit=",
        "-DPIANO_KEXT_NAME=\"A830\"",
        "-Wno-sign-conversion",
        "-Wno-shorten-64-to-32",
        "-Wno-missing-field-initializers",
    ]

    jobs: list[tuple[dict, Path, Path, list[str], bool]] = []
    for name in INHERITED + GEN8:
        src = a830_dir / name
        # The Adreno OS table alone gets a board-scoped SPI hook.
        flags = common_flags + (["-Darmcpu_spi_attach=mojito_a830_spi_attach"] if name == "Adreno830Start.cpp" else [])
        if name == "Adreno830Start.cpp":
            flags.append("-Dadreno830_status_queue=mojito_a830_status_queue")
        if name == "NativeAdrenoPublish.cpp":
            # Use the pinned driver's own acquire-load in the same translation
            # unit. Do not infer permanent loss from an absent query or timeout.
            if src.read_text().count("bool lost() {return __atomic_load_n(&g.lost,__ATOMIC_ACQUIRE)!=0;}") != 1:
                raise SystemExit("A830 terminal loss source mismatch")
            provider = output / name
            provider.write_text(
                '#include "' + src.resolve().as_posix() + '"\n'
                'extern "C" bool mojito_a830_display_lost(void);\n'
                'extern "C" bool mojito_a830_display_lost(void) {return lost();}\n')
            src = provider
        jobs.append((cxx_record, src, output / (src.stem + ".o"), flags, False))

    for rel in PLATFORM:
        src = a830_dir / rel
        jobs.append((c_record, src, output / (src.stem + ".o"), common_flags, True))

    for src in [kits_dir / "AdrenoPM4/AdrenoPM4.c", *sorted((kits_dir / "ArmSmmu4K").glob("ArmSmmu4K*.c"))]:
        jobs.append((c_record, src, output / (src.stem + ".o"), common_flags, True))

    for name in ("Tb322fcA830Board.cpp", "Tb322fcA830Accel.cpp", "Tb322fcA830Start.cpp"):
        src = board_dir / name
        jobs.append((cxx_record, src, output / (src.stem + ".o"), common_flags, False))

    if len(jobs)!=53 or len({obj.name for _,_,obj,_,_ in jobs})!=53:
        raise SystemExit("A830 object set changed")
    if any(not src.is_file() for _,src,_,_,_ in jobs):
        raise SystemExit("Incomplete A830 checkout")
    def compile_one(item: tuple[dict, Path, Path, list[str], bool]) -> tuple[Path, Path]:
        record, src, obj, extra, c_only = item
        cmd = build_compile_cmd(record, src, obj, includes, extra, c_only=c_only)
        res = subprocess.run(cmd, cwd=record["directory"], text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        (output / f"{src.stem}.log").write_text(res.stdout)
        if res.returncode:
            raise SystemExit(f"{src.name} compile failed:\n{res.stdout[-6000:]}")
        target.check_object(obj.read_bytes(), src.name)
        return src, obj

    max_workers = int(os.environ.get("JOBS", "4"))
    objects: list[Path] = []
    with concurrent.futures.ThreadPoolExecutor(max_workers=max(1, max_workers)) as pool:
        for src, obj in pool.map(compile_one, jobs):
            if src.name == "Tb322fcA830Accel.cpp":
                late = obj.with_suffix(".late.o")
                defer_constructor(obj, late, "__GLOBAL__sub_I_Tb322fcA830Accel.cpp")
                target.check_object(late.read_bytes(), src.name + " deferred")
                obj = late
            objects.append(obj)

    coalesce_weak_for_fixup_chains(tree, output, objects)
    return objects
