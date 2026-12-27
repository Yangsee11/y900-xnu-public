#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Cloud build orchestrator for TB522FU (Mojito) macOS 27.3 (26C5035r) Stage-2 UFS arm64e kernel."""
from __future__ import annotations

import argparse
import hashlib
import json
import os
import shutil
import struct
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
LOCK = json.loads((ROOT / "upstream.lock.json").read_text())
WORK_UX = ROOT / ".work/UniXNU"


def run(cmd: list[str], *, cwd: Path | None = None, env: dict[str, str] | None = None) -> None:
    print("+", " ".join(str(c) for c in cmd), flush=True)
    subprocess.run([str(c) for c in cmd], cwd=cwd, env=env, check=True)


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1024 * 1024), b""):
            h.update(chunk)
    return h.hexdigest()


def verify_lock() -> None:
    if not (WORK_UX / "unixnu").is_file():
        raise SystemExit(f"Missing UniXNU checkout at {WORK_UX}")
    head = subprocess.check_output(["git", "-C", str(WORK_UX), "rev-parse", "HEAD"], text=True).strip()
    if head != LOCK["unixnu"]["commit"]:
        raise SystemExit(f"UniXNU HEAD {head} != pinned {LOCK['unixnu']['commit']}")


def sync_device_scripts() -> None:
    for tree in WORK_UX.glob("out/mojito/*/mojito_macos/tree"):
        dst = tree / "scripts"
        if not dst.is_dir():
            continue
        for src in (ROOT / "scripts").iterdir():
            if src.is_file():
                shutil.copy2(src, dst / src.name)


def configure() -> None:
    verify_lock()
    os_profile = LOCK["os_profile"]
    run(
        ["./unixnu", "defconfig", "mojito_macos_defconfig", "-D", str(ROOT), "--os", os_profile],
        cwd=WORK_UX,
    )
    sync_device_scripts()


def check_zero_fixup_imports(kernel: Path) -> int:
    raw = kernel.read_bytes()
    ncmds = struct.unpack_from("<I", raw, 16)[0]
    off = 32
    for _ in range(ncmds):
        cmd, size = struct.unpack_from("<II", raw, off)
        if cmd == 0x80000034:  # LC_DYLD_CHAINED_FIXUPS
            dataoff, _ = struct.unpack_from("<II", raw, off + 8)
            _, _, imports_off, syms_off, imports_cnt, imports_fmt, _ = struct.unpack_from("<7I", raw, dataoff)
            if imports_cnt:
                names = []
                for idx in range(min(imports_cnt, 32)):
                    if imports_fmt == 1:
                        (word,) = struct.unpack_from("<I", raw, dataoff + imports_off + idx * 4)
                        name_off = (word >> 9) & 0x7FFFFF
                    else:
                        name_off = 0
                    s = raw[dataoff + syms_off + name_off :].split(b"\0", 1)[0].decode("utf-8", errors="ignore")
                    names.append(s)
                raise SystemExit(f"Native kernel has {imports_cnt} chained fixup imports: {names}")
        off += size
    return len(raw)


def build_native() -> Path:
    configure()
    os_profile = LOCK["os_profile"]
    env = dict(os.environ, UNIXNU_DEVICE=str(ROOT), TB322FC_REQUIRE_VERIFIED_POLICY="1")
    run(["./unixnu", "fetch", "-D", str(ROOT), "--os", os_profile], cwd=WORK_UX, env=env)
    run(
        ["./unixnu", "build", "kernel", "-D", str(ROOT), "--os", os_profile, "--skip-prelink"],
        cwd=WORK_UX,
        env=env,
    )
    tree = WORK_UX / f"out/mojito/{os_profile}/mojito_macos/tree"
    kernel = tree / "build/xnu/ios-obj/DEVELOPMENT_ARM64_BCM2837/mach.development.bcm2837.unstripped.noctf"
    if not kernel.is_file():
        raise SystemExit(f"Native kernel missing: {kernel}")

    # Seal source crypto POST HMAC on .unstripped.noctf (consumed by local XnuPrelink)
    seal_script = tree / "scripts/seal-source-crypto-kernel.py"
    if seal_script.is_file():
        seal_env = dict(env, UNIXNU_XNU_ARCH="arm64e", UNIXNU_IOS_VERSION="27.0", UNIXNU_XNU_TARGET="macosx")
        run([sys.executable, "-B", str(seal_script), str(kernel)], cwd=tree, env=seal_env)

    nbytes = check_zero_fixup_imports(kernel)
    digest = sha256_file(kernel)
    print(f"Native A9 kernel built & sealed: {kernel} ({nbytes} bytes, 0 fixup imports, sha256={digest})")
    return kernel


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("stage", choices=("configure", "native"))
    ns = parser.parse_args()
    if ns.stage == "configure":
        configure()
    else:
        build_native()


if __name__ == "__main__":
    main()
