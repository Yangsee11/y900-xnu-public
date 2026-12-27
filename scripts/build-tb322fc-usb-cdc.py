#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Build TB322FC SM8750P Y900 CDC-NCM + XNU ifnet archive."""
from __future__ import annotations

import subprocess
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from tb322fc_archive_util import (
    build_compile_cmd,
    load_compile_record,
    load_helper,
    pack_archive_and_invalidate,
    resolve_context,
)


def main() -> None:
    device, tree, framework, _ = resolve_context()
    record = load_compile_record(tree, "osfmk/DEVELOPMENT/startup.o.json")
    target = load_helper("kernel_target", framework / "scripts/kernel_target.py")

    src_dir = device / "package/Tb322fcUsbCdc"
    out_dir = tree / "build/tb322fc-usb-cdc"
    out_dir.mkdir(parents=True, exist_ok=True)

    objects: list[Path] = []
    for name in ("Dwc3.c", "tb322fc_usb_console.c", "Y9Net.c"):
        obj = out_dir / (Path(name).stem + ".o")
        use = record
        if name == "Y9Net.c":
            objroot = tree / "build/xnu/ios-obj/DEVELOPMENT_ARM64_BCM2837"
            for bsd in ("if_fake", "if_vlan", "kpi_interface", "if", "dlil"):
                item = "bsd/DEVELOPMENT/" + bsd + ".o.json"
                if (objroot / item).is_file():
                    use = load_compile_record(tree, item)
                    break
        cmd = build_compile_cmd(
            use,
            src_dir / name,
            obj,
            [src_dir, device / "soc/sm8750/include", device / ".work/UniXNU-xiaomipad8pro/package/PianoA830/adreno830/platform/sm8750"],
            ["-O2"],
            c_only=True,
        )
        subprocess.run(cmd, cwd=use["directory"], check=True)
        target.check_object(obj.read_bytes(), name)
        objects.append(obj)

    pack_archive_and_invalidate(tree, out_dir / "libTb322fcUsbCdc.a", objects, "usb-cdc")


if __name__ == "__main__":
    main()
