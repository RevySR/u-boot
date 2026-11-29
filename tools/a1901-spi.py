#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Pack and verify the 8 MiB Lemote A1901 SPI image from native build outputs."""

import argparse
import hashlib
import json
import os
import libfdt
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory

from elftools.elf.elffile import ELFFile


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("uboot_build", type=Path)
    args = parser.parse_args()
    firmware = (args.uboot_build / "u-boot-nodtb.bin").resolve()
    build = args.uboot_build.resolve()
    dtb = build / "dts/dt.dtb"
    spl = (build / "spl/u-boot-spl.bin").read_bytes()
    if not 0 < len(spl) <= 0x20000:
        raise ValueError("SPL exceeds its 128 KiB reset region")
    config = (build / ".config").read_text().splitlines()
    required = {"CONFIG_SPL_TEXT_BASE=0xffffffff9fc00000",
                "CONFIG_A1901_SPL_UBOOT_BASE=0xffffffff9d400000",
                "# CONFIG_SPL_OS_BOOT is not set", "CONFIG_CMD_UFETCH=y",
                "CONFIG_BOOTSTD_FULL=y", "CONFIG_BOOTMETH_GRUB=y",
                "CONFIG_BOOTMETH_PMON=y", 'CONFIG_BOOTCOMMAND="bootflow scan -b"'}
    if required.difference(config) or "CONFIG_A1901_SPL_INHERIT_PCIE=y" in config:
        raise ValueError("expected the native NOR reset configuration")
    with (args.uboot_build / "u-boot").open("rb") as source:
        elf = ELFFile(source)
        symbols = elf.get_section_by_name(".symtab")
        start = symbols.get_symbol_by_name("_start")[0]["st_value"]
        end = symbols.get_symbol_by_name("_end")[0]["st_value"]
        if (elf["e_machine"] != "EM_MIPS" or elf.elfclass != 64 or
                not elf.little_endian or elf["e_entry"] != start):
            raise ValueError("expected the MIPS64EL U-Boot entry point")
    if end - start != firmware.stat().st_size or end % 8:
        raise ValueError("SPL must append the control DTB at the linked _end")
    if dtb.stat().st_size >= 0x10000 or start < 0xffffffff80200000 or end + 0x10000 > 0xffffffff82040000:
        raise ValueError("firmware and control DTB exceed the A1901 low RAM load region")
    addr = f"<0x{start >> 32:x} 0x{start & 0xffffffff:x}>"
    with TemporaryDirectory(dir=build, prefix=".a1901-") as temp:
        work = Path(temp)
        its = work / "uboot.its"
        its.write_text(f"""/dts-v1/;
/ {{
    description = "Lemote A1901 U-Boot";
    #address-cells = <2>;
    images {{
        firmware {{
            description = "U-Boot proper";
            data = /incbin/({json.dumps(str(firmware))});
            type = "firmware";
            arch = "mips64";
            os = "u-boot";
            compression = "none";
            load = {addr};
            entry = {addr};
            hash {{ algo = "sha256"; }};
        }};
        fdt {{
            description = "A1901 board device tree";
            data = /incbin/({json.dumps(str(dtb))});
            type = "flat_dt";
            arch = "mips64";
            compression = "none";
            hash {{ algo = "sha256"; }};
        }};
    }};
    configurations {{
        default = "a1901";
        a1901 {{
            description = "Lemote A1901";
            firmware = "firmware";
            fdt = "fdt";
        }};
    }};
}};
""", encoding="utf-8")
        fit = work / "uboot.itb"
        subprocess.run([build / "tools/mkimage", "-f", its, fit], check=True)
        data = fit.read_bytes()
        if not 0 < len(data) <= 0x380000:
            raise ValueError("FIT exceeds the SPL staging buffer")
        tree = libfdt.Fdt(data)
        for name, source in (("firmware", firmware), ("fdt", dtb)):
            node = tree.path_offset("/images/" + name)
            content = bytes(tree.getprop(node, "data"))
            digest = tree.first_subnode(node)
            if (content != source.read_bytes() or tree.getprop(digest, "algo").as_str() != "sha256" or
                    bytes(tree.getprop(digest, "value")) != hashlib.sha256(content).digest()):
                raise ValueError(f"{name} payload or FIT hash differs from its build output")
        image = bytearray(b"\xff" * 0x800000)
        image[:len(spl)] = spl
        image[0x400000:0x400000 + len(data)] = data
        flash = work / "flash.bin"
        flash.write_bytes(image)
        os.replace(fit, build / "a1901-uboot.itb")
        os.replace(flash, build / "a1901-uboot-spi.bin")
        print(f"A1901 SPI NOR: {len(image)} bytes, SPL {len(spl)}, FIT {len(data)}")


if __name__ == "__main__":
    main()
