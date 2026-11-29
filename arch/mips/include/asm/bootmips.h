/* SPDX-License-Identifier: GPL-2.0+ */
#ifndef __ASM_MIPS_BOOTMIPS_H
#define __ASM_MIPS_BOOTMIPS_H

int mips_boot_elf(ulong addr, ulong size, const char *ramdisk, const char *handoff);

#endif
