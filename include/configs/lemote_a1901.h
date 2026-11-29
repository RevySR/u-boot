/* SPDX-License-Identifier: GPL-2.0+ */

#ifndef __CONFIG_LEMOTE_A1901_H
#define __CONFIG_LEMOTE_A1901_H

#define CFG_SYS_SDRAM_BASE	0xffffffff80000000
#define CFG_SYS_INIT_SP_OFFSET	0x04000000
#define CFG_SYS_NS16550_CLK	100000000
#define CFG_SYS_NS16550_COM1	0xffffffffbfe001e0
#ifdef CONFIG_A1901_SPL_UBOOT_BASE
#define CFG_SYS_UBOOT_BASE	CONFIG_A1901_SPL_UBOOT_BASE
#else
/* Unused by the LinuxBoot Falcon image. */
#define CFG_SYS_UBOOT_BASE	0xffffffffbd200000
#endif

#endif
