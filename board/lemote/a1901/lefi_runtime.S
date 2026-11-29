/* SPDX-License-Identifier: GPL-2.0+ */
/* Copied into reserved RAM. The kernel can call these without U-Boot's gp. */
#include <asm/regdef.h>
	.set noreorder
	.section .text.lefi_runtime, "ax"
	.balign 4
	.globl a1901_lefi_restart, a1901_lefi_poweroff, a1901_lefi_runtime_end
a1901_lefi_restart:
	lui	t0, 0xb00d
	li	t1, 1
	sw	t1, 0x30(t0)
	sync
	jr	ra
	 nop
a1901_lefi_poweroff:
	lui	t0, 0xb00d
	lw	t1, 0x0c(t0)
	sw	t1, 0x0c(t0)
	li	t1, 0x3c00
	sw	t1, 0x14(t0)
	sync
	jr	ra
	 nop
a1901_lefi_runtime_end:
