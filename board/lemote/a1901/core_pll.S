/* SPDX-License-Identifier: GPL-2.0+ */
/* Single-node lm-a1901 clock path from Bonito/loongson3_clksetting.S. */
#include <asm/asm.h>
#include <asm/regdef.h>
#include <linux/errno.h>

#define NODE_CFG	0x900000001fe00000
#define SYS_PLL		0x1b0
#define MIKU_TABLE	0xffffffffbd600800
#define A1901_MAGIC	0xbcda1901
/* BONITO_100M, CORE_FREQ=1800, USE_LS_PLL=1: REFC=1, LOOPC=18, DIV=1. */
#define CORE_PLL_CFG	((18ULL << 54) | (1ULL << 48) | (1ULL << 42) | \
			 (18ULL << 32) | (1ULL << 26) | (2 << 19) | (3 << 10) | (1 << 7))

	.set noreorder
/* BSP only, before the memory PLL and DDR training. No stack or global data. */
LEAF(a1901_core_pll)
	dli	t0, NODE_CFG
	sw	zero, 0x440(t0)
	sw	zero, 0x448(t0)

	/* Disable HT0, set HT1 to 4/8 and LS132 to 1/8 of the node clock. */
	lw	t1, 0x180(t0)
	li	t2, 0xf0ffffff
	and	t1, t1, t2
	sw	t1, 0x180(t0)
	lw	t1, 0x180(t0)
	li	t2, 0x0fffffff
	and	t1, t1, t2
	li	t2, 0xb0000000
	or	t1, t1, t2
	sw	t1, 0x180(t0)
	lw	t1, 0x420(t0)
	li	t2, 0xfff0ffff
	and	t1, t1, t2
	li	t2, 0x00080000
	or	t1, t1, t2
	sw	t1, 0x420(t0)

	/* BBGEN uses the reversed four-bit process trim at 0x478[28:25]. */
	lw	t1, 0x478(t0)
	srl	t1, t1, 25
	andi	t1, t1, 15
	andi	t2, t1, 1
	sll	t3, t2, 3
	andi	t2, t1, 2
	sll	t2, t2, 1
	or	t3, t3, t2
	andi	t2, t1, 4
	srl	t2, t2, 1
	or	t3, t3, t2
	srl	t2, t1, 3
	or	t3, t3, t2
	sltiu	t2, t3, 3
	bnez	t2, 1f
	 li	t1, 0x6400
	sltiu	t2, t3, 7
	beqz	t2, 2f
	 nop
	addiu	t3, t3, -2
	li	t2, 6
	subu	t2, t2, t3
	sll	t2, t2, 4
	ori	t2, t2, 4
	subu	t2, t2, t3
	sll	t1, t2, 8
1:	li	t2, 0xff0031
	or	t1, t1, t2
	sw	t1, 0x1a0(t0)
	lw	t1, 0x1a0(t0)
2:
	lw	t1, 0x194(t0)
	andi	t1, t1, 0xc0
	li	t2, 0x80
	bne	t1, t2, 5f
	 nop

	dli	a4, CORE_PLL_CFG
	dli	t1, MIKU_TABLE
	lw	t2, 0(t1)
	li	t3, A1901_MAGIC
	bne	t2, t3, 3f
	 nop
	lwu	t2, 0x14(t1)
	dli	t3, ~((0x1ffULL << 32) | (0x3fULL << 42) | (0xfULL << 26))
	and	a4, a4, t3
	dsrl	a5, t2, 24
	dsll	a5, a5, 26
	or	a4, a4, a5
	dsrl	a5, t2, 8
	andi	a5, a5, 0xffff
	dsll	a5, a5, 32
	or	a4, a4, a5
	andi	a5, t2, 0xff
	dsll	a5, a5, 42
	or	a4, a4, a5
3:	li	t1, (7 << 19)
	sd	t1, SYS_PLL(t0)
	li	t1, 1
	sd	t1, SYS_PLL+8(t0)
	sd	a4, SYS_PLL(t0)
	ori	a4, a4, 4
	sd	a4, SYS_PLL(t0)

	li	t2, 0x10000
	li	t3, 0x100000
4:	ld	t1, SYS_PLL(t0)
	and	t1, t1, t2
	bnez	t1, 6f
	 addiu	t3, t3, -1
	bnez	t3, 4b
	 nop
	jr	ra
	 li	v0, -ETIMEDOUT
6:	ld	t1, SYS_PLL(t0)
	ori	t1, t1, 1
	sd	t1, SYS_PLL(t0)
5:	jr	ra
	 move	v0, zero
END(a1901_core_pll)
