/* SPDX-License-Identifier: GPL-2.0+ */

#include <asm/asm.h>
#include <asm/mipsregs.h>
#include <asm/regdef.h>

#include "ddr4.h"

/* Loongson 3A4000, chapters 10 and 15.1 of the register manual. */
#define LS3A_UART0		0xffffffffbfe001e0
#define UART_LCR		3
#define UART_IER		1
#define UART_LSR		5
#define UART_LSR_THRE		0x20
#define UART_DIV_115200		54	/* 100 MHz / (16 * 115200) */
#define LS3A_MEM_PLL		0x900000001fe001c0
#define LS3A_CORE_FREQ_CTRL	0x900000001fe001d0
#define LS3A_CHIP_CONFIG2	0x900000001fe00420
#define LS3A_CORE_SRAM_CTRL	0x900000001fe00430
#define LS3A_NODE_ROUTE		0x900000003ff00400
#define LS3A_CLKEN_PERCORE	(1 << 23)
#define LS3A_SPI_PARAM		0xffffffffbfe001f4
#define SPI_BOOT_READ		0x47	/* divide by 8, fast read, burst, memory enable */
#define MEM_PLL_LOCK_POLLS	0x200000
#define LS3A_IPI_BASE		0x900000003ff01000
#define LS3A_IPI_ENABLE		0x04
#define LS3A_IPI_CLEAR		0x0c
#define LS3A_MAILBOX_PC		0x20
#define LS3A_MAILBOX_SP		0x28
#define LS3A_MAILBOX_GP		0x30
#define LS3A_MAILBOX_A1		0x38
#define LS3A_SYSTEM_INIT_OK	0x5a5a
#define A1901_PRID		0x0014c004

	.set noreorder

ENTRY(a1901_reset)
	mfc0	t0, CP0_PRID
	li	t1, A1901_PRID
	bne	t0, t1, .Lunsupported_cpu
	 nop
	/* Keep boot exception vectors and enable XKPHYS. No stack exists yet. */
	li	t0, ST0_BEV | ST0_ERL | ST0_KX
	mtc0	t0, CP0_STATUS
	mtc0	zero, CP0_CAUSE
	ehb
	/* start.S:96-100 disables store combining before PHY requests. */
	mfc0	t0, $16, 6
	ori	t0, t0, 0x200
	li	t1, ~(1 << 16)
	and	t0, t0, t1
	mtc0	t0, $16, 6
	ehb

	/* lm-a1901 start.S:406-415 enables unaligned kernel accesses. */
	li	a4, 0xfffe0004
	.word	(0xc8000118 | (8 << 21) | (9 << 11)) /* rdcsr a5, a4 */
	li	t0, ~((1 << 21) | (1 << 22))
	and	a5, a5, t0
	li	t0, (1 << 25) | (1 << 26)
	or	a5, a5, t0
	.word	(0xc8010118 | (8 << 21) | (9 << 11)) /* wrcsr a5, a4 */
	mfc0	t0, $16, 6
	ori	t0, t0, (1 << 10)
	mtc0	t0, $16, 6
	ehb

	/* lm-a1901 start.S:418-422, then program the counter before MCSR lock. */
	li	a4, 0xfffe0008
	.word	(0xc8000118 | (8 << 21) | (9 << 11)) /* rdcsr a5, a4 */
	ori	a5, a5, 0x18
	.word	(0xc8010118 | (8 << 21) | (9 << 11)) /* wrcsr a5, a4 */
	bal	a1901_set_counter_frequency
	 nop

	/* start.S:463-483 configures CPUCFG7, locks MCSR, and sets CP0 Config7. */
	/* A1901_PRID & 0x1fff is nonzero on every supported core. */
	li	a5, 3
	li	a4, 0xfffe001c
	.word	(0xc8010118 | (8 << 21) | (9 << 11)) /* wrcsr a5, a4 */
	dli	a4, 0xffffffffffff0000
	move	a5, zero
	.word	(0xc8010118 | (8 << 21) | (9 << 11)) /* wrcsr a5, a4 */
	mfc0	t0, $16, 7
	ori	t0, t0, 5
	mtc0	t0, $16, 7
	ehb

	/* start.S:485-497, single-node lm-a1901 builds without MCC. */
	PTR_LI	t0, 0xffffffffbfe00000
	lw	t1, 0x180(t0)
	li	t2, ~((1 << 6) | (1 << 11))
	and	t1, t1, t2
	sw	t1, 0x180(t0)
	lw	t1, 8(t0)
	li	t2, ~1
	and	t1, t1, t2
	sw	t1, 8(t0)

	/* lm-a1901 start.S:499-504 programs the 100 MHz SPI read path. */
	PTR_LI	t0, LS3A_SPI_PARAM
	li	t1, SPI_BOOT_READ
	sb	t1, 0(t0)

	mfc0	t0, CP0_EBASE
	andi	t0, t0, MIPS_EBASE_CPUNUM
	bnez	t0, a1901_secondary
	 nop

	PTR_LI	t0, LS3A_UART0
	li	t1, 0x80			/* DLAB */
	sb	t1, UART_LCR(t0)
	li	t1, UART_DIV_115200
	sb	t1, 0(t0)
	sb	zero, 1(t0)
	li	t1, 3				/* 8N1 */
	sb	t1, UART_LCR(t0)
	sb	zero, UART_IER(t0)

	/* Only the boot core runs while the shared PLL and DDR are set up. */
	PTR_LI	t0, LS3A_CORE_FREQ_CTRL
	li	t1, 0x0f
	sw	t1, 0(t0)

	bal	a1901_core_power
	 nop
	li	t0, 0x9e
	bne	v0, t0, .Lpower_failed
	 nop
	bal	a1901_core_pll
	 nop
	bnez	v0, .Lclock_failed
	 nop
	PTR_LI	a0, LS3A_MEM_PLL
	bal	a1901_ddr4_mempll
	 li	a1, MEM_PLL_LOCK_POLLS
	bnez	v0, .Lclock_failed
	 nop

	bal	a1901_ddr4_preinit
	 nop
	bnez	v0, 13f
	 nop
	/* lm-a1901 start.S:1041 and loongson3_def.h:84,95-98. */
	PTR_LI	t0, LS3A_CORE_SRAM_CTRL
	li	t1, 0x02be127a
	sw	t1, 0(t0)

	/* start.S:1089, SET_NODEMASK(0, 0), before selecting cached KSEG0. */
	PTR_LI	t0, LS3A_NODE_ROUTE
	ld	t1, 0(t0)
	li	t2, ~(7 << 4)
	and	t1, t1, t2
	sd	t1, 0(t0)

#ifndef CONFIG_A1901_SPL_INHERIT_PCIE
	/* lm-a1901 start.S:1123-1126 asserts PCIe PERST before cached ROM. */
	PTR_LI	t0, 0x900000001fe00500
	li	t2, ~(1 << 4)
	.irp	off, 8, 0, 4
	lw	t1, \off(t0)
	and	t1, t1, t2
	sw	t1, \off(t0)
	.endr
#endif
	/* Initialize L1 tags before training uses cached DIMM records. */
#ifdef CONFIG_MIPS_CACHE_DISABLE
	bal	mips_cache_disable
	 nop
#endif
#ifdef CONFIG_MIPS_CACHE_SETUP
	bal	mips_cache_reset
	 nop
#endif
	/* start.S:1137-1140 sets K0 cacheability to coherent cached. */
	mfc0	t0, CP0_CONFIG
	ori	t0, t0, 7
	xori	t0, t0, 4
	mtc0	t0, CP0_CONFIG
	ehb
	/* start.S:1142-1153 runs the training loops from cached boot ROM. */
	PTR_LA	t0, .Lcached
	li	t1, ~(1 << 29)
	and	t0, t0, t1
	jr	t0
	 nop
.Lcached:
	/* start.S:1427, SET_HT_REG_DISABLE(0, 0xb), before DDR training. */
	PTR_LI	t0, LS3A_NODE_ROUTE
	ld	t1, 0(t0)
	li	t2, 0xb
	dins	t1, t2, 44, 4
	sd	t1, 0(t0)

	bal	a1901_ddr4_vref_set
	 nop

	PTR_LI	t0, A1901_SCACHE_LOCK
	li	t1, -4096
	sd	t1, 0x48(t0)
	PTR_LI	t1, 0x8000000010000000
	sd	t1, 8(t0)
	sync

	/* PMON probes and trains MC0 before starting MC1. */
	li	a0, 0x50		/* MC0 DIMM */
	bal	a1901_ddr4_spd_probe
	 nop
	move	s0, v0
	beqz	s0, .Lmc1_spd
	 nop
	beqz	v1, .Lunsupported_speed
	 nop
	move	a0, zero
	bal	a1901_ddr4_configure_mc
	 move	a1, v1
	bnez	v0, 13f
	 nop
.Lmc1_spd:
	li	a0, 0x52		/* MC1 DIMM */
	bal	a1901_ddr4_spd_probe
	 nop
	move	s1, v0
	beqz	s1, .Lsize_check
	 nop
	beqz	v1, .Lunsupported_speed
	 nop
	li	a0, 1
	bal	a1901_ddr4_configure_mc
	 move	a1, v1
	bnez	v0, 13f
	 nop
.Lsize_check:
	/* A single channel uses its DIMM. Interleave equal capacity on both. */
	beqz	s0, 8f
	 or	a1, s0, s1
	beqz	s1, 8f
	 sltu	t0, s0, s1
	movn	a1, s0, t0
	movz	a1, s1, t0
	dsll	a1, a1, 1
8:	beqz	a1, 6f
	 nop
	bal	a1901_ddr4_mc_windows
	 move	a0, zero
	beqz	v0, 9f
	 move	s8, v0
	beqz	s0, 12f
	 nop
	move	a0, zero
	bal	a1901_ddr4_map_mc
	 move	a1, s8
	beqz	v0, .Lroute_failed
	 nop
12:	beqz	s1, 14f
	 nop
	li	a0, 1
	bal	a1901_ddr4_map_mc
	 move	a1, s8
	beqz	v0, .Lroute_failed
	 nop
14:
	sltu	a2, zero, s0
	sltu	t0, zero, s1
	sll	t0, t0, 1
	or	a2, a2, t0
	PTR_LI	a0, LS3A_DDR_ROUTE
	PTR_LI	a1, LS3A_DDR_FEATURES
	bal	a1901_ddr4_route
	 nop
	bnez	v0, .Lroute_failed
	 nop
	/* start.S:1675-1699 copies both records before unlocking the page. */
	PTR_LI	t0, A1901_DIMM_CACHE
	PTR_LI	t1, A1901_DIMM_SDRAM
	daddiu	t2, t0, 2 * A1901_MC_INFO_SIZE
1:	ld	t3, 0(t0)
	sd	t3, 0(t1)
	daddiu	t0, t0, 8
	bne	t0, t2, 1b
	 daddiu	t1, t1, 8
	PTR_LI	t0, A1901_SCACHE_LOCK
	sd	zero, 8(t0)
	sd	zero, 0x48(t0)
	sync
	/* LS3A4000_HitInvalidateSCache on 32-byte lines. */
	mfc0	t3, CP0_STATUS
	li	t0, ST0_DE
	mtc0	t0, CP0_STATUS
	PTR_LI	t0, 0xffffffff90000000
	daddiu	t1, t0, 4096
1:	cache	0x13, 0(t0)
	cache	0x13, 32(t0)
	cache	0x13, 64(t0)
	cache	0x13, 96(t0)
	daddiu	t0, t0, 128
	bne	t0, t1, 1b
	 nop
	mtc0	t3, CP0_STATUS
	ehb
	/* start.S:1981-1986 releases APs after shared cache and DDR setup. */
	PTR_LI	t0, LS3A_IPI_BASE
	li	t1, LS3A_SYSTEM_INIT_OK
	sw	t1, LS3A_MAILBOX_PC(t0)
	sync
	/* A1901 SecMain publishes the mailbox before releasing the clocks. */
	PTR_LI	t0, LS3A_CHIP_CONFIG2
	lw	t1, 0(t0)
	li	t2, LS3A_CLKEN_PERCORE
	or	t1, t1, t2
	sw	t1, 0(t0)
	PTR_LI	t0, LS3A_CORE_FREQ_CTRL
	li	t1, -1
	sw	t1, 0(t0)
	sync
	PTR_LA	a0, .Lready_message
	bal	a1901_uart_puts
	 nop
	/* PMON loongson3A4000_ddr4_config.S:488-498 sums both DIMMs for HT. */
	daddu	a1, s0, s1
	b	a1901_after_dimm_probe
	 move	a0, s8
6:	PTR_LA	a0, .Lno_dimm_message
	b	.Lfail
	 nop
9:	PTR_LA	a0, .Lsize_message
	b	.Lfail
	 nop
13:	PTR_LA	a0, .Ltrain_message
	b	.Lfail
	 nop
.Lunsupported_cpu:
	b	.Lunsupported_cpu
	 nop
.Lunsupported_speed:
	PTR_LA	a0, .Lspeed_message
	b	.Lfail
	 nop
.Lroute_failed:
	PTR_LA	a0, .Lroute_message
	b	.Lfail
	 nop
.Lpower_failed:
	PTR_LA	a0, .Lpower_message
	b	.Lfail
	 nop
.Lclock_failed:
	PTR_LA	a0, .Lclock_message
.Lfail:
	/* Clock and preinitialization failures can precede cache setup. */
	li	t0, (1 << 29)
	or	a0, a0, t0
	bal	a1901_uart_puts
	 nop
4:	b	4b
	 nop
.Lready_message:
	.asciz "A1901 SPL: DDR4 ready\r\n"
.Lno_dimm_message:
	.asciz "A1901 SPL: no supported DDR4 DIMM\r\n"
.Lsize_message:
	.asciz "A1901 SPL: DDR4 capacity cannot be mapped\r\n"
.Ltrain_message:
	.asciz "A1901 SPL: DDR4 initialization or leveling failed\r\n"
.Lspeed_message:
	.asciz "A1901 SPL: unsupported DDR4 DIMM profile\r\n"
.Lpower_message:
	.asciz "A1901 SPL: core regulator VID readback failed\r\n"
.Lclock_message:
	.asciz "A1901 SPL: DDR4 clock setup failed\r\n"
.Lroute_message:
	.asciz "A1901 SPL: DDR4 routing failed\r\n"
	.align 2
END(a1901_reset)

LEAF(a1901_uart_puts)
	PTR_LI	t0, LS3A_UART0
1:	lbu	t2, 0(a0)
	beqz	t2, 4f
	 daddiu	a0, a0, 1
	li	t3, 0x10000
2:	lbu	t1, UART_LSR(t0)
	andi	t1, t1, UART_LSR_THRE
	bnez	t1, 3f
	 addiu	t3, t3, -1
	bnez	t3, 2b
	 nop
	b	4f
	 nop
3:	b	1b
	 sb	t2, 0(t0)
4:	jr	ra
	 nop
END(a1901_uart_puts)

/* lm-a1901 start.S:435-461 publishes the stable counter rate per CPU. */
LEAF(a1901_set_counter_frequency)
	PTR_LI	t0, 0xffffffffbd600800
	lw	t1, 0(t0)
	li	t2, 0xbcda1901
	bne	t1, t2, 1f
	 nop
	lw	a6, 0xc(t0)
	b	2f
	 lw	a7, 0x10(t0)
1:
	li	a6, 25000000
	li	a7, ((1800 / 25) | (1 << 16))
2:
	li	a4, 0xfffe0010
	move	a5, a6
	.word	(0xc8010118 | (8 << 21) | (9 << 11)) /* wrcsr a5, a4 */
	li	a4, 0xfffe0014
	move	a5, a7
	.word	(0xc8010118 | (8 << 21) | (9 << 11))
	jr	ra
	 nop
END(a1901_set_counter_frequency)

LEAF(a1901_secondary)
	PTR_LI	t1, LS3A_IPI_BASE
	/* start.S:2441-2467 waits for the BSP before selecting cached KSEG0. */
	li	t3, LS3A_SYSTEM_INIT_OK
1:
	lw	t2, LS3A_MAILBOX_PC(t1)
	bne	t2, t3, 1b
	 nop
	mfc0	t2, CP0_CONFIG
	ori	t2, t2, 7
	xori	t2, t2, 4
	mtc0	t2, CP0_CONFIG
	ehb
	PTR_LA	t2, .Lsecondary_cached
	li	t3, ~(1 << 29)
	and	t2, t2, t3
	jr	t2
	 nop
.Lsecondary_cached:
	mfc0	t0, CP0_EBASE
	andi	t0, t0, MIPS_EBASE_CPUNUM
	dsll	t0, t0, 8
	or	t1, t1, t0
	sw	zero, LS3A_IPI_ENABLE(t1)
	li	t2, -1
	sw	t2, LS3A_IPI_CLEAR(t1)
	sd	zero, LS3A_MAILBOX_PC(t1)
	sd	zero, LS3A_MAILBOX_SP(t1)
	sd	zero, LS3A_MAILBOX_GP(t1)
	sd	zero, LS3A_MAILBOX_A1(t1)
	sync
1:	li	t2, 0x1000
2:	addiu	t2, t2, -1
	bnez	t2, 2b
	 nop
	/* start.S:2491-2503 uses a KSEG entry and cached stack pointers. */
	lw	t9, LS3A_MAILBOX_PC(t1)
	beqz	t9, 1b
	 nop
	sync
	PTR_LI	t3, 0xffffffff00000000
	or	t9, t9, t3
	PTR_LI	t3, 0x9800000000000000
	ld	sp, LS3A_MAILBOX_SP(t1)
	or	sp, sp, t3
	ld	gp, LS3A_MAILBOX_GP(t1)
	or	gp, gp, t3
	ld	a1, LS3A_MAILBOX_A1(t1)
	jr	t9
	 nop
END(a1901_secondary)
