/* SPDX-License-Identifier: GPL-2.0+ */

#include <asm/asm.h>
#include <asm/regdef.h>
#include <linux/errno.h>

#include "ddr4.h"

/* 3A4000 chip configuration registers, sections 4.5 and 4.13. */
#define LS3A_DDR_CHANNEL_SHIFT	30
#define LS3A_DDR_INTERLEAVE	(1 << 39)
#define LS3A_DDR_INTERLEAVE_SEL	(0x3f << 32)
#define LS3A_DDR_INTERLEAVE_A8	(8 << 32)
#define LS3A_DDR_CFG_DISABLE	(1 << 4)
#define LS3A_DDR_CFG_DEFAULT	(1 << 5)

/* 3A4000 register manual, sections 2.2, 4.7 and 4.10. */
#define LS3A_PLL_STRAPS		(0x0194 - 0x01c0)
#define MEM_CLKSEL_MASK		(3 << 8)
#define MEM_CLKSEL_SOFT_100	(2 << 8)
#define MEM_PLL_SELECT		(1 << 0)
#define MEM_PLL_LOCK		(1 << 6)
#define MEM_PLL_PD		(1 << 7)
/* lm-a1901: 100 MHz / 1 * 36 / 9. */
#define MEM_PLL_CONFIG		((9 << 24) | (36 << 14) | (1 << 8) | 0x3a)

/* DDR4 PHY version 0x11, table 13-2 and section 13.5.1. */
#define MC_VERSION		0x0000
#define MC_PHY_V11		0x11
#define MC_INIT_PHY		0x02
#define MC_INIT_DRAM		0x01
#define MC_DLL_CONFIG		0x0030
#define MC_DLL_CK		0x0038
#define MC_CKCA_CLOCK		0x0048
#define MC_DS2_CLOCK		0x0078
#define MC_DS6_CLOCK		0x00b8
#define MC_DLL_LOCK		1
#define MC_DLL_GROUP_CTRL	0x0908
#define MC_DLL_GROUP_OUT	0x090c
#define MC_DLL_SELECT_MAX	0x0a
#define MC_RESET_HOLD		0x1000
#define MC_PREINIT_ATTEMPTS	8
/* DS2 and DS6 share the CK/CA double-rate clock on A1901. */
#define MC_DLL_GROUP_RESET_N	0x00808080
#define MC_PAD_CK		0x0800
#define MC_PAD_CA		0x0808
#define MC_PAD_COMP_I		0x0830
#define MC_PAD_VREF_DS0		0x0810
#define MC_PAD_VREF_DS4		0x0818
#define MC_PAD_DS_ODT0		0x0840
#define MC_PAD_DS_ODT4		0x0848
#define MC_PAD_DS_ODT		0x89bf89bf89bf89bf
#define MC_TRESET		0x1000
#define MC_TCKE_DELAY		0x1001
#define MC_TXPR			0x1002
#define MC_TMOD			0x1004
#define MC_TWLDQSEN		0x1005
#define MC_TRP			0x1006
#define MC_TREF			0x1010
#define MC_TRFC			0x1012
#define MC_TREF_RETENTION	0x1014
#define MC_TXS			0x101c
#define MC_TXSRD		0x101e
#define MC_TCKESR		0x101f
#define MC_TXP			0x1020
#define MC_TCPDED		0x1022
#define MC_TRDPDEN		0x1023
#define MC_TZQCS		0x1029
#define MC_TZQCL		0x102a
#define MC_TZQ_PERIOD		0x102b
#define MC_TRAS			0x1040
#define MC_TRRD_DLR		0x1044
#define MC_TRRD_L		0x1045
#define MC_TRRD_S		0x1046
#define MC_TRCD			0x1047
#define MC_TFAW			0x1048
#define MC_TFAW_SLR		0x1049
#define MC_TWR			0x104a
#define MC_TWR_CRC_DM		0x104b
#define MC_TRTP			0x104c
#define MC_TCCD_L		0x1050
#define MC_TCCD_S		0x1051
#define MC_TWTR_L		0x1054
#define MC_TWTR_S		0x1055
#define MC_TWTR_L_CRC_DM	0x1056
#define MC_TWTR_S_CRC_DM	0x1057
#define MC_TRL			0x1060
#define MC_TPHY_RDLAT		0x1061
#define MC_TWL			0x1064
#define MC_CS_MAP		0x1108
#define MC_CKE_MAP		0x110c
#define MC_DDR4_MR0		0x1180
#define MC_DDR4_MR2		0x1184
#define MC_DDR4_MR6		0x118c
#define MC_ADDR_MIRROR		0x1208
#define MC_COL_DIFF		0x1230
#define MC_ROW_DIFF		0x1231
#define MC_BA_DIFF		0x1232
#define MC_BG_DIFF		0x1233
#define MC_CID_DIFF		0x1234
#define MC_CS_DIFF		0x1235
#define MC_ODT_WRITE_RANKS	0x13c0
#define MC_INIT_POLLS		0x200000

/* DDR4 reset and CKE delays use 4096 nCK units. Refresh uses 16 nCK. */
#define DDR4_RESET_200US		40
#define DDR4_CKE_500US		98
#define DDR4_TRFC_EXIT_CYCLES	8
#define DDR4_REFRESH_7800NS	390
#define DDR4_RETENTION_32MS	25600000
#define DDR4_TMOD_CYCLES	24
#define DDR4_WRITE_LEVEL_DELAY	(DDR4_TMOD_CYCLES + A1901_DDR4_CWL - 1)

/* Loongson 3A4000 DDR controller address windows, table 13-2. */
#define MC_WINDOW_BASE		0x1500
#define MC_WINDOW_MASK		0x1580
#define MC_WINDOW_MAP		0x1600
#define MC_WINDOW_ENABLE	0x80
#define DDR_LOW_ALIAS_SIZE	0x10000000
#define DDR_MAX_SIZE		0x2000000000

	.set noreorder

	.macro mc_seed op, reg, value
	li	t0, \value
	\op	t0, \reg(a0)
	.endm

/* a0: MEM PLL register, a1: lock poll limit. Call before starting DDR. */
LEAF(a1901_ddr4_mempll)
	li	t0, MEM_PLL_PD
	sw	t0, 0(a0)
	lw	t0, LS3A_PLL_STRAPS(a0)
	andi	t0, t0, MEM_CLKSEL_MASK
	li	t1, MEM_CLKSEL_SOFT_100
	bne	t0, t1, .Lpll_done
	 nop
	li	t0, MEM_PLL_CONFIG
	sw	t0, 0(a0)
1:	lw	t0, 0(a0)
	andi	t0, t0, MEM_PLL_LOCK
	bnez	t0, 2f
	 nop
	addiu	a1, a1, -1
	bnez	a1, 1b
	 nop
	jr	ra
	 li	v0, -ETIMEDOUT
2:	lw	t0, 0(a0)
	ori	t0, t0, MEM_PLL_SELECT
	sw	t0, 0(a0)
	ld	t0, 0(a0)		/* PMON reads back the frequency dividers. */
.Lpll_done:
	jr	ra
	 move	v0, zero
END(a1901_ddr4_mempll)

/* Single-node provisional initialization, start.S:766-1023. */
LEAF(a1901_ddr4_preinit)
	PTR_LI	a0, 0x900004000ff00000
	PTR_LI	a1, 0x900005000ff00000
	.macro preinit_pair op, off, value
	dli	t0, \value
	\op	t0, \off(a0)
	\op	t0, \off(a1)
	.endm
	preinit_pair sb, MC_ADDR_MIRROR, 0xaa
	preinit_pair sb, MC_CS_DIFF, 2
	.irp base, a0, a1
	li	t0, 3
	.irp reg, 0, 1, 2, 3, 4, 5
	sb	t0, MC_RANKS_ENABLED + \reg(\base)
	.endr
	.endr
	preinit_pair sw, MC_CS_MAP, 0x10
	preinit_pair sw, MC_CKE_MAP, 0x21
	preinit_pair sw, MC_ODT_WRITE_RANKS, 0x21
	preinit_pair sw, MC_DLL_GROUP_CTRL, 0xe1e1c1
	preinit_pair sd, 0x40, 0x2a
	preinit_pair sd, MC_DLL_CK, 0x140
	preinit_pair sd, MC_PAD_CK, 0x0506647f0026d2df
	preinit_pair sd, MC_PAD_CA, 0x000101010003ed79
	.irp base, a0, a1
	PTR_LI	t0, 0x0a010a010a010a01
	sd	t0, MC_PAD_VREF_DS0(\base)
	sd	t0, MC_PAD_VREF_DS4(\base)
	.endr
	.irp base, a0, a1
	PTR_LI	t0, MC_PAD_DS_ODT
	sd	t0, MC_PAD_DS_ODT0(\base)
	sd	t0, MC_PAD_DS_ODT4(\base)
	.endr
	preinit_pair sd, MC_PAD_COMP_I, 0xb42
	.irp base, a0, a1
	lbu	t0, MC_INIT(\base)
	ori	t0, t0, MC_INIT_PHY
	sb	t0, MC_INIT(\base)
	.endr
	.irp base, a0, a1
	li	t3, MC_INIT_POLLS
1:	ld	t0, MC_DLL_CONFIG(\base)
	dext	t0, t0, 40, 1
	bnez	t0, 2f
	 addiu	t3, t3, -1
	bnez	t3, 1b
	 nop
	b	.Lmc_timeout
	 nop
2:
	.endr
	.irp base, a0, a1
	li	v1, MC_PREINIT_ATTEMPTS
2:	lw	t0, MC_DLL_GROUP_CTRL(\base)
	li	t1, 0x7f7f7f
	and	t0, t0, t1
	sw	t0, MC_DLL_GROUP_CTRL(\base)
	li	t3, 0x60
1:	addiu	t3, t3, -1
	bnez	t3, 1b
	 nop
	lw	t0, MC_DLL_GROUP_CTRL(\base)
	li	t1, MC_DLL_GROUP_RESET_N
	or	t0, t0, t1
	sw	t0, MC_DLL_GROUP_CTRL(\base)
	.rept	5
	lbu	t0, MC_DLL_GROUP_CTRL(\base)
	.endr
	li	t3, 0x100000
1:	lbu	t0, MC_CKCA_CLOCK + 2(\base)
	lbu	t1, MC_DS2_CLOCK + 2(\base)
	lbu	t2, MC_DS6_CLOCK + 2(\base)
	and	t0, t0, t1
	and	t0, t0, t2
	andi	t0, t0, 1
	bnez	t0, 3f
	 addiu	t3, t3, -1
	bnez	t3, 1b
	 nop
	addiu	v1, v1, -1
	bnez	v1, 2b
	 nop
	b	.Lmc_timeout
	 nop
3:
	.endr
	.irp base, a0, a1
	.irp clock, MC_CKCA_CLOCK, MC_DS2_CLOCK, MC_DS6_CLOCK
	ld	t0, \clock(\base)
	ori	t0, t0, 0x100
	sd	t0, \clock(\base)
	.endr
	.endr
	.irp base, a0, a1
	lbu	t0, MC_INIT(\base)
	ori	t0, t0, MC_INIT_DRAM
	sb	t0, MC_INIT(\base)
	.endr
	.irp base, a0, a1
	li	t3, MC_INIT_POLLS
	li	t1, 3
1:	lbu	t0, MC_RANKS_READY(\base)
	beq	t0, t1, 2f
	 addiu	t3, t3, -1
	bnez	t3, 1b
	 nop
	b	.Lmc_timeout
	 nop
2:
	.endr
	/* PMON stores the rank status read above into the self-refresh ports. */
	sd	t0, 0x1308(a0)
	sd	t0, 0x1308(a1)
	li	t3, 0x100
1:	addiu	t3, t3, -1
	bnez	t3, 1b
	 nop
	PTR_LI	t2, 0x900000001fe00180
	ld	t0, 0(t2)
	li	t1, ~0x1080
	and	t0, t0, t1
	sd	t0, 0(t2)
	li	t3, 0x1000
1:	addiu	t3, t3, -1
	bnez	t3, 1b
	 nop
	ori	t0, t0, 0x1080
	sd	t0, 0(t2)
	jr	ra
	 move	v0, zero
END(a1901_ddr4_preinit)

/* VREF_SET in lm-a1901 start.S, before SPD detection for either channel. */
LEAF(a1901_ddr4_vref_set)
	PTR_LI	a0, 0x900000003ff00180
	PTR_LI	a1, 0x900000003ff00400
	PTR_LI	a2, 0x900000000ff00810
	PTR_LI	a3, 0x0801080108010801
	.irp channel, 0, 1
	lw	t0, 0(a0)
	li	t1, ~(0x10 << (5 * \channel))
	and	t0, t0, t1
	sw	t0, 0(a0)
	lw	t0, 0(a1)
	li	t1, 0x3fffffff
	and	t0, t0, t1
	li	t1, (1 << (30 + \channel))
	or	t0, t0, t1
	sw	t0, 0(a1)
	sd	a3, 0(a2)
	sd	a3, 8(a2)
	sd	a3, 16(a2)
	li	t1, 0x0b42
	sd	t1, 32(a2)
	lw	t0, 0(a0)
	ori	t0, t0, (0x10 << (5 * \channel))
	sw	t0, 0(a0)
	.endr
	lw	t0, 0(a1)
	li	t1, 0x3fffffff
	and	t0, t0, t1
	li	t1, 1 << 30
	or	t0, t0, t1
	sw	t0, 0(a1)
	jr	ra
	 nop
END(a1901_ddr4_vref_set)

/*
 * Configure one channel before DDR accesses are possible. a0 is the
 * channel index and a1 is the setup word. Return zero or an errno in v0.
 */
LEAF(a1901_ddr4_configure_mc)
	move	t8, ra
	move	s3, a0
	move	s2, a2
	move	a5, a1

	/* mc_init:163-188 selects MC0 first, then optionally MC1. */
	PTR_LI	t0, 0x900000001fe00400
	ld	t1, 0(t0)
	li	t2, 1
	dins	t1, t2, 30, 2
	sd	t1, 0(t0)
	beqz	s3, 1f
	 nop
	ld	t1, 0(t0)
	li	t2, 2
	dins	t1, t2, 30, 2
	sd	t1, 0(t0)
1:	sync
	PTR_LI	a6, 0x900000003ff00180
	sll	t0, s3, 2
	addu	t0, t0, s3
	li	a4, 1 << 4
	sllv	a4, a4, t0
	sll	t0, a4, 1
	lw	t1, 0(a6)
	or	t1, t1, t0
	sw	t1, 0(a6)
	sync
	lw	t1, 0(a6)
	nor	t0, a4, zero
	and	t1, t1, t0
	sw	t1, 0(a6)
	sync
	PTR_LI	a0, 0x900000000ff00000
.Lsetup_mc:
	bal	a1901_ddr4_mc_setup
	 move	a1, a5
	bnez	v0, .Lclose_cfg
	 nop
	li	a1, 1			/* The SPD profile enables rank 0. */
	bal	a1901_ddr4_mc_init
	 li	a2, MC_INIT_POLLS
	li	t0, -EAGAIN
	beq	v0, t0, .Lretry_mc
	 nop
	bnez	v0, .Lclose_cfg
	 nop
	/* mc_init.S:347,356: close then reopen the configuration space. */
	lw	t0, 0(a6)
	or	t0, t0, a4
	sw	t0, 0(a6)
	sync
	lw	t0, 0(a6)
	nor	t1, a4, zero
	and	t0, t0, t1
	sw	t0, 0(a6)
	sync
1:	ld	t0, MC_RANKS_ENABLED(a0)
	andi	t0, t0, 0xff
	ld	t1, MC_INIT(a0)
	ext	t1, t1, 8, 8
	bne	t0, t1, 1b
	 nop
	/* mc_init leveling: deassert MR0 DLL reset for CS0 through CS7. */
	move	t0, a0
	daddiu	t1, a0, 8 * 0x10
1:	lhu	t2, MC_DDR4_MR0(t0)
	andi	t2, t2, 0xfeff
	sh	t2, MC_DDR4_MR0(t0)
	daddiu	t0, t0, 0x10
	bne	t0, t1, 1b
	 nop
	bal	a1901_ddr4_train
	 li	a1, MC_INIT_POLLS
	bnez	v0, .Lclose_cfg
	 nop
	/* disable_mc_regs_default: clear bit 5 or 10 and keep config open. */
	sll	t1, a4, 1
	nor	t1, t1, zero
	lw	t0, 0(a6)
	and	t0, t0, t1
	sw	t0, 0(a6)
	sync
	/* The cold path reads both IDs even before receiver training. */
	bal	a1901_ddr4_spd_ids
	 nop
	bal	a1901_ddr4_mc_vref
	 nop
	bnez	v0, .Lclose_cfg
	 nop
	/* mc_init.S:872-895 sets MR6 in three distinct commands. */
	.irp value, 0x80, 0xa5, 0
	lhu	a2, MC_DDR4_MR6(a0)
	.if \value
	andi	a2, a2, 0xff80
	ori	a2, a2, \value
	.else
	andi	a2, a2, 0xff00
	.endif
	bal	a1901_ddr4_mrs
	 li	a1, 6
	bnez	v0, .Lclose_cfg
	 nop
	.endr
	bal	a1901_ddr4_train_wrlat
	 nop
	/* mc_init.S:1694-1711 initializes the two slot-ID pairs once. */
	PTR_LI	s4, A1901_DIMM_CACHE
	li	t0, 400
	lw	t1, 0(s4)
	beq	t1, t0, 1f
	 nop
	sw	t0, 0(s4)
	sd	zero, 8(s4)
	sd	zero, 16(s4)
	sd	zero, A1901_MC_INFO_SIZE+8(s4)
	sd	zero, A1901_MC_INFO_SIZE+16(s4)
1:
	li	t0, A1901_MC_INFO_SIZE
	mul	t0, t0, s3
	daddu	s4, s4, t0
	bal	a1901_ddr4_spd_ids
	 nop
	li	t0, 400
	sw	t0, 0(s4)
	sd	v0, 8(s4)
	sd	v1, 16(s4)
	bal	a1901_ddr4_dram_vref
	 li	s6, MC_INIT_POLLS
	bnez	v0, .Lclose_cfg
	 nop
	bal	a1901_ddr4_read_bits
	 nop
	bal	a1901_ddr4_write_bits
	 nop
	bal	a1901_ddr4_save_training
	 nop
	move	v0, zero
.Lclose_cfg:
	PTR_LI	t2, 0x900000003ff00180
	sll	t0, s3, 2
	addu	t0, t0, s3
	li	t1, 1 << 4
	sllv	t1, t1, t0
	lw	t0, 0(t2)
	or	t0, t0, t1
	sw	t0, 0(t2)
	sync
	jr	t8
	 move	ra, t8
.Lretry_mc:
	/* mc_config.S:3863-3895 resets only the rejected channel. */
	PTR_LI	t3, 0x900000001fe00180
	li	t1, 1 << 7
	beqz	s3, 1f
	 nop
	sll	t1, t1, 5
1:	ld	t0, 0(t3)
	nor	t2, t1, zero
	and	t0, t0, t2
	sd	t0, 0(t3)
	li	t2, MC_RESET_HOLD
1:	daddiu	t2, t2, -1
	bnez	t2, 1b
	 nop
	or	t0, t0, t1
	sd	t0, 0(t3)
	li	t2, MC_RESET_HOLD
1:	daddiu	t2, t2, -1
	bnez	t2, 1b
	 nop
	PTR_LA	a0, .Lreset_mc_msg
	bal	a1901_uart_puts
	 nop
	PTR_LI	a0, 0x900000000ff00000
	b	.Lsetup_mc
	 nop
END(a1901_ddr4_configure_mc)

/*
 * loongson3A4000_ddr4_config.S:417-441 selects one MC, enables its
 * default register mapping, opens configuration space and writes windows.
 * a0: channel, a1: capacity in bytes.
 */
LEAF(a1901_ddr4_map_mc)
	PTR_LI	t0, LS3A_DDR_ROUTE
	ld	t1, 0(t0)
	li	t2, 1
	sllv	t2, t2, a0
	dins	t1, t2, LS3A_DDR_CHANNEL_SHIFT, 2
	sd	t1, 0(t0)

	PTR_LI	t0, LS3A_DDR_FEATURES
	sll	t2, a0, 2
	addu	t2, t2, a0
	li	t3, LS3A_DDR_CFG_DEFAULT
	sllv	t3, t3, t2
	sync
	lw	t1, 0(t0)
	or	t1, t1, t3
	sw	t1, 0(t0)
	sync
	srl	t3, t3, 1
	nor	t3, t3, zero
	lw	t1, 0(t0)
	and	t1, t1, t3
	sw	t1, 0(t0)
	sync

	PTR_LI	a0, 0x900000000ff00000
	b	a1901_ddr4_mc_windows
	 nop
END(a1901_ddr4_map_mc)

/* loongson3A4000_ddr4_config.S:443-462, after the last window write. */
LEAF(a1901_ddr4_route)
	li	t0, 3
	bne	a2, t0, 1f
	 nop
	ld	t1, 0(a0)
	dins	t1, a2, LS3A_DDR_CHANNEL_SHIFT, 2
	sd	t1, 0(a0)
	ld	t1, 0(a0)
	PTR_LI	t0, ~LS3A_DDR_INTERLEAVE_SEL
	and	t1, t1, t0
	PTR_LI	t0, LS3A_DDR_INTERLEAVE | LS3A_DDR_INTERLEAVE_A8
	or	t1, t1, t0
	sd	t1, 0(a0)
1:
	.irp shift, 0, 5
	sync
	lw	t1, 0(a1)
	ori	t1, t1, (LS3A_DDR_CFG_DISABLE << \shift)
	sw	t1, 0(a1)
	sync
	.endr
	.irp shift, 0, 5
	sync
	lw	t1, 0(a1)
	li	t0, ~(LS3A_DDR_CFG_DEFAULT << \shift)
	and	t1, t1, t0
	sw	t1, 0(a1)
	sync
	.endr
	jr	ra
	 move	v0, zero
END(a1901_ddr4_route)

/*
 * Check normal DDR access before establishing the stack. a0 and a1
 * point to the low and high aliases of the same scratch area. a2 points
 * to an independent scratch area at the end of the high range.
 * All three addresses must be uncached. This overwrites both areas.
 */
LEAF(a1901_ddr4_memcheck)
	PTR_LI	a3, 0xa55a966969965aa5
	li	t2, 2
.Lcheck_pass:
	move	t3, zero
1:	xor	v1, a3, t3
	daddu	t0, a0, t3
	sd	v1, 0(t0)
	nor	v1, zero, v1
	daddu	t0, a2, t3
	sd	v1, 0(t0)
	daddiu	t3, t3, 8
	sltiu	t0, t3, DDR_CHECK_SIZE
	bnez	t0, 1b
	 nop
	sync
	move	t3, zero
2:	xor	v1, a3, t3
	daddu	t0, a1, t3
	ld	t1, 0(t0)
	bne	t1, v1, .Lcheck_failed
	 daddu	t0, a2, t3
	ld	t1, 0(t0)
	nor	v1, zero, v1
	bne	t1, v1, .Lcheck_failed
	 daddiu	t3, t3, 8
	sltiu	t0, t3, DDR_CHECK_SIZE
	bnez	t0, 2b
	 nop

	/* Swap the aliases and invert every data bit for a second pass. */
	move	t0, a0
	move	a0, a1
	move	a1, t0
	addiu	t2, t2, -1
	bnez	t2, .Lcheck_pass
	 nor	a3, zero, a3
	jr	ra
	 move	v0, zero
.Lcheck_failed:
	jr	ra
	 li	v0, -EIO
END(a1901_ddr4_memcheck)

/* a0 is the selected aperture, a1 is the setup word from the SPD probe. */
LEAF(a1901_ddr4_mc_setup)
	lhu	t0, MC_VERSION(a0)
	li	t1, MC_PHY_V11
	bne	t0, t1, .Lsetup_no_phy
	 nop
	lhu	t0, MC_INIT(a0)
	bnez	t0, .Lsetup_busy
	 nop
	beqz	a1, .Lsetup_invalid
	 nop

	/* mc_config stores all 744 doublewords before applying SPD overrides. */
	PTR_LA	t0, a1901_mc0_params
	PTR_LA	t1, a1901_mc1_params
	movn	t0, t1, s3
	move	t1, a0
	daddiu	t2, t0, 744 * 8
1:	ld	t3, 0(t0)
	sd	t3, 0(t1)
	daddiu	t0, t0, 8
	bne	t0, t2, 1b
	 daddiu	t1, t1, 8

	.irp off, 0x1500, 0x1508, 0x1510
	ld	t0, \off(a0)
	sd	t0, \off(a0)		/* OR with node zero. */
	.endr
	sb	zero, 0x1448(a0)	/* 2T mode disabled in lm-a1901. */
	sb	zero, 0x1284(a0)	/* Non-ECC UDIMM. */
	sb	a1, MC_COL_DIFF(a0)
	ext	t0, a1, 8, 3
	sb	t0, MC_ROW_DIFF(a0)
	li	t0, 1
	sb	t0, MC_BA_DIFF(a0)
	sb	zero, MC_BG_DIFF(a0)
	li	t0, 3
	sb	t0, MC_CID_DIFF(a0)
	ld	t0, MC_ADDR_MIRROR(a0)
	ext	t1, a1, 15, 1
	li	t2, 0xaa
	movz	t2, zero, t1
	dins	t0, t2, 0, 8
	sd	t0, MC_ADDR_MIRROR(a0)
	ld	t0, 0x1200(a0)
	li	t1, 3
	dins	t0, t1, 24, 16
	sd	t0, 0x1200(a0)
	ld	t0, 0x1280(a0)
	lbu	t1, 0x1440(a0)
	xori	t1, t1, 3
	sltu	t1, zero, t1
	dins	t0, t1, 56, 8
	sd	t0, 0x1280(a0)
	li	t0, 3
	sb	t0, MC_CS_DIFF(a0)
	li	t0, 1
	.irp byte, 0, 2, 3, 4, 5, 1
	sb	t0, MC_RANKS_ENABLED + \byte(a0)
	.endr
	sw	zero, MC_CS_MAP(a0)
	sw	t0, MC_CKE_MAP(a0)
	sw	t0, MC_ODT_WRITE_RANKS(a0)
	sb	t0, 0x703(a0)

	b	a1901_ddr4_mc_seed
	 nop
.Lsetup_no_phy:
	jr	ra
	 li	v0, -ENODEV
.Lsetup_busy:
	jr	ra
	 li	v0, -EBUSY
.Lsetup_invalid:
	jr	ra
	 li	v0, -EINVAL
END(a1901_ddr4_mc_setup)

/* Profile settings for the A1901 routing and DDR4. All clocks are gated. */
	.macro update_mr reg, mask
	lhu	t1, \reg(a0)
	li	t2, ~(\mask)
	and	t1, t1, t2
	or	t0, t0, t1
	.irp rank, 0, 1, 2, 3, 4, 5, 6, 7
	sh	t0, \reg + 16 * \rank(a0)
	.endr
	.endm

LEAF(a1901_ddr4_mc_seed)
	sb	zero, 0x1068(a0)		/* tPL */
	ext	t2, s2, DDR_TIMING_CL_SHIFT, 8
	sb	t2, MC_TRL(a0)
	/* mc_config.S set_tRL encodes CL in MR0 A[12,6:4,2]. */
	sltiu	t0, t2, 17
	bnez	t0, .Lcl_linear
	 addiu	t1, t2, -9
	sltiu	t0, t2, 25
	beqz	t0, .Lcl_linear
	 andi	t0, t2, 1
	beqz	t0, .Lcl_even
	 addiu	t1, t2, -17
	srl	t1, t1, 1
	addiu	t1, t1, 1
	andi	t1, t1, 3
	b	.Lcl_linear
	 addiu	t1, t1, 12
.Lcl_even:
	addiu	t1, t2, -18
	srl	t1, t1, 1
	addiu	t1, t1, 8
.Lcl_linear:
	andi	t0, t1, 1
	sll	t0, t0, 2
	andi	t2, t1, 14
	sll	t2, t2, 3
	or	t0, t0, t2
	andi	t1, t1, 16
	sll	t1, t1, 8
	or	t0, t0, t1
	update_mr MC_DDR4_MR0, 0x1074
	mc_seed sb, MC_TRESET, DDR4_RESET_200US
	mc_seed sb, MC_TCKE_DELAY, DDR4_CKE_500US
	dext	t0, a1, 48, 16
	sh	t0, MC_TRFC(a0)
	addiu	t0, t0, DDR4_TRFC_EXIT_CYCLES
	sh	t0, MC_TXPR(a0)
	mc_seed sb, MC_TMOD, DDR4_TMOD_CYCLES
	mc_seed sb, MC_TWL, A1901_DDR4_CWL
	li	t0, (A1901_DDR4_CWL - 9) << 3
	update_mr MC_DDR4_MR2, 0x38
	mc_seed sb, MC_TWLDQSEN, DDR4_WRITE_LEVEL_DELAY
	ext	t0, a1, 16, 8
	sb	t0, MC_TRP(a0)
	mc_seed sh, MC_TREF, DDR4_REFRESH_7800NS
	mc_seed sw, MC_TREF_RETENTION, DDR4_RETENTION_32MS
	sh	zero, 0x101a(a0)		/* tRFC_dlr, monolithic DIMM */
	lhu	t0, MC_TRFC(a0)
	addiu	t0, t0, DDR4_TRFC_EXIT_CYCLES
	sh	t0, MC_TXS(a0)
	mc_seed sb, MC_TXSRD, 3
	mc_seed sb, MC_TCKESR, 5
	mc_seed sb, MC_TXP, 5
	mc_seed sb, MC_TCPDED, 4
	lbu	t0, MC_TRL(a0)
	addiu	t0, t0, 5
	sb	t0, MC_TRDPDEN(a0)
	mc_seed sb, MC_TZQCS, 128
	mc_seed sb, MC_TZQCL, 2
	mc_seed sb, MC_TZQ_PERIOD, 98
	dext	t0, a1, 32, 8
	sb	t0, MC_TRAS(a0)
	ext	t0, s2, DDR_TIMING_TRRD_S_SHIFT, 8
	sb	t0, MC_TRRD_DLR(a0)
	sb	t0, MC_TRRD_S(a0)
	ext	t0, s2, DDR_TIMING_TRRD_L_SHIFT, 8
	sb	t0, MC_TRRD_L(a0)
	ext	t0, a1, 24, 8
	sb	t0, MC_TRCD(a0)
	ext	t0, s2, DDR_TIMING_TFAW_SHIFT, 8
	andi	t1, a1, 0xff
	beqz	t1, 1f
	 nop
	sb	t0, MC_TFAW(a0)
1:	mc_seed sb, MC_TFAW_SLR, 34
	dext	t2, a1, 40, 8
	sb	t2, MC_TWR(a0)
	addiu	t1, t2, -10
	srl	t1, t1, 1
	li	t3, 22
	xor	t3, t2, t3
	li	v1, 7
	movz	t1, v1, t3
	li	t3, 24
	xor	t3, t2, t3
	li	v1, 6
	movz	t1, v1, t3
	andi	t2, t1, 7
	sll	t2, t2, 9
	move	t0, t2
	andi	t1, t1, 8
	sll	t1, t1, 10
	or	t0, t0, t1

	update_mr MC_DDR4_MR0, 0x2e00
	dext	t0, s2, DDR_TIMING_TWR_SHIFT, 8
	addiu	t0, t0, 4
	sb	t0, MC_TWR_CRC_DM(a0)
	mc_seed sb, MC_TRTP, 6
	dext	t0, s2, DDR_TIMING_TCCD_L_SHIFT, 8
	sb	t0, MC_TCCD_L(a0)
	addiu	t0, t0, -4
	sll	t0, t0, 10
	update_mr MC_DDR4_MR6, 0x1c00
	mc_seed sb, MC_TCCD_S, 4
	dext	t0, s2, DDR_TIMING_TWTR_L_SHIFT, 8
	sb	t0, MC_TWTR_L(a0)
	dext	t1, s2, DDR_TIMING_TWTR_S_SHIFT, 8
	sb	t1, MC_TWTR_S(a0)
	addiu	t0, t0, 4
	sb	t0, MC_TWTR_L_CRC_DM(a0)
	addiu	t1, t1, 4
	sb	t1, MC_TWTR_S_CRC_DM(a0)
	lbu	t0, MC_TRL(a0)
	addiu	t0, t0, 7
	sb	t0, MC_TPHY_RDLAT(a0)
	jr	ra
	 move	v0, zero
END(a1901_ddr4_mc_seed)

/*
 * a0 is the selected controller's uncached aperture. With a1 zero, only
 * check the PHY revision. Otherwise a1 is the expected rank mask and a2 is
 * the poll limit for each phase. Call after selecting the DLL clocks and
 * programming DIMM geometry and timings, with the clocks gated. This
 * starts the controller before leveling or any DRAM access.
 */
LEAF(a1901_ddr4_mc_init)
	lhu	t0, MC_VERSION(a0)
	li	t1, MC_PHY_V11
	bne	t0, t1, .Lno_phy
	 nop
	beqz	a1, .Lmc_ready
	 nop
	lbu	t0, MC_RANKS_ENABLED(a0)
	bne	t0, a1, .Lbad_mc_config
	 lbu	t1, MC_INIT(a0)
	lbu	t0, MC_RANKS_READY(a0)
	andi	t1, t1, MC_INIT_PHY | MC_INIT_DRAM
	li	t2, MC_INIT_PHY | MC_INIT_DRAM
	bne	t0, a1, 1f
	 nop
	beq	t1, t2, .Lmc_ready
	 nop
1:	or	t1, t1, t0
	bnez	t1, .Lmc_busy
	 nop
	beqz	a2, .Lbad_mc_config
	 nop
	/* CK/CA supplies the double-rate clock for DS2 and DS6. */
	.irp group, 1, 2
	lbu	t0, MC_DLL_GROUP_CTRL + \group(a0)
	ori	t0, t0, 0x20
	sb	t0, MC_DLL_GROUP_CTRL + \group(a0)
	.endr
	.irp clock, MC_DS2_CLOCK, MC_DS6_CLOCK
	lbu	t0, \clock(a0)
	andi	t0, t0, 0xfe
	sb	t0, \clock(a0)
	.endr
	lw	t0, MC_DLL_GROUP_CTRL(a0)
	li	t1, ~0x101010
	and	t0, t0, t1
	sw	t0, MC_DLL_GROUP_CTRL(a0)
	lw	t0, MC_DLL_GROUP_CTRL(a0)
	li	t1, 0x010101
	or	t0, t0, t1
	sw	t0, MC_DLL_GROUP_CTRL(a0)
	.irp clock, MC_CKCA_CLOCK, MC_DS2_CLOCK, MC_DS6_CLOCK
	lbu	t0, \clock + 7(a0)
	ori	t0, t0, 1
	sb	t0, \clock + 7(a0)
	.endr
	lhu	t0, MC_VERSION(a0)
	lw	t0, MC_DLL_GROUP_CTRL(a0)
	li	t1, 0x404040
	or	t0, t0, t1
	sw	t0, MC_DLL_GROUP_CTRL(a0)
	.rept	5
	lb	t0, MC_DLL_GROUP_CTRL(a0)
	.endr
	ld	t0, MC_INIT(a0)
	ori	t0, t0, MC_INIT_PHY
	sd	t0, MC_INIT(a0)
	move	k0, a0
	move	k1, ra
	PTR_LA	a0, .Linit_start_msg
	bal	a1901_uart_puts
	 nop
	move	a0, k0
	move	ra, k1

	move	a3, a2
2:	ld	t0, MC_DLL_CONFIG(a0)
	dext	t0, t0, 40, 1
	bnez	t0, 3f
	 addiu	a3, a3, -1
	bnez	a3, 2b
	 nop
	b	.Lmc_timeout
	 nop
3:	lhu	t0, MC_VERSION(a0)
	lw	t0, MC_CKCA_CLOCK + 4(a0)
	li	t1, 1 << 24
	or	t0, t0, t1
	sw	t0, MC_CKCA_CLOCK + 4(a0)
	xor	t0, t0, t1
	sw	t0, MC_CKCA_CLOCK + 4(a0)
	move	a3, a2
1:	lbu	t0, MC_CKCA_CLOCK + 3(a0)
	andi	t0, t0, 1
	bnez	t0, .Ldll_lock
	 addiu	a3, a3, -1
	bnez	a3, 1b
	 nop
	b	.Lmc_timeout
	 nop
.Ldll_lock:
	move	v1, a2
.Ldll_reset:
	lhu	t0, MC_VERSION(a0)
	lw	t0, MC_DLL_GROUP_CTRL(a0)
	li	t1, 0x7f7f7f
	and	t0, t0, t1
	sw	t0, MC_DLL_GROUP_CTRL(a0)
	li	t0, 0x60
1:	addiu	t0, t0, -1
	bnez	t0, 1b
	 nop
	lw	t0, MC_DLL_GROUP_CTRL(a0)
	li	t1, MC_DLL_GROUP_RESET_N
	or	t0, t0, t1
	sw	t0, MC_DLL_GROUP_CTRL(a0)
	.rept	5
	lbu	t0, MC_DLL_GROUP_CTRL(a0)
	.endr
	li	a3, 0x100000
4:	lbu	t0, MC_CKCA_CLOCK + 2(a0)
	lbu	t1, MC_DS2_CLOCK + 2(a0)
	lbu	t2, MC_DS6_CLOCK + 2(a0)
	and	t0, t0, t1
	and	t0, t0, t2
	andi	t0, t0, MC_DLL_LOCK
	bnez	t0, 5f
	 addiu	a3, a3, -1
	bnez	a3, 4b
	 nop
	addiu	v1, v1, -1
	bnez	v1, .Ldll_reset
	 nop
	b	.Lmc_timeout
	 nop

5:	ld	a7, MC_DLL_GROUP_CTRL(a0)
	PTR_LA	a0, .Ldll_msg
	bal	a1901_uart_puts
	 nop
	bal	a1901_uart_hex32
	 dsrl	a1, a7, 32
	bal	a1901_uart_hex32
	 move	a1, a7
	move	a0, k0
	move	ra, k1
	.irp group, 0, 1, 2
	lb	t0, MC_DLL_GROUP_OUT + \group(a0)
	sltiu	t0, t0, MC_DLL_SELECT_MAX + 1
	beqz	t0, .Lmc_retry
	 nop
	.endr
	.irp clock, MC_CKCA_CLOCK, MC_DS2_CLOCK, MC_DS6_CLOCK
	ld	t0, \clock(a0)
	ori	t0, t0, 0x100
	sd	t0, \clock(a0)
	.endr
	ld	t0, MC_INIT(a0)
	ori	t0, t0, MC_INIT_DRAM
	sd	t0, MC_INIT(a0)
6:	ld	t0, MC_RANKS_ENABLED(a0)
	andi	t0, t0, 0xff
	ld	t1, MC_INIT(a0)
	ext	t1, t1, 8, 8
	beq	t0, t1, .Lmc_ready
	 addiu	a2, a2, -1
	bnez	a2, 6b
	 nop
.Lmc_timeout:
	jr	ra
	 li	v0, -ETIMEDOUT
.Lmc_retry:
	jr	ra
	 li	v0, -EAGAIN
.Lmc_ready:
	jr	ra
	 move	v0, zero
.Lno_phy:
	jr	ra
	 li	v0, -ENODEV
.Lbad_mc_config:
	jr	ra
	 li	v0, -EINVAL
.Lmc_busy:
	jr	ra
	 li	v0, -EBUSY
END(a1901_ddr4_mc_init)

/*
 * a0: selected controller's configuration aperture, or zero to validate.
 * a1: total DDR capacity after selecting single-channel or interleaved mode.
 * Return usable capacity in v0, or zero if the windows cannot describe it.
 * Program the selected controller before any normal DDR accesses.
 */
LEAF(a1901_ddr4_mc_windows)
	PTR_LI	t0, DDR_HIGH_BASE
	PTR_LI	t1, DDR_LOW_ALIAS_SIZE
	sltu	t1, t1, a1
	beqz	t1, .Linvalid
	 daddiu	t2, a1, -1
	and	t2, a1, t2
	bnez	t2, .Linvalid
	 nop
	PTR_LI	t1, DDR_MAX_SIZE
	sltu	t1, t1, a1
	bnez	t1, .Linvalid
	 move	v0, a1
	beqz	a0, .Ldone
	 nop

	/* winconf_mc_one:2555-2560, the low 256 MiB alias. */
	PTR_LI	t1, -DDR_LOW_ALIAS_SIZE
	li	t2, MC_WINDOW_ENABLE
	sd	zero, MC_WINDOW_BASE(a0)
	sd	t1, MC_WINDOW_MASK(a0)
	sd	t2, MC_WINDOW_MAP(a0)

	/* The high windows begin at 2 GiB and double in size each pass. */
	move	t1, t0			/* window size */
	move	t3, a1			/* remaining bytes */
1:	daddiu	a0, a0, 8
	sltu	a2, t3, t1
	beqz	a2, 2f
	 nop
	move	t1, t3			/* last partial window */
	ori	t2, t1, MC_WINDOW_ENABLE
2:	dsubu	a2, zero, t1
	sd	t0, MC_WINDOW_BASE(a0)
	sd	a2, MC_WINDOW_MASK(a0)
	sd	t2, MC_WINDOW_MAP(a0)
	dsubu	t3, t3, t1
	beqz	t3, .Ldone
	 daddu	t0, t0, t1
	ori	t2, t0, MC_WINDOW_ENABLE
	b	1b
	 dsll	t1, t1, 1
.Ldone:
	jr	ra
	 nop
.Linvalid:
	jr	ra
	 move	v0, zero
END(a1901_ddr4_mc_windows)

	.section .rodata
.Linit_start_msg:	.asciz "\r\ninit start"
.Ldll_msg:		.asciz "\r\n908:"
.Lreset_mc_msg:		.asciz "\r\n begin Reset MC "
