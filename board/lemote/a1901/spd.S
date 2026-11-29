/* SPDX-License-Identifier: GPL-2.0+ */

#include <asm/asm.h>
#include <asm/regdef.h>

#include "ddr4.h"

/* Loongson 3A4000 register manual, section 15.3. */
#define LS3A_I2C0		0xffffffffbfe00120
#define I2C_PRER_LO		0
#define I2C_PRER_HI		1
#define I2C_CTRL		2
#define I2C_DATA		3
#define I2C_CMD			4
#define I2C_STAT		4
#define I2C_ENABLE		0x80
#define I2C_START		0x80
#define I2C_STOP		0x40
#define I2C_READ		0x20
#define I2C_WRITE		0x10
#define I2C_NACK		0x08
#define I2C_IACK		0x01
#define I2C_RX_NACK		0x80
#define I2C_BUSY		0x40
#define I2C_ARB_LOST		0x20
#define I2C_TIP			0x02
#define I2C_TIMEOUT		0x100
/* PMON i2cinit setting for the A1901 100 MHz LPB clock. */
#define SPD_PRESCALE		0x0753
#define SPD_TYPE_OFFSET		2
#define SPD_TYPE_DDR4		0x0c
#define SPD_MODULE_TYPE		3
#define SPD_DENSITY_OFFSET	4
#define SPD_ADDRESSING		5
#define SPD_PACKAGE_OFFSET	6
#define SPD_ORG_OFFSET		12
#define SPD_BUS_OFFSET		13
#define SPD_TCK_MIN_OFFSET	18
#define SPD_CAS_LATENCIES	20
#define SPD_TAA			24
#define SPD_TRCD		25
#define SPD_TRP			26
#define SPD_TRAS_UPPER		27
#define SPD_TRAS_LOW		28
#define SPD_TRFC1_LOW		30
#define SPD_TRFC1_HIGH		31
#define SPD_TFAW_HIGH		36
#define SPD_TFAW_LOW		37
#define SPD_TRRD_S		38
#define SPD_TRRD_L		39
#define SPD_TCCD_L		40
#define SPD_TWR_HIGH		41
#define SPD_TWR_LOW		42
#define SPD_TWTR_HIGH		43
#define SPD_TWTR_S_LOW		44
#define SPD_TWTR_L_LOW		45
#define SPD_TCCD_L_FINE		117
#define SPD_TRRD_L_FINE		118
#define SPD_TRRD_S_FINE		119
#define SPD_TRP_FINE		121
#define SPD_TRCD_FINE		122
#define SPD_TAA_FINE		123
#define SPD_TCK_MIN_FINE	125
#define SPD_MTB_PS		125
#define SPD_CRC_LO		126
#define SPD_CRC_HI		127
#define SPD_UDIMM_MIRROR	131
#define SPD_CRC_POLY		0x1021

	.set noreorder

	.macro capture_spd index, reg, shift
	xori	t2, a3, \index
	bnez	t2, 90f
	 nop
	dins	\reg, t3, \shift, 8
90:
	.endm

/* a0: 7-bit address. Return capacity in v0 and settings in v1 and a2. */
LEAF(a1901_ddr4_spd_probe)
	move	a2, ra
	move	v1, zero
	PTR_LI	t0, LS3A_I2C0
	/* PROBE_CHANNEL_DIMM initializes I2C0 before its first transaction. */
	lbu	t1, I2C_CTRL(t0)
	andi	t1, t1, 0x7f
	sb	t1, I2C_CTRL(t0)
	li	t1, SPD_PRESCALE & 0xff
	sb	t1, I2C_PRER_LO(t0)
	li	t1, SPD_PRESCALE >> 8
	sb	t1, I2C_PRER_HI(t0)
	lbu	t1, I2C_CTRL(t0)
	ori	t1, t1, I2C_ENABLE
	sb	t1, I2C_CTRL(t0)
	sll	a0, a0, 1
	sb	a0, I2C_DATA(t0)
	bal	.Lcommand
	 li	a1, I2C_START | I2C_WRITE | I2C_IACK
	andi	t2, t1, I2C_RX_NACK | I2C_ARB_LOST | I2C_TIMEOUT
	bnez	t2, .Labort
	 nop

	/* Set the SPD read pointer, then start a read from the same address. */
	sb	zero, I2C_DATA(t0)
	bal	.Lcommand
	 li	a1, I2C_WRITE | I2C_IACK
	andi	t2, t1, I2C_RX_NACK | I2C_ARB_LOST | I2C_TIMEOUT
	bnez	t2, .Labort
	 ori	a0, a0, 1
	sb	a0, I2C_DATA(t0)
	bal	.Lcommand
	 li	a1, I2C_START | I2C_WRITE | I2C_IACK
	andi	t2, t1, I2C_RX_NACK | I2C_ARB_LOST | I2C_TIMEOUT
	bnez	t2, .Labort
	 nop

	move	a3, zero		/* SPD byte index */
	move	a4, zero		/* CRC state */
	move	a6, zero
	move	a7, zero
	move	k0, zero
	move	k1, zero
.Lread:
	li	a1, I2C_READ | I2C_IACK
	li	t2, SPD_UDIMM_MIRROR
	bne	a3, t2, 1f
	 nop
	ori	a1, a1, I2C_STOP | I2C_NACK
1:	bal	.Lcommand
	 nop
	andi	t2, t1, I2C_ARB_LOST | I2C_TIMEOUT
	bnez	t2, .Labort
	 nop
	lbu	t3, I2C_DATA(t0)
	capture_spd SPD_TYPE_OFFSET, a7, 0
	capture_spd SPD_TRAS_UPPER, a7, 8
	capture_spd SPD_TRCD_FINE, a7, 16
	capture_spd SPD_TRP_FINE, a7, 24
	capture_spd SPD_TAA_FINE, a7, 32
	capture_spd SPD_TAA, a7, 40
	capture_spd SPD_CAS_LATENCIES, k0, 0
	capture_spd SPD_CAS_LATENCIES + 1, k0, 8
	capture_spd SPD_CAS_LATENCIES + 2, k0, 16
	capture_spd SPD_CAS_LATENCIES + 3, k0, 24
	capture_spd SPD_TWR_HIGH, k1, 8
	capture_spd SPD_TWR_LOW, k1, 0
	capture_spd SPD_TWTR_HIGH, k1, 16
	capture_spd SPD_TWTR_S_LOW, k1, 24
	capture_spd SPD_TWTR_L_LOW, k1, 32
	capture_spd SPD_TFAW_HIGH, a6, 0
	capture_spd SPD_TFAW_LOW, a6, 8
	capture_spd SPD_TRRD_S, a6, 16
	capture_spd SPD_TRRD_L, a6, 24
	capture_spd SPD_TCCD_L, a6, 32
	capture_spd SPD_TCCD_L_FINE, a6, 40
	capture_spd SPD_TRRD_L_FINE, a6, 48
	capture_spd SPD_TRRD_S_FINE, a6, 56
	capture_spd SPD_DENSITY_OFFSET, v1, 0
	capture_spd SPD_PACKAGE_OFFSET, v1, 8
	capture_spd SPD_ORG_OFFSET, v1, 16
	capture_spd SPD_BUS_OFFSET, v1, 24
	capture_spd SPD_MODULE_TYPE, v1, 32
	capture_spd SPD_ADDRESSING, v1, 40
	capture_spd SPD_TRFC1_LOW, v1, 48
	capture_spd SPD_TRFC1_HIGH, v1, 56
	capture_spd SPD_TCK_MIN_OFFSET, v0, 8
	capture_spd SPD_TCK_MIN_FINE, v0, 24
	capture_spd SPD_TRCD, v0, 40
	capture_spd SPD_TRP, v0, 48
	capture_spd SPD_TRAS_LOW, v0, 56
	xori	t2, a3, SPD_UDIMM_MIRROR
	beqz	t2, .Lmirror
	 nop
	sltiu	t2, a3, SPD_CRC_HI + 1
	beqz	t2, .Lnext
	 nop
	xori	t2, a3, SPD_CRC_HI
	beqz	t2, .Lcheck_crc
	 xori	t2, a3, SPD_CRC_LO
	beqz	t2, .Lnext
	 movz	a5, t3, t2

	sll	t3, t3, 8
	xor	a4, a4, t3
	li	a5, 8
2:	andi	t2, a4, 0x8000
	sll	a4, a4, 1
	beqz	t2, 3f
	 addiu	a5, a5, -1
	xori	a4, a4, SPD_CRC_POLY
3:	bnez	a5, 2b
	 nop
.Lnext:
	b	.Lread
	 addiu	a3, a3, 1

.Lcheck_crc:
	sll	t3, t3, 8
	or	t3, t3, a5
	andi	a4, a4, 0xffff
	b	.Lnext
	 xor	a4, a4, t3
.Lmirror:
	dins	a7, t3, 48, 1
	andi	t2, a7, 0xff
	xori	t2, t2, SPD_TYPE_DDR4
	or	a4, a4, t2
	move	a3, v0
	b	.Lstop_wait
	 sltiu	v0, a4, 1

.Labort:
	andi	t2, t1, I2C_ARB_LOST
	bnez	t2, .Lreturn
	 move	v0, zero
	bal	.Lcommand
	 li	a1, I2C_STOP | I2C_IACK
.Lstop_wait:
	bal	.Lwait_clear
	 li	a1, I2C_BUSY | I2C_TIP
	andi	t2, t1, I2C_TIMEOUT
	movn	v0, zero, t2
.Lreturn:
	beqz	v0, .Lfailed
	 move	t8, v1
	bal	a1901_ddr4_spd_capacity
	 move	a0, v1
	beqz	v0, .Lfailed
	 nop
	bal	a1901_ddr4_spd_clock_ok
	 move	a0, a3
	beqz	v1, .Lfailed
	 move	a1, a3
	move	a0, t8
	move	a3, a7
	b	a1901_ddr4_spd_setup_word
	 move	ra, a2
.Lfailed:
	jr	a2
	 move	v1, zero

.Lcommand:
	sb	a1, I2C_CMD(t0)
	sync
	li	a1, I2C_TIP
.Lwait_clear:
	li	t2, 0x200000
4:	lbu	t1, I2C_STAT(t0)
	and	t3, t1, a1
	beqz	t3, 5f
	 addiu	t2, t2, -1
	bnez	t2, 4b
	 nop
	li	t1, I2C_TIMEOUT
5:	jr	ra
	 nop
END(a1901_ddr4_spd_probe)


/* Both slots, in SPD_REGS_INFO order. The unwired slot has selector 0xf. */
LEAF(a1901_ddr4_spd_ids)
	move	k1, ra
	PTR_LI	t0, LS3A_I2C0
	sll	a3, s3, 2
	ori	a3, a3, 0xa0
	bal	.Lslot_id
	 nop
	move	a6, v0
	bal	.Lslot_id
	 li	a3, 0xbe
	move	v1, v0
	jr	k1
	 move	v0, a6

.Lslot_id:
	move	a5, ra
	move	a4, zero
	.irp off, 0x48, 0x47, 0x46, 0x45, 0x44, 0x43, 0x41, 0x40
	bal	.Lpage1_read
	 li	t1, \off
	dsll	a4, a4, 8
	or	a4, a4, v0
	.endr
	jr	a5
	 move	v0, a4

	.macro issue cmd, mask
	li	t2, \cmd
	sb	t2, I2C_CMD(t0)
1:
	lbu	t2, I2C_STAT(t0)
	andi	t2, t2, \mask
	bnez	t2, 1b
	 nop
	.endm

/* i2c_ls.S:152-286 selects and restores the EEPROM page for each byte. */
.Lpage1_read:
	li	t2, 0x6e
	sb	t2, I2C_DATA(t0)
	issue (I2C_START | I2C_WRITE), I2C_TIP
	issue I2C_STOP, I2C_BUSY
	sb	a3, I2C_DATA(t0)
	issue (I2C_START | I2C_WRITE), I2C_TIP
	sb	t1, I2C_DATA(t0)
	issue I2C_WRITE, I2C_TIP
	ori	t2, a3, 1
	sb	t2, I2C_DATA(t0)
	issue (I2C_START | I2C_WRITE), I2C_TIP
	issue (I2C_READ | I2C_NACK), I2C_TIP
	lbu	v0, I2C_DATA(t0)
	issue I2C_STOP, I2C_BUSY
	li	t2, 0x6c
	sb	t2, I2C_DATA(t0)
	issue (I2C_START | I2C_WRITE), I2C_TIP
	issue I2C_STOP, I2C_BUSY
	jr	ra
	 nop
END(a1901_ddr4_spd_ids)

/* Decode packed DDR4 SPD bytes 4, 6, 12 and 13, from least to most significant. */
LEAF(a1901_ddr4_spd_capacity)
	/* Stacked packages and asymmetric ranks need separate geometry. */
	li	t0, (1 << 15) | (1 << 22)
	and	t0, a0, t0
	bnez	t0, 1f
	 move	v0, zero

	andi	t0, a0, 0xf		/* SDRAM density code */
	sltiu	t1, t0, 8
	beqz	t1, 1f
	 ext	t2, a0, 16, 3		/* SDRAM device width code */
	sltiu	t1, t2, 3		/* x4, x8 and x16 devices */
	beqz	t1, 1f
	 ext	t3, a0, 24, 3		/* primary bus width code */
	sltiu	t1, t3, 4
	beqz	t1, 1f
	 addiu	t0, t0, 26
	addiu	t1, t3, 1
	sltu	t1, t1, t2		/* A device cannot be wider than the bus. */
	bnez	t1, 1f
	 nop

	/* (256 Mbit / 8) << density, times bus width / device width. */
	addu	t0, t0, t3
	subu	t0, t0, t2
	ext	t1, a0, 19, 3		/* package ranks minus one */
	addiu	t1, t1, 1
	dsllv	v0, t1, t0
1:	jr	ra
	 nop
END(a1901_ddr4_spd_capacity)

/* tCKAVGmin uses SPD bytes 18 and 125. */
LEAF(a1901_ddr4_spd_clock_ok)
	ext	t0, a0, 8, 8
	ext	t1, a0, 24, 8
	seb	t1, t1
	li	t2, SPD_MTB_PS
	mul	t0, t0, t2
	addu	t0, t0, t1
	jr	ra
	 sltiu	v1, t0, A1901_DDR4_TCK_PS + 1
END(a1901_ddr4_spd_clock_ok)

/*
 * a0: geometry and tRFC1, a1: clock bytes and coarse timings, a3: fine
 * timings and CAS limits, a6: tFAW, tRRD and tCCD as packed by the probe.
 * v0 is the decoded capacity.
 * Return col_diff, row_diff, tRP, tRCD, tRAS, nWR and tRFC (16 bits) in v1
 * Return the secondary timing fields in a2.
 */
LEAF(a1901_ddr4_spd_setup_word)
	/* Single-rank 64-bit x8 UDIMMs with four groups of four banks. */
	PTR_LI	t0, 0xfffffffff0
	and	t0, a0, t0
	PTR_LI	t1, 0x0203010080
	bne	t0, t1, .Lsetup_return
	 move	v1, zero

	dext	t0, a0, 40, 3
	dext	t1, a0, 43, 3
	sltiu	t2, t0, 4
	sltiu	t3, t1, 7
	and	t2, t2, t3
	beqz	t2, .Lsetup_return
	 addu	t2, t0, t1
	addiu	t2, t2, 12 + 9 + 2 + 2 + 3
	li	t3, 1
	dsllv	t3, t3, t2
	bne	t3, v0, .Lsetup_return
	 li	t2, 3
	subu	a4, t2, t0		/* 12 address bits minus SPD columns */
	li	t2, 6
	subu	t1, t2, t1		/* 18 address bits minus SPD rows */
	dext	t2, a3, 48, 1
	ins	a4, t1, 8, 8
	dins	a4, t2, 15, 1

	move	t9, ra
	move	a2, zero
	dext	t0, a3, 40, 8
	dext	t1, a3, 32, 8
	bal	.Lspd_cycles
	 seb	t1, t1
	/* mc_config.S set_tRL: bit 31 selects the base of the CAS map. */
	li	t2, 7
	ext	t1, k0, 31, 1
	sll	t1, t1, 4
	addu	t2, t2, t1
	beq	t0, t2, .Lcas_base
	 nop
	dsubu	t0, t0, t2
	dsrlv	t1, k0, t0
1:	andi	t3, t1, 1
	bnez	t3, 2f
	 nop
	beqz	t1, .Lsetup_end		/* Empty tail cannot terminate PMON's loop. */
	 dsrl	t1, t1, 1
	b	1b
	 daddiu	t0, t0, 1
2:	b	.Lcas_ready
	 daddu	t0, t0, t2
.Lcas_base:
	/* The equal-base branch jumps straight to label 5 in set_tRL. */
	dext	t1, a3, 39, 1
	addu	t0, t0, t1
	addu	t0, t0, t2
.Lcas_ready:
	dins	a2, t0, DDR_TIMING_CL_SHIFT, 8

	/* Page size = 2^(11 + device width code - col_diff) bytes. */
	andi	t3, a4, 0xff
	li	t2, 12			/* x8 device width code is one */
	subu	a5, t2, t3
	ext	t0, a6, 0, 4
	sll	t0, t0, 8
	ext	t1, a6, 8, 8
	or	t0, t0, t1
	bal	.Lspd_cycles
	 move	t1, zero
	li	t2, 16
	li	t1, 9
	beq	a5, t1, 1f
	 nop
	li	t2, 20
	li	t1, 10
	beq	a5, t1, 1f
	 nop
	li	t2, 28
	li	t1, 11
	bne	a5, t1, .Lpage_other
	 nop
1:	sltu	t1, t0, t2
	movn	t0, t2, t1
	b	.Lfaw
	 nop
.Lpage_other:
	/* PMON's page-size diagnostic skips the store to 0x1048. */
	li	t0, 0
.Lfaw:
	dins	a2, t0, DDR_TIMING_TFAW_SHIFT, 8

	ext	t0, a6, 16, 8
	dext	t1, a6, 56, 8
	bal	.Lspd_cycles
	 seb	t1, t1
	li	t2, 4
	li	t1, 11
	bne	a5, t1, 1f
	 nop
	li	t2, 5
1:	sltu	t1, t0, t2
	movn	t0, t2, t1
	dins	a2, t0, DDR_TIMING_TRRD_S_SHIFT, 8

	ext	t0, a6, 24, 8
	dext	t1, a6, 48, 8
	bal	.Lspd_cycles
	 seb	t1, t1
	li	t2, 5
	li	t1, 11
	bne	a5, t1, 1f
	 nop
	li	t2, 6
1:	sltiu	t1, a5, 12
	li	t3, 4
	movz	t2, t3, t1
	sltu	t1, t0, t2
	movn	t0, t2, t1
	dins	a2, t0, DDR_TIMING_TRRD_L_SHIFT, 8

	dext	t0, a6, 32, 8
	dext	t1, a6, 40, 8
	/* set_tCCD_L uses zero for positive FTB and sign extends negative FTB. */
	seb	t1, t1
	sra	t2, t1, 31
	bal	.Lspd_cycles
	 and	t1, t1, t2
	li	t2, 5
	sltu	t1, t0, t2
	movn	t0, t2, t1
	dins	a2, t0, DDR_TIMING_TCCD_L_SHIFT, 8

	ext	t0, k1, 0, 12
	bal	.Lspd_cycles
	 move	t1, zero
	li	t2, 12			/* 15 ns */
	sltu	t1, t0, t2
	movn	t0, t2, t1
	dins	a2, t0, DDR_TIMING_TWR_SHIFT, 8
	daddiu	t0, t0, 1
	li	t1, -2
	and	t0, t0, t1
	li	t2, 26
	sltu	t1, t2, t0
	movn	t0, t2, t1
	dins	a4, t0, 40, 8
	ext	t0, k1, 16, 4
	sll	t0, t0, 8
	ext	t1, k1, 24, 8
	or	t0, t0, t1
	bal	.Lspd_cycles
	 move	t1, zero
	li	t2, 2
	sltu	t1, t0, t2
	movn	t0, t2, t1
	dins	a2, t0, DDR_TIMING_TWTR_S_SHIFT, 8
	ext	t0, k1, 20, 4
	sll	t0, t0, 8
	dext	t1, k1, 32, 8
	or	t0, t0, t1
	bal	.Lspd_cycles
	 move	t1, zero
	li	t2, 6
	sltu	t1, t0, t2
	movn	t0, t2, t1
	dins	a2, t0, DDR_TIMING_TWTR_L_SHIFT, 8

	dext	t0, a1, 48, 8
	ext	t1, a3, 24, 8
	bal	.Lspd_cycles
	 seb	t1, t1
	dins	a4, t0, 16, 8
	dext	t0, a1, 40, 8
	ext	t1, a3, 16, 8
	bal	.Lspd_cycles
	 seb	t1, t1
	dins	a4, t0, 24, 8
	ext	t0, a3, 12, 4
	dsll	t0, t0, 8
	dext	t2, a1, 56, 8
	or	t0, t0, t2
	bal	.Lspd_cycles
	 move	t1, zero
	dins	a4, t0, 32, 8
	dext	t0, a0, 48, 16
	bal	.Lspd_cycles
	 move	t1, zero
	/* Protocol floor for monolithic SDRAM, selected by geometry. */
	andi	t1, a0, 0xf
	li	t2, 128
	li	t3, 3
	beq	t1, t3, 1f
	 nop
	li	t2, 208
	li	t3, 4
	beq	t1, t3, 1f
	 nop
	li	t2, 280
	li	t3, 5
	beq	t1, t3, 1f
	 nop
	li	t2, 440
1:	sltu	t1, t0, t2
	movn	t0, t2, t1
	dins	a4, t0, 48, 16
	move	v1, a4
.Lsetup_end:
	move	ra, t9
.Lsetup_return:
	jr	ra
	 nop

/* mc_config.S int_rounding with the lm-a1901 application clock. */
.Lspd_cycles:
	li	t2, SPD_MTB_PS
	dmul	t0, t0, t2
	daddu	t0, t0, t1
	li	t2, 1000
	dmul	t0, t0, t2
	li	t3, A1901_DDR4_TCK_PS
	ddivu	zero, t0, t3
	mflo	t0
	daddiu	t0, t0, 974
	ddivu	zero, t0, t2
	jr	ra
	 mflo	t0
END(a1901_ddr4_spd_setup_word)
