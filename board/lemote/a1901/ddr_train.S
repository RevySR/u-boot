/* SPDX-License-Identifier: GPL-2.0+ */

#include <asm/asm.h>
#include <asm/regdef.h>
#include <linux/errno.h>

#include "ddr4.h"

/* 3A4000 register manual, sections 13.5.3 and 13.5.5. */
#define MC_SLICE_BASE		0x0100
#define MC_SLICE_STRIDE		0x80
#define MC_DATA_SLICES		8	/* 64-bit bus without ECC */
#define SLICE_WRDQ		0x00
#define SLICE_WRDQS		0x01
#define SLICE_1XDLY		0x03
#define SLICE_GATE		0x0a
#define SLICE_2XDLY		0x1a
#define DLL_TAP_MASK		0x7f
#define DLL_TAPS		(DLL_TAP_MASK + 1)
#define DLL_WRITE_BIAS		0x40
#define DLL_GATE_BIAS		0x40
#define LEVEL_STABLE_TAPS	32
#define WRITE_PHASE_LIMIT	(4 * DLL_TAPS)
#define READ_LATENCY_START	3
#define READ_LATENCY_LIMIT	256
#define LEVEL_SETTLE		20000
#define DLL_SETTLE		0x1000
#define MC_READ_LATENCY		0x1062
#define MC_CA_2T		0x1448

#define MC_LEVEL_MODE		0x0700
#define MC_LEVEL_REQUEST	0x0701
#define MC_LEVEL_READY		0x0708
#define MC_RDDATA_STORE		0x3319
#define MC_RDDATA_FOUND		0x3330
#define MC_LEVEL_RESPONSE	0x0710
#define LEVEL_WRITE		1
#define LEVEL_GATE		2

#define MC_COMMAND_MODE		0x1120
#define MC_COMMAND_ACTIVE	0x1122
#define MC_COMMAND_REQ		0x1121
#define MC_COMMAND_OP		0x1123
#define MC_COMMAND_CS		0x1128
#define MC_COMMAND_C		0x1129
#define MC_COMMAND_BG		0x112a
#define MC_COMMAND_BA		0x112b
#define MC_COMMAND_ADDRESS	0x112c
#define MC_COMMAND_CKE		0x112f
#define MC_COMMAND_MRS		8
#define MC_MRS_SETTLE		0x30000
#define MR1_WRITE_LEVEL		(1 << 7)
#define MR3_MPR			(1 << 2)
#define MR4_READ_PREAMBLE	(1 << 10)

	.set noreorder

	/* Replace the byte of a packed lane value without touching its peers. */
	.macro update_lane_byte reg, value
	li	t0, 0xff
	dsllv	t0, t0, t2
	nor	t0, t0, zero
	and	\reg, \reg, t0
	dsllv	t0, \value, t2
	or	\reg, \reg, t0
	.endm

/*
 * Train the eight data slices of the initialized single rank at a0.
 * a1 is the handshake poll budget. This runs before DRAM and clobbers
 * s4-s7 and k0/k1 in addition to a0-a3 and t0-t3.
 */
LEAF(a1901_ddr4_train)
	move	s4, ra
	move	s6, a1

	lhu	a2, MC_DDR4_MR1(a0)
	ori	a2, a2, MR1_WRITE_LEVEL
	bal	a1901_ddr4_mrs
	 li	a1, 1
	bnez	v0, .Lwrite_exit
	 nop

	sb	zero, MC_LEVEL_MODE(a0)
	bal	.Lsettle
	 li	t0, LEVEL_SETTLE
	li	t0, LEVEL_WRITE
	sb	t0, MC_LEVEL_MODE(a0)
	bal	.Lwait_ready
	 nop
	bnez	v0, .Lreturn
	 nop
	bal	.Lwrite_phase
	 move	a1, zero
	bnez	v0, .Lwrite_exit
	 nop
	bal	.Lwrite_offset
	 li	a1, 1 - LEVEL_STABLE_TAPS
	bal	.Lsettle
	 li	t0, DLL_SETTLE
	bal	.Lwrite_phase
	 li	a1, 1
	bnez	v0, .Lwrite_exit
	 nop
	bal	.Lwrite_offset
	 li	a1, 1 - LEVEL_STABLE_TAPS
	bal	.Lsettle
	 li	t0, DLL_SETTLE
	bal	.Lwrite_offset
	 li	a1, -DLL_WRITE_BIAS
.Lwrite_exit:
	move	s5, v0
	sb	zero, MC_LEVEL_MODE(a0)
	lhu	a2, MC_DDR4_MR1(a0)
	andi	a2, a2, 0xff7f
	bal	a1901_ddr4_mrs
	 li	a1, 1
	movz	s5, v0, s5
	bal	.Lsettle
	 li	t0, LEVEL_SETTLE
	lhu	a2, MC_DDR4_MR1(a0)
	andi	a2, a2, 0xefff
	bal	a1901_ddr4_mrs
	 li	a1, 1
	movn	v0, s5, s5
	bnez	v0, .Lreturn
	 nop
	lbu	t0, MC_CA_2T(a0)
	sltu	t0, zero, t0
	addiu	t0, t0, READ_LATENCY_START
	sb	t0, MC_READ_LATENCY(a0)
	sd	zero, MC_RDDATA_STORE(a0)
	sb	zero, MC_RDDATA_STORE + 8(a0)
	sh	zero, MC_RDDATA_FOUND(a0)
	lhu	a2, MC_DDR4_MR3(a0)
	andi	a2, a2, 0xfffc	/* MPR page 0 */
	ori	a2, a2, MR3_MPR
	bal	a1901_ddr4_mrs
	 li	a1, 3
	bnez	v0, .Lgate_exit
	 nop
	lhu	a2, MC_DDR4_MR4(a0)
	ori	a2, a2, MR4_READ_PREAMBLE
	bal	a1901_ddr4_mrs
	 li	a1, 4
	bnez	v0, .Lgate_exit
	 nop

	sb	zero, MC_LEVEL_MODE(a0)
	bal	.Lsettle
	 li	t0, LEVEL_SETTLE
	bal	.Lread_gate
	 nop
.Lgate_exit:
	move	s5, v0
	sb	zero, MC_LEVEL_MODE(a0)
	sb	zero, MC_LEVEL_REQUEST(a0)
	bal	.Lsettle
	 li	t0, LEVEL_SETTLE
	lhu	a2, MC_DDR4_MR4(a0)
	andi	a2, a2, 0xfbff
	bal	a1901_ddr4_mrs
	 li	a1, 4
	movz	s5, v0, s5
	lhu	a2, MC_DDR4_MR3(a0)
	andi	a2, a2, 0xfffb
	bal	a1901_ddr4_mrs
	 li	a1, 3
	movn	v0, s5, s5
.Lreturn:
	sync
	jr	s4
	 move	ra, s4
/*
 * PMON's A1901 ddr4_leveling first finds 32 low samples across all
 * slices, then restarts each slice at the beginning of that run and
 * finds 32 high samples. One request samples all slices together.
 */
.Lwrite_phase:
	move	s7, ra
	move	a2, zero		/* One sample count per slice */
	li	a3, WRITE_PHASE_LIMIT
.Lwrite_sample:
	bal	.Lsample
	 nop
	bnez	v0, .Lscan_done
	 nop
	move	s5, zero		/* At least one tap still moving */
	move	t2, zero
	daddiu	t3, a0, MC_SLICE_BASE
.Lwrite_slice:
	ld	v1, MC_LEVEL_RESPONSE(a0)
	dsrlv	t0, v1, t2
	andi	t0, t0, 1
	xor	t0, t0, a1
	dsrlv	t1, a2, t2
	andi	t1, t1, 0xff
	addiu	t1, t1, 1
	movn	t1, zero, t0
	li	t0, LEVEL_STABLE_TAPS
	bne	t1, t0, .Lwrite_advance
	 nop
	b	.Lwrite_count
	 addiu	t1, t1, -1
.Lwrite_advance:
	li	s5, 1
	ld	t0, SLICE_WRDQ(t3)
	andi	t0, t0, DLL_TAP_MASK
	bnez	t0, 1f
	 nop
	li	k0, DLL_SETTLE
2:	addiu	k0, k0, -1
	bnez	k0, 2b
	 nop
1:	addiu	t0, t0, 1
	andi	t0, t0, DLL_TAP_MASK
	sb	t0, SLICE_WRDQ(t3)
	sb	t0, SLICE_1XDLY(t3)
.Lwrite_count:
	update_lane_byte a2, t1
	addiu	t2, t2, 8
	sltiu	t0, t2, MC_DATA_SLICES * 8
	bnez	t0, .Lwrite_slice
	 daddiu	t3, t3, MC_SLICE_STRIDE
	beqz	s5, .Lscan_done
	 move	v0, zero
	addiu	a3, a3, -1
	bnez	a3, .Lwrite_sample
	 nop
	b	.Lscan_done
	 li	v0, -ERANGE

.Lwrite_offset:
	daddiu	t3, a0, MC_SLICE_BASE
	daddiu	t1, t3, MC_DATA_SLICES * MC_SLICE_STRIDE
1:	lbu	t2, SLICE_WRDQ(t3)
	addu	t2, t2, a1
	andi	t2, t2, DLL_TAP_MASK
	sb	t2, SLICE_WRDQ(t3)
	sb	t2, SLICE_1XDLY(t3)
	daddiu	t3, t3, MC_SLICE_STRIDE
	bne	t3, t1, 1b
	 nop
	jr	ra
	 nop

/*
 * Follow PMON's DDR4 gate search. Keep the first 32-high run for each
 * slice, increase tRDDATA when an unfinished slice wraps, then derive
 * the shared latency and the slice's two read-cycle fields.
 */
.Lread_gate:
	move	s7, ra
	li	t0, LEVEL_GATE
	sb	t0, MC_LEVEL_MODE(a0)
	bal	.Lwait_ready
	 nop
	bnez	v0, .Lscan_done
	 nop
	daddiu	t3, a0, MC_SLICE_BASE
	daddiu	t2, t3, (MC_DATA_SLICES + 1) * MC_SLICE_STRIDE
1:	sb	zero, SLICE_GATE(t3)
	lbu	t0, SLICE_2XDLY(t3)
	andi	t0, t0, 0xc3
	sb	t0, SLICE_2XDLY(t3)
	daddiu	t3, t3, MC_SLICE_STRIDE
	bne	t3, t2, 1b
	 nop
	move	a2, zero		/* Consecutive high samples per slice */

.Lread_sample:
	bal	.Lsample
	 nop
	bnez	v0, .Lscan_done
	 nop
	move	a3, zero		/* At least one tap wrapped */
	move	t2, zero
	daddiu	t3, a0, MC_SLICE_BASE
.Lread_slice:
	lhu	t0, MC_RDDATA_FOUND(a0)
	srl	t1, t2, 3
	srlv	t0, t0, t1
	andi	t0, t0, 1
	bnez	t0, .Lread_next_lane
	 nop
	ld	t0, MC_LEVEL_RESPONSE(a0)
	dsrlv	t0, t0, t2
	andi	t0, t0, 1
	dsrlv	t1, a2, t2
	andi	t1, t1, 0xff
	addiu	t1, t1, 1
	movz	t1, zero, t0
	update_lane_byte a2, t1
	li	t0, LEVEL_STABLE_TAPS
	bne	t1, t0, .Lread_advance
	 nop
	lbu	t0, MC_READ_LATENCY(a0)
	srl	t1, t2, 3
	daddu	k1, a0, t1
	sb	t0, MC_RDDATA_STORE(k1)
	li	t0, 1
	sllv	t0, t0, t1
	lhu	t1, MC_RDDATA_FOUND(a0)
	or	t0, t0, t1
	b	.Lread_next_lane
	 sh	t0, MC_RDDATA_FOUND(a0)
.Lread_advance:
	ld	t1, 8(t3)
	dext	t0, t1, 16, 7
	addiu	t0, t0, 1
	andi	t0, t0, DLL_TAP_MASK
	dins	t1, t0, 16, 8
	bnez	t0, .Lread_next_lane
	 sd	t1, 8(t3)
	li	a3, 1
	bal	.Lsettle
	 li	t0, DLL_SETTLE
	li	a1, DLL_TAPS
.Lread_resync:
	bal	.Lsample
	 nop
	bnez	v0, .Lscan_done
	 addiu	a1, a1, -1
	bnez	a1, .Lread_resync
	 nop
.Lread_next_lane:
	addiu	t2, t2, 8
	sltiu	t0, t2, MC_DATA_SLICES * 8
	bnez	t0, .Lread_slice
	 daddiu	t3, t3, MC_SLICE_STRIDE
	lhu	t0, MC_RDDATA_FOUND(a0)
	xori	t0, t0, 0xff
	beqz	t0, .Lread_normalize
	 nop
	beqz	a3, .Lread_sample
	 nop
	lbu	t0, MC_READ_LATENCY(a0)
	addiu	t0, t0, 1
	sltiu	t1, t0, READ_LATENCY_LIMIT
	bnez	t1, .Lread_sample
	 sb	t0, MC_READ_LATENCY(a0)
	b	.Lscan_done
	 li	v0, -ERANGE

.Lread_normalize:
	lbu	a1, MC_RDDATA_STORE(a0)
	sb	a1, MC_READ_LATENCY(a0)
	move	t2, a0
	daddiu	t3, a0, MC_SLICE_BASE
	daddiu	k1, a0, MC_DATA_SLICES
1:	ld	t1, 8(t3)
	dext	t0, t1, 16, 8
	addiu	t0, t0, -DLL_GATE_BIAS
	andi	t0, t0, DLL_TAP_MASK
	dins	t1, t0, 16, 8
	sd	t1, 8(t3)
	lbu	t1, MC_RDDATA_STORE(t2)
	andi	t0, t0, 0x40
	beqz	t0, 2f
	 nop
	addiu	t1, t1, -1
	sb	t1, MC_RDDATA_STORE(t2)
2:	sltu	t0, t1, a1
	beqz	t0, 3f
	 nop
	move	a1, t1
	sb	a1, MC_READ_LATENCY(a0)
3:	daddiu	t2, t2, 1
	bne	t2, k1, 1b
	 daddiu	t3, t3, MC_SLICE_STRIDE

	daddiu	t3, a0, MC_SLICE_BASE
	move	t2, a0
2:	lbu	t1, MC_RDDATA_STORE(t2)
	subu	t1, t1, a1
	sll	t0, t1, 2
	or	t1, t1, t0
	sll	t1, t1, 2
	lbu	t0, SLICE_2XDLY(t3)
	andi	t0, t0, 0xc3
	or	t1, t1, t0
	sb	t1, SLICE_2XDLY(t3)
	daddiu	t2, t2, 1
	bne	t2, k1, 2b
	 daddiu	t3, t3, MC_SLICE_STRIDE
	move	v0, zero
.Lscan_done:
	jr	s7
	 nop

.Lsettle:
	addiu	t0, t0, -1
	bnez	t0, .Lsettle
	 nop
	jr	ra
	 nop

.Lwait_ready:
	move	t1, s6
1:	ld	t0, MC_LEVEL_READY(a0)
	andi	t0, t0, 0xff
	bnez	t0, 2f
	 addiu	t1, t1, -1
	bnez	t1, 1b
	 nop
	jr	ra
	 li	v0, -ETIMEDOUT
2:	jr	ra
	 move	v0, zero

.Lsample:
	ld	t1, MC_LEVEL_MODE(a0)
	li	t0, 1
	dins	t1, t0, 8, 8
	sd	t1, MC_LEVEL_MODE(a0)
	move	t1, s6
1:	ld	t0, MC_LEVEL_READY(a0)
	andi	t0, t0, 0x0100
	bnez	t0, 2f
	 addiu	t1, t1, -1
	bnez	t1, 1b
	 nop
	jr	ra
	 li	v0, -ETIMEDOUT
2:	jr	ra
	 move	v0, zero

END(a1901_ddr4_train)

/* A1901 PMON issues one direct MRS command for rank zero. */
LEAF(a1901_ddr4_mrs)
	li	t0, 1
	sb	t0, MC_COMMAND_MODE(a0)
	sync
	move	t1, s6
1:	lbu	t0, MC_COMMAND_ACTIVE(a0)
	bnez	t0, 2f
	 addiu	t1, t1, -1
	bnez	t1, 1b
	 nop
	b	.Lmr_exit
	 li	v0, -ETIMEDOUT
2:	li	t0, 0xfe
	sb	t0, MC_COMMAND_CS(a0)
	sb	zero, MC_COMMAND_C(a0)
	li	t0, MC_COMMAND_MRS
	sb	t0, MC_COMMAND_OP(a0)
	sw	a2, MC_COMMAND_ADDRESS(a0)
	li	t0, 0xff
	sb	t0, MC_COMMAND_CKE(a0)
	andi	t0, a1, 3
	sb	t0, MC_COMMAND_BA(a0)
	srl	t0, a1, 2
	sb	t0, MC_COMMAND_BG(a0)
	li	t0, 1
	sb	t0, MC_COMMAND_REQ(a0)
	sync
	li	t0, MC_MRS_SETTLE
3:	addiu	t0, t0, -1
	bnez	t0, 3b
	 nop
	move	v0, zero
.Lmr_exit:
	sb	zero, MC_COMMAND_REQ(a0)
	sb	zero, MC_COMMAND_MODE(a0)
	jr	ra
	 nop
END(a1901_ddr4_mrs)
