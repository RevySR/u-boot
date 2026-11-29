/* SPDX-License-Identifier: GPL-2.0+ */
/* Loongson 3A4000 PHY 0x11, lm-a1901 mc_vref_training.S. */

#include <asm/asm.h>
#include <asm/regdef.h>
#include "ddr4.h"

#define DLL_CODE       0x00e0
#define VREF_DLY       0x00e1
#define VREF_NUM       0x00e2
#define VREF_SAMPLE    0x00e3
#define LEVEL_MODE     0x0700
#define LEVEL_REQ      0x0701
#define LEVEL_READY    0x0708
#define LEVEL_DONE     0x0709
#define VREF_DS0       0x0810
#define VREF_SYNC      0x0832
#define RL             0x1060
#define RDDATA         0x1062
#define SLICE_RESULT   0x1140
#define COMMON_RESULT  0x1150
#define RETURN_PC      0x1160
#define ONES           0x3300
#define ZEROS          0x3310
#define SAMPLES        0x3320
#define COUNT          0x3370
#define SHIFT          0x3371
#define VREF_COUNT     0x3372
#define SLICES         0x3373
#define RDDATA_DEFAULT 0x3374
#define VREF_FLAG      0x3375
#define RL_CURRENT     0x3376
#define RL_FLAG        0x3377
#define RL_1           0x3378
#define RL_2           0x3379
#define RL_3           0x337a
#define RL_4           0x337b
#define RL_5           0x337c
#define FIND_RL        0x337d

	.set noreorder

	.macro wait_count count
	li	t0, \count
.Lwait\@:
	addiu	t0, t0, -1
	bnez	t0, .Lwait\@
	 nop
	.endm

	/* Rotate the two words of the PMON 128-tap ring one step. */
	.macro rotate low, high
	dsll	t0, \low, 63
	dsll	t1, \high, 63
	dsrl	\low, \low, 1
	dsrl	\high, \high, 1
	or	\low, \low, t1
	or	\high, \high, t0
	.endm

	.macro set_slice_vref value
	dsll	t0, s4, 1
	daddu	t0, a0, t0
	lhu	t1, VREF_DS0(t0)
	andi	t1, t1, 0xf01f
	ori	t1, t1, 1
	sll	t2, \value, 5
	or	t1, t1, t2
	sh	t1, VREF_DS0(t0)
	.endm

	/* k1 preserves the MC base across XIP console output. */
	.macro message label
	move	k1, a0
	PTR_LA	a0, \label
	bal	a1901_uart_puts
	 nop
	move	a0, k1
	.endm

	.macro hexword reg, shift
	dsrl	a1, \reg, \shift
	bal	a1901_uart_hex32
	 nop
	.endm

/* a0 stays at the MC aperture; s3 selects its locked cache record.
 * s6 is the MRS poll budget. The caller's return register t8 is preserved.
 */
LEAF(a1901_ddr4_mc_vref)
	move	s8, ra
	li	t0, -1
	sd	t0, COMMON_RESULT(a0)
	sd	t0, COMMON_RESULT+8(a0)
	lhu	a2, MC_DDR4_MR3(a0)
	andi	a2, a2, 0xe7fc
	ori	a2, a2, 4
	bal	a1901_ddr4_mrs
	 li	a1, 3
	bnez	v0, .Lvref_out
	 nop
	li	t0, 2
	sb	t0, LEVEL_MODE(a0)
	wait_count 20000
1:	lbu	t0, LEVEL_READY(a0)
	beqz	t0, 1b
	 nop
	li	t0, 8			/* 64-bit non-ECC UDIMM */
	sb	t0, SLICES(a0)
	move	s4, zero
.Lslice:
	message .Lslice_msg
	hexword s4, 0
	bal	.Lsweep
	 nop
	bnez	v0, .Lvref_out
	 nop
	.irp half, 0, 8
	ld	t0, SLICE_RESULT+\half(a0)
	ld	t1, COMMON_RESULT+\half(a0)
	and	t1, t1, t0
	sd	t1, COMMON_RESULT+\half(a0)
	.endr

	ld	s5, SLICE_RESULT(a0)
	ld	s7, SLICE_RESULT+8(a0)
	message .Lresult_msg
	hexword s7, 32
	hexword s7, 0
	hexword s5, 32
	hexword s5, 0
	message .Lnewline

	/* mc_vref_training.S:367-455. Start with a 16-code window,
	 * shrink it one code at a time, then choose the same midpoint.
	 */
	li	a3, 0xffff
	li	a4, 111
.Lwindow:
	addiu	a4, a4, 1
	move	a5, zero
	ld	s5, SLICE_RESULT(a0)
	ld	s7, SLICE_RESULT+8(a0)
1:	and	t2, s5, a3
	beq	t2, a3, .Lmeasure
	 nop
	rotate s5, s7
	addiu	a5, a5, 1
	sltu	t0, a4, a5
	beqz	t0, 1b
	 nop
	dsrl	a3, a3, 1
	bnez	a3, .Lwindow
	 nop
	message .Lfallback_msg
	b	.Lsave_vref
	 li	s2, 0x0801 >> 5
.Lmeasure:
	subu	a6, a4, a5
	move	s2, zero
2:	and	t2, s5, a3
	bne	t2, a3, 3f
	 nop
	rotate s5, s7
	addiu	s2, s2, 1
	sltu	t0, a6, s2
	beqz	t0, 2b
	 nop
3:	li	t0, 127
	subu	t0, t0, a4
	addu	s2, s2, t0
	srl	s2, s2, 1
	addu	s2, s2, a5
	addiu	s2, s2, 1
	message .Lvalue_msg
	hexword s2, 32
	hexword s2, 0
	message .Lnewline
.Lsave_vref:
	set_slice_vref s2
	PTR_LI	t0, A1901_DIMM_CACHE
	li	t1, A1901_MC_INFO_SIZE
	mul	t1, t1, s3
	daddu	t0, t0, t1
	daddu	t0, t0, s4
	sb	s2, A1901_DIMM_VREF(t0)
	addiu	s4, s4, 1
	lbu	t0, SLICES(a0)
	bne	s4, t0, .Lslice
	 nop
	sb	zero, LEVEL_MODE(a0)
	wait_count 20000
	lhu	a2, MC_DDR4_MR3(a0)
	andi	a2, a2, 0xfffb
	bal	a1901_ddr4_mrs
	 li	a1, 3
	bnez	v0, .Lvref_out
	 nop
	message .Ldone_msg
	move	v0, zero
.Lvref_out:
	jr	s8
	 nop

/* Convert the current read latency to MR0, preserving the other fields.
 * mc_vref_training.S:615-680 uses the same mapping as mc_config.S.
 */
.Lrl_mrs:
	sltiu	t0, a2, 17
	bnez	t0, .Lrl_short
	 nop
	sltiu	t0, a2, 25
	beqz	t0, .Lrl_long
	 andi	t0, a2, 1
	beqz	t0, .Lrl_even
	 nop
	addiu	t0, a2, -17
	srl	t0, t0, 1
	addiu	t0, t0, 13
	andi	t0, t0, 15
	b	.Lrl_encode
	 ori	t0, t0, 12
.Lrl_even:
	addiu	t0, a2, -18
	srl	t0, t0, 1
	b	.Lrl_encode
	 addiu	t0, t0, 8
.Lrl_long:
	b	.Lrl_encode
	 addiu	t0, a2, -9
.Lrl_short:
	addiu	t0, a2, -9
.Lrl_encode:
	andi	t1, t0, 1
	sll	t1, t1, 2
	andi	t2, t0, 14
	sll	t2, t2, 3
	or	t1, t1, t2
	andi	t0, t0, 16
	sll	t0, t0, 8
	or	t0, t0, t1
	lhu	a2, 0x1180(a0)
	andi	a2, a2, 0xef8b
	or	a2, a2, t0
	b	a1901_ddr4_mrs
	 move	a1, zero

.Lsweep:
	sd	ra, RETURN_PC(a0)
	li	t0, 5
	sb	t0, VREF_DLY(a0)
	lbu	t0, RDDATA(a0)
	sb	t0, RDDATA_DEFAULT(a0)
	.irp byte, VREF_FLAG, FIND_RL, RL_1, RL_2, RL_3, RL_4, RL_5, RL_FLAG
	sb	zero, \byte(a0)
	.endr
	lbu	t0, RL(a0)
	sb	t0, RL_CURRENT(a0)
.Ldelay:
	lb	a2, RL_CURRENT(a0)
	bal	.Lrl_mrs
	 nop
	bnez	v0, .Lsweep_out
	 nop
	li	t0, -1
	sd	t0, SLICE_RESULT(a0)
	sd	t0, SLICE_RESULT+8(a0)
	sb	s4, VREF_NUM(a0)
	.rept 6
	lbu	t0, VREF_NUM(a0)
	.endr
	sb	zero, VREF_COUNT(a0)
.Lscan:
	message .Ldot
	move	s2, zero
	move	s5, zero
	move	s7, zero
.Lcode:
	.irp off, 0,8,16,24,32,40,48,56,64,72
	sd	zero, SAMPLES+\off(a0)
	.endr
	sd	zero, ONES(a0)
	sd	zero, ONES+8(a0)
	li	t0, -1
	sd	t0, ZEROS(a0)
	sd	t0, ZEROS+8(a0)
	set_slice_vref s2
	bnez	s2, 1f
	 nop
	wait_count 0x200
1:	.rept 3
	lh	t0, VREF_SYNC(a0)
	.endr
	sb	zero, COUNT(a0)
	sb	zero, SHIFT(a0)
.Lbit:
	sb	zero, COUNT(a0)
.Lcapture:
	move	k0, zero
.Ltap:
	sb	k0, DLL_CODE(a0)
	bnez	k0, 1f
	 nop
	wait_count 0x200
1:	lbu	t0, DLL_CODE(a0)
	lbu	t0, DLL_CODE(a0)
	li	t0, 1
	sb	t0, LEVEL_REQ(a0)
	sb	zero, LEVEL_REQ(a0)
2:	lbu	t0, LEVEL_DONE(a0)
	beqz	t0, 2b
	 nop
	lbu	t0, VREF_SAMPLE(a0)
	lbu	t1, COUNT(a0)
	lbu	t2, SHIFT(a0)
	srlv	t0, t0, t2
	andi	t0, t0, 1
	dsllv	t0, t0, k0
	dsll	t1, t1, 4
	andi	t2, k0, 64
	srl	t2, t2, 3
	or	t1, t1, t2
	daddu	t1, t1, a0
	ld	t2, SAMPLES(t1)
	or	t2, t2, t0
	sd	t2, SAMPLES(t1)
	addiu	k0, k0, 1
	sltiu	t0, k0, 128
	bnez	t0, .Ltap
	 nop
	lbu	t0, COUNT(a0)
	sll	t0, t0, 4
	daddu	t3, t0, a0
	.irp half, 0, 8
	ld	t0, ONES+\half(a0)
	ld	t1, ZEROS+\half(a0)
	ld	t2, SAMPLES+\half(t3)
	or	t0, t0, t2
	and	t1, t1, t2
	sd	t0, ONES+\half(a0)
	sd	t1, ZEROS+\half(a0)
	.endr
	lbu	t0, COUNT(a0)
	addiu	t0, t0, 1
	sb	t0, COUNT(a0)
	sltiu	t0, t0, 5
	bnez	t0, .Lcapture
	 nop

	/* Correct OR and AND bitmaps with the four-of-five criterion.
	 * Keep the per-tap read/modify/write order of lines 1344-1491.
	 */
	.macro correct offset, zero_sample
	move	a4, zero
1:	ld	t0, \offset(a0)
	dsrlv	t0, t0, a4
	andi	t0, t0, 1
	.if \zero_sample
	bnez	t0, 4f
	.else
	beqz	t0, 4f
	.endif
	 move	a5, zero
	move	a6, a0
	daddiu	a7, a0, 5*16
2:	ld	t0, SAMPLES+((\offset) & 8)(a6)
	dsrlv	t0, t0, a4
	andi	t0, t0, 1
	.if \zero_sample
	xori	t0, t0, 1
	.endif
	addu	a5, a5, t0
	daddiu	a6, a6, 16
	bne	a6, a7, 2b
	 nop
	sltiu	t0, a5, 4
	beqz	t0, 4f
	 li	t1, 1
	dsllv	t1, t1, a4
	ld	t0, \offset(a0)
	.if \zero_sample
	or	t0, t0, t1
	.else
	nor	t1, t1, zero
	and	t0, t0, t1
	.endif
	sd	t0, \offset(a0)
4:	addiu	a4, a4, 1
	sltiu	t0, a4, 64
	bnez	t0, 1b
	 nop
	.endm
	correct ONES, 0
	correct ONES+8, 0
	correct ZEROS, 1
	correct ZEROS+8, 1

	/* PMON tests exactly 127 positions in each 128-tap ring. */
	.macro find_run bitmap, require_ones
	ld	a4, \bitmap(a0)
	ld	a5, \bitmap+8(a0)
	li	a6, 127
	PTR_LI	a7, 0xffffffffff
1:	beqz	a6, .Lbit_fail
	 and	t2, a4, a7
	rotate a4, a5
	.if \require_ones
	bne	t2, a7, 1b
	.else
	bnez	t2, 1b
	.endif
	 addiu	a6, a6, -1
	.endm
	find_run ONES, 1
	find_run ZEROS, 0
	li	t0, 1
	dsllv	t0, t0, s2
	andi	t1, s2, 64
	bnez	t1, 1f
	 nop
	b	2f
	 or	s5, s5, t0
1:	or	s7, s7, t0
2:	sd	zero, ONES(a0)
	sd	zero, ONES+8(a0)
	.irp off, 0,8,16,24,32,40,48,56,64,72
	sd	zero, SAMPLES+\off(a0)
	.endr
	li	t0, -1
	sd	t0, ZEROS(a0)
	sd	t0, ZEROS+8(a0)
	lbu	t0, SHIFT(a0)
	addiu	t0, t0, 1
	sb	t0, SHIFT(a0)
	sltiu	t0, t0, 8
	bnez	t0, .Lbit
	 nop
	b	.Lnext_code
	 nop
.Lbit_fail:
	li	t0, 1
	dsllv	t0, t0, s2
	nor	t0, t0, zero
	andi	t1, s2, 64
	bnez	t1, 1f
	 nop
	b	.Lnext_code
	 and	s5, s5, t0
1:	and	s7, s7, t0
.Lnext_code:
	addiu	s2, s2, 1
	sltiu	t0, s2, 128
	bnez	t0, .Lcode
	 nop
	ld	t0, SLICE_RESULT(a0)
	and	t0, t0, s5
	sd	t0, SLICE_RESULT(a0)
	ld	t0, SLICE_RESULT+8(a0)
	and	t0, t0, s7
	sd	t0, SLICE_RESULT+8(a0)
	move	a4, zero
	move	a5, zero
1:	ld	t0, SLICE_RESULT(a0)
	ld	t1, SLICE_RESULT+8(a0)
	dsrlv	t0, t0, a4
	dsrlv	t1, t1, a4
	andi	t0, t0, 1
	andi	t1, t1, 1
	addu	a5, a5, t0
	addu	a5, a5, t1
	addiu	a4, a4, 1
	sltiu	t0, a4, 64
	bnez	t0, 1b
	 nop
	lbu	t0, RL_FLAG(a0)
	li	t1, 1
	beq	t0, t1, .Llast_rl
	 nop
	lbu	t0, VREF_FLAG(a0)
	beq	t0, t1, .Lnext_rl
	 nop
	sltiu	t0, a5, 11
	bnez	t0, .Ltry_delay
	 nop
	sb	t1, VREF_FLAG(a0)
	lbu	t0, VREF_DLY(a0)
	addiu	t0, t0, 2
	b	.Ldelay
	 sb	t0, VREF_DLY(a0)
.Ltry_delay:
	lbu	t0, VREF_DLY(a0)
	addiu	t0, t0, 1
	sltiu	t1, t0, 32
	beqz	t1, .Lrestore
	 nop
	b	.Ldelay
	 sb	t0, VREF_DLY(a0)
.Lnext_rl:
	lbu	t1, FIND_RL(a0)
	addiu	t1, t1, 1
	sb	t1, FIND_RL(a0)
	lbu	t0, RDDATA(a0)
	addiu	t0, t0, 1
	sb	t0, RDDATA(a0)
	lb	t0, RL_CURRENT(a0)
	addiu	t0, t0, 1
	sb	t0, RL_CURRENT(a0)
	sltiu	t0, t0, 34
	beqz	t0, .Lrl_error
	 nop
	sltiu	t0, t1, 5
	beqz	t0, 2f
	 daddu	t2, a0, t1
	b	.Ldelay
	 sb	a5, RL_1-1(t2)
2:	sb	a5, RL_5(a0)
	lb	t0, RL_1(a0)
	sltu	t0, t0, a5
	bnez	t0, .Lshift_rl
	 nop
	lb	t0, RL_4(a0)
	sltiu	t0, t0, 10
	bnez	t0, .Lrl_error
	 nop
	lbu	t0, RDDATA(a0)
	addiu	t0, t0, -3
	sb	t0, RDDATA(a0)
	lbu	t0, RL_CURRENT(a0)
	addiu	t0, t0, -3
	sb	t0, RL_CURRENT(a0)
	lb	t0, RL_1(a0)
	.irp off, RL_2, RL_3, RL_4, RL_5
	lb	t1, \off(a0)
	addu	t0, t0, t1
	.endr
	sltiu	t0, t0, 51
	bnez	t0, .Lshift_rl
	 li	t1, 1
	b	.Ldelay
	 sb	t1, RL_FLAG(a0)
.Lshift_rl:
	.irp off, RL_2, RL_3, RL_4, RL_5
	lbu	t0, \off(a0)
	sb	t0, \off-1(a0)
	.endr
	lbu	t0, FIND_RL(a0)
	addiu	t0, t0, -1
	b	.Ldelay
	 sb	t0, FIND_RL(a0)
.Lrl_error:
	message .Lrl_error_msg
.Llast_rl:
	lbu	t0, RDDATA(a0)
	addiu	t0, t0, -1
	sb	t0, RDDATA(a0)
	lb	a2, RL_CURRENT(a0)
	addiu	a2, a2, -1
	sb	a2, RL_CURRENT(a0)
	bal	.Lrl_mrs
	 nop
	bnez	v0, .Lsweep_out
	 nop
	lbu	t0, VREF_COUNT(a0)
	addiu	t0, t0, 1
	sb	t0, VREF_COUNT(a0)
	sltiu	t0, t0, 2
	bnez	t0, .Lscan
	 nop
.Lrestore:
	lbu	t0, RDDATA_DEFAULT(a0)
	sb	t0, RDDATA(a0)
	lb	a2, RL(a0)
	bal	.Lrl_mrs
	 nop
.Lsweep_out:
	ld	ra, RETURN_PC(a0)
	jr	ra
	 nop
END(a1901_ddr4_mc_vref)

/* Eight lowercase hexadecimal digits as in start.S hexserial. */
LEAF(a1901_uart_hex32)
	PTR_LI	t0, 0xffffffffbfe001e0
	li	t1, 28
1:	srlv	t2, a1, t1
	andi	t2, t2, 15
	sltiu	t3, t2, 10
	bnez	t3, 2f
	 addiu	t2, t2, '0'
	addiu	t2, t2, 'a'-'0'-10
2:	lbu	t3, 5(t0)
	andi	t3, t3, 0x20
	beqz	t3, 2b
	 nop
	sb	t2, 0(t0)
	bnez	t1, 1b
	 addiu	t1, t1, -4
	jr	ra
	 nop
END(a1901_uart_hex32)

	.section .rodata
.Lslice_msg:	.asciz "\r\nslice:"
.Lresult_msg:	.asciz "\r\nresult:          "
.Lvalue_msg:	.asciz "Vref_value is :"
.Lfallback_msg:	.asciz "Vref training failing!!!  Vref_value set as default value\r\n"
.Lrl_error_msg:	.asciz "Training RL ERROR!!!!!***********************************************************************\r\n"
.Ldone_msg:	.asciz "\r\n Vref training done!\r\n"
.Lnewline:	.asciz "\r\n"
.Ldot:		.asciz "."
