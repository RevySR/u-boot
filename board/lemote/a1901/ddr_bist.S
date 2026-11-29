/* SPDX-License-Identifier: GPL-2.0+ */
/* DDR4 register test engine and DRAM reference-voltage training. */

#include <asm/asm.h>
#include <asm/regdef.h>
#include "ddr4.h"

#define BASE_ADDR	0x1140
#define VALID_BITS	0x1148
#define PAGE_SIZE	0x1150
#define PAGE_COUNT	0x1154
#define VALID_ECC	0x115b
#define BIST_CTL	0x3150
#define BIST_STATUS	0x3160
#define MR6		0x118c
#define VREF_RANGE	0x3301
#define CS_COVER	0x3310
#define CS_NUM		0x3311

	.set noreorder
	.macro message label
	move	k1, a0
	PTR_LA	a0, \label
	bal	a1901_uart_puts
	 nop
	move	a0, k1
	.endm

/* test_engin.S:41-277. v0 is one for a passing test. */
LEAF(a1901_ddr4_bist)
	move	k0, ra
	.irp off, 0x3100, 0x3120, 0x3130, 0x3140, 0x3148, 0x3150, 0x3158
	sd	zero, \off(a0)
	.endr
	.rept 3
	ld	t0, BIST_CTL(a0)
	.endr
	lb	t0, PAGE_SIZE(a0)
	sll	t0, t0, 8
	li	t1, 0x09030001
	or	t0, t0, t1
	sw	t0, 0x3100(a0)
	ld	t0, BASE_ADDR(a0)
	sd	t0, 0x3120(a0)
	dli	t0, 0x5555555555555555
	sd	t0, 0x3130(a0)
	ld	t0, VALID_BITS(a0)
	sd	t0, 0x3140(a0)
	lb	t0, VALID_ECC(a0)
	sb	t0, 0x3148(a0)
	ld	t0, 0x1230(a0)
	sd	t0, 0x3110(a0)
	lw	t0, PAGE_COUNT(a0)
	sw	t0, 0x3154(a0)
	li	t0, 0x0f0f0f0f
	sw	t0, 0x3158(a0)
	sw	t0, 0x315c(a0)
	li	t0, 0x1d0
	sw	t0, BIST_CTL(a0)
	sync
	lw	t0, BIST_CTL(a0)
	ori	t0, t0, 1
	sw	t0, BIST_CTL(a0)
1:
	ld	t0, BIST_STATUS(a0)
	andi	t1, t0, 6
	xori	t1, t1, 6
	bnez	t1, 1b
	 nop
	andi	v0, t0, 1
	xori	v0, v0, 1
	message .Lempty
	li	t0, 0x1000
1:
	addiu	t0, t0, -1
	bnez	t0, 1b
	 nop
	sd	zero, BIST_CTL(a0)
	sd	zero, 0x3100(a0)
	jr	k0
	 nop
END(a1901_ddr4_bist)

	.macro load_mr6
	lb	t0, CS_COVER(a0)
	addiu	t0, t0, -1
	sll	t0, t0, 4
	daddu	t0, t0, a0
	lhu	a2, MR6(t0)
	.endm
	.macro send_mr6
	bal	a1901_ddr4_mrs
	 li	a1, 6
	bnez	v0, .Lreturn
	 nop
	.endm

/* The admitted A1901 UDIMMs use CS0. s4 points to this MC's DIMM record. */
LEAF(a1901_ddr4_dram_vref)
	move	s8, ra
	message .Lstart
	lbu	t0, 0x1100(a0)
	clz	t0, t0
	li	t1, 32
	subu	t0, t1, t0
	sb	t0, CS_NUM(a0)
	li	t0, 1
	sb	t0, CS_COVER(a0)
.Lrank:
	li	t0, 2
	sb	t0, VREF_RANGE(a0)
.Lrange:
	load_mr6
	andi	a2, a2, 0xff3f
	lb	t1, VREF_RANGE(a0)
	sll	t1, t1, 6
	or	a2, a2, t1
	sh	a2, MR6(t0)
	send_mr6
	move	s7, zero
	move	s5, zero
.Lscan:
	load_mr6
	andi	a2, a2, 0xffc0
	or	a2, a2, s7
	send_mr6
	lb	t0, CS_NUM(a0)
	lb	t1, CS_COVER(a0)
	/* The single chip select starts at the base of the channel. */
	sd	zero, BASE_ADDR(a0)
	li	t0, -1
	sd	t0, VALID_BITS(a0)
	lb	t0, 0x1284(a0)
	andi	t0, t0, 1
	subu	t0, zero, t0
	sb	t0, VALID_ECC(a0)
	sb	zero, PAGE_SIZE(a0)
	li	t0, 1
	sw	t0, PAGE_COUNT(a0)
	bal	a1901_ddr4_bist
	 nop
	dsllv	t0, v0, s7
	or	s5, s5, t0
	addiu	s7, s7, 1
	sltiu	t0, s7, 51
	bnez	t0, .Lscan
	 nop
	message .Lrange_msg
	lb	a1, VREF_RANGE(a0)
	addiu	a1, a1, -1
	bal	a1901_uart_hex32
	 nop
	message .Lis
	dsrl	a1, s5, 32
	bal	a1901_uart_hex32
	 nop
	bal	a1901_uart_hex32
	 move	a1, s5
	message .Lcrlf
	bnez	s5, .Lselect
	 nop
	/* Leave training in the current range, then switch the range. */
	load_mr6
	andi	a2, a2, 0xff7f
	sh	a2, MR6(t0)
	send_mr6
	load_mr6
	andi	a2, a2, 0xff3f
	send_mr6
	lb	t0, VREF_RANGE(a0)
	addiu	t0, t0, 1
	sb	t0, VREF_RANGE(a0)
	xori	t0, t0, 3
	beqz	t0, .Lrange
	 nop
	message .Lfailed
	load_mr6
	andi	a2, a2, 0xff3f
	ori	a2, a2, 0x80
	sh	a2, MR6(t0)
	send_mr6
	b	.Lstore
	 li	s7, 0x15
.Lselect:
	/* ddr_vref_training.S:352-391 searches widths 16 through 1. */
	li	a4, 0xffff
	li	a5, 35
1:
	move	a6, zero
2:
	dsllv	t0, a4, a6
	and	t1, t0, s5
	beq	t0, t1, 3f
	 nop
	addiu	a6, a6, 1
	sltu	t1, a5, a6
	beqz	t1, 2b
	 nop
	srl	a4, a4, 1
	addiu	a5, a5, 1
	li	t0, 51
	bne	a5, t0, 1b
	 nop
	move	a6, zero
3:
	addiu	t2, a6, 1
4:
	dsllv	t0, a4, t2
	and	t1, t0, s5
	bne	t1, t0, 5f
	 nop
	addiu	t2, t2, 1
	sltu	t1, a5, t2
	beqz	t1, 4b
	 nop
5:
	subu	t2, t2, a6
	li	t0, 51
	subu	t0, t0, a5
	addu	t0, t0, t2
	srl	t0, t0, 1
	addu	s7, a6, t0
.Lstore:
	lb	t0, CS_COVER(a0)
	addu	t0, t0, -1
	daddu	t0, t0, s4
	sb	s7, 288(t0)
	load_mr6
	andi	a2, a2, 0xffc0
	or	a2, a2, s7
	sh	a2, MR6(t0)
	send_mr6
	load_mr6
	andi	a2, a2, 0xff7f
	sh	a2, MR6(t0)
	send_mr6
	message .Lcs
	lb	a1, CS_COVER(a0)
	addiu	a1, a1, -1
	bal	a1901_uart_hex32
	 nop
	message .Lvalue
	bal	a1901_uart_hex32
	 move	a1, s7
	message .Ldone
	lb	t1, CS_NUM(a0)
	lb	t0, CS_COVER(a0)
	addiu	t0, t0, 1
	sb	t0, CS_COVER(a0)
	sltu	t1, t1, t0
	beqz	t1, .Lrank
	 nop
	move	v0, zero
.Lreturn:
	jr	s8
	 nop
END(a1901_ddr4_dram_vref)

	.section .rodata
.Lempty:	.asciz ""
.Lstart:	.asciz "\r\n DDR vref training start!!!\r\n"
.Lrange_msg:	.asciz "\r\n DDR Vref in Range "
.Lis:		.asciz " is: "
.Lcrlf:		.asciz "\r\n"
.Lfailed:	.asciz "\r\n DDR Vref training fail!!!"
.Lcs:		.asciz "\r\n CS "
.Lvalue:	.asciz " DDR vref is: "
.Ldone:		.asciz "\r\n DDR vref training done!!!"
