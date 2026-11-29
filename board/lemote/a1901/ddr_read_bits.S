/* SPDX-License-Identifier: GPL-2.0+ */
/* A1901 DDR4 read DQS and data-bit training, rd_bit_training.S. */

#include <asm/asm.h>
#include <asm/regdef.h>

#define RDDQS0	0x108
#define RDDQS1	0x109
#define BDLY_P	0x150
#define BDLY_N	0x160
#define VECTORS	0x3300
#define COUNT	0x3350
#define NEG	0x3360
#define POS	0x3368
#define RET_PC	0x3370

	.set noreorder

	.macro say label
	move	k1, a0
	PTR_LA	a0, \label
	bal	a1901_uart_puts
	 nop
	move	a0, k1
	.endm
	.macro set_bit_delays val
	.irp edge, BDLY_P, BDLY_N
	.irp bit, 0,1,2,3,4,5,6,7
	sb	\val, \edge+\bit(s4)
	.endr
	.endr
	.endm
	.macro settle
	li	t0, 128
1:
	addiu	t0, t0, -1
	bnez	t0, 1b
	 nop
	.endm

LEAF(a1901_ddr4_read_bits)
	sd	ra, RET_PC(a0)
	sd	zero, NEG(a0)
	sd	zero, POS(a0)
	move	s2, zero
.Llane:
	say .Llane_msg
	bal	a1901_uart_hex32
	 move	a1, s2
	say .Lellipsis
	sd	zero, NEG(a0)
	sd	zero, POS(a0)
	sll	t0, s2, 7
	daddu	s4, a0, t0
	li	s5, 0x1ff		/* bit 8 selects the positive edge */
	lb	t0, 0xd(a0)
	li	t1, 3
	bne	t0, t1, .Ledge
	 nop
	li	s6, 0xff
.Ledge:
	.irp off, 0,8,16,24,32,40,48,56,64
	sd	zero, VECTORS+\off(a0)
	.endr
	set_bit_delays zero
	move	s7, zero
.Ldll:
	ori	t0, s7, 0x80
	sb	t0, RDDQS0(s4)
	lb	t1, 0xd(a0)
	li	t2, 3
	bne	t1, t2, 1f
	 nop
	sb	t0, RDDQS1(s4)
1:	settle
	sw	zero, COUNT(a0)
	move	s8, zero
.Lrepeat:
	bal	.Lsample
	 move	a5, zero
	/* Each byte in s8 counts passing samples for one data bit. */
	.irp bit, 0,1,2,3,4,5,6,7
	ext	t0, v0, \bit, 1
	dsll	t0, t0, (8*\bit)
	daddu	s8, s8, t0
	.endr
	lw	t0, COUNT(a0)
	addiu	t0, t0, 1
	sw	t0, COUNT(a0)
	andi	t0, t0, 0xff
	xori	t0, t0, 10
	bnez	t0, .Lrepeat
	 nop
	li	t0, 63
	subu	t0, t0, s7
	.irp bit, 0,1,2,3,4,5,6,7
	andi	t1, s8, 0xff
	sltiu	t1, t1, 8
	xori	t1, t1, 1
	dsllv	t1, t1, t0
	ld	t2, VECTORS+8*\bit(a0)
	or	t2, t2, t1
	sd	t2, VECTORS+8*\bit(a0)
	dsrl	s8, s8, 8
	.endr
	addiu	s7, s7, 1
	sltiu	t0, s7, 64
	bnez	t0, .Ldll
	 nop
	say .Ldll_msg
	bal	.Lvectors
	 li	a5, 1
	bal	.Lcompress
	 li	a5, 32
	move	s7, zero
.Lbdly:
	set_bit_delays s7
	settle
	bal	.Lsample
	 li	a5, 1
	li	t0, 31
	subu	t0, t0, s7
	.irp bit, 0,1,2,3,4,5,6,7
	ext	t1, v0, \bit, 1
	dsllv	t1, t1, t0
	lw	t2, VECTORS+4+8*\bit(a0)
	or	t2, t2, t1
	sw	t2, VECTORS+4+8*\bit(a0)
	.endr
	addiu	s7, s7, 1
	sltiu	t0, s7, 16
	bnez	t0, .Lbdly
	 nop
	say .Lbdly_msg
	bal	.Lvectors
	 move	a5, zero
	bal	.Lcompress
	 li	a5, 16
	move	s7, zero
.Lmid:
	sll	t0, s7, 3
	daddu	t0, t0, a0
	ld	a4, VECTORS(t0)
	/* PMON passes only the low 32 bits to find_continues_1. */
	bal	.Lfind_mid
	 dext	a4, a4, 0, 32
	sll	t3, v0, 1
	sll	t0, s7, 3
	dsllv	t2, t3, t0
	andi	t0, s5, 0x100
	beqz	t0, 1f
	 daddiu	t1, a0, NEG
	daddiu	t1, a0, POS
1:
	ld	t0, 0(t1)
	or	t0, t0, t2
	sd	t0, 0(t1)
	lb	t0, 0xd(a0)
	xori	t0, t0, 3
	bnez	t0, 2f
	 sltiu	t1, s7, 4
	bnez	t1, 2f
	 nop
	andi	t0, s6, 0xff
	sltu	t0, t3, t0
	movn	s6, t3, t0
	b	3f
	 nop
2:
	andi	t0, s5, 0xff
	sltu	t0, t3, t0
	andi	t1, s5, 0x100
	or	t1, t1, t3
	movn	s5, t1, t0
3:
	addiu	s7, s7, 1
	sltiu	t0, s7, 8
	bnez	t0, .Lmid
	 nop
	andi	t0, s5, 0x100
	bnez	t0, .Ledge
	 andi	s5, s5, 0xff
	lb	t0, 0x36(a0)
	sll	t1, s5, 7
	divu	t1, t1, t0
	sb	t1, RDDQS0(s4)
	lb	t0, 0xd(a0)
	xori	t0, t0, 3
	bnez	t0, 1f
	 nop
	lb	t0, 0x36(a0)
	sll	t1, s6, 7
	divu	t1, t1, t0
	sb	t1, RDDQS1(s4)
1:
	.irp edge, POS,NEG
	move	s7, zero
2:
	ld	t2, \edge(a0)
	sll	t1, s7, 3
	dsrlv	t2, t2, t1
	andi	t2, t2, 0xff
	lb	t0, 0xd(a0)
	xori	t0, t0, 3
	sltiu	t1, s7, 4
	or	t0, t0, t1
	move	t1, s5
	movz	t1, s6, t0
	subu	t2, t2, t1
	sltiu	t0, t2, 16
	beqz	t0, .Lerror
	 daddu	t0, s4, s7
	.if \edge == POS
	sb	t2, BDLY_P(t0)
	.else
	sb	t2, BDLY_N(t0)
	.endif
	addiu	s7, s7, 1
	sltiu	t0, s7, 8
	bnez	t0, 2b
	 nop
	.endr
	addiu	s2, s2, 1
	lb	t0, 0x1284(a0)
	sltu	t0, zero, t0
	addiu	t0, t0, 8
	bne	s2, t0, .Llane
	 nop
	b	.Ldone
	 nop
.Lerror:
	say .Lerror_msg
.Ldone:
	ld	ra, RET_PC(a0)
	jr	ra
	 nop

/* Return the per-bit pass mask for this edge. a5 selects the BDLY sweep. */
.Lsample:
	move	t9, ra
	sd	zero, 0x1140(a0)
	sll	t3, s2, 3
	li	t0, 0xff
	dsllv	t0, t0, t3
	sd	t0, 0x1148(a0)
	sb	zero, 0x115b(a0)
	sb	zero, 0x1150(a0)
	li	t0, 1
	sw	t0, 0x1154(a0)
	bal	a1901_ddr4_bist
	 nop
	bnez	v0, .Lpass
	 nop
	sll	t3, s2, 3
	/* The first set of reads also takes place on the BDLY sweep. */
	.irp off, 0x3180,0x3188,0x31a0,0x31a8
	ld	t0, \off(a0)
	.endr
	ld	t0, 0x3180(a0)
	ld	t1, 0x3188(a0)
	/* rd_bit_training.S:506-511 overwrites the first read on BDLY. */
	movn	t0, zero, a5
	or	t0, t0, t1
	ld	t1, 0x31a0(a0)
	ld	t2, 0x31a8(a0)
	or	t1, t1, t2
	andi	t2, s5, 0x100
	movz	t0, t1, t2
	dsrlv	t0, t0, t3
	nor	v0, t0, zero
	jr	t9
	 andi	v0, v0, 0xff
.Lpass:
	jr	t9
	 li	v0, 0xff

.Lvectors:
	move	t9, ra
	move	a6, a0
	daddiu	a7, a0, 64
1:
	lw	a1, VECTORS+4(a6)
	bal	a1901_uart_hex32
	 nop
	beqz	a5, 2f
	 nop
	lw	a1, VECTORS(a6)
	bal	a1901_uart_hex32
	 nop
2:
	say .Lcrlf
	daddiu	a6, a6, 8
	bne	a6, a7, 1b
	 nop
	jr	t9
	 nop

/* Retain one bit for each adjacent pair that passed at both taps. */
.Lcompress:
	move	t0, a0
	daddiu	a7, a0, 64
1:
	li	t2, 32
	bne	a5, t2, 2f
	 nop
	ld	t1, VECTORS(t0)
	sd	zero, VECTORS(t0)
	b	3f
	 nop
2:
	lw	t1, VECTORS+4(t0)
	sw	zero, VECTORS+4(t0)
3:
	move	t2, zero
	move	t3, zero
4:
	andi	a6, t1, 3
	xori	a6, a6, 3
	sltiu	a6, a6, 1
	dsllv	a6, a6, t2
	or	t3, t3, a6
	addiu	t2, t2, 1
	bne	t2, a5, 4b
	 dsrl	t1, t1, 2
	li	t2, 32
	bne	a5, t2, 5f
	 nop
	sw	t3, VECTORS(t0)
	b	6f
	 nop
5:
	sll	t3, t3, 16
	sw	t3, VECTORS+4(t0)
6:
	daddiu	t0, t0, 8
	bne	t0, a7, 1b
	 nop
	jr	ra
	 nop

/* find_continues_1 scans low then high twice, most significant bit first. */
.Lfind_mid:
	move	v0, zero
	move	a5, zero
	move	a6, zero
	move	a7, zero
1:
	andi	t0, a5, 63
	li	t1, 31
	subu	t1, t1, t0
	dsrlv	t2, a4, t1
	andi	t2, t2, 1
	beqz	t2, 2f
	 nop
	b	3f
	 addiu	a6, a6, 1
2:
	sltu	t2, a7, a6
	beqz	t2, 3f
	 nop
	subu	v0, t0, a6
	andi	v0, v0, 0xff
	move	a7, a6
3:
	dsrlv	t2, a4, t1
	andi	t2, t2, 1
	movz	a6, zero, t2
	addiu	a5, a5, 1
	sltiu	t0, a5, 128
	bnez	t0, 1b
	 nop
	srl	t0, a7, 1
	jr	ra
	 addu	v0, v0, t0
END(a1901_ddr4_read_bits)

	.section .rodata
.Llane_msg:	.asciz "\r\nnow train dataslice:"
.Lellipsis:	.asciz "..."
.Ldll_msg:	.asciz "\r\ntest rddqs_dll vector:\r\n"
.Lbdly_msg:	.asciz "\r\ntest bly_dll vector:\r\n"
.Lcrlf:		.asciz "\r\n"
.Lerror_msg:	.asciz "ERROR: bit dly value for rddqs exceed max value\r\n"
