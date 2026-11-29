/* SPDX-License-Identifier: GPL-2.0+ */
/* A1901 DDR4 write-bit training, wr_bit_training.S. */

#include <asm/asm.h>
#include <asm/regdef.h>
#include "ddr4.h"

#define DLL_RESULT	0x3300
#define BDLY_RESULT	0x3308
#define DLL_OR		0x1160
#define BDLY_OR		0x1168
#define LONGEST		0x1158
#define FIRST		0x1159
#define CYCLE		0x115a
#define CENTER		0x1170

	.set noreorder
	.macro say label
	move	k1, a0
	PTR_LA	a0, \label
	bal	a1901_uart_puts
	 nop
	move	a0, k1
	.endm
	.macro hex reg
	bal	a1901_uart_hex32
	 move	a1, \reg
	.endm

LEAF(a1901_ddr4_write_bits)
	move	s8, ra
	move	s6, zero
.Llane:
	sll	t0, s6, 7
	daddu	s4, a0, t0
	.irp off, 0,8,16,24,32,40,48,56,64,72,80,88,96,104,112,120,128
	sd	zero, DLL_RESULT+\off(a0)
	.endr
	say .Lslice
	hex s6
	say .Lstart
	move	s5, zero
.Lbit:
	say .Lbit_msg
	hex s5
	say .Ldot
	sb	zero, CYCLE(a0)
.Lcycle:
	move	s7, zero
.Ldll:
	ori	t0, s7, 0x80
	sb	t0, 0x101(s4)
	bal	.Lsample
	 li	a4, DLL_RESULT
	addiu	s7, s7, 1
	lb	t0, 0x36(a0)
	li	t1, 63
	sltu	t2, t1, t0
	movn	t0, t1, t2
	sltu	t0, t0, s7
	beqz	t0, .Ldll
	 nop
	lb	t0, 0x36(a0)
	sltiu	t0, t0, 64
	bnez	t0, .Lcycle_end
	 move	s7, zero
.Lbdly:
	sb	s7, 0x12b(s4)
	bal	.Lsample
	 li	a4, BDLY_RESULT
	addiu	s7, s7, 1
	lb	t0, 0x36(a0)
	daddiu	t0, t0, -63
	sltu	t0, t0, s7
	beqz	t0, .Lbdly
	 nop
.Lcycle_end:
	sb	zero, 0x12b(s4)
	li	t0, 0x80
	sb	t0, 0x101(s4)
	move	t0, zero
1:
	sltiu	t1, t0, 0x201
	bnez	t1, 1b
	 addiu	t0, t0, 1
	lb	t0, CYCLE(a0)
	addiu	t0, t0, 1
	sb	t0, CYCLE(a0)
	sltiu	t0, t0, 4
	bnez	t0, .Lcycle
	 nop
	.irp kind, 0,8
	.irp off, 0,16,32,48
	ld	t0, DLL_OR+\kind(a0)
	ld	t1, DLL_RESULT+\kind+\off(a0)
	or	t0, t0, t1
	sd	t0, DLL_OR+\kind(a0)
	.endr
	.endr
	move	a6, zero
1:
	say .Lno
	hex a6
	say .Lresult
	sll	t0, a6, 4
	daddu	a7, t0, a0
	ld	a1, BDLY_RESULT(a7)
	bal	a1901_uart_hex32
	 nop
	say .Ldash
	ld	a5, DLL_RESULT(a7)
	bal	a1901_uart_hex32
	 dsrl	a1, a5, 32
	say .Lunder
	hex a5
	addiu	a6, a6, 1
	sltiu	t0, a6, 4
	bnez	t0, 1b
	 nop
	say .Lcrlf
	li	a4, 64
	bal	.Lcorrect
	 move	a5, zero
	li	a4, 16
	bal	.Lcorrect
	 li	a5, 8
	say .Lcorrect_msg
	ld	a1, BDLY_OR(a0)
	bal	a1901_uart_hex32
	 nop
	say .Ldash
	ld	a5, DLL_OR(a0)
	bal	a1901_uart_hex32
	 dsrl	a1, a5, 32
	say .Lunder
	hex a5
	say .Lcrlf
	sb	zero, LONGEST(a0)
	sb	zero, FIRST(a0)
	move	a6, zero
	move	a7, zero
1:
	ld	t0, DLL_OR(a0)
	andi	t2, t0, 1
	dsrl	t0, t0, 1
	ld	t1, BDLY_OR(a0)
	dsll	t3, t1, 63
	or	t0, t0, t3
	sd	t0, DLL_OR(a0)
	dsrl	t1, t1, 1
	sll	t3, t2, 15
	or	t1, t1, t3
	sd	t1, BDLY_OR(a0)
	beqz	t2, 2f
	 nop
	b	4f
	 addiu	a7, a7, 1
2:
	lb	t0, LONGEST(a0)
	sltu	t0, t0, a7
	beqz	t0, 3f
	 nop
	sb	a7, LONGEST(a0)
	subu	t0, a6, a7
	sb	t0, FIRST(a0)
3:
	move	a7, zero
4:
	addiu	a6, a6, 1
	sltiu	t0, a6, 80
	bnez	t0, 1b
	 nop
	say .Lmax
	lb	a1, LONGEST(a0)
	bal	a1901_uart_hex32
	 nop
	say .Lfirst
	lb	a1, FIRST(a0)
	bal	a1901_uart_hex32
	 nop
	lb	a5, LONGEST(a0)
	dsrl	a5, a5, 1
	lb	t0, FIRST(a0)
	daddu	a5, a5, t0
	daddiu	a5, a5, 1
	say .Lmid
	hex a5
	say .Lcrlf
	daddu	t0, a0, s5
	sb	a5, CENTER(t0)
	/* The reference shifts the cycle index right by four on this clear. */
	.rept 4
	sd	zero, DLL_RESULT(a0)
	sd	zero, BDLY_RESULT(a0)
	.endr
	addiu	s5, s5, 1
	sltiu	t0, s5, 8
	bnez	t0, .Lbit
	 nop
	move	a5, zero
	.irp bit, 0,1,2,3,4,5,6,7
	lb	t0, CENTER+\bit(a0)
	sltu	t1, a5, t0
	movn	a5, t0, t1
	.endr
	say .Lmax_mid
	hex a5
	lb	t0, 0x36(a0)
	dsll	t1, a5, 7
	ddivu	t1, t1, t0
	sb	t1, 0x101(s4)
	sb	zero, 0x12b(s4)
	move	a6, zero
1:
	daddu	t0, a6, a0
	lb	t1, CENTER(t0)
	dsubu	t1, a5, t1
	sltiu	t2, t1, 16
	beqz	t2, 2f
	 daddu	t0, a6, s4
	sb	t1, 0x120(t0)
	b	3f
	 nop
2:
	say .Lerror
	hex a6
	say .Lexceed
3:
	addiu	a6, a6, 1
	sltiu	t0, a6, 8
	bnez	t0, 1b
	 nop
	addiu	s6, s6, 1
	lb	t0, 0x1284(a0)
	sltu	t0, zero, t0
	addiu	t0, t0, 8
	bne	s6, t0, .Llane
	 nop
	say .Lcrlf
	jr	s8
	 nop

/* Check the selected data bit and add the result to this cycle's bitmap. */
.Lsample:
	move	t9, ra
	sd	zero, 0x1140(a0)
	sll	t1, s6, 3
	li	t0, 0xff
	dsllv	t0, t0, t1
	sd	t0, 0x1148(a0)
	sb	zero, 0x115b(a0)
	sb	zero, 0x1150(a0)
	li	t0, 1
	sw	t0, 0x1154(a0)
	bal	a1901_ddr4_bist
	 nop
	bnez	v0, 1f
	 li	t0, -1
	ld	t0, 0x3180(a0)
	.irp off, 0x3188,0x31a0,0x31a8
	ld	t1, \off(a0)
	or	t0, t0, t1
	.endr
	nor	t0, t0, zero
	sll	t1, s6, 3
	dsrlv	t0, t0, t1
1:
	dsrlv	t0, t0, s5
	andi	t0, t0, 1
	dsllv	t0, t0, s7
	lb	t1, CYCLE(a0)
	sll	t1, t1, 4
	daddu	t1, t1, a0
	daddu	t1, t1, a4
	ld	t2, 0(t1)
	or	t0, t0, t2
	sd	t0, 0(t1)
	jr	t9
	 nop

/* Keep taps seen in at least three cycles, then repair single-tap holes. */
.Lcorrect:
	daddu	a6, a0, a5
	move	a7, zero
1:
	ld	t0, DLL_OR(a6)
	dsrlv	t0, t0, a7
	andi	t0, t0, 1
	beqz	t0, 2f
	 nop
	move	t1, zero
	.irp off, 0,16,32,48
	ld	t0, DLL_RESULT+\off(a6)
	dsrlv	t0, t0, a7
	andi	t0, t0, 1
	addu	t1, t1, t0
	.endr
	sltiu	t0, t1, 3
	beqz	t0, 2f
	 nop
	ld	t1, DLL_OR(a6)
	li	t2, 1
	dsllv	t2, t2, a7
	nor	t2, t2, zero
	and	t1, t1, t2
	sd	t1, DLL_OR(a6)
2:
	addiu	a7, a7, 1
	bne	a7, a4, 1b
	 nop
	/* Both passes use DLL_OR in wr_bit_training.S:370 and :437. */
	addiu	a4, a4, -9
	move	a7, zero
1:
	ld	t0, DLL_OR(a0)
	dsrlv	t1, t0, a7
	andi	t1, t1, 0x1ff
	xori	t1, t1, 0x1ef
	bnez	t1, 2f
	 nop
	li	t1, 0x1ff
	dsllv	t1, t1, a7
	or	t0, t0, t1
	sd	t0, DLL_OR(a0)
2:
	addiu	a7, a7, 1
	bne	a7, a4, 1b
	 nop
	jr	ra
	 nop
END(a1901_ddr4_write_bits)

	.section .rodata
.Lslice:	.asciz "\r\nSlice No."
.Lstart:	.asciz " start"
.Lbit_msg:	.asciz "\r\nBit No."
.Ldot:		.asciz "."
.Lno:		.asciz "\r\n No. "
.Lresult:	.asciz " result is: "
.Ldash:		.asciz "--"
.Lunder:	.asciz "_"
.Lcrlf:		.asciz "\r\n"
.Lcorrect_msg:	.asciz "      correct result is: "
.Lmax:		.asciz "\r\nmax="
.Lfirst:	.asciz "\r\nlsb="
.Lmid:		.asciz "\r\nmid="
.Lmax_mid:	.asciz "\r\nmax mid is"
.Lerror:	.asciz "\r\nERROR: bit dly value for wrdq "
.Lexceed:	.asciz "\r\n exceed max value\r\n"

	.text
/* mc_init.S:1793-1828 saves nine 28-byte slice records. */
LEAF(a1901_ddr4_save_training)
	move	s8, ra
	PTR_LI	t0, A1901_DIMM_CACHE
	li	t1, A1901_MC_INFO_SIZE
	mul	t1, s3, t1
	daddu	t0, t0, t1
	daddiu	t0, t0, 36
	move	t1, a0
	daddiu	t3, a0, 9 * 128
1:
	lb	t2, 0x101(t1)
	sb	t2, 0(t0)
	lh	t2, 0x108(t1)
	sh	t2, 2(t0)
	ld	t2, 0x120(t1)
	sd	t2, 4(t0)
	ld	t2, 0x150(t1)
	sd	t2, 12(t0)
	ld	t2, 0x160(t1)
	sd	t2, 20(t0)
	daddiu	t0, t0, 28
	daddiu	t1, t1, 128
	bne	t1, t3, 1b
	 nop
	say .Lparam_msg
	say .Lphy_msg
	move	a6, a0
	bal	.Ldump
	 li	a7, 290
	say .Lctrl_msg
	daddiu	a6, a0, 0x1000
	bal	.Ldump
	 li	a7, 231
	jr	s8
	 nop
.Ldump:
	move	t9, ra
1:
	ld	a5, 0(a6)
	bal	a1901_uart_hex32
	 andi	a1, a6, 0xffff
	say .Laddr
	bal	a1901_uart_hex32
	 dsrl	a1, a5, 32
	hex a5
	say .Lcrlf
	daddiu	a7, a7, -1
	bnez	a7, 1b
	 daddiu	a6, a6, 8
	jr	t9
	 nop
END(a1901_ddr4_save_training)

	.section .rodata
.Lparam_msg:	.asciz "The MC param after leveling is:\r\n"
.Lphy_msg:	.asciz "PHY:\r\n"
.Lctrl_msg:	.asciz "\r\nCTRL:\r\n"
.Laddr:		.asciz ":  "
