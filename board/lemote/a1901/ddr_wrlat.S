/* SPDX-License-Identifier: GPL-2.0+ */
/* lm-a1901 loongson3A4000_mc_init.S:1083-1681, non-ECC UDIMM. */

#include <asm/asm.h>
#include <asm/regdef.h>

#define PHY_2XDLY	0x011a
#define WRITE_LATENCY	0x1065
#define CHANNEL_WIDTH	0x1203
#define CA_2T		0x1448
#define LANE_LATENCIES	0x3300

	.set noreorder

	.macro read_phy_five
	.rept 5
	ld	t0, 0(t9)
	.endr
	.endm

	.macro pattern_store off, byte
	dli	t0, (0x0101010101010101 * \byte)
	sd	t0, \off(a6)
	.endm

	.macro verify off, byte
	dli	t0, (0x0101010101010101 * \byte)
	ld	t1, \off(a7)
	bne	t1, t0, .Lrestart
	 nop
	.endm

	.macro message label
	PTR_LA	a0, \label
	bal	a1901_uart_puts
	 nop
	.endm

/* a0 is the MC exposed at the default aperture. Keep s0/s1/s3 and t8. */
LEAF(a1901_ddr4_train_wrlat)
	move	k0, ra
	move	t9, a0
	PTR_LI	a6, 0xb800000000000000
	PTR_LI	a7, 0x9000000000000000
	message .Lstart
.Lrestart:
	move	t1, t9
	daddiu	t2, t9, 9 * 0x80
1:
	lbu	t0, PHY_2XDLY(t1)
	andi	t0, t0, 0x3c
	sb	t0, PHY_2XDLY(t1)
	daddiu	t1, t1, 0x80
	bne	t1, t2, 1b
	 nop
	lbu	t0, CHANNEL_WIDTH(t9)
	li	s2, 1
	sllv	s2, s2, t0
	sd	zero, LANE_LATENCIES(t9)
	sd	zero, LANE_LATENCIES+8(t9)
	lb	t0, 0x1284(t9)	/* ECC is disabled by the admitted SPD profile. */
	move	s4, zero
	li	s6, 0xff
.Llane:
	lbu	t0, CA_2T(t9)
	sltu	t0, zero, t0
	addiu	t0, t0, 3
	sb	t0, WRITE_LATENCY(t9)
	read_phy_five
	sync
.Ltrial:
	pattern_store 0, 0x66
	pattern_store 8, 0x55
	pattern_store 16, 0x44
	pattern_store 24, 0x33
	pattern_store 32, 0x22
	pattern_store 40, 0x11
	pattern_store 48, 0x00
	pattern_store 56, 0x88
	sync
	read_phy_five
	ld	s5, 0(a7)
	sync
	sll	t1, s4, 3
	dsrlv	s5, s5, t1
	andi	s5, s5, 0xff
	lb	s7, WRITE_LATENCY(t9)
	lbu	t0, CA_2T(t9)
	sltu	t0, zero, t0
	addiu	a5, t0, 3
.Lclear:
	read_phy_five
	sync
	sb	a5, WRITE_LATENCY(t9)
	li	t0, -1
	.irp off, 0, 8, 16, 24, 32, 40, 48, 56
	sd	t0, \off(a6)
	.endr
	sync
	read_phy_five
	ld	t0, 0(a7)
	read_phy_five
	/* The empty PRINTSTR in mc_init.S:1285 is part of this loop. */
	message .Lempty
	addiu	a5, a5, 1
	sltiu	t0, a5, 17
	bnez	t0, .Lclear
	 nop
	sb	s7, WRITE_LATENCY(t9)
	li	t0, 0x66
	beq	s5, t0, .Lsave
	 nop
	lb	t1, WRITE_LATENCY(t9)
	addiu	t1, t1, 1
	sltiu	t0, t1, 17
	beqz	t0, .Lfallback
	 nop
	sb	t1, WRITE_LATENCY(t9)
	read_phy_five
	b	.Ltrial
	 nop
.Lfallback:
	message .Lerror
	li	t0, 4
	sb	t0, WRITE_LATENCY(t9)
.Lsave:
	sll	t0, s4, 3
	li	t2, 0xff
	dsllv	t2, t2, t0
	nor	t2, t2, zero
	ld	t1, LANE_LATENCIES(t9)
	and	t1, t1, t2
	lb	t2, WRITE_LATENCY(t9)
	dsllv	t2, t2, t0
	or	t1, t1, t2
	sd	t1, LANE_LATENCIES(t9)
	lb	t1, WRITE_LATENCY(t9)
	sltu	t0, t1, s6
	movn	s6, t1, t0
	addiu	s4, s4, 1
	bne	s4, s2, .Llane
	 nop
	lb	t0, 0x1284(t9)
	sb	s6, WRITE_LATENCY(t9)
	move	t1, t9
	move	t2, t9
	daddu	t3, t2, s2
1:
	lb	t0, LANE_LATENCIES(t2)
	subu	t0, t0, s6
	andi	t0, t0, 3
	lbu	a5, PHY_2XDLY(t1)
	andi	a5, a5, 0x3c
	or	t0, t0, a5
	sb	t0, PHY_2XDLY(t1)
	daddiu	t1, t1, 0x80
	daddiu	t2, t2, 1
	bne	t2, t3, 1b
	 nop
	pattern_store 0, 0x55
	pattern_store 8, 0xaa
	pattern_store 16, 0x33
	pattern_store 24, 0xcc
	pattern_store 32, 0x77
	pattern_store 40, 0x88
	pattern_store 48, 0x11
	pattern_store 56, 0xee
	verify 0, 0x55
	verify 8, 0xaa
	verify 16, 0x33
	verify 24, 0xcc
	verify 32, 0x77
	verify 40, 0x88
	verify 48, 0x11
	verify 56, 0xee
	message .Lsuccess
	move	a0, t9
	jr	k0
	 move	v0, zero
END(a1901_ddr4_train_wrlat)

	.section .rodata
.Lstart:
	.asciz "\r\nstart training of tPHY_WR\r\n"
.Lerror:
	.asciz "\r\nError in tPHY_WR training"
.Lsuccess:
	.asciz "\r\ntPHY_WRLAT training success"
.Lempty:
	.asciz ""
