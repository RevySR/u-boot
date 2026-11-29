/* SPDX-License-Identifier: GPL-2.0+ */
/* lm-a1901 selects UPI9212S_V on CPU I2C0. Byte transfers follow
 * ls3a4000_vctrl.S:56-86, 89-222, 224-354 and 392-501.
 */
#include <asm/asm.h>
#include <asm/regdef.h>
#include <linux/errno.h>

#define I2C0	0x900000001fe00120
#define UPI_WR	0x4a
#define UPI_RD	0x4b

	.set noreorder
	.macro i2c_init
	dli	t0, I2C0
	lbu	t1, 2(t0)
	li	t2, ~0x80
	and	t1, t1, t2
	sb	t1, 2(t0)
	li	t1, 0x53
	sb	t1, 0(t0)
	li	t1, 2
	sb	t1, 1(t0)
	lbu	t1, 2(t0)
	ori	t1, t1, 0x80
	sb	t1, 2(t0)
	.endm

	.macro wait_bit bit, error
	li	t2, 0x10000
1:	lbu	t1, 4(t0)
	andi	t3, t1, \bit
	beqz	t3, 2f
	 addiu	t2, t2, -1
	bnez	t2, 1b
	 nop
	b	\error
	 li	v0, -ETIMEDOUT
2:
	.endm

	.macro send value, cmd, error
	li	t1, \value
	sb	t1, 3(t0)
	li	t1, \cmd
	sb	t1, 4(t0)
	wait_bit 2, \error
	andi	t1, t1, 0x80
	bnez	t1, \error
	 li	v0, -ENXIO
	.endm

	.macro stop error
	li	t1, 0x40
	sb	t1, 4(t0)
	wait_bit 0x40, \error
	.endm

	.macro write_reg reg, value
	send	UPI_WR, 0x90, .Lpower_abort
	send	\reg, 0x10, .Lpower_abort
	send	\value, 0x10, .Lpower_abort
	stop	.Lpower_return
	.endm

/* Returns the controller's programmed VID word, or a negative errno. */
LEAF(a1901_core_vid)
	i2c_init
	send	UPI_WR, 0x90, .Lvid_abort
	send	0x30, 0x10, .Lvid_abort
	send	UPI_RD, 0x90, .Lvid_abort
	li	t1, 0x20
	sb	t1, 4(t0)
	wait_bit 2, .Lvid_abort
	lbu	v1, 3(t0)
	li	t1, 0x28
	sb	t1, 4(t0)
	wait_bit 2, .Lvid_abort
	lbu	v0, 3(t0)
	sll	v0, v0, 8
	or	v0, v0, v1
.Lvid_abort:
	stop	.Lvid_return
.Lvid_return:
	jr	ra
	 nop
END(a1901_core_vid)

/* Set the board's documented VID before enabling its 1.8 GHz core PLL. */
LEAF(a1901_core_power)
	i2c_init
	write_reg 0x39, 0x94
	write_reg 0x3c, 0x1f
	write_reg 0x30, 0x9e
	b	a1901_core_vid
	 nop
.Lpower_abort:
	stop	.Lpower_return
.Lpower_return:
	jr	ra
	 nop
END(a1901_core_power)
