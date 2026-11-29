// SPDX-License-Identifier: GPL-2.0+
/*
 * LS7A dedicated DDR3, Lemote A1901. Source references below refer to
 * PMON pmon/arch/mips/mm/loongson3C_ddr3_leveling.S unless noted.
 * The system DDR4 controllers use a separate training procedure.
 */
#include <asm/io.h>
#include <linux/bitops.h>
#include <linux/errno.h>
#include <linux/kernel.h>

#include "ls7a.h"

#define GM_MODE		0x180
#define GM_REQ		0x181
#define GM_READY	0x185
#define GM_DONE		0x186
#define GM_RESPONSE	0x187
#define GM_TAP_MASK	0x7f
#define GM_WRDQ_HALF	0x00
#define GM_WRDQS_HALF	0x01
#define GM_RDDQS_HALF	0x02
#define GM_RDOE_BEGIN	0x0e
#define GM_RDOE_END	0x0f
#define GM_GATE_TAP	0x18
#define GM_WRDQ_TAP	0x19
#define GM_WRDQS_TAP	0x1a

/* ddr_leveling_define.h:26-52. Read the configured bus width and ECC flag. */
static unsigned int gm_lanes(void __iomem *mc)
{
	u8 width = readb(mc + 0x1f2);
	u8 ecc = readb(mc + 0x252);

	return (width == 3 ? 2 : width == 7 ? 4 : 8) + (ecc & 1);
}

static void __iomem *gm_lane(void __iomem *mc, unsigned int i)
{
	return mc + 0x20 * (i + 1);
}

static int gm_wait(void __iomem *reg, bool exact)
{
	unsigned int n;

	for (n = 0; n < 0x200000; n++) {
		u8 value = readb(reg);

		if (exact ? value == 1 : value != 0)
			return 0;
	}
	return -ETIMEDOUT;
}

static int gm_sample(void __iomem *mc, unsigned int i, bool exact)
{
	int ret;

	writeb(1, mc + GM_REQ);
	writeb(0, mc + GM_REQ);
	ret = gm_wait(mc + GM_DONE, exact);
	return ret ? ret : readb(mc + GM_RESPONSE + i);
}

static void gm_write_data_phase(void __iomem *lane)
{
	u8 strobe = readb(lane + GM_WRDQS_TAP);
	u8 data = (strobe - 32) & GM_TAP_MASK;

	writeb(strobe < 64, lane + GM_WRDQS_HALF);
	writeb(data, lane + GM_WRDQ_TAP);
	writeb(data < 64, lane + GM_WRDQ_HALF);
}

static void gm_step_strobe(void __iomem *lane, int step)
{
	writeb((readb(lane + GM_WRDQS_TAP) + step) & GM_TAP_MASK, lane + GM_WRDQS_TAP);
	gm_write_data_phase(lane);
}

/* Lines 533-573. Adjust each boundary in a separate pass over the lanes. */
static void gm_strobe_boundaries(void __iomem *mc)
{
	static const u8 low[] = {120, 24, 56, 88};
	static const u8 high[] = {8, 40, 72, 104};
	unsigned int i, b, n;

	for (b = 0; b < ARRAY_SIZE(low); b++) {
		n = gm_lanes(mc);
		for (i = 0; i < n; i++) {
			void __iomem *lane = gm_lane(mc, i);
			u8 pos = readb(lane + GM_WRDQS_TAP);

			if (pos > low[b] && pos < high[b]) {
				writeb(pos & 8 ? low[b] : high[b], lane + GM_WRDQS_TAP);
				gm_write_data_phase(lane);
			}
		}
	}
}

/* Lines 183-754,1204-1215. A1901 uses the unbuffered write-data ordering. */
static int gm_write_level(void __iomem *mc)
{
	unsigned int count = gm_lanes(mc), i, step, stable, edge;
	bool delayed = false;
	int value;

	for (i = 0; i < count; i++)
		writeb(0, gm_lane(mc, i) + GM_WRDQS_TAP);
	writeb(1, mc + GM_MODE);
	if (gm_wait(mc + GM_READY, false))
		return -ETIMEDOUT;
	count = gm_lanes(mc);
	for (i = 0; i < count; i++) {
		for (step = 0; step <= 0x500; step++) {
			value = gm_sample(mc, i, false);
			if (value < 0)
				return value;
			if (!(value & 1))
				break;
			gm_step_strobe(gm_lane(mc, i), 1);
		}
		if (step > 0x500)
			return -ETIMEDOUT;
	}
	count = gm_lanes(mc);
	for (i = 0; i < count; i++)
		gm_step_strobe(gm_lane(mc, i), 16);
	count = gm_lanes(mc);
	for (i = 0; i < count; i++) {
		stable = 0;
		for (step = 0; step <= 0x500; step++) {
			value = gm_sample(mc, i, false);
			if (value < 0)
				return value;
			stable = value & 1 ? stable + 1 : 0;
			if (stable == 6)
				break;
			gm_step_strobe(gm_lane(mc, i), 1);
		}
		if (step > 0x500)
			return -ETIMEDOUT;
		gm_step_strobe(gm_lane(mc, i), -5);
	}
	gm_strobe_boundaries(mc);
	count = gm_lanes(mc);
	for (i = 0; i < count; i++)
		gm_write_data_phase(gm_lane(mc, i));

	/* The soldered GMEM uses the unbuffered lane order. */
	count = gm_lanes(mc);
	for (edge = 1; edge < count; edge++)
		if (readb(gm_lane(mc, edge - 1)) && !readb(gm_lane(mc, edge)))
			break;
	if (edge != 8) {
		for (i = 1; i < count; i++) {
			void __iomem *reg = gm_lane(mc, i) + 0x10;
			u64 val = readq(reg) & ~GENMASK_ULL(39, 32);

			if (i >= edge) {
				val |= BIT_ULL(32);
				delayed = true;
			}
			writeq(val, reg);
		}
	}
	if (delayed || (readq(gm_lane(mc, 0)) & 0xff)) {
		writeq(readq(mc + 0x1c0) - 1, mc + 0x1c0);
		writeq(readq(mc + 0x1d0) - BIT_ULL(32), mc + 0x1d0);
	}
	writeq(readq(mc + GM_MODE) & ~0xffULL, mc + GM_MODE);
	return 0;
}

static int gm_delta(void __iomem *reg, int delta)
{
	int val = (signed char)readb(reg) + delta;

	writeb(val, reg);
	return val;
}

/* Read-enable timing uses eight physical slices plus the optional ECC slice.
 * PMON ddr_leveling_define.h:130-193 couples their coarse tap to TRDDATA.
 */
static int gm_adjust_coarse(void __iomem *mc, int val, int step)
{
	unsigned int n, i;

	if (val != (step > 0 ? 4 : 0))
		return val;
	n = 8 + (readb(mc + 0x252) & 1);
	for (i = 0; i < n; i++) {
		gm_delta(gm_lane(mc, i) + GM_RDOE_END, -step);
		gm_delta(gm_lane(mc, i) + GM_RDOE_BEGIN, -step);
	}
	return gm_delta(mc + 0x1c0, step);
}

static int gm_reset(void __iomem *mc)
{
	writeb(0, mc + 0x18);
	writeb(1, mc + 0x18);
	return gm_wait(mc + 0x163, false);
}

static int gm_gate_step(void __iomem *mc, void __iomem *lane, int delta,
			bool end_first, bool reread)
{
	int val = ((readb(lane + GM_GATE_TAP) & GM_TAP_MASK) + delta);
	int step = val < 0 ? -1 : 1;

	writeb(val & GM_TAP_MASK, lane + GM_GATE_TAP);
	if (val < 0 || val > GM_TAP_MASK) {
		gm_delta(lane + (end_first ? GM_RDOE_END : GM_RDOE_BEGIN), step);
		val = gm_delta(lane + (end_first ? GM_RDOE_BEGIN : GM_RDOE_END), step);
		if (reread)
			val = (signed char)readb(lane + GM_RDOE_END);
		val = gm_adjust_coarse(mc, val, step);
	}
	return val;
}

/* Lines 1471-1554 and 1574-1708. Require six consecutive nonzero samples. */
static int gm_gate_edge(void __iomem *mc, unsigned int i, bool high)
{
	void __iomem *lane = gm_lane(mc, i);
	unsigned int n, stable = 0;
	int resp;

	for (n = 0; n < 0x502; n++) {
		resp = gm_sample(mc, i, false);
		if (resp < 0)
			return resp;
		if (!high && !(resp & 3))
			return 0;
		stable = resp & 3 ? stable + 1 : 0;
		if (high && stable == 6) {
			int tap = readb(lane + GM_GATE_TAP) & GM_TAP_MASK;

			if (tap >= 5) {
				writeb(tap - 5, lane + GM_GATE_TAP);
			} else {
				tap = readb(lane + GM_GATE_TAP);
				writeb(tap + 128 - 5, lane + GM_GATE_TAP);
				gm_delta(lane + GM_RDOE_BEGIN, -1);
				gm_adjust_coarse(mc, gm_delta(lane + GM_RDOE_END, -1), -1);
			}
			return 0;
		}
		gm_gate_step(mc, lane, 1, false, false);
	}
	return -ETIMEDOUT;
}

static void gm_preamble_rescan_step(void __iomem *mc, void __iomem *lane)
{
	unsigned int tap = (readb(lane + GM_GATE_TAP) + 1) & GM_TAP_MASK;

	writeb(tap, lane + GM_GATE_TAP);
	if (!tap) {
		writeq(readq(lane + 8) + 0x0101000000000000ULL, lane + 8);
		gm_adjust_coarse(mc, (signed char)readb(lane + GM_RDOE_END), 1);
		writeq(readq(lane + 16) + 0x1010000, lane + 16);
	}
}

/* Lines 1719-2250. Check the preamble and re-scan both edges on rejection. */
static int gm_preamble(void __iomem *mc, unsigned int i)
{
	void __iomem *lane = gm_lane(mc, i);
	unsigned int attempt, count, n, margin, streak;
	int tap, val, resp;

	for (attempt = 0; attempt <= 11; attempt++) {
		/* 3A4000 A1901 uses the 96-tap preamble for either GMEM revision. */
		readb(mc);
		if ((signed char)readb(lane + GM_RDOE_END) >= 4)
			writeb(3, lane + GM_RDOE_END);
		if ((signed char)readb(lane + GM_RDOE_BEGIN) >= 4)
			writeb(3, lane + GM_RDOE_BEGIN);
		gm_gate_step(mc, lane, -96, true, false);
		for (n = 0; n < 2; n++) {
			writeb(1, mc + GM_REQ);
			writeb(0, mc + GM_REQ);
		}
		margin = 90;
		streak = 0;
		for (count = 0; count < 0x502; count++) {
			resp = gm_sample(mc, i, true);
			if (resp < 0)
				return resp;
			if (margin > 1)
				margin--;
			streak = resp & 3 ? streak + 1 : 0;
			if (streak == 5)
				break;
			gm_gate_step(mc, lane, 1, false, true);
		}
		if (count == 0x502)
			return -ETIMEDOUT;
		if (margin == 1)
			break;
		/* PMON leaves the retry loop before changing the lane on retry 12. */
		if (attempt > 10)
			return -ERANGE;
		gm_delta(lane + GM_RDOE_BEGIN, -1);
		val = gm_delta(lane + GM_RDOE_END, -1);
		if (!val)
			gm_adjust_coarse(mc, val, -1);
		for (n = 0; n < 2; n++) {
			for (count = 0; count < 0x502; count++) {
				resp = gm_sample(mc, i, true);
				if (resp < 0)
					return resp;
				if (!!(resp & 3) == !!n)
					break;
				gm_preamble_rescan_step(mc, lane);
			}
			if (count == 0x502)
				return -ETIMEDOUT;
		}
	}
	if (attempt == 12)
		return -ETIMEDOUT;
	val = (signed char)readb(lane + GM_RDOE_END);
	if (val >= 4) {
		writeb(val - 4, lane + GM_RDOE_END);
		writeb(val - 4, lane + GM_RDOE_BEGIN);
		gm_adjust_coarse(mc, val - 4, -1);
	}
	tap = readb(lane + GM_GATE_TAP) & GM_TAP_MASK;
	if (tap < 4) {
		writeb(tap + 128 - 4, lane + GM_GATE_TAP);
		gm_delta(lane + GM_RDOE_END, -1);
		tap = gm_adjust_coarse(mc, gm_delta(lane + GM_RDOE_BEGIN, -1), -1);
	}
	writeb(tap - 4, lane + GM_GATE_TAP);
	return gm_reset(mc);
}

/* Lines 1216-1287 and 2255-2383. Program the read gate and half-cycle bits. */
static int gm_gate_level(void __iomem *mc)
{
	unsigned int i, n;
	int tap, phase, ret;

	writeb(readb(mc + 0x169), mc + 0x16a);
	for (i = 0; i < 2; i++) {
		ret = gm_reset(mc);
		if (ret)
			return ret;
	}
	n = gm_lanes(mc);
	for (i = 0; i < n; i++)
		writeb(0, gm_lane(mc, i) + GM_GATE_TAP);
	writeb(2, mc + GM_MODE);
	ret = gm_wait(mc + GM_READY, true);
	if (ret)
		return ret;
	n = gm_lanes(mc);
	for (i = 0; i < n; i++) {
		ret = gm_gate_edge(mc, i, false);
		if (ret)
			return ret;
	}
	ret = gm_reset(mc);
	if (ret)
		return ret;
	n = gm_lanes(mc);
	for (i = 0; i < n; i++) {
		ret = gm_gate_edge(mc, i, true);
		if (ret)
			return ret;
	}
	n = gm_lanes(mc);
	for (i = 0; i < n; i++) {
		ret = gm_preamble(mc, i);
		if (ret)
			return ret;
	}
	n = gm_lanes(mc);
	for (i = 0; i < n; i++) {
		void __iomem *lane = gm_lane(mc, i);

		tap = readb(lane + GM_GATE_TAP);
		phase = (tap + readb(lane + GM_WRDQ_TAP)) & GM_TAP_MASK;
		writeb(phase >= 0x3a || phase < 0x10, lane + GM_RDDQS_HALF);
	}
	ret = gm_reset(mc);
	if (ret)
		return ret;
	n = gm_lanes(mc);
	for (i = 0; i < n; i++)
		gm_gate_step(mc, gm_lane(mc, i), -32, false, false);
	return 0;
}

/* Lines 2927-2995. Derive ODT enable and delay from each lane's read enables. */
static void gm_odt(void __iomem *lane)
{
	unsigned int tap;

	if (!readb(lane + GM_RDOE_BEGIN)) {
		writeb(0, lane + 18);
		writeb(0, lane + 16);
	} else {
		tap = readb(lane + 12);
		if (tap < 2) {
			writeb(tap + 2, lane + 16);
			writeb(readb(lane + GM_RDOE_BEGIN) - 1, lane + 18);
		} else {
			writeb(readb(lane + 12) - 2, lane + 16);
			writeb(readb(lane + GM_RDOE_BEGIN), lane + 18);
		}
	}
	if (readb(lane + GM_RDOE_END) == 3) {
		writeb(3, lane + 19);
		writeb(3, lane + 17);
	} else {
		tap = readb(lane + 13);
		if (tap < 2) {
			writeb(tap + 2, lane + 17);
			writeb(readb(lane + GM_RDOE_END), lane + 19);
		} else {
			writeb(readb(lane + 13) - 2, lane + 17);
			writeb(readb(lane + GM_RDOE_END) + 1, lane + 19);
		}
	}
}

/* Lines 3005-3040,3195-3202. Restart once after leaving leveling mode. */
static int gm_restart_controller(void __iomem *mc)
{
	unsigned int i;

	clrbits_le64(mc + GM_MODE, 0xff);
	clrbits_le64(mc + 0x18, 0xff);
	clrsetbits_le64(mc + 0x18, 0xff, 1);
	for (i = 0; i < 0x200000; i++)
		if (readq(mc + 0x160) & GENMASK_ULL(31, 24))
			break;
	if (i == 0x200000)
		return -ETIMEDOUT;
	writeb(1, mc + 0x19);
	writeb(0, mc + 7);
	return 0;
}

int a1901_gmem_train(void __iomem *mc)
{
	unsigned int i, n;
	int ret;

	for (i = 0; i < 0x200000; i++)
		if (readq(mc + 0x160) & GENMASK_ULL(31, 24))
			break;
	if (i == 0x200000)
		return -ETIMEDOUT;
	ret = gm_write_level(mc);
	if (!ret)
		ret = gm_gate_level(mc);
	if (!ret) {
		n = gm_lanes(mc);
		for (i = 0; i < n; i++)
			gm_odt(gm_lane(mc, i));
		clrbits_le64(mc + GM_MODE, 0xff);
	}
	/* A rejected preamble reaches the same controller restart in PMON. */
	if (ret && ret != -ERANGE)
		return ret;
	return gm_restart_controller(mc);
}
