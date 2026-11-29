// SPDX-License-Identifier: GPL-2.0-only

#include <asm/io.h>
#include <linux/bitfield.h>
#include <linux/bitops.h>
#include <linux/errno.h>
#include <linux/kernel.h>
#include <linux/sizes.h>

#include "ddr.h"

#define SG2002_PACKAGE_INFO	((void __iomem *)0x03000004UL)
#define SG2002_PACKAGE_TYPE	GENMASK(30, 28)
#define SG2002_PACKAGE_NY_2G_BGA	0
#define SG2002_PACKAGE_NY_2G_QFN	5
#define DDR_PHY_BASE		((void __iomem *)0x08000000UL)
#define DDR_CTRL_BASE		((void __iomem *)0x08004000UL)
#define DDR_PHY_APB_BASE	((void __iomem *)0x08006000UL)
#define DDR_TOP_BASE		((void __iomem *)0x0800a000UL)
#define DDR_SSC_BASE		((void __iomem *)0x03002900UL)

#define DDR_PLL_DIV_RESET	0x04
#define DDR_PLL_CONTROL		0x0c
#define DDR_PLL_STATUS		0x10
#define DDR_PLL_LOCKED		BIT(15)
#define DDR_PLL_MASTER_RESET	BIT(7)

struct ddr_reg {
	u16 offset;
	u32 value;
};

/*
 * Board DDR3-1866 x16 profile from Milk-V SDK v2 revision 6f8962c394dd,
 * fsbl/plat/cv181x/ddr/ddr_config/ddr3_1866_x16/ddrc_init.c.
 * Keep the register order through controller reset release.
 */
static const struct ddr_reg ddr3_1866_controller[] = {
	{ 0x00c, 0x63746371 },
	{ 0x044, 0x00000000 },
	{ 0x148, 0x999f0000 },
	{ 0x000, 0x81041401 },
	{ 0x030, 0x00000000 },
	{ 0x034, 0x00930001 },
	{ 0x038, 0x00020000 },
	{ 0x050, 0x00201070 },
	{ 0x060, 0x00000000 },
	{ 0x064, 0x007100a4 },
	{ 0x0c0, 0x00000000 },
	{ 0x0c4, 0x00000000 },
	{ 0x0d0, 0x000100e5 },
	{ 0x0d4, 0x006a0000 },
	{ 0x0dc, 0x1f140040 },
	{ 0x0e0, 0x00600000 },
	{ 0x0e4, 0x000b03bf },
	{ 0x100, 0x0e111f10 },
	{ 0x104, 0x00030417 },
	{ 0x108, 0x0507060a },
	{ 0x10c, 0x00002007 },
	{ 0x110, 0x07020307 },
	{ 0x114, 0x05050303 },
	{ 0x120, 0x00000907 },
	{ 0x13c, 0x00000000 },
	{ 0x180, 0xc0960026 },
	{ 0x184, 0x00000001 },
	{ 0x190, 0x048a8305 },
	{ 0x194, 0x00070202 },
	{ 0x198, 0x07c13121 },
	{ 0x19c, 0x00000021 },
	{ 0x1a0, 0xc0400018 },
	{ 0x1a4, 0x00fe00ff },
	{ 0x1a8, 0x80000000 },
	{ 0x1b0, 0x000002c1 },
	{ 0x1c0, 0x00000001 },
	{ 0x1c4, 0x00000001 },
	{ 0x200, 0x00001f1f },
	{ 0x204, 0x00070707 },
	{ 0x208, 0x00000000 },
	{ 0x20c, 0x1f000000 },
	{ 0x210, 0x00001f1f },
	{ 0x214, 0x060f0606 },
	{ 0x218, 0x06060606 },
	{ 0x21c, 0x00000606 },
	{ 0x220, 0x00003f3f },
	{ 0x224, 0x06060606 },
	{ 0x228, 0x06060606 },
	{ 0x22c, 0x001f1f06 },
	{ 0x240, 0x08000610 },
	{ 0x244, 0x00000000 },
	{ 0x250, 0x00003f85 },
	{ 0x254, 0x00000000 },
	{ 0x25c, 0x100000f0 },
	{ 0x264, 0x100000f0 },
	{ 0x26c, 0x100000f0 },
	{ 0x300, 0x00000000 },
	{ 0x304, 0x00000000 },
	{ 0x30c, 0x00000000 },
	{ 0x320, 0x00000001 },
	{ 0x36c, 0x00000000 },
	{ 0x400, 0x00000011 },
	{ 0x404, 0x00006000 },
	{ 0x408, 0x00006000 },
	{ 0x490, 0x00000001 },
	{ 0x494, 0x00000007 },
	{ 0x498, 0x0000006a },
	{ 0x49c, 0x00000e07 },
	{ 0x4a0, 0x01a801a8 },
	{ 0x4b4, 0x00006000 },
	{ 0x4b8, 0x00006000 },
	{ 0x540, 0x00000001 },
	{ 0x544, 0x00000007 },
	{ 0x548, 0x0000006a },
	{ 0x54c, 0x00000e07 },
	{ 0x550, 0x01a801a8 },
	{ 0x564, 0x00006000 },
	{ 0x568, 0x00006000 },
	{ 0x5f0, 0x00000001 },
	{ 0x5f4, 0x00000007 },
	{ 0x5f8, 0x0000006a },
	{ 0x5fc, 0x00000e07 },
	{ 0x600, 0x01a801a8 },
};

/* DDR3-1866 x16 PHY profile and 2 Gb NY package routing from SDK v2. */
static const struct ddr_reg ddr3_1866_phy[] = {
	{ 0x0000, 0x03020100 },
	{ 0x0004, 0x07060504 },
	{ 0x0008, 0x0b0a0908 },
	{ 0x000c, 0x0f0e0d0c },
	{ 0x0010, 0x13121110 },
	{ 0x0014, 0x00161514 },
	{ 0x0018, 0x00000000 },
	{ 0x001c, 0x00000100 },
	{ 0x0020, 0x76543210 },
	{ 0x0024, 0x00000008 },
	{ 0x0028, 0x76543210 },
	{ 0x002c, 0x00000008 },
	{ 0x0040, 0x00000000 },
	{ 0x0044, 0x007f000d },
	{ 0x0048, 0x00000000 },
	{ 0x004c, 0x00000008 },
	{ 0x0050, 0x00000006 },
	{ 0x0054, 0x0c000b00 },
	{ 0x0058, 0x0916004f },
	{ 0x005c, 0x00000000 },
	{ 0x0060, 0x04000370 },
	{ 0x0064, 0x0d000a00 },
	{ 0x0068, 0x00800000 },
	{ 0x0070, 0x00000108 },
	{ 0x0074, 0x00072000 },
	{ 0x0080, 0x1f00e000 },
	{ 0x0084, 0x010b0c0a },
	{ 0x0088, 0x0a010114 },
	{ 0x008c, 0xaaaa008f },
	{ 0x0090, 0x00003800 },
	{ 0x0094, 0x00000801 },
	{ 0x00a0, 0x07400540 },
	{ 0x00a4, 0x01420504 },
	{ 0x00a8, 0x0055000a },
	{ 0x00ac, 0x00553c5a },
	{ 0x00b0, 0x00aaa5c3 },
	{ 0x00b4, 0x00aaf0f0 },
	{ 0x00b8, 0x1e000f0f },
	{ 0x00bc, 0x00083e13 },
	{ 0x00f0, 0x00000000 },
	{ 0x00f4, 0x00030033 },
	{ 0x00f8, 0x0021002c },
	{ 0x00fc, 0x00370016 },
	{ 0x0100, 0x04000000 },
	{ 0x0104, 0x00000000 },
	{ 0x010c, 0x00000000 },
	{ 0x0110, 0x00000000 },
	{ 0x0114, 0x00000000 },
	{ 0x0118, 0x00000000 },
	{ 0x011c, 0x00006a10 },
	{ 0x0120, 0x00000000 },
	{ 0x0124, 0xfffffef7 },
	{ 0x0128, 0x0000001f },
	{ 0x012c, 0x00000001 },
	{ 0x0130, 0x00000101 },
	{ 0x0134, 0x00000100 },
	{ 0x0138, 0x00000014 },
	{ 0x0140, 0x00000000 },
	{ 0x0144, 0x00000000 },
	{ 0x0148, 0x00000808 },
	{ 0x014c, 0x00000000 },
	{ 0x0150, 0x00000005 },
	{ 0x0154, 0x00000101 },
	{ 0x0158, 0x00000000 },
	{ 0x015c, 0x00000000 },
	{ 0x0164, 0x00000000 },
	{ 0x0168, 0x00333331 },
	{ 0x016c, 0x00000000 },
	{ 0x0170, 0x00000000 },
	{ 0x0174, 0x00000100 },
	{ 0x0180, 0x00020010 },
	{ 0x0184, 0x00000000 },
	{ 0x0188, 0x00000000 },
	{ 0x018c, 0x00090400 },
	{ 0x0190, 0x0002120e },
	{ 0x0200, 0x00000000 },
	{ 0x0204, 0x00000440 },
	{ 0x0208, 0x00000000 },
	{ 0x0220, 0x00000000 },
	{ 0x0224, 0x00000440 },
	{ 0x0228, 0x00000000 },
	{ 0x0400, 0x00000000 },
	{ 0x0404, 0x00000000 },
	{ 0x0408, 0x00000000 },
	{ 0x040c, 0x00000000 },
	{ 0x0410, 0x00100000 },
	{ 0x0414, 0x00100000 },
	{ 0x0418, 0x00000002 },
	{ 0x041c, 0x00004040 },
	{ 0x0500, 0x00001001 },
	{ 0x0504, 0x00100000 },
	{ 0x0508, 0x00000000 },
	{ 0x050c, 0x00000000 },
	{ 0x0510, 0x00000004 },
	{ 0x0514, 0x00000000 },
	{ 0x0518, 0x00000000 },
	{ 0x051c, 0x00000000 },
	{ 0x0520, 0x00000003 },
	{ 0x0540, 0x00001001 },
	{ 0x0544, 0x00100000 },
	{ 0x0548, 0x00000000 },
	{ 0x054c, 0x00000000 },
	{ 0x0550, 0x00000004 },
	{ 0x0554, 0x00000000 },
	{ 0x0558, 0x00000000 },
	{ 0x055c, 0x00000000 },
	{ 0x0560, 0x00000003 },
	{ 0x0900, 0x00000400 },
	{ 0x092c, 0x00000400 },
	{ 0x0930, 0x00000400 },
	{ 0x0934, 0x00000400 },
	{ 0x0938, 0x00000400 },
	{ 0x0940, 0x00000000 },
	{ 0x0970, 0x00000000 },
	{ 0x0974, 0x00000000 },
	{ 0x0978, 0x00000000 },
	{ 0x097c, 0x08080404 },
	{ 0x0980, 0x08080808 },
	{ 0x0a00, 0x06400640 },
	{ 0x0a04, 0x06400640 },
	{ 0x0a08, 0x06400640 },
	{ 0x0a0c, 0x06400640 },
	{ 0x0a10, 0x00000640 },
	{ 0x0a14, 0x0b000000 },
	{ 0x0a18, 0x0a000900 },
	{ 0x0a1c, 0x00040600 },
	{ 0x0a20, 0x00400040 },
	{ 0x0a24, 0x00400040 },
	{ 0x0a28, 0x00400040 },
	{ 0x0a2c, 0x00400040 },
	{ 0x0a30, 0x00000040 },
	{ 0x0a34, 0x00000000 },
	{ 0x0a38, 0x00000808 },
	{ 0x0a3c, 0x08080808 },
	{ 0x0a40, 0x06400640 },
	{ 0x0a44, 0x06400640 },
	{ 0x0a48, 0x06400640 },
	{ 0x0a4c, 0x06400640 },
	{ 0x0a50, 0x00000640 },
	{ 0x0a54, 0x0b000000 },
	{ 0x0a58, 0x0a000900 },
	{ 0x0a5c, 0x00040600 },
	{ 0x0a60, 0x00400040 },
	{ 0x0a64, 0x00400040 },
	{ 0x0a68, 0x00400040 },
	{ 0x0a6c, 0x00400040 },
	{ 0x0a70, 0x00000040 },
	{ 0x0a74, 0x00000000 },
	{ 0x0a78, 0x00000808 },
	{ 0x0a7c, 0x08080808 },
	{ 0x0b00, 0x00000000 },
	{ 0x0b04, 0x00000000 },
	{ 0x0b08, 0x00404000 },
	{ 0x0b0c, 0x00000a00 },
	{ 0x0b10, 0x00000000 },
	{ 0x0b14, 0x00080e0e },
	{ 0x0b18, 0x00000000 },
	{ 0x0b1c, 0x00000000 },
	{ 0x0b20, 0x40400000 },
	{ 0x0b24, 0x00100010 },
	{ 0x0b30, 0x00000000 },
	{ 0x0b34, 0x00000000 },
	{ 0x0b38, 0x00404000 },
	{ 0x0b3c, 0x00000a00 },
	{ 0x0b40, 0x00000000 },
	{ 0x0b44, 0x00080e0e },
	{ 0x0b48, 0x00000000 },
	{ 0x0b4c, 0x00000000 },
	{ 0x0b50, 0x40400000 },
	{ 0x0b54, 0x00100010 },
};

static const struct ddr_reg ddr3_ny_2g_routing[] = {
	{ 0x0000, 0x08070d09 },
	{ 0x0004, 0x0605020b },
	{ 0x0008, 0x14040100 },
	{ 0x000c, 0x15030e0c },
	{ 0x0010, 0x0a0f1213 },
	{ 0x0014, 0x00111016 },
	{ 0x0018, 0x00000000 },
	{ 0x001c, 0x00000100 },
	{ 0x0020, 0x82135764 },
	{ 0x0024, 0x00000000 },
	{ 0x0028, 0x67513028 },
	{ 0x002c, 0x00000004 },
};

/* PHY electrical tuning from the SDK DDR3-1866 x16 profile. */
static const struct ddr_reg ddr3_1866_tuning[] = {
	{ 0x0150, 0x00000005 },
	{ 0x097c, 0x08080404 },
	{ 0x0980, 0x08080808 },
	{ 0x0a38, 0x00000606 },
	{ 0x0a3c, 0x06060606 },
	{ 0x0a78, 0x00000606 },
	{ 0x0a7c, 0x06060606 },
	{ 0x0b24, 0x00100010 },
	{ 0x0b54, 0x00100010 },
	{ 0x0410, 0x00120002 },
	{ 0x0414, 0x00100002 },
	{ 0x0a00, 0x06430643 },
	{ 0x0a04, 0x06430643 },
	{ 0x0a08, 0x06430643 },
	{ 0x0a0c, 0x06430643 },
	{ 0x0a10, 0x00000643 },
	{ 0x0a14, 0x0a7e007e },
	{ 0x0a40, 0x06480648 },
	{ 0x0a44, 0x06480648 },
	{ 0x0a48, 0x06480648 },
	{ 0x0a4c, 0x06480648 },
	{ 0x0a50, 0x00000648 },
	{ 0x0a54, 0x0a7e007e },
	{ 0x0500, 0x00041001 },
	{ 0x0540, 0x00041001 },
	{ 0x0504, 0x00100000 },
	{ 0x0544, 0x00100000 },
	{ 0x0138, 0x00000014 },
	{ 0x0b00, 0x00020402 },
	{ 0x0b04, 0x05020401 },
	{ 0x0b08, 0x00313902 },
	{ 0x0b30, 0x06000100 },
	{ 0x0b34, 0x02010303 },
	{ 0x0b38, 0x00323900 },
	{ 0x0b0c, 0x00000a14 },
	{ 0x0b3c, 0x00000a14 },
	{ 0x0930, 0x04000400 },
	{ 0x0934, 0x04000400 },
};

static void ddr_write_profile(void __iomem *base,
			      const struct ddr_reg *regs, unsigned int count)
{
	for (unsigned int i = 0; i < count; i++)
		writel(regs[i].value, base + regs[i].offset);
}

/* The SG2002 machine timer runs at 25 MHz before DDR is available. */
#define DDR_TICKS_PER_US	25
#define DDR_WAIT_TICKS		(10000 * DDR_TICKS_PER_US)

static u64 ddr_ticks(void)
{
	u64 ticks;

	asm volatile("rdtime %0" : "=r" (ticks));
	return ticks;
}

static int ddr_wait(void __iomem *reg, u32 mask, u32 expected)
{
	u64 start = ddr_ticks();

	do {
		if ((readl(reg) & mask) == expected)
			return 0;
	} while (ddr_ticks() - start < DDR_WAIT_TICKS);

	return -ETIMEDOUT;
}

static void ddr3_configure_ssc(void)
{
	const u32 rate_div16 = 1866 >> 4;
	const u32 span = rate_div16 * 250 / 100;
	u32 feedback;

	/*
	 * Match the SDK's integer formula, including its truncation.
	 * The numerator needs 64 bits at the source PLL rate.
	 */
	feedback = (752ULL << 26) / rate_div16;
	writel(feedback, DDR_SSC_BASE + 0x54);
	writel(span, DDR_SSC_BASE + 0x58);
	writel((u64)feedback * 15 / (span * 1000), DDR_SSC_BASE + 0x5c);
	clrsetbits_le32(DDR_SSC_BASE + 0x50, GENMASK(6, 0),
			(~readl(DDR_SSC_BASE + 0x50) & BIT(0)) | BIT(5));
}

static int ddr3_pll_init(void)
{
	writel(0, DDR_PHY_APB_BASE + 0x28);
	writel(0x00080001, DDR_PHY_APB_BASE + 0x54);
	writel(0x01010808, DDR_PHY_APB_BASE + 0x58);
	ddr3_configure_ssc();

	clrsetbits_le32(DDR_PHY_APB_BASE + DDR_PLL_CONTROL, GENMASK(15, 0), 0x030b);
	clrbits_le32(DDR_PHY_APB_BASE + DDR_PLL_STATUS, GENMASK(7, 0));
	writel(1, DDR_PHY_APB_BASE + DDR_PLL_DIV_RESET);
	setbits_le32(DDR_PHY_APB_BASE + DDR_PLL_CONTROL, DDR_PLL_MASTER_RESET);

	return ddr_wait(DDR_PHY_APB_BASE + DDR_PLL_STATUS,
			DDR_PLL_LOCKED, DDR_PLL_LOCKED);
}

#define PHY_PLL_SPEED		0x4c
#define PHY_PLL_SPEED_CHANGE	BIT(0)
#define PHY_PLL_SPEED_CURRENT	GENMASK(5, 4)
#define PHY_PLL_SPEED_NEXT	GENMASK(9, 8)
#define PHY_PLL_LOW_SPEED	BIT(13)
#define PHY_PLL_HALF_SPEED	BIT(14)
#define PHY_PLL_DQS_RESET	0x08
#define PHY_DLL_CALIBRATE	0x40
#define PHY_DLL_START		(BIT(1) | BIT(17))
#define PHY_DLL_STATUS		0x3014
#define PHY_DLL_DONE		BIT(16)
#define CTRL_SWCTL		0x320
#define CTRL_DFIMISC		0x1b0
#define CTRL_DFI_START		BIT(5)
#define CTRL_DFISTAT		0x1bc
#define CTRL_DFI_DONE		BIT(0)
#define CTRL_STAT		0x04
#define CTRL_MODE		GENMASK(2, 0)
#define CTRL_MODE_NORMAL	1

static int ddr_phy_switch_clock(void)
{
	u32 speed = 0;
	u32 next, current;

	writel(0, DDR_PHY_APB_BASE + DDR_PLL_DIV_RESET);
	writel(0, DDR_PHY_APB_BASE + PHY_PLL_DQS_RESET);
	clrbits_le32(DDR_PHY_APB_BASE + DDR_PLL_CONTROL, DDR_PLL_MASTER_RESET);

	/* Preserve the SDK's six APB reads after resetting the dividers. */
	for (unsigned int i = 0; i < 6; i++)
		speed = readl(DDR_PHY_APB_BASE + PHY_PLL_SPEED);
	if (speed & PHY_PLL_SPEED_CHANGE) {
		next = FIELD_GET(PHY_PLL_SPEED_NEXT, speed);
		current = FIELD_GET(PHY_PLL_SPEED_CURRENT, speed);
		if (next > 2)
			return -EINVAL;

		speed &= ~(PHY_PLL_SPEED_CURRENT | PHY_PLL_SPEED_NEXT);
		speed |= FIELD_PREP(PHY_PLL_SPEED_CURRENT, next) |
			 FIELD_PREP(PHY_PLL_SPEED_NEXT, current);
		writel(speed, DDR_PHY_APB_BASE + PHY_PLL_SPEED);
		switch (next) {
		case 0:
			setbits_le32(DDR_PHY_APB_BASE + DDR_PLL_CONTROL,
				     PHY_PLL_LOW_SPEED);
			break;
		case 1:
			setbits_le32(DDR_PHY_APB_BASE + DDR_PLL_CONTROL,
				     PHY_PLL_HALF_SPEED);
			break;
		case 2:
			clrbits_le32(DDR_PHY_APB_BASE + DDR_PLL_CONTROL,
				     PHY_PLL_LOW_SPEED | PHY_PLL_HALF_SPEED);
			ddr3_configure_ssc();
			break;
		}
	}

	writel(1, DDR_PHY_APB_BASE + DDR_PLL_DIV_RESET);
	setbits_le32(DDR_PHY_APB_BASE + DDR_PLL_CONTROL, DDR_PLL_MASTER_RESET);
	writel(1, DDR_PHY_APB_BASE + PHY_PLL_DQS_RESET);
	return ddr_wait(DDR_PHY_APB_BASE + DDR_PLL_STATUS,
			DDR_PLL_LOCKED, DDR_PLL_LOCKED);
}

static void ddr_dfi_request(bool start)
{
	writel(0, DDR_CTRL_BASE + CTRL_SWCTL);
	clrsetbits_le32(DDR_CTRL_BASE + CTRL_DFIMISC, CTRL_DFI_START,
			start ? CTRL_DFI_START : 0);
	writel(1, DDR_CTRL_BASE + CTRL_SWCTL);
}

static int ddr_phy_start(void)
{
	u64 start;
	int ret;

	ddr_dfi_request(true);
	/* Release command/address power-down before the byte lanes. */
	clrbits_le32(DDR_PHY_APB_BASE + 0x40, BIT(24) | BIT(30));
	writel(0, DDR_PHY_APB_BASE + 0x40);
	setbits_le32(DDR_PHY_APB_BASE + 0x1c, BIT(7));
	writel(0, DDR_PHY_APB_BASE);
	clrbits_le32(DDR_PHY_APB_BASE + 0x1c, BIT(7));

	ret = ddr_wait(DDR_PHY_BASE + 0x3028, BIT(8), BIT(8));
	if (ret)
		return ret;
	writel(0, DDR_PHY_BASE + 0x118);
	ret = ddr_phy_switch_clock();
	if (ret)
		return ret;

	clrbits_le32(DDR_PHY_BASE + 0x154, BIT(0));
	writel(0, DDR_PHY_BASE + 0x130);
	clrbits_le32(DDR_PHY_BASE + PHY_DLL_CALIBRATE, PHY_DLL_START);
	if (readl(DDR_PHY_APB_BASE + PHY_PLL_SPEED) & PHY_PLL_SPEED_CURRENT) {
		setbits_le32(DDR_PHY_BASE + PHY_DLL_CALIBRATE, PHY_DLL_START);
		ret = ddr_wait(DDR_PHY_BASE + PHY_DLL_STATUS, PHY_DLL_DONE, PHY_DLL_DONE);
		if (ret)
			return ret;
	}

	writel(BIT(31), DDR_PHY_APB_BASE + 0x40);
	writel(0, DDR_PHY_APB_BASE);
	/* The SDK waits 20 us before acknowledging PHY clock initialization. */
	start = ddr_ticks();
	while (ddr_ticks() - start < 20 * DDR_TICKS_PER_US)
		;
	writel(BIT(4), DDR_PHY_BASE + 0x120);
	writel(1, DDR_PHY_BASE + 0x118);

	clrbits_le32(DDR_PHY_BASE + 0x154, BIT(0));
	writel(0, DDR_PHY_BASE + 0x130);
	setbits_le32(DDR_PHY_BASE + 0x204, BIT(18));
	setbits_le32(DDR_PHY_BASE + 0x224, BIT(18));

	ret = ddr_wait(DDR_CTRL_BASE + CTRL_DFISTAT, CTRL_DFI_DONE, CTRL_DFI_DONE);
	if (ret)
		return ret;

	ddr_dfi_request(false);
	return ddr_wait(DDR_CTRL_BASE + CTRL_STAT, CTRL_MODE, CTRL_MODE_NORMAL);
}

#define CTRL_MRCTRL0		0x10
#define CTRL_MRCTRL1		0x14
#define CTRL_MRSTAT		0x18
#define CTRL_MR_BUSY		BIT(0)
#define CTRL_MR_RANK0		BIT(4)
#define CTRL_MR_ADDRESS		GENMASK(15, 12)
#define CTRL_MR_START		BIT(31)
#define CTRL_ZQCTL0		0x180
#define CTRL_ZQ_DISABLE_AUTO	BIT(31)
#define CTRL_PWRCTL		0x30
#define CTRL_RFSHCTL3		0x60
#define CTRL_NO_REFRESH		BIT(0)
#define CTRL_DFIUPD0		0x1a0
#define CTRL_DFITMG0		0x190
#define CTRL_PORT_STATUS	0x3fc
#define CTRL_PCTRL(port)	(0x490 + (port) * 0xb0)
#define CTRL_MR01		0xdc
#define CTRL_MR23		0xe0

#define PHY_WR_LEVEL		0x180
#define PHY_RD_GATE		0x184
#define PHY_LEVEL_REQUEST	BIT(0)
#define PHY_LEVEL_MPR		BIT(4)
#define PHY_LEVEL_STATUS	0x3444
#define PHY_WR_LEVEL_DONE	BIT(0)
#define PHY_RD_GATE_DONE	BIT(1)
#define PHY_RD_RESPONSE_DQ0	0x5c

#define DDR_BIST_BASE		((void __iomem *)0x08010000UL)
#define BIST_WRITE_LEVEL	0x40000a00
#define BIST_READ_GATE		0x80003a00

static int ddr_write_mr(u32 address, u16 value)
{
	u32 zq = readl(DDR_CTRL_BASE + CTRL_ZQCTL0);
	u32 control = CTRL_MR_RANK0 | FIELD_PREP(CTRL_MR_ADDRESS, address);
	int ret;

	writel(zq | CTRL_ZQ_DISABLE_AUTO, DDR_CTRL_BASE + CTRL_ZQCTL0);
	ret = ddr_wait(DDR_CTRL_BASE + CTRL_MRSTAT, CTRL_MR_BUSY, 0);
	if (!ret) {
		writel(control, DDR_CTRL_BASE + CTRL_MRCTRL0);
		writel(value, DDR_CTRL_BASE + CTRL_MRCTRL1);
		writel(control | CTRL_MR_START, DDR_CTRL_BASE + CTRL_MRCTRL0);
		ret = ddr_wait(DDR_CTRL_BASE + CTRL_MRSTAT, CTRL_MR_BUSY, 0);
	}
	writel(zq, DDR_CTRL_BASE + CTRL_ZQCTL0);
	return ret;
}

static void ddr_level_bist(const u32 *commands, unsigned int count)
{
	writel(0x00060006, DDR_BIST_BASE);
	for (unsigned int i = 0; i < 6; i++)
		writel(i < count ? commands[i] : 0, DDR_BIST_BASE + 0x40 + 4 * i);
	writel(0, DDR_BIST_BASE + 0x10);
	writel(0x000fffff, DDR_BIST_BASE + 0x14);
	writel(4, DDR_BIST_BASE + 0x18);
}

static void ddr_training_clock_gating(bool enable)
{
	writel(enable ? 0x2c81 : 0x12f5, DDR_PHY_APB_BASE + 0x44);
	if (enable)
		clrsetbits_le32(DDR_CTRL_BASE + CTRL_DFITMG0, GENMASK(28, 24),
				FIELD_PREP(GENMASK(28, 24), 6));
	writel(enable ? 0x30033 : 0, DDR_PHY_BASE + 0xf4);
	clrsetbits_le32(DDR_CTRL_BASE + CTRL_PWRCTL, BIT(9), enable ? BIT(9) : 0);
	clrsetbits_le32(DDR_CTRL_BASE + 0x148, BIT(23) | BIT(31),
			enable ? BIT(23) | BIT(31) : 0);
}

static int ddr_write_level(void)
{
	u16 mr1 = readl(DDR_CTRL_BASE + CTRL_MR01);
	u16 training_mr1 = (mr1 & ~(BIT(9) | BIT(2))) | BIT(6);
	int ret, restore;

	/* The DDR3-1866 profile has write ODT disabled. */
	ddr_level_bist((const u32[]){ BIST_WRITE_LEVEL }, 1);
	ret = ddr_write_mr(1, training_mr1);
	if (!ret)
		ret = ddr_write_mr(1, training_mr1 | BIT(7));
	if (!ret) {
		clrsetbits_le32(DDR_PHY_BASE + PHY_WR_LEVEL, BIT(4), PHY_LEVEL_REQUEST);
		ret = ddr_wait(DDR_PHY_BASE + PHY_LEVEL_STATUS,
			       PHY_WR_LEVEL_DONE, PHY_WR_LEVEL_DONE);
	}
	writel(0x00040000, DDR_BIST_BASE);
	clrbits_le32(DDR_CTRL_BASE + CTRL_RFSHCTL3, CTRL_NO_REFRESH);
	restore = ddr_write_mr(1, mr1);
	if (!restore)
		restore = ddr_write_mr(2, readl(DDR_CTRL_BASE + CTRL_MR23) >> 16);

	return ret ? ret : restore;
}

static int ddr_read_gate(void)
{
	bool mpr = readl(DDR_PHY_BASE + PHY_RD_GATE) & PHY_LEVEL_MPR;
	u16 mr3 = readl(DDR_CTRL_BASE + CTRL_MR23) & ~BIT(2);
	int ret = 0;
	int restore = 0;

	if (mpr) {
		setbits_le32(DDR_CTRL_BASE + CTRL_RFSHCTL3, CTRL_NO_REFRESH);
		ret = ddr_write_mr(3, mr3 | BIT(2));
	}
	if (!ret) {
		ddr_level_bist((const u32[]){ BIST_READ_GATE }, 1);
		setbits_le32(DDR_PHY_BASE + PHY_RD_GATE, PHY_LEVEL_REQUEST);
		ret = ddr_wait(DDR_PHY_BASE + PHY_LEVEL_STATUS,
			       PHY_RD_GATE_DONE, PHY_RD_GATE_DONE);
	}
	writel(0x00040000, DDR_BIST_BASE);
	if (mpr) {
		restore = ddr_write_mr(3, mr3);
		clrbits_le32(DDR_CTRL_BASE + CTRL_RFSHCTL3, CTRL_NO_REFRESH);
	}
	return ret ? ret : restore;
}

static int ddr_run_level(int (*train)(void))
{
	u32 pwr = readl(DDR_CTRL_BASE + CTRL_PWRCTL);
	u32 ports[3];
	int ret;

	for (unsigned int i = 0; i < ARRAY_SIZE(ports); i++) {
		ports[i] = readl(DDR_CTRL_BASE + CTRL_PCTRL(i + 1));
		writel(0, DDR_CTRL_BASE + CTRL_PCTRL(i + 1));
	}
	ret = ddr_wait(DDR_CTRL_BASE + CTRL_PORT_STATUS, ~0U, 0);
	if (!ret) {
		clrbits_le32(DDR_CTRL_BASE + CTRL_PWRCTL, BIT(5) | BIT(3) | BIT(1) | BIT(0));
		ddr_training_clock_gating(false);
		ret = train();
		writel(pwr, DDR_CTRL_BASE + CTRL_PWRCTL);
		ddr_training_clock_gating(true);
	}
	for (unsigned int i = 0; i < ARRAY_SIZE(ports); i++)
		writel(ports[i], DDR_CTRL_BASE + CTRL_PCTRL(i + 1));

	return ret;
}

/*
 * Command queue settings from the SDK PHY training routines. Each command
 * includes an operation, the end index in pattern SRAM and a pattern ID.
 */
#define BIST_WRITE		BIT(30)
#define BIST_READ		BIT(31)
#define BIST_LOOP		(BIT(31) | BIT(30) | BIT(0))
#define BIST_PRBS_PATTERN	(5U << 9)
#define BIST_SRAM_PATTERN	(6U << 9)
#define BIST_MASK_PATTERN	(7U << 9)
#define BIST_NIBBLE_PATTERN	(3U << 9)
#define BIST_PRBS_END		(511U << 12)
#define BIST_SRAM_END		(258U << 12)
#define BIST_REPEAT		2U

#define PHY_RD_LEVEL		0x188
#define PHY_WR_DQ_LEVEL		0x18c
#define PHY_WR_DQ_DONE		BIT(3)
#define PHY_RD_LEVEL_DONE	BIT(2)
#define PHY_WR_DQ_MODE		BIT(12)
#define PHY_WR_DM_MODE		BIT(13)
#define PHY_TRAIN_BIST		BIT(4)
#define PHY_TRAIN_VREF		BIT(10)
#define PHY_RD_VALID_DELAY	GENMASK(20, 16)

static int ddr_ca_park(bool enable)
{
	int ret;

	writel(1, DDR_PHY_BASE + 0x174);
	ret = ddr_wait(DDR_PHY_BASE + 0x3030, GENMASK(9, 8), GENMASK(9, 8));
	if (!ret) {
		writel(enable ? 0x1b : 0, DDR_TOP_BASE);
		writel(1, DDR_TOP_BASE + 4);
		writel(0x01ffffcb, DDR_TOP_BASE + 8);
		writel(0x3fffffff, DDR_TOP_BASE + 0xc);
	}
	writel(BIT(4), DDR_PHY_BASE + 0x174);
	return ret;
}

static int ddr_write_data_level(void)
{
	static const u32 modes[] = {
		PHY_WR_DQ_MODE | PHY_WR_DM_MODE, PHY_WR_DQ_MODE, PHY_WR_DM_MODE,
	};
	static const u32 data_commands[] = {
		BIST_WRITE | BIST_PRBS_END | BIST_PRBS_PATTERN,
		BIST_READ | BIST_PRBS_END | BIST_PRBS_PATTERN,
		BIST_WRITE | BIST_SRAM_END | BIST_SRAM_PATTERN,
		BIST_READ | BIST_SRAM_END | BIST_SRAM_PATTERN,
	};
	static const u32 mask_commands[] = {
		BIST_WRITE | BIST_SRAM_END | BIST_NIBBLE_PATTERN,
		BIST_WRITE | BIST_SRAM_END | BIST_MASK_PATTERN,
		BIST_READ | BIST_SRAM_END | BIST_MASK_PATTERN,
	};
	int ret = 0;

	for (unsigned int i = 0; i < ARRAY_SIZE(modes); i++) {
		bool mask_only = modes[i] == PHY_WR_DM_MODE;
		int cleanup;

		ret = ddr_ca_park(true);
		if (ret)
			return ret;
		clrsetbits_le32(DDR_PHY_BASE + 0xbc, PHY_WR_DQ_MODE | PHY_WR_DM_MODE,
				modes[i]);
		if (mask_only)
			setbits_le32(DDR_CTRL_BASE + 0xc, BIT(7));
		writel(0x0f05, DDR_BIST_BASE + 0x24);
		if (mask_only)
			ddr_level_bist(mask_commands, ARRAY_SIZE(mask_commands));
		else
			ddr_level_bist(data_commands, ARRAY_SIZE(data_commands));
		clrsetbits_le32(DDR_PHY_BASE + PHY_WR_DQ_LEVEL, PHY_TRAIN_VREF,
				PHY_LEVEL_REQUEST | PHY_TRAIN_BIST |
				(mask_only ? 0 : PHY_TRAIN_VREF));
		ret = ddr_wait(DDR_PHY_BASE + PHY_LEVEL_STATUS,
			       PHY_WR_DQ_DONE, PHY_WR_DQ_DONE);
		clrbits_le32(DDR_CTRL_BASE + 0xc, BIT(7));
		writel(0x00040000, DDR_BIST_BASE);
		cleanup = ddr_ca_park(false);
		if (ret || cleanup)
			return ret ? ret : cleanup;
	}
	return 0;
}

static int ddr_bist_check(void)
{
	int ret;

	writel(0x00030003, DDR_BIST_BASE);
	ret = ddr_wait(DDR_BIST_BASE + 0x80, BIT(2), BIT(2));
	if (!ret && (readl(DDR_BIST_BASE + 0x80) & BIT(3)))
		ret = -EIO;
	writel(0x00050000, DDR_BIST_BASE);
	return ret;
}

static int ddr_read_valid(void)
{
	static const u32 commands[] = {
		BIST_WRITE | BIST_PRBS_END | BIST_PRBS_PATTERN,
		BIST_READ | BIST_PRBS_END | BIST_PRBS_PATTERN,
	};
	u32 offset = readl(DDR_PHY_BASE + 0x94) & GENMASK(3, 0);
	int tap, ret;

	ddr_level_bist(commands, ARRAY_SIZE(commands));
	for (tap = 9; tap >= 2; tap--) {
		clrsetbits_le32(DDR_PHY_BASE + 0xb14, PHY_RD_VALID_DELAY,
				FIELD_PREP(PHY_RD_VALID_DELAY, tap));
		clrsetbits_le32(DDR_PHY_BASE + 0xb44, PHY_RD_VALID_DELAY,
				FIELD_PREP(PHY_RD_VALID_DELAY, tap));
		ret = ddr_bist_check();
		if (ret == -ETIMEDOUT)
			return ret;
		if (ret == -EIO) {
			tap += 1 + offset;
			clrsetbits_le32(DDR_PHY_BASE + 0xb14, PHY_RD_VALID_DELAY,
					FIELD_PREP(PHY_RD_VALID_DELAY, tap));
			clrsetbits_le32(DDR_PHY_BASE + 0xb44, PHY_RD_VALID_DELAY,
					FIELD_PREP(PHY_RD_VALID_DELAY, tap));
			return ddr_bist_check();
		}
	}
	return 0;
}

static int ddr_read_data_level(void)
{
	static const u32 commands[] = {
		BIST_WRITE | BIST_PRBS_END | BIST_PRBS_PATTERN | BIST_REPEAT,
		BIST_READ | BIST_PRBS_END | BIST_PRBS_PATTERN | BIST_REPEAT,
		BIST_WRITE | BIST_SRAM_END | BIST_SRAM_PATTERN | BIST_REPEAT,
		BIST_READ | BIST_SRAM_END | BIST_SRAM_PATTERN | BIST_REPEAT,
		BIST_LOOP,
	};
	u32 initial = readl(DDR_PHY_BASE + 0x8c);
	int ret, cleanup;

	ret = ddr_ca_park(true);
	if (ret)
		return ret;
	clrsetbits_le32(DDR_PHY_BASE + 0x80, GENMASK(22, 16) | GENMASK(30, 24),
			0x1f200000);
	clrsetbits_le32(DDR_PHY_BASE + 0x8c, GENMASK(7, 4) | GENMASK(3, 1), BIT(4));
	writel(0x0f05, DDR_BIST_BASE + 0x24);
	ddr_level_bist(commands, ARRAY_SIZE(commands));
	setbits_le32(DDR_PHY_BASE + PHY_RD_LEVEL, PHY_LEVEL_REQUEST);
	ret = ddr_wait(DDR_PHY_BASE + PHY_LEVEL_STATUS,
		       PHY_RD_LEVEL_DONE, PHY_RD_LEVEL_DONE);
	if (!ret && (initial & BIT(2))) {
		setbits_le32(DDR_PHY_BASE + PHY_RD_LEVEL, PHY_LEVEL_REQUEST);
		ret = ddr_wait(DDR_PHY_BASE + PHY_LEVEL_STATUS,
			       PHY_RD_LEVEL_DONE, PHY_RD_LEVEL_DONE);
	}
	if (initial & BIT(2))
		setbits_le32(DDR_PHY_BASE + 0x8c, BIT(2));
	if (!ret)
		ret = ddr_read_valid();
	writel(0x00040000, DDR_BIST_BASE);
	cleanup = ddr_ca_park(false);
	return ret ? ret : cleanup;
}

static int ddr_check_ram(void)
{
	void __iomem *low = (void __iomem *)0x80000000UL;
	void __iomem *high = low + SZ_128M;
	const u32 first = 0x55aa55aa;
	const u32 second = ~first;

	writel(first, low);
	writel(second, high);
	if (readl(low) != first || readl(high) != second)
		return -EIO;
	writel(second, low);
	writel(first, high);
	if (readl(low) != second || readl(high) != first)
		return -EIO;

	return 0;
}

int duo256m_ddr_configure(void)
{
	u32 package = FIELD_GET(SG2002_PACKAGE_TYPE, readl(SG2002_PACKAGE_INFO));
	int ret;

	if (package != SG2002_PACKAGE_NY_2G_BGA &&
	    package != SG2002_PACKAGE_NY_2G_QFN)
		return -ENODEV;

	ret = ddr3_pll_init();
	if (ret)
		return ret;

	ddr_write_profile(DDR_CTRL_BASE, ddr3_1866_controller,
			  ARRAY_SIZE(ddr3_1866_controller));

	/* Disable controller clock gating before releasing reset. */
	writel(0x00000fff, DDR_TOP_BASE + 0x14);
	writel(0, DDR_TOP_BASE + 0x20);

	ddr_write_profile(DDR_PHY_BASE, ddr3_1866_phy,
			  ARRAY_SIZE(ddr3_1866_phy));
	writel(0x02620504, DDR_PHY_BASE + 0xa4);
	ddr_write_profile(DDR_PHY_BASE, ddr3_ny_2g_routing,
			  ARRAY_SIZE(ddr3_ny_2g_routing));
	ddr_write_profile(DDR_PHY_BASE, ddr3_1866_tuning,
			  ARRAY_SIZE(ddr3_1866_tuning));
	ret = ddr_phy_start();
	if (ret)
		return ret;

	/* Prepare the controller for the SDK's low-speed training sequence. */
	writel(0, DDR_CTRL_BASE + CTRL_PWRCTL);
	writel(0xc0400018, DDR_CTRL_BASE + CTRL_DFIUPD0);
	writel(0x00000fff, DDR_TOP_BASE + 0x14);
	writel(0x00fe0000, DDR_PHY_BASE + PHY_RD_RESPONSE_DQ0);

	ret = ddr_run_level(ddr_write_level);
	if (ret)
		return ret;

	ret = ddr_run_level(ddr_read_gate);
	if (ret)
		return ret;
	ret = ddr_run_level(ddr_write_data_level);
	if (ret)
		return ret;
	ret = ddr_run_level(ddr_read_data_level);
	if (ret)
		return ret;

	/* Adjust refresh timing for the board's fixed 256 MiB package. */
	writel(0x0071004b, DDR_CTRL_BASE + 0x64);
	writel(0x00000904, DDR_CTRL_BASE + 0x120);
	writel(BIT(1), DDR_CTRL_BASE + CTRL_RFSHCTL3);
	writel(0, DDR_CTRL_BASE + CTRL_RFSHCTL3);
	writel(0x00400018, DDR_CTRL_BASE + CTRL_DFIUPD0);
	writel(0, DDR_TOP_BASE + 0x14);
	return ddr_check_ram();
}
