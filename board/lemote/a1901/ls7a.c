// SPDX-License-Identifier: GPL-2.0+

#include <asm/io.h>
#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/errno.h>
#include <linux/sizes.h>
#include <pci.h>

#include "ls7a.h"

/* 3A4000 user manual, sections 3.3 and 14.5. */
#define LS3A_XBAR_BASE		0x900000003ff02000UL
#define LS3A_XBAR_MASTER_SHIFT	8
#define LS3A_XBAR_MASK		0x40
#define LS3A_XBAR_MAP		0x80
#define LS3A_XBAR_ENABLE	BIT_ULL(7)
#define LS3A_XBAR_HT1_LOW	0xe
#define LS3A_PA_MASK		GENMASK_ULL(47, 0)

#define LS3A_HT1_LINK_CTRL	0x44
#define LS3A_HT_LINK_INIT_DONE	BIT(5)
#define LS3A_HT_LINK_POLLS	0x200000
#define HT_RX_WIN0		0x140
#define HT_WIN_STRIDE		8
#define HT_WIN_MATCH		0x04
#define HT_WIN_MATCH_VALUE(base, size) \
	((((u64)(base) >> HT_WIN_SHIFT) << 16) | \
	 ((~((u64)(size) - 1) >> HT_WIN_SHIFT) & GENMASK(15, 0)))
#define HT_APP_CONFIG0		0x1c0
#define HT_APP_CONFIG1		0x1c4
#define HT_DW_WRITE		BIT(26)
#define LS3A_HT_INT_8BIT	BIT(10)
#define LS3A_HT_EXT_IOI		0x274
#define LS3A_HT_EXT_IOI_ALLOW	BIT(30)
#define LS7A_HT_REVISION	0x108
#define LS7A_HT_CFG_WINDOW	0x168
#define LS7A_HT_TX_POST_WIN0	0x170

#define LS7A_PCI_CFG_BASE	0x90000efdfe000000UL
#define LS7A_CFG_SLOT(slot)	((void __iomem *)(LS7A_PCI_CFG_BASE + ((slot) << 11)))
#define LS7A_MISC_SLOT		2
#define LS7A_CONFBUS_SLOT	21
#define LS7A_MISC_BASE		0x10080000
#define LS7A_INT_BASE		0x10000000
#define LS7A_SB_ENABLE_REG	0x434
#define LS7A_SB_CTRL		0x430
#define USB_SYSTEM_REFCLK	BIT(3)
#define USB_PHY_RESET		BIT(9)
#define USB_HOST_RESET		BIT(8)
#define USB_HOST_ENABLE		BIT(10)
#define USB0_PCI_HEADER		0x30c0
#define USB0_PHY_TUNING		0x700
#define LS7A_INT_BASE_REG	0x460
#define LS7A_HPET_BASE_REG	0x464
#define LS7A_MISC_HEADER	0x3000
#define LS7A_CONFBUS_HEADER	0x33c0
#define LS7A_LPC_HEADER		0x3440
#define LS7A_MISC_HEADER_MASK	0x3800
#define LS7A_CONFBUS_HEADER_MASK	0x3878
#define LS7A_LPC_HEADER_MASK	0x3888
#define LS7A_LPC_CTRL_BASE	0x10002000
#define LS7A_LPC_MEM_BASE	0x12000000

struct ls3a_window {
	u64 cpu_base;
	u64 size;
	u64 ht_base;
};

/* LS7A user manual, section 3.1, and the A1901 legacy I/O window. */
static const struct ls3a_window a1901_ht_windows[] = {
	{ 0x10000000, SZ_128M, 0x00000e0010000000 },
	{ 0x40000000, SZ_1G,   0x00000e0040000000 },
	{ 0x18000000, SZ_64M,  0x00000efdfc000000 },
	{ 0x1e000000, SZ_16M,  0x00000e0000000000 },
};

/* The legacy alias is needed by CPUs, HT0 and the HT1-high requester. */
static const u8 a1901_ht_masters[] = { 0, 1, 2, 3, 10, 11, 15, 12, 13, 14 };
#define A1901_LEGACY_MASTER_COUNT	7

static void a1901_map_ls7a(void)
{
	unsigned int i, j, count;

	for (i = 0; i < ARRAY_SIZE(a1901_ht_masters); i++) {
		void __iomem *base = (void __iomem *)(LS3A_XBAR_BASE +
			(a1901_ht_masters[i] << LS3A_XBAR_MASTER_SHIFT));

		count = ARRAY_SIZE(a1901_ht_windows);
		if (i >= A1901_LEGACY_MASTER_COUNT)
			count--;
		for (j = 0; j < count; j++) {
			const struct ls3a_window *win = &a1901_ht_windows[j];
			void __iomem *reg = base + j * sizeof(u64);
			u64 mask = LS3A_PA_MASK & ~(win->size - 1);
			u64 map = win->ht_base | LS3A_XBAR_ENABLE | LS3A_XBAR_HT1_LOW;

			if (readq(reg) == win->cpu_base &&
			    readq(reg + LS3A_XBAR_MASK) == mask &&
			    readq(reg + LS3A_XBAR_MAP) == map)
				continue;

			/* Disable the old mapping while its match fields change. */
			writeq(0, reg + LS3A_XBAR_MAP);
			writeq(win->cpu_base, reg);
			writeq(mask, reg + LS3A_XBAR_MASK);
			writeq(map, reg + LS3A_XBAR_MAP);
		}
	}
}

static void ht_write_window(void __iomem *reg, u32 match, u32 control)
{
	writel(match, reg + HT_WIN_MATCH);
	writel(control, reg);
}

static int ht_write_cpu_window(void __iomem *reg, u32 match, u32 control)
{
	writel(match, reg + HT_WIN_MATCH);
	if (readl(reg + HT_WIN_MATCH) == match) {
		writel(control, reg);
		if (readl(reg) == control)
			return 0;
	}
	writel(0, reg);
	return -EIO;
}

/* Single-node lm-a1901 path in pmon/arch/mips/ls7a/ls3a7a_ht_init.S. */
static int a1901_init_ht1(u8 node_gib)
{
	void __iomem *cpu = LS3A_HT1_CFG;
	void __iomem *pch = (void __iomem *)LS7A_PCI_CFG_BASE;

	/* Lines 96-111: one GiB contributes 64 units of 16 MiB. */
	u32 uma_target = ((SZ_2G - LS7A_UMA_SIZE) >> HT_WIN_SHIFT) +
			 ((u32)node_gib << 6);
	const struct {
		u32 match;
		u32 control;
	} rx[] = {
		{ HT_WIN_MATCH_VALUE(SZ_2G, SZ_256M), HT_WIN_ENABLE | HT_WIN_TRANSLATE },
		{ HT_WIN_MATCH_VALUE(SZ_512M, LS7A_UMA_SIZE),
		  HT_WIN_ENABLE | HT_WIN_TRANSLATE | uma_target },
		{ HT_WIN_MATCH_VALUE(0, SZ_256G), HT_WIN_ENABLE },
	};
	unsigned int i;

	/* Lines 90-117: CPU receive windows. Retain SPL's readback checks. */
	for (i = 0; i < ARRAY_SIZE(rx); i++) {
		if (ht_write_cpu_window(cpu + HT_RX_WIN0 + i * HT_WIN_STRIDE,
					rx[i].match, rx[i].control))
			return -EIO;
	}

	/* Lines 215-243: transmit write masks, 8-bit vectors and EXT_IOI. */
	clrbits_le32(cpu + HT_APP_CONFIG0, HT_DW_WRITE);
	setbits_le32(cpu + HT_APP_CONFIG1, LS3A_HT_INT_8BIT);
	setbits_le32(cpu + LS3A_HT_EXT_IOI, LS3A_HT_EXT_IOI_ALLOW);

	/* Lines 254-268: LS7A receive windows for memory and I/O. */
	ht_write_window(pch + HT_RX_WIN0, HT_WIN_MATCH_VALUE(0, SZ_512G),
			HT_WIN_ENABLE);
	ht_write_window(pch + HT_RX_WIN1,
			HT_WIN_MATCH_VALUE(0xfdfc000000ULL, SZ_16M), HT_WIN_ENABLE);

	/* Lines 270-285, ls7a_config.S:239-243: posted DMA on later revisions. */
	if (readb(pch + LS7A_HT_REVISION)) {
		ht_write_window(pch + LS7A_HT_TX_POST_WIN0,
				HT_WIN_MATCH_VALUE(0, SZ_512G), HT_WIN_ENABLE);
		clrbits_le32(pch + HT_APP_CONFIG1, BIT(11));
	}

	/* Lines 288-298: transmit write masks, then enable HT config access. */
	clrbits_le32(pch + HT_APP_CONFIG0, HT_DW_WRITE);
	writel(0xc000fe00, pch + LS7A_HT_CFG_WINDOW);
	return 0;
}

static int a1901_enable_fixed_bar(void __iomem *cfg, u32 base)
{
	u16 cmd = readw(cfg + PCI_COMMAND);
	u32 narrow_bar = base | PCI_BASE_ADDRESS_MEM_TYPE_64;

	if (readl(cfg + PCI_BASE_ADDRESS_0) != narrow_bar ||
	    readl(cfg + PCI_BASE_ADDRESS_1)) {
		writew(cmd & ~PCI_COMMAND_MEMORY, cfg + PCI_COMMAND);
		writel(0, cfg + PCI_BASE_ADDRESS_1);
		writel(narrow_bar, cfg + PCI_BASE_ADDRESS_0);
	}
	if (!(readw(cfg + PCI_COMMAND) & PCI_COMMAND_MEMORY))
		writew(cmd | PCI_COMMAND_MEMORY, cfg + PCI_COMMAND);

	if (readl(cfg + PCI_BASE_ADDRESS_0) != narrow_bar ||
	    readl(cfg + PCI_BASE_ADDRESS_1) ||
	    !(readw(cfg + PCI_COMMAND) & PCI_COMMAND_MEMORY))
		return -EIO;
	return 0;
}

/* LS7A clock and PCI shadow registers, lm-a1901 ls7a_init.S:7-235. */
#define PLL_FIELDS(loop, div2, div1, div0) \
	(((loop) << 21) | ((div2) << 14) | ((div1) << 7) | (div0))

static int ls7a_set_pll(void __iomem *reg, u32 fields)
{
	void __iomem *ctl = reg + 4;
	unsigned int left = 0x1000;
	u32 status;

	/* ls7a_config.S:18-80. Run from backup clocks during programming. */
	clrbits_le32(ctl, GENMASK(10, 8));
	setbits_le32(ctl, BIT(13));
	clrbits_le32(ctl, BIT(11));
	writel(fields, reg);
	clrsetbits_le32(ctl, GENMASK(5, 0), 4);
	setbits_le32(ctl, BIT(11));
	clrbits_le32(ctl, BIT(12));
	clrbits_le32(ctl, BIT(13));
	do {
		status = readl(ctl);
		if (!--left)
			return -ETIMEDOUT;
	} while (!(status & BIT(7)));
	setbits_le32(ctl, GENMASK(10, 8));
	return 0;
}

static int ls7a_config_clocks(void __iomem *conf)
{
	static const u32 fields[] = {
		PLL_FIELDS(80, 8, 16, 12), PLL_FIELDS(127, 8, 6, 12),
		PLL_FIELDS(96, 72, 6, 100), PLL_FIELDS(104, 68, 68, 68),
		PLL_FIELDS(104, 68, 68, 68),
	};
	void __iomem *rev = (void __iomem *)(LS7A_PCI_CFG_BASE + LS7A_HT_REVISION);
	unsigned int i;
	int ret;

	/* ls7a_init.S:7-47, single-node DMA destination and HT-high clock. */
	clrbits_le32(conf + 0x41c, 0x000f000f);
	clrbits_le32(conf + 0x418, BIT(1));
	for (i = 0; i < ARRAY_SIZE(fields); i++) {
		u32 value = fields[i];

		/* ls7a_init.S:50-136 reads the revision before PLL1 and PLL2. */
		if (i == 1 && readb(rev))
			value = PLL_FIELDS(120, 5, 5, 12);
		if (i == 2 && readb(rev))
			value = PLL_FIELDS(96, 72, 4, 100);
		ret = ls7a_set_pll(conf + 0x480 + 0x10 * i, value);
		if (ret)
			return ret;
	}
	return 0;
}

static void ls7a_config_headers(void __iomem *conf)
{
	static const u16 multifunction[] = {
		0x304e, 0x308e, 0x32ce, 0x330e, 0x334e,
	};
	void __iomem *lpc = conf + LS7A_LPC_HEADER;
	unsigned int i;

	/* ls7a_init.S:140-172, strict HT ordering and all 19 shadow headers. */
	setbits_le32(conf + 0x414, GENMASK(18, 0));
	for (i = 0; i <= 0x480; i += 0x40) {
		writeb(0, conf + 0x300c + i);
		writel(0x100, conf + 0x303c + i);
	}
	for (i = 0; i < ARRAY_SIZE(multifunction); i++)
		writeb(BIT(7), conf + multifunction[i]);
	writew(0x0400, conf + 0x31ca);
	writew(0x0380, conf + 0x320a);

	/* ls7a_init.S:173-200, LPC decoding and hidden system functions. */
	writew(PCI_CLASS_BRIDGE_ISA, lpc + PCI_CLASS_DEVICE);
	writel(0xfc000000, lpc + PCI_BASE_ADDRESS_4);
	writel(0xfd, lpc + PCI_BASE_ADDRESS_5);
	writel(LS7A_LPC_CTRL_BASE, lpc + PCI_BASE_ADDRESS_0);
	writel(LS7A_LPC_MEM_BASE, lpc + PCI_BASE_ADDRESS_2);
	setbits_le32(lpc + PCI_COMMAND, PCI_COMMAND_IO | PCI_COMMAND_MEMORY);
	setbits_le32(conf + LS7A_MISC_HEADER_MASK, 0xf);
	setbits_le32(conf + LS7A_CONFBUS_HEADER_MASK, 0xf);
	writel(U32_MAX, conf + LS7A_MISC_HEADER);
	writel(U32_MAX, conf + LS7A_CONFBUS_HEADER);

	/* ls7a_init.S:202-233, per-function write masks, INT and HPET. */
	for (i = 0; i <= 0x90; i += 8) {
		writew(0x10, conf + 0x3800 + i);
		writel(BIT(28), conf + 0x3804 + i);
	}
	writel(0xfff, conf + 0x3838);
	writel(0, conf + 0x383c);
	setbits_le32(conf + 0x3844, 0xfc);
	writel(0, conf + LS7A_LPC_HEADER_MASK);
	writel(LS7A_INT_BASE | PCI_BASE_ADDRESS_MEM_TYPE_64, conf + LS7A_INT_BASE_REG);
	writel(LS7A_HPET_BASE | PCI_BASE_ADDRESS_MEM_TYPE_64, conf + LS7A_HPET_BASE_REG);
}

/* ls7a_init.S:930-1041. RAM entry can reuse the configured PCIe links. */
void a1901_config_usb(void __iomem *conf)
{
	unsigned int host, port;

	setbits_le32(conf + LS7A_SB_CTRL, USB_SYSTEM_REFCLK);
	a1901_bridge_delay(0x1000);
	for (host = 0; host < 2; host++) {
		unsigned int shift = 4 * host;

		clrbits_le32(conf + LS7A_SB_CTRL, USB_PHY_RESET << shift);
		a1901_bridge_delay(0x1000000);
		clrbits_le32(conf + LS7A_SB_CTRL, USB_HOST_RESET << shift);
		setbits_le32(conf + LS7A_SB_CTRL, USB_HOST_ENABLE << shift);
		for (port = 0; port < 3; port++)
			setbits_le32(conf + USB0_PHY_TUNING + 0x10 * host + 4 * port, 0x79);
	}
}

/* ls7a_init.S:660-1076, lm-a1901 uses three SATA ports and two USB hosts. */
void a1901_config_southbridge(void __iomem *conf)
{
	unsigned int port;

	for (port = 0; port < 3; port++)
		writel(0x30c31cf9, conf + 0x744 + port * 0x10);
	for (port = 0; port < 3; port++)
		writel(0xf3000403, conf + 0x740 + port * 0x10);
	for (port = 0; port < 3; port++) {
		void __iomem *phy = conf + 0x740 + port * 0x10;

		setbits_le32(phy + 4, BIT(31));
		setbits_le32(phy, BIT(2));
		clrbits_le32(phy, BIT(1));
		a1901_bridge_delay(0x1000);
		clrbits_le32(phy + 4, BIT(31));
		clrbits_le32(phy, BIT(2));
		a1901_bridge_delay(0x1000000);
		clrbits_le32(conf + LS7A_SB_ENABLE_REG, BIT(8 + port * 4));
		setbits_le32(conf + LS7A_SB_ENABLE_REG, BIT(10 + port * 4));
	}
	a1901_config_usb(conf);
	clrbits_le32(conf + LS7A_SB_CTRL, BIT(5));
	clrbits_le32(conf + LS7A_SB_CTRL, BIT(7));
	setbits_le32(conf + LS7A_SB_ENABLE_REG, BIT(0));
}

int a1901_ls7a_init(ulong installed_bytes)
{
	void __iomem *conf = (void __iomem *)(LS7A_HT1_MEM_BASE | LS7A_CONFBUS_BASE);
	unsigned int tries;
	u32 ctrl;
	int ret;

	for (tries = 0; tries < LS3A_HT_LINK_POLLS; tries++) {
		ctrl = readl(LS3A_HT1_CFG + LS3A_HT1_LINK_CTRL);
		if (ctrl != U32_MAX && (ctrl & LS3A_HT_LINK_INIT_DONE))
			break;
	}
	if (tries == LS3A_HT_LINK_POLLS)
		return -ETIMEDOUT;

	a1901_map_ls7a();
	ret = a1901_init_ht1((installed_bytes >> 30) & 0xff);
	if (ret)
		return ret;
	ret = a1901_enable_fixed_bar(LS7A_CFG_SLOT(LS7A_MISC_SLOT), LS7A_MISC_BASE);
	if (ret)
		return ret;
	ret = a1901_enable_fixed_bar(LS7A_CFG_SLOT(LS7A_CONFBUS_SLOT), LS7A_CONFBUS_BASE);
	if (ret)
		return ret;

	if (!IS_ENABLED(CONFIG_A1901_SPL_INHERIT_PCIE)) {
		ret = ls7a_config_clocks(conf);
		if (ret)
			return ret;
	}
	ls7a_config_headers(conf);
	if (IS_ENABLED(CONFIG_A1901_SPL_INHERIT_PCIE))
		setbits_le32(conf + LS7A_SB_ENABLE_REG, BIT(0));

	return 0;
}

#ifdef CONFIG_SPL_OS_BOOT
/*
 * Falcon has no U-Boot proper PCI scan. Set the lines of the LS7A functions
 * which already have fixed BDFs. Linux assigns bus numbers to external devices.
 * The INTA pins were programmed via the writable shadow headers above.
 */
void a1901_fixup_pci_lines(void)
{
	unsigned int slot, fn;

	for (slot = 3; slot <= 23; slot++) {
		unsigned int funcs = slot <= 7 ? 2 : slot == 8 ? 3 : 1;

		for (fn = 0; fn < funcs; fn++) {
			void __iomem *cfg = LS7A_CFG_SLOT(slot) + (fn << 8);

			if (readw(cfg + PCI_VENDOR_ID) == 0x0014)
				writeb(a1901_pci_irq(slot, fn), cfg + PCI_INTERRUPT_LINE);
		}
	}
}
#endif
