// SPDX-License-Identifier: GPL-2.0+

#include <asm/io.h>
#include <linux/bitops.h>
#include <linux/errno.h>
#include <linux/delay.h>
#include <pci.h>

#include "ls7a.h"

#define LS3A_GPIO_BASE		((void __iomem *)0x900000001fe00500UL)
#define GPIO_PERST_N		BIT(4)
#define LS7A_NB			0x420
#define LS7A_NB_CLOCKS		0x424
#define PHY_RESETS		(BIT(28) | BIT(24) | BIT(20) | BIT(16) | BIT(8))
#define PORT_CLOCKS		GENMASK(19, 8)
#define INTERNAL_REFCLK		BIT(2)

#define PHY_FIRST		0x580
#define PHY_H			0x5c0
#define PHY_G0			0x5e0
#define PHY_G1			0x600
#define PHY_STRIDE		0x20
#define PHY_MODE		0x08
#define PHY_DLL			0x0c
#define PHY_POWERDOWN_LO	BIT(24)
#define PHY_POWERDOWN_HI	BIT(25)
#define PHY_SPLIT		BIT(26)
#define PHY_FORCE_MODE		BIT(27)
#define PHY_CMD_DONE		BIT(2)

#define ROOT_HEADER_BASE	0x90000efe00000000UL
#define ROOT_LINK_CFG		0x07000000
#define ROOT_TX_CFG		0x08000000
#define ROOT_SWING_MASK		GENMASK(18, 17)
#define ROOT_TRY_GEN2		BIT(17)
#define ROOT_TRAIN_MASK		(GENMASK(20, 18) | GENMASK(4, 2))

static void a1901_release_perst(void)
{
	setbits_le32(LS3A_GPIO_BASE + 8, GPIO_PERST_N);
	clrbits_le32(LS3A_GPIO_BASE, GPIO_PERST_N);
	clrbits_le32(LS3A_GPIO_BASE + 4, GPIO_PERST_N);
}

/* PMON ls7a_init.S:239-532, A1901 uses the internal reference clock. */
static int ls7a_reset_phys(void __iomem *conf)
{
	unsigned int off;
	u32 ready;
	int ret;

	for (off = PHY_FIRST; off <= PHY_G1; off += PHY_STRIDE)
		writel(0xc2492331, conf + off);
	for (off = PHY_FIRST; off <= PHY_G1; off += PHY_STRIDE)
		writel(0x073e70b0, conf + off + 4);
	for (off = PHY_FIRST; off <= PHY_G1; off += PHY_STRIDE)
		writel(0x20000, conf + off + PHY_MODE);

	/* ls7a_init.S:263-268 sets the PHY resets. */
	setbits_le32(conf + LS7A_NB, PHY_RESETS);
	for (off = PHY_FIRST; off <= PHY_G1; off += PHY_STRIDE)
		setbits_le32(conf + off + PHY_MODE,
			     PHY_FORCE_MODE | (off >= PHY_H ? PHY_SPLIT : 0));
	for (off = PHY_FIRST; off <= PHY_G1; off += PHY_STRIDE)
		setbits_le32(conf + off + PHY_MODE, PHY_POWERDOWN_LO);

	setbits_le32(conf + LS7A_NB, INTERNAL_REFCLK);
	a1901_bridge_delay(0x1000000);
	for (off = PHY_FIRST; off <= PHY_G1; off += PHY_STRIDE)
		clrbits_le32(conf + off + PHY_MODE, PHY_POWERDOWN_LO);
	clrbits_le32(conf + LS7A_NB, PHY_RESETS);
	a1901_release_perst();
	for (ret = 0; ret < 0x200000; ret++) {
		ready = readl(conf + LS7A_NB_CLOCKS);
		if ((ready & PORT_CLOCKS) == PORT_CLOCKS)
			break;
	}
	if (ret == 0x200000)
		return -ETIMEDOUT;

	a1901_bridge_delay(0x10000000);
	for (off = PHY_FIRST; off <= PHY_G1; off += PHY_STRIDE)
		clrbits_le32(conf + off + PHY_MODE, PHY_FORCE_MODE);
	setbits_le32(conf + LS7A_NB, PHY_RESETS);
	a1901_bridge_delay(0x1000000);
	clrbits_le32(conf + LS7A_NB, PHY_RESETS);
	return 0;
}

/* ls7a_config.S:154-233 samples the two phase detectors 20 times. */
static int ls7a_phase_score(void __iomem *dll, int *imbalance)
{
	int i, shift, score = 0;

	*imbalance = 0;
	for (i = 0; i < 20; i++) {
		u32 phases = readl(dll);

		for (shift = 24; shift <= 28; shift += 4) {
			switch ((phases >> shift) & 0xf) {
			case 3:
				(*imbalance)++;
				score--;
				break;
			case 12:
				(*imbalance)--;
				score--;
				break;
			case 1:
			case 4:
			case 5:
				score++;
				break;
			}
		}
	}
	return score;
}

static void ls7a_calibrate_dll(void __iomem *dll)
{
	int imbalance, old, shift;
	int score = ls7a_phase_score(dll, &imbalance);
	u32 tap;

	if (imbalance > -10 && imbalance < 10)
		return;
	shift = imbalance > 0 ? 8 : 0;
	for (;;) {
		tap = (readl(dll) >> shift) & 0xff;
		if (tap == 0xff)
			return;
		writel((((tap << 1) | 1) & 0xff) << shift, dll);
		old = score;
		score = ls7a_phase_score(dll, &imbalance);
		if (score <= old - 2) {
			tap = (readl(dll) >> shift) & 0xff;
			writel((tap >> 1) << shift, dll);
			return;
		}
	}
}

static int ls7a_phy_lanes(void __iomem *phy, unsigned int banks)
{
	unsigned int bank, lane;
	u32 status;
	int ret;

	for (bank = 0; bank < banks; bank++) {
		void __iomem *cmd = phy + 0x10 + 8 * bank;

		for (lane = 0; lane < 4; lane++) {
			for (ret = 0; ret < 0x200000; ret++) {
				status = readl(cmd + 4);
				if (status & PHY_CMD_DONE)
					break;
			}
			if (ret == 0x200000)
				return -ETIMEDOUT;
			writel(0x4fff1002 + (lane << 8), cmd);
			writel(1, cmd + 4);
		}
	}
	return 0;
}

static bool ls7a_probe_port(unsigned int first_slot, unsigned int port, bool *mode)
{
	u32 bar = 0x60000000 + (port << 20);
	void __iomem *mmio = (void __iomem *)(LS7A_HT1_MEM_BASE | bar);
	void __iomem *hdr = (void __iomem *)(ROOT_HEADER_BASE +
					    ((first_slot + port) << 11));
	unsigned int i;
	u32 state = 0;

	clrsetbits_le32(hdr + ROOT_TX_CFG + 0xc, ROOT_SWING_MASK, ROOT_TRY_GEN2);
	setbits_le32(hdr + ROOT_LINK_CFG + 0x1c, BIT(26));
	writel(bar, hdr + PCI_BASE_ADDRESS_0);
	clrbits_le32(mmio + 0x54, ROOT_TRAIN_MASK);
	clrbits_le32(mmio + 0x58, ROOT_TRAIN_MASK);
	writel(0xff204c, mmio);
	for (i = 0; !state && i < 100; i++)
		state = readl(mmio + 0xc) & 0x3f;
	if (!port)
		*mode = !!(readl(mmio + 0x28) & PHY_SPLIT);
	writel(0, hdr + PCI_BASE_ADDRESS_0);
	return !!state;
}

/* ls7a_init.S:1101-2143, F0, F1, H, G0, G1 in that order. */
struct ls7a_root_group {
	u16 phy;
	u8 first_slot;
	u8 ports;
	u8 access_bit;
	u8 banks;
};

static const struct ls7a_root_group groups[] = {
	{ 0x580, 9,  4,  9, 1 },
	{ 0x5a0, 13, 2, 17, 1 },
	{ 0x5c0, 19, 2, 21, 2 },
	{ 0x5e0, 15, 2, 25, 2 },
	{ 0x600, 17, 2, 29, 2 },
};

static int ls7a_probe_group(void __iomem *conf, const struct ls7a_root_group *g)
{
	unsigned int port, absent = 0;
	unsigned int all = BIT(g->ports) - 1;
	void __iomem *phy = conf + g->phy;
	bool mode;
	int ret;

	setbits_le32(conf + LS7A_NB, BIT(g->access_bit));
	ret = ls7a_phy_lanes(phy, g->banks);
	if (ret)
		return ret;
	if (!ls7a_probe_port(g->first_slot, 0, &mode))
		absent = BIT(0);
	if (g->banks == 1 ? mode : !mode) {
		absent |= all & ~BIT(0);
	} else {
		for (port = 1; port < g->ports; port++) {
			if (!ls7a_probe_port(g->first_slot, port, &mode))
				absent |= BIT(port);
		}
	}
	if (absent == all) {
		setbits_le32(phy + PHY_MODE, g->banks == 1 ? PHY_POWERDOWN_LO :
			     PHY_POWERDOWN_LO | PHY_POWERDOWN_HI);
		clrbits_le32(conf + LS7A_NB, BIT(g->access_bit));
	}
	clrbits_le32(conf + LS7A_NB, absent << (g->access_bit + 1));
	return 0;
}

int a1901_pcie_init(void)
{
	void __iomem *conf = (void __iomem *)(LS7A_HT1_MEM_BASE | LS7A_CONFBUS_BASE);
	unsigned int off, i;
	int ret;

	ret = ls7a_reset_phys(conf);
	if (ret)
		return ret;
	for (off = PHY_H; off <= PHY_G1; off += PHY_STRIDE)
		ls7a_calibrate_dll(conf + off + PHY_DLL);

	/* ls7a_init.S:660-1076 programs the southbridge before link probing. */
	a1901_config_southbridge(conf);
	a1901_bridge_delay(0x10000000);
	for (i = 0; i < ARRAY_SIZE(groups); i++) {
		ret = ls7a_probe_group(conf, &groups[i]);
		if (ret)
			return ret;
	}
	ret = a1901_config_gmem(conf);
	if (ret)
		return ret;
	/* ls7a_init.S:2294-2305 enables the active uncache accelerators. */
	setbits_le32(conf + LS7A_NB_CLOCKS, GENMASK(5, 0));
	setbits_le32(conf + 0x430, 0xef000000);
	return 0;
}
