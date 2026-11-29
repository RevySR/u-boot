// SPDX-License-Identifier: GPL-2.0+
#include <asm/io.h>
#include <linux/bitops.h>
#include <linux/errno.h>
#include <linux/kernel.h>
#include <pci.h>

#include "ls7a.h"

/* lm-a1901 ls7a_init.S:2158-2170, temporary GPU BAR and DDR3 settings. */
#define GMEM_BAR	0x40000000U
#define GMEM_CS0	BIT_ULL(24)
#define GMEM_CFG_OFF	BIT(24)

static const u64 gmem_params[] = {
#include "gmem-params.inc"
};

static int ls7a_gmem_controller(void __iomem *mc)
{
	unsigned int i;
	u64 value;

	/* lsmc7a_config_param.S:16-107, setup word 0xc3a10404. */
	for (i = 0; i < ARRAY_SIZE(gmem_params); i++)
		writeq(gmem_params[i], mc + 8 * i);
	clrsetbits_le64(mc + 0x210, GENMASK_ULL(9, 8), 0);
	clrsetbits_le64(mc + 0x210, GENMASK_ULL(35, 34), 3ULL << 34);
	clrsetbits_le64(mc + 0x210, GENMASK_ULL(18, 16), 3 << 16);
	clrsetbits_le64(mc + 0x210, GENMASK_ULL(2, 0), 6);
	clrbits_le64(mc + 0x168, GENMASK_ULL(51, 48));
	value = readq(mc + 0x170) & 0x0000ffff0000ffffULL;
	writeq(value, mc + 0x170);
	setbits_le64(mc + 0x170, 0x8421000000000000ULL);
	setbits_le64(mc + 0x18, BIT_ULL(0));
	for (i = 0; i < 0x200000; i++) {
		if (readq(mc + 0x160) & GMEM_CS0)
			return 0;
	}
	return -ETIMEDOUT;
}

int a1901_config_gmem(void __iomem *conf)
{
	void __iomem *gpu = (void __iomem *)0x90000efdfe003000UL;
	void __iomem *mem = (void __iomem *)(LS7A_HT1_MEM_BASE | GMEM_BAR);
	static const u8 patterns[] = {5, 10, 3, 12, 7, 8, 1, 14};
	unsigned int i;
	int ret;

	/* ls7a_init.S:2158-2178, ls7A_gmem_config.S:10-18,47-57,85-91. */
	writel(GMEM_BAR, gpu + PCI_BASE_ADDRESS_2);
	writel(0, gpu + PCI_BASE_ADDRESS_3);
	writel(PCI_COMMAND_MEMORY, gpu + PCI_COMMAND);
	clrbits_le32(conf + 0x424, GMEM_CFG_OFF);
	ret = ls7a_gmem_controller(mem);
	if (!ret)
		ret = a1901_gmem_train(mem);
	setbits_le32(conf + 0x424, GMEM_CFG_OFF);
	if (!ret) {
		writel(SZ_128M - 1, conf + 0x3838);
		writel(0, conf + 0x383c);
		/* ls7a_init.S:2181-2220 exercises the decoded VRAM aperture. */
		for (i = 0; i < ARRAY_SIZE(patterns); i++)
			writeq(0x1111111111111111ULL * patterns[i], mem + 8 * i);
		for (i = 0; i < ARRAY_SIZE(patterns); i++)
			readq(mem + 8 * i);
	}
	/* ls7a_init.S:2287-2291 restores the GPU mapping for PCI enumeration. */
	writel(0, gpu + PCI_COMMAND);
	writel(0, gpu + PCI_BASE_ADDRESS_2);
	writel(0, gpu + PCI_BASE_ADDRESS_3);
	return ret;
}
