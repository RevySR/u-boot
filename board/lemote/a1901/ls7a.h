/* SPDX-License-Identifier: GPL-2.0+ */

#ifndef A1901_LS7A_H
#define A1901_LS7A_H

#include <asm/io.h>
#include <linux/bitops.h>
#include <linux/sizes.h>
#include <linux/kernel.h>

#define LS3A_HT1_CFG		((void __iomem *)0x90000efdfb000000UL)
#define HT_RX_WIN1		0x148
#define HT_WIN_ENABLE		BIT(31)
#define HT_WIN_TRANSLATE	BIT(30)
#define HT_WIN_SHIFT		24
#define LS7A_UMA_SIZE		SZ_512M
#define LS7A_HT1_MEM_BASE	0x90000e0000000000UL
#define LS7A_CONFBUS_BASE	0x10010000
#define LS7A_ACPI_RST_CNT	0x100d0030
#define LS7A_HPET_BASE		0x10001000

/* HT receive window 1 translates the LS7A video aperture into DDR. */
static inline u64 a1901_uma_base(void)
{
	u32 ctrl = readl(LS3A_HT1_CFG + HT_RX_WIN1);

	if ((ctrl & (HT_WIN_ENABLE | HT_WIN_TRANSLATE)) !=
	    (HT_WIN_ENABLE | HT_WIN_TRANSLATE))
		return 0;
	return (u64)(ctrl & GENMASK(25, 0)) << HT_WIN_SHIFT;
}

/* tgt_machdep.c:1538-1649 returns the LS7A interrupt input plus 64. */
static inline u8 a1901_pci_irq(unsigned int slot, unsigned int fn)
{
	static const u8 root_irqs[] = {
		32, 33, 34, 35, 36, 37, 40, 41, 42, 43, 38, 39,
	};
	u8 input = 0;

	switch (slot) {
	case 3:
		input = fn ? 14 : 12;
		break;
	case 4:
	case 5:
		input = 48 + 2 * (slot - 4) + !fn;
		break;
	case 6:
		input = fn ? 28 : 29;
		break;
	case 7:
		input = 58;
		break;
	case 8:
		input = 16 + fn;
		break;
	default:
		if (slot >= 9 && slot < 9 + ARRAY_SIZE(root_irqs))
			input = root_irqs[slot - 9];
	}
	return 64 + input;
}

void __noreturn a1901_spl_init(ulong trained_bytes, ulong installed_bytes);
int a1901_ls7a_init(ulong installed_bytes);
/* Exact PMON countdown, also usable before the HPET is configured. */
static inline void a1901_bridge_delay(unsigned int count)
{
	asm volatile(".set push\n\t.set noreorder\n"
		     "1: addiu %0, %0, -1\n\tbnez %0, 1b\n\tnop\n\t.set pop"
		     : "+r" (count));
}

void a1901_config_usb(void __iomem *conf);
void a1901_config_southbridge(void __iomem *conf);

int a1901_pcie_init(void);
int a1901_config_gmem(void __iomem *conf);
int a1901_gmem_train(void __iomem *mc);
void a1901_fixup_pci_lines(void);

#endif
