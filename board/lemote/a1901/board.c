// SPDX-License-Identifier: GPL-2.0+
#include <asm/addrspace.h>
#include <asm/global_data.h>
#include <asm/io.h>
#include <dm.h>
#include <dm/ofnode.h>
#include <fdtdec.h>
#include <init.h>
#include <pci.h>
#include <stdio.h>
#include <linux/errno.h>
#include <linux/ioport.h>
#include <linux/libfdt.h>
#include <time.h>

#include "ls7a.h"

DECLARE_GLOBAL_DATA_PTR;

int board_fdt_blob_setup(void **fdtp)
{
	/* SPL appends the fixed-up control DTB after the U-Boot image. */
	if (!*fdtp || fdt_check_header(*fdtp) ||
	    fdt_node_check_compatible(*fdtp, 0, "lemote,a1901"))
		return -EINVAL;
	return 0;
}

int dram_init(void)
{
	ofnode mem = ofnode_path("/memory");
	struct resource low, high;
	u64 uma = a1901_uma_base();
	int ret;

	ret = ofnode_read_resource(mem, 0, &low);
	if (ret)
		return ret;
	ret = ofnode_read_resource(mem, 1, &high);
	if (ret)
		return ret;
	gd->dram[0].start = CKSEG0ADDR(low.start);
	gd->dram[0].size = resource_size(&low);
	gd->dram[1].start = PHYS_TO_XKPHYS(K_CALG_NONCOHERENT, high.start);
	gd->dram[1].size = resource_size(&high);
	gd->ram_size = gd->dram[0].size + gd->dram[1].size;
	/* Keep the high-bank LMB allocator and loadinitrd below the UMA tail. */
	if (uma >= high.start && uma <= high.end && high.end - uma < LS7A_UMA_SIZE)
		gd->dram[1].size = uma - high.start;
	return 0;
}

phys_size_t get_effective_memsize(void)
{
	/* MIPS relocates code and the initial stack within CKSEG0. */
	return gd->dram[0].size;
}

int dram_init_banksize(void)
{
	gd->ram_base = gd->dram[0].start;
	return 0;
}

ulong get_tbclk(void)
{
	if (!gd->cpu_clk) {
		int node = fdt_path_offset(gd->fdt_blob, "/cpu-clock");

		gd->cpu_clk = fdtdec_get_uint(gd->fdt_blob, node, "clock-frequency", 0);
	}
	return gd->cpu_clk / 2;
}

void _machine_restart(void)
{
	/* lm-a1901 tgt_reboot() writes the LS7A ACPI reset control. */
	writel(1, (void __iomem *)CKSEG1ADDR(LS7A_ACPI_RST_CNT));
}

int board_late_init(void)
{
	int ret = pci_init();

	if (ret)
		printf("LS7A PCI initialization failed: %d\n", ret);
	return 0;
}

/* tgt_machdep.c:1651-1673, children inherit their root port's INTx line. */
void board_pci_fixup_dev(struct udevice *bus, struct udevice *dev)
{
	struct udevice *root_dev = dev;
	pci_dev_t bdf;

	while (dev_seq(bus)) {
		root_dev = bus;
		bus = dev_get_parent(bus);
		if (!bus || device_get_uclass_id(bus) != UCLASS_PCI)
			return;
	}
	bdf = dm_pci_get_bdf(root_dev);
	dm_pci_write_config8(dev, PCI_INTERRUPT_LINE,
			     a1901_pci_irq(PCI_DEV(bdf), PCI_FUNC(bdf)));
}
