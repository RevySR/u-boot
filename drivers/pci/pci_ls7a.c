// SPDX-License-Identifier: GPL-2.0+
#include <dm.h>
#include <pci.h>
#include <asm/io.h>
#include <dm/ofnode.h>
#include <dm/uclass.h>
#include <dm/uclass-internal.h>
#include <linux/errno.h>
#include <linux/ioport.h>

/* See drivers/pci/controller/pci-loongson.c in Linux. */
struct ls7a_pci {
	void __iomem *cfg1;
};

#define LS7A_PCI_VENDOR		0x0014
#define LS7A_PCI_LPC		0x7a0c
#define LS7A_PCI_CONF		0x7a10

static bool ls7a_skip_autoconfig(const struct udevice *dev)
{
	const struct pci_child_plat *plat = dev_get_parent_plat(dev);

	/* Linux pci-loongson.c system_bus_quirk(): fixed system-bus decoders. */
	return plat->vendor == LS7A_PCI_VENDOR &&
		(plat->device == LS7A_PCI_LPC || plat->device == LS7A_PCI_CONF);
}

static bool ls7a_root_port(u16 device)
{
	return device >= 0x7a09 && device <= 0x7a69 && (device & 0xf) == 9;
}

static int ls7a_cfg_addr(const struct udevice *bus, pci_dev_t bdf, uint off,
			 void **address)
{
	const struct ls7a_pci *priv = dev_get_priv(bus);
	unsigned int slot = PCI_DEV(bdf), fn = PCI_FUNC(bdf);
	int busno = PCI_BUS(bdf) - dev_seq(bus);
	ulong index = (slot << 11) | (fn << 8) | (off & 0xff) |
		      ((off & 0xf00) << 16);

	if (busno == 0) {
		if (slot >= 9 && slot <= 20 && fn)
			return -ENODEV;
	} else {
		struct udevice *bridge;

		if (slot && !uclass_find_device_by_seq(UCLASS_PCI, PCI_BUS(bdf),
						     &bridge)) {
			struct pci_child_plat *plat = dev_get_parent_plat(bridge);

			if (plat && plat->vendor == 0x0014 && ls7a_root_port(plat->device))
				return -ENODEV;
		}
		index |= BIT(28) | (busno << 16);
	}
	*address = priv->cfg1 + index;
	return 0;
}

static int ls7a_read_config(const struct udevice *bus, pci_dev_t bdf, uint off,
			    ulong *value, enum pci_size_t size)
{
	void *base;

	/* The first three root ports advertise the wrong PCI bridge class. */
	if (PCI_BUS(bdf) == dev_seq(bus) && (off & ~3) == PCI_CLASS_REVISION &&
	    !ls7a_cfg_addr(bus, bdf, 0, &base)) {
		u32 id = readl(base);
		u16 device = id >> 16;

		if ((id & 0xffff) == LS7A_PCI_VENDOR && ls7a_root_port(device) &&
		    device <= 0x7a29) {
			u32 reg = (PCI_CLASS_BRIDGE_PCI_NORMAL << 8) |
				  readb(base + PCI_CLASS_REVISION);

			*value = pci_conv_32_to_size(reg, off, size);
			return 0;
		}
	}

	return pci_generic_mmap_read_config(bus, ls7a_cfg_addr, bdf, off, value, size);
}

static int ls7a_write_config(struct udevice *bus, pci_dev_t bdf, uint off,
			     ulong value, enum pci_size_t size)
{
	return pci_generic_mmap_write_config(bus, ls7a_cfg_addr, bdf, off, value, size);
}

static int ls7a_probe(struct udevice *dev)
{
	struct ls7a_pci *priv = dev_get_priv(dev);
	struct resource window;
	int ret = ofnode_read_resource(dev_ofnode(dev), 1, &window);

	if (ret)
		return ret;
	priv->cfg1 = map_physmem(window.start, resource_size(&window), MAP_NOCACHE);
	return priv->cfg1 ? 0 : -ENOMEM;
}

static const struct dm_pci_ops ls7a_ops = {
	.read_config = ls7a_read_config,
	.write_config = ls7a_write_config,
	.skip_autoconfig = ls7a_skip_autoconfig,
};

static const struct udevice_id ls7a_ids[] = {
	{ .compatible = "loongson,ls7a-pci" },
	{ }
};

U_BOOT_DRIVER(ls7a_pci) = {
	.name = "ls7a_pci",
	.id = UCLASS_PCI,
	.of_match = ls7a_ids,
	.ops = &ls7a_ops,
	.probe = ls7a_probe,
	.priv_auto = sizeof(struct ls7a_pci),
};
