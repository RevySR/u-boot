// SPDX-License-Identifier: GPL-2.0-only

#include <asm/io.h>
#include <clk.h>
#include <dm.h>
#include <generic-phy.h>
#include <linux/bitops.h>
#include <linux/errno.h>

#define PHY_VBUS_POWER		BIT(1)
#define PHY_ID_OVERRIDE		BIT(6)
#define PHY_ID_DEVICE		BIT(7)

struct cv1800b_usb_phy {
	void __iomem *control;
	struct clk_bulk clocks;
};

static int cv1800b_usb_phy_power_on(struct phy *phy)
{
	struct cv1800b_usb_phy *priv = dev_get_priv(phy->dev);

	return clk_enable_bulk(&priv->clocks);
}

static int cv1800b_usb_phy_power_off(struct phy *phy)
{
	struct cv1800b_usb_phy *priv = dev_get_priv(phy->dev);

	return clk_disable_bulk(&priv->clocks);
}

static int cv1800b_usb_phy_set_mode(struct phy *phy, enum phy_mode mode,
				     int submode)
{
	struct cv1800b_usb_phy *priv = dev_get_priv(phy->dev);
	u32 value = PHY_ID_OVERRIDE;

	switch (mode) {
	case PHY_MODE_USB_DEVICE:
		value |= PHY_ID_DEVICE;
		break;
	case PHY_MODE_USB_HOST:
		value |= PHY_VBUS_POWER;
		break;
	default:
		return -EINVAL;
	}

	clrsetbits_le32(priv->control, PHY_VBUS_POWER | PHY_ID_OVERRIDE |
			PHY_ID_DEVICE, value);
	return 0;
}

static int cv1800b_usb_phy_probe(struct udevice *dev)
{
	struct cv1800b_usb_phy *priv = dev_get_priv(dev);
	fdt_addr_t base = dev_read_addr(dev_get_parent(dev));
	u32 offset;

	if (base == FDT_ADDR_T_NONE || dev_read_u32(dev, "reg", &offset))
		return -EINVAL;

	priv->control = (void __iomem *)(uintptr_t)(base + offset);
	return clk_get_bulk(dev, &priv->clocks);
}

static int cv1800b_usb_phy_remove(struct udevice *dev)
{
	struct cv1800b_usb_phy *priv = dev_get_priv(dev);

	return clk_release_bulk(&priv->clocks);
}

static const struct phy_ops cv1800b_usb_phy_ops = {
	.power_on = cv1800b_usb_phy_power_on,
	.power_off = cv1800b_usb_phy_power_off,
	.set_mode = cv1800b_usb_phy_set_mode,
};

static const struct udevice_id cv1800b_usb_phy_ids[] = {
	{ .compatible = "sophgo,cv1800b-usb2-phy" },
	{ }
};

U_BOOT_DRIVER(cv1800b_usb_phy) = {
	.name = "cv1800b-usb2-phy",
	.id = UCLASS_PHY,
	.of_match = cv1800b_usb_phy_ids,
	.probe = cv1800b_usb_phy_probe,
	.remove = cv1800b_usb_phy_remove,
	.ops = &cv1800b_usb_phy_ops,
	.priv_auto = sizeof(struct cv1800b_usb_phy),
};
