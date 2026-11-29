// SPDX-License-Identifier: GPL-2.0-only

#include <asm/io.h>
#include <dm.h>
#include <linux/bitops.h>
#include <linux/errno.h>
#include <reset-uclass.h>

struct cv1800b_reset {
	void __iomem *base;
	fdt_size_t size;
};

static int cv1800b_set_reset(struct reset_ctl *reset, bool assert)
{
	struct cv1800b_reset *priv = dev_get_priv(reset->dev);
	ulong offset = (reset->id / 32) * sizeof(u32);
	u32 mask = BIT(reset->id % 32);

	if (offset >= priv->size)
		return -EINVAL;

	clrsetbits_le32(priv->base + offset, mask, assert ? 0 : mask);
	return 0;
}

static int cv1800b_assert(struct reset_ctl *reset)
{
	return cv1800b_set_reset(reset, true);
}

static int cv1800b_deassert(struct reset_ctl *reset)
{
	return cv1800b_set_reset(reset, false);
}

static int cv1800b_probe(struct udevice *dev)
{
	struct cv1800b_reset *priv = dev_get_priv(dev);
	fdt_addr_t address = dev_read_addr_size(dev, &priv->size);

	if (address == FDT_ADDR_T_NONE)
		return -EINVAL;

	priv->base = (void __iomem *)(uintptr_t)address;
	return 0;
}

static const struct reset_ops cv1800b_reset_ops = {
	.rst_assert = cv1800b_assert,
	.rst_deassert = cv1800b_deassert,
};

static const struct udevice_id cv1800b_reset_ids[] = {
	{ .compatible = "sophgo,cv1800b-reset" },
	{ }
};

U_BOOT_DRIVER(cv1800b_reset) = {
	.name = "cv1800b-reset",
	.id = UCLASS_RESET,
	.of_match = cv1800b_reset_ids,
	.probe = cv1800b_probe,
	.ops = &cv1800b_reset_ops,
	.priv_auto = sizeof(struct cv1800b_reset),
};
