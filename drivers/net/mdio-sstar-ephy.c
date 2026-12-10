// SPDX-License-Identifier: GPL-2.0+
/*
 * SigmaStar Infinity6C internal 10/100 PHY as an MDIO bus.
 *
 * The PHY's IEEE registers are memory-mapped in their own RIU bank (0x1518),
 * register n at 4 * n. The EMAC's management interface does not reach it
 * (reads there return 0 on silicon). Each read first sets bit 2 of register
 * 1, as the vendor driver does.
 */

#include <dm.h>
#include <miiphy.h>
#include <asm/io.h>
#include <linux/delay.h>

#define EPHY_READ_LATCH		BIT(2)

struct sstar_ephy_mdio {
	void __iomem *base;
	int addr;
};

static int sstar_ephy_read(struct udevice *dev, int addr, int devad, int reg)
{
	struct sstar_ephy_mdio *p = dev_get_priv(dev);

	if (addr != p->addr || reg > 31)
		return 0xffff;
	writel(readl(p->base + 4) | EPHY_READ_LATCH, p->base + 4);
	udelay(1);
	return readl(p->base + reg * 4) & 0xffff;
}

static int sstar_ephy_write(struct udevice *dev, int addr, int devad, int reg,
			    u16 val)
{
	struct sstar_ephy_mdio *p = dev_get_priv(dev);

	if (addr != p->addr || reg > 31)
		return 0;
	writel(val, p->base + reg * 4);
	return 0;
}

static int sstar_ephy_probe(struct udevice *dev)
{
	struct sstar_ephy_mdio *p = dev_get_priv(dev);
	ofnode child;

	p->base = dev_read_addr_ptr(dev);
	if (!p->base)
		return -EINVAL;
	/* the one PHY: the child node's address (0 on the Infinity6C) */
	p->addr = 0;
	dev_for_each_subnode(child, dev)
		p->addr = ofnode_read_u32_default(child, "reg", 0);
	return 0;
}

static const struct mdio_ops sstar_ephy_ops = {
	.read = sstar_ephy_read,
	.write = sstar_ephy_write,
};

static const struct udevice_id sstar_ephy_ids[] = {
	{ .compatible = "sstar,infinity6c-ephy-mdio" },
	{ }
};

U_BOOT_DRIVER(sstar_ephy_mdio) = {
	.name = "sstar_ephy_mdio",
	.id = UCLASS_MDIO,
	.of_match = sstar_ephy_ids,
	.ops = &sstar_ephy_ops,
	.probe = sstar_ephy_probe,
	.priv_auto = sizeof(struct sstar_ephy_mdio),
};
