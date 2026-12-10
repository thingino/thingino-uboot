// SPDX-License-Identifier: GPL-2.0+
/*
 * SigmaStar/MStar EMAC: an AT91RM9200-style Cadence EMAC (Linux drives it
 * as macb's at91ether), whose 32-bit view of the block puts register N at
 * N * 2.
 *
 * Received frames land in a ring of descriptors and buffers; a frame is sent
 * from one buffer whose address goes into TAR and length into TCR. The ring
 * and the buffers live in non-cached memory. The bus masters see DRAM from
 * bus address 0 (the device tree's dma-ranges).
 */

#include <cpu_func.h>
#include <dm.h>
#include <log.h>
#include <miiphy.h>
#include <net.h>
#include <phy.h>
#include <phys2bus.h>
#include <asm/io.h>
#include <linux/delay.h>
#include <linux/iopoll.h>
#include <linux/kernel.h>
#include "macb.h"

#define EMAC_RX_DESCR		16
#define EMAC_RBUFF_SZ		0x600	/* 1518 rounded up */
#define EMAC_TX_TIMEOUT_US	100000


struct emac_desc {
	u32 addr;
	u32 ctrl;
};

struct sstar_emac {
	void __iomem *regs;
	struct phy_device *phy;
	struct emac_desc *ring;
	u8 *rx_buf;
	u8 *tx_buf;
	unsigned int rx_tail;
	u32 isr;	/* ISR bits read and not yet acted on: ISR clears on read */
};

static u32 emac_readl(struct sstar_emac *e, unsigned int off)
{
	return readl(e->regs + off * 2);
}

static void emac_writel(struct sstar_emac *e, unsigned int off, u32 val)
{
	writel(val, e->regs + off * 2);
}

static u32 emac_isr(struct sstar_emac *e)
{
	e->isr |= emac_readl(e, MACB_ISR);
	return e->isr;
}

static u32 emac_bus(struct udevice *dev, void *p)
{
	return dev_phys_to_bus(dev, (phys_addr_t)(uintptr_t)p);
}

static int sstar_emac_write_hwaddr(struct udevice *dev)
{
	struct eth_pdata *pdata = dev_get_plat(dev);
	struct sstar_emac *e = dev_get_priv(dev);
	const u8 *a = pdata->enetaddr;

	emac_writel(e, MACB_SA1B, a[0] | a[1] << 8 | a[2] << 16 | a[3] << 24);
	emac_writel(e, MACB_SA1T, a[4] | a[5] << 8);
	return 0;
}

static int sstar_emac_start(struct udevice *dev)
{
	struct sstar_emac *e = dev_get_priv(dev);
	u32 ncfgr;
	int i, ret;

	ret = phy_startup(e->phy);
	if (ret)
		return ret;
	if (!e->phy->link) {
		log_err("%s: no link\n", dev->name);
		return -ENETDOWN;
	}

	ncfgr = MACB_BF(CLK, MACB_CLK_DIV32) | MACB_BIT(BIG);
	if (e->phy->speed == SPEED_100)
		ncfgr |= MACB_BIT(SPD);
	if (e->phy->duplex == DUPLEX_FULL)
		ncfgr |= MACB_BIT(FD);
	emac_writel(e, MACB_NCFGR, ncfgr);

	for (i = 0; i < EMAC_RX_DESCR; i++) {
		e->ring[i].addr = emac_bus(dev, e->rx_buf + i * EMAC_RBUFF_SZ) &
				  ~(MACB_BIT(RX_USED) | MACB_BIT(RX_WRAP));
		e->ring[i].ctrl = 0;
	}
	e->ring[EMAC_RX_DESCR - 1].addr |= MACB_BIT(RX_WRAP);
	e->rx_tail = 0;
	emac_writel(e, MACB_RBQP, emac_bus(dev, e->ring));

	emac_writel(e, MACB_RSR, ~0);
	emac_writel(e, MACB_TSR, ~0);
	emac_readl(e, MACB_ISR);
	e->isr = 0;
	emac_writel(e, MACB_NCR, MACB_BIT(CLRSTAT));
	emac_writel(e, MACB_NCR, MACB_BIT(RE) | MACB_BIT(TE));
	return 0;
}

static int sstar_emac_send(struct udevice *dev, void *packet, int len)
{
	struct sstar_emac *e = dev_get_priv(dev);
	u32 tsr;
	int ret;

	ret = readl_poll_timeout(e->regs + MACB_TSR * 2, tsr,
				 tsr & MACB_BIT(RM9200_BNQ), EMAC_TX_TIMEOUT_US);
	if (ret) {
		log_err("%s: transmitter busy\n", dev->name);
		return ret;
	}
	memcpy(e->tx_buf, packet, len);
	e->isr &= ~MACB_BIT(TCOMP);
	emac_writel(e, MACB_TAR, emac_bus(dev, e->tx_buf));
	emac_writel(e, MACB_TCR, len);
	/* done is TCOMP in ISR, as at91ether takes it */
	ret = read_poll_timeout(emac_isr, tsr, tsr & MACB_BIT(TCOMP), 1,
				EMAC_TX_TIMEOUT_US, e);
	e->isr &= ~MACB_BIT(TCOMP);
	emac_writel(e, MACB_TSR, emac_readl(e, MACB_TSR));
	if (ret)
		log_err("%s: transmit timed out\n", dev->name);
	return ret;
}

static int sstar_emac_recv(struct udevice *dev, int flags, uchar **packetp)
{
	struct sstar_emac *e = dev_get_priv(dev);
	struct emac_desc *d = &e->ring[e->rx_tail];

	if (emac_isr(e) & MACB_BIT(RXUBR)) {
		/* out of buffers: restart the receiver (EMAC erratum) */
		u32 ncr = emac_readl(e, MACB_NCR);

		e->isr &= ~MACB_BIT(RXUBR);
		emac_writel(e, MACB_RSR, emac_readl(e, MACB_RSR));
		emac_writel(e, MACB_NCR, ncr & ~MACB_BIT(RE));
		emac_writel(e, MACB_NCR, ncr | MACB_BIT(RE));
	}
	if (!(d->addr & MACB_BIT(RX_USED)))
		return -EAGAIN;
	*packetp = e->rx_buf + e->rx_tail * EMAC_RBUFF_SZ;
	return MACB_BFEXT(RX_FRMLEN, d->ctrl);
}

static int sstar_emac_free_pkt(struct udevice *dev, uchar *packet, int len)
{
	struct sstar_emac *e = dev_get_priv(dev);

	e->ring[e->rx_tail].addr &= ~MACB_BIT(RX_USED);
	e->rx_tail = (e->rx_tail + 1) % EMAC_RX_DESCR;
	return 0;
}

static void sstar_emac_stop(struct udevice *dev)
{
	struct sstar_emac *e = dev_get_priv(dev);

	emac_writel(e, MACB_NCR, 0);
	phy_shutdown(e->phy);
}

static int sstar_emac_probe(struct udevice *dev)
{
	struct sstar_emac *e = dev_get_priv(dev);

	e->regs = dev_read_addr_ptr(dev);
	if (!e->regs)
		return -EINVAL;

	e->ring = (void *)noncached_alloc(EMAC_RX_DESCR * sizeof(*e->ring),
					  ARCH_DMA_MINALIGN);
	e->rx_buf = (void *)noncached_alloc(EMAC_RX_DESCR * EMAC_RBUFF_SZ,
					    ARCH_DMA_MINALIGN);
	e->tx_buf = (void *)noncached_alloc(PKTSIZE_ALIGN, ARCH_DMA_MINALIGN);
	if (!e->ring || !e->rx_buf || !e->tx_buf)
		return -ENOMEM;

	emac_writel(e, MACB_NCR, 0);
	emac_writel(e, MACB_NCFGR, MACB_BF(CLK, MACB_CLK_DIV32) | MACB_BIT(BIG));

	e->phy = dm_eth_phy_connect(dev);
	if (!e->phy)
		return -ENODEV;
	return phy_config(e->phy);
}

static const struct eth_ops sstar_emac_ops = {
	.start = sstar_emac_start,
	.send = sstar_emac_send,
	.recv = sstar_emac_recv,
	.free_pkt = sstar_emac_free_pkt,
	.stop = sstar_emac_stop,
	.write_hwaddr = sstar_emac_write_hwaddr,
};

static const struct udevice_id sstar_emac_ids[] = {
	{ .compatible = "mstar,msc313-emac" },
	{ }
};

U_BOOT_DRIVER(sstar_emac) = {
	.name = "sstar_emac",
	.id = UCLASS_ETH,
	.of_match = sstar_emac_ids,
	.ops = &sstar_emac_ops,
	.probe = sstar_emac_probe,
	.priv_auto = sizeof(struct sstar_emac),
	.plat_auto = sizeof(struct eth_pdata),
};
