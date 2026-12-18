// SPDX-License-Identifier: GPL-2.0+
/*
 * SigmaStar FCIE5 SD host, as on the Infinity6C (SSC377).
 *
 * One command, and its data, is a "job": the command goes into a FIFO of
 * byte pairs, the data moves by the block's DMA to a MIU address (DDR from
 * bus address 0), and the job's end sets bits in the MIE event register,
 * which is polled. A read's command and data are one job; a write's data is
 * a second job once the command is answered. The sequence and the register
 * values are the vendor's (hal_sdmmc_v5.c) in its default speed modes, as in
 * the Linux driver of the same name.
 *
 * The card clock is the clkgen's FCIE source select (its third register
 * here), with a gate that disables when set; two glitch-free selects
 * between it and the 12 MHz boot clock (bit 6 of that register, and the
 * SDIO bit of SC_GP_CTRL, the second register) are set once at probe.
 *
 * Card power (vmmc-supply) and the pads (pinctrl) come from the device tree,
 * as does card detect (cd-gpios); without them the slot is left as the boot
 * chain set it and taken to hold a card.
 */

#include <cpu_func.h>
#include <dm.h>
#include <log.h>
#include <mmc.h>
#include <phys2bus.h>
#include <asm/cache.h>
#include <asm/gpio.h>
#include <asm/io.h>
#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/iopoll.h>
#include <linux/kernel.h>

#define FCIE_REG(n)		((n) * 4)

#define FCIE_MIE_EVENT		FCIE_REG(0x00)
#define  MIE_DATA_END		BIT(0)
#define  MIE_CMD_END		BIT(1)
#define  MIE_ERR_STS		BIT(2)
#define  MIE_BUSY_END		BIT(4)
#define  MIE_R2N_RDY		BIT(5)
#define  MIE_EVENTS		(MIE_DATA_END | MIE_CMD_END | MIE_ERR_STS | \
				 MIE_BUSY_END | MIE_R2N_RDY)
#define FCIE_MIE_INT_EN		FCIE_REG(0x01)
#define FCIE_MMA_PRI		FCIE_REG(0x02)
#define  MMA_PRI_INIT		0x33
#define FCIE_DMA_ADDR_L		FCIE_REG(0x03)
#define FCIE_DMA_ADDR_H		FCIE_REG(0x04)
#define FCIE_DMA_LEN_L		FCIE_REG(0x05)
#define FCIE_DMA_LEN_H		FCIE_REG(0x06)
#define FCIE_MIE_FUNC_CTL	FCIE_REG(0x07)
#define  MIE_FUNC_EMMC_EN	BIT(0)
#define FCIE_JOB_BLK_CNT	FCIE_REG(0x08)
#define FCIE_BLK_SIZE		FCIE_REG(0x09)
#define FCIE_CMD_RSP_SIZE	FCIE_REG(0x0a)
#define  CMD_SIZE_5		(5 << 8)
#define FCIE_SD_MODE		FCIE_REG(0x0b)
#define  SD_MODE_CLK_EN		BIT(0)
#define  SD_MODE_BUS_4		BIT(1)
#define FCIE_SD_CTL		FCIE_REG(0x0c)
#define  SD_CTL_RSPR2_EN	BIT(0)
#define  SD_CTL_RSP_EN		BIT(1)
#define  SD_CTL_CMD_EN		BIT(2)
#define  SD_CTL_DTRX_EN		BIT(3)
#define  SD_CTL_JOB_DIR		BIT(4)
#define  SD_CTL_JOB_START	BIT(6)
#define  SD_CTL_ERR_DET_ON	BIT(9)
#define FCIE_SD_STS		FCIE_REG(0x0d)
#define  SD_STS_WR_TOUT		BIT(2)
#define  SD_STS_CMD_NORSP	BIT(3)
#define  SD_STS_CMDRSP_CERR	BIT(4)
#define  SD_STS_RD_TOUT		BIT(5)
#define  SD_STS_ERRORS		GENMASK(5, 0)
#define  SD_STS_DAT0		BIT(8)
#define FCIE_BOOT_MOD		FCIE_REG(0x0e)
#define  BOOT_MOD_BOOT		BIT(2)
#define FCIE_DDR_MOD		FCIE_REG(0x0f)
#define  DDR_MOD_DEFAULT	(BIT(10) | BIT(13) | BIT(14))
#define FCIE_SDIO_MODE		FCIE_REG(0x11)
#define  SDIO_MODE_INIT		BIT(3)
#define FCIE_DMA_ADDR_35_32	FCIE_REG(0x19)
#define FCIE_CFIFO		FCIE_REG(0x20)
#define FCIE_BOOT		FCIE_REG(0x37)
#define  BOOT_NAND_IMI		GENMASK(2, 0)
#define FCIE_RST		FCIE_REG(0x3f)
#define  RST_SOFT_N		BIT(0)
#define  RST_STS		GENMASK(3, 1)

/* the clkgen register of the card clock, and SC_GP_CTRL's select */
#define CLKGEN_GATE		BIT(0)
#define CLKGEN_MUX_SHIFT	2
#define CLKGEN_MUX		GENMASK(5, 2)
#define CLKGEN_BOOT_SEL		BIT(6)
#define SC_GP_SDIO_CLK_SEL	BIT(5)

#define FCIE_CMD_TIMEOUT_US	100000
#define FCIE_DATA_TIMEOUT_US	2000000
#define FCIE_BUSY_TIMEOUT_US	3000000
#define FCIE_RESET_TIMEOUT_US	100000

/* the clkgen's FCIE sources, by select value */
static const unsigned int fcie_rates[] = {
	48000000,	/* upll_384m / 8 */
	43200000,	/* mpll_86m / 2 */
	40000000,	/* upll_320m / 8 */
	36000000,	/* mpll_288m / 8 */
	32000000,	/* upll_320m / 10 */
	20000000,	/* upll_320m / 16 */
	12000000,	/* xtali_12m */
	300000,		/* xtali_12m / 40 */
};

struct sstar_fcie_plat {
	struct mmc_config cfg;
	struct mmc mmc;
};

struct sstar_fcie {
	void __iomem *base;
	void __iomem *clkgen;
	u16 sd_mode;
	unsigned int nrc_us;
	struct gpio_desc cd_gpio;	/* optional: cd-gpios */
};

static void fcie_writew(struct sstar_fcie *h, u16 val, unsigned int reg)
{
	writew(val, h->base + reg);
}

static u16 fcie_readw(struct sstar_fcie *h, unsigned int reg)
{
	return readw(h->base + reg);
}

static void fcie_reset(struct sstar_fcie *h)
{
	u16 v;

	fcie_writew(h, fcie_readw(h, FCIE_SD_CTL) & ~SD_CTL_JOB_START, FCIE_SD_CTL);
	fcie_writew(h, fcie_readw(h, FCIE_RST) & ~RST_SOFT_N, FCIE_RST);
	if (readw_poll_timeout(h->base + FCIE_RST, v, (v & RST_STS) == RST_STS,
			       FCIE_RESET_TIMEOUT_US))
		log_warning("FCIE: reset did not go low\n");
	fcie_writew(h, fcie_readw(h, FCIE_RST) | RST_SOFT_N, FCIE_RST);
	if (readw_poll_timeout(h->base + FCIE_RST, v, !(v & RST_STS),
			       FCIE_RESET_TIMEOUT_US))
		log_warning("FCIE: reset did not go high\n");
}

static void fcie_clear(struct sstar_fcie *h)
{
	fcie_writew(h, SD_STS_ERRORS, FCIE_SD_STS);
	fcie_writew(h, MIE_EVENTS, FCIE_MIE_EVENT);
}

static int fcie_wait(struct sstar_fcie *h, u16 events, unsigned int timeout_us)
{
	u16 ev;

	return readw_poll_timeout(h->base + FCIE_MIE_EVENT, ev,
				  (ev & events) == events ||
				  ((ev & MIE_CMD_END) && (ev & MIE_ERR_STS)),
				  timeout_us);
}

static int fcie_sts_error(struct sstar_fcie *h, struct mmc_cmd *cmd)
{
	u16 sts = fcie_readw(h, FCIE_SD_STS) & SD_STS_ERRORS;

	if (!(cmd->resp_type & MMC_RSP_CRC))
		sts &= ~SD_STS_CMDRSP_CERR;
	if (sts & (SD_STS_CMD_NORSP | SD_STS_RD_TOUT | SD_STS_WR_TOUT))
		return -ETIMEDOUT;
	if (sts)
		return -EILSEQ;
	return 0;
}

static u8 fcie_fifo_byte(struct sstar_fcie *h, unsigned int i)
{
	return readb(h->base + FCIE_CFIFO + (i / 2) * 4 + (i & 1));
}

static void fcie_read_resp(struct sstar_fcie *h, struct mmc_cmd *cmd)
{
	unsigned int i;

	if (cmd->resp_type & MMC_RSP_136) {
		/* the index byte (0x3f), then bits 127..8 */
		for (i = 0; i < 4; i++)
			cmd->response[i] = fcie_fifo_byte(h, 1 + i * 4) << 24 |
					   fcie_fifo_byte(h, 2 + i * 4) << 16 |
					   fcie_fifo_byte(h, 3 + i * 4) << 8 |
					   (i < 3 ? fcie_fifo_byte(h, 4 + i * 4) : 0);
	} else {
		cmd->response[0] = fcie_fifo_byte(h, 1) << 24 |
				   fcie_fifo_byte(h, 2) << 16 |
				   fcie_fifo_byte(h, 3) << 8 |
				   fcie_fifo_byte(h, 4);
	}
}

static int sstar_fcie_send_cmd(struct udevice *dev, struct mmc_cmd *cmd,
			       struct mmc_data *data)
{
	struct sstar_fcie *h = dev_get_priv(dev);
	bool write = data && (data->flags & MMC_DATA_WRITE);
	u16 ctl = SD_CTL_ERR_DET_ON | SD_CTL_CMD_EN;
	u16 rsp_size = 0;
	ulong buf = 0, len = 0;
	bool stuck;
	u16 v;
	int ret;

	if (cmd->resp_type & MMC_RSP_PRESENT) {
		ctl |= SD_CTL_RSP_EN;
		rsp_size = 5;
		if (cmd->resp_type & MMC_RSP_136) {
			ctl |= SD_CTL_RSPR2_EN;
			rsp_size = 16;
		}
	}
	if (write)
		ctl |= SD_CTL_JOB_DIR;

	if (data) {
		u32 addr;

		buf = write ? (ulong)data->src : (ulong)data->dest;
		len = data->blocksize * data->blocks;
		flush_dcache_range(rounddown(buf, ARCH_DMA_MINALIGN),
				   roundup(buf + len, ARCH_DMA_MINALIGN));
		addr = dev_phys_to_bus(dev, buf);
		fcie_writew(h, data->blocksize, FCIE_BLK_SIZE);
		fcie_writew(h, data->blocks, FCIE_JOB_BLK_CNT);
		fcie_writew(h, lower_16_bits(len), FCIE_DMA_LEN_L);
		fcie_writew(h, upper_16_bits(len), FCIE_DMA_LEN_H);
		fcie_writew(h, lower_16_bits(addr), FCIE_DMA_ADDR_L);
		fcie_writew(h, upper_16_bits(addr), FCIE_DMA_ADDR_H);
		fcie_writew(h, 0, FCIE_DMA_ADDR_35_32);
	}

	fcie_writew(h, CMD_SIZE_5 | rsp_size, FCIE_CMD_RSP_SIZE);
	fcie_writew(h, MIE_FUNC_EMMC_EN, FCIE_MIE_FUNC_CTL);
	fcie_writew(h, h->sd_mode, FCIE_SD_MODE);
	fcie_writew(h, 0, FCIE_SD_CTL);
	fcie_writew(h, SDIO_MODE_INIT, FCIE_SDIO_MODE);
	fcie_writew(h, fcie_readw(h, FCIE_BOOT_MOD) & ~BOOT_MOD_BOOT, FCIE_BOOT_MOD);
	fcie_writew(h, fcie_readw(h, FCIE_BOOT) & ~BOOT_NAND_IMI, FCIE_BOOT);
	fcie_writew(h, MMA_PRI_INIT, FCIE_MMA_PRI);
	fcie_writew(h, DDR_MOD_DEFAULT, FCIE_DDR_MOD);

	/* the command token: 0x40 | index, then the argument, MSB first */
	fcie_writew(h, (cmd->cmdarg >> 24) << 8 | (0x40 | cmd->cmdidx), FCIE_CFIFO);
	fcie_writew(h, ((cmd->cmdarg >> 8) & 0xff) << 8 |
		    ((cmd->cmdarg >> 16) & 0xff), FCIE_CFIFO + 4);
	fcie_writew(h, cmd->cmdarg & 0xff, FCIE_CFIFO + 8);

	udelay(h->nrc_us);
	fcie_clear(h);

	if (data && !write) {
		fcie_writew(h, ctl | SD_CTL_DTRX_EN, FCIE_SD_CTL);
		fcie_writew(h, ctl | SD_CTL_DTRX_EN | SD_CTL_JOB_START, FCIE_SD_CTL);
		ret = fcie_wait(h, MIE_CMD_END | MIE_DATA_END,
				FCIE_CMD_TIMEOUT_US + FCIE_DATA_TIMEOUT_US);
	} else {
		fcie_writew(h, ctl, FCIE_SD_CTL);
		fcie_writew(h, ctl | SD_CTL_JOB_START, FCIE_SD_CTL);
		ret = fcie_wait(h, MIE_CMD_END, FCIE_CMD_TIMEOUT_US);
	}
	stuck = ret != 0;
	if (!ret)
		ret = fcie_sts_error(h, cmd);
	if (ret)
		goto out;

	fcie_read_resp(h, cmd);

	if (cmd->resp_type & MMC_RSP_BUSY) {
		ret = readw_poll_timeout(h->base + FCIE_SD_STS, v, v & SD_STS_DAT0,
					 FCIE_BUSY_TIMEOUT_US);
		if (ret)
			goto out;
	}

	if (write) {
		fcie_clear(h);
		ctl = SD_CTL_ERR_DET_ON | SD_CTL_JOB_DIR | SD_CTL_DTRX_EN;
		fcie_writew(h, ctl, FCIE_SD_CTL);
		fcie_writew(h, ctl | SD_CTL_JOB_START, FCIE_SD_CTL);
		ret = fcie_wait(h, MIE_DATA_END, FCIE_DATA_TIMEOUT_US);
		stuck = ret != 0;
		if (!ret)
			ret = fcie_sts_error(h, cmd);
		if (!ret)
			ret = readw_poll_timeout(h->base + FCIE_SD_STS, v,
						 v & SD_STS_DAT0,
						 FCIE_BUSY_TIMEOUT_US);
	}

out:
	if (data && !write)
		invalidate_dcache_range(rounddown(buf, ARCH_DMA_MINALIGN),
					roundup(buf + len, ARCH_DMA_MINALIGN));
	/* as the vendor's _SDMMC_EndProcess: reset after a job that never ended */
	if (stuck)
		fcie_reset(h);
	fcie_clear(h);
	return ret;
}

static int sstar_fcie_set_ios(struct udevice *dev)
{
	struct sstar_fcie_plat *plat = dev_get_plat(dev);
	struct sstar_fcie *h = dev_get_priv(dev);
	struct mmc *mmc = &plat->mmc;
	unsigned int i, rate = 0;
	u16 v;

	if (mmc->clock && h->clkgen) {
		/* the fastest source at or below the request */
		for (i = 0; i < ARRAY_SIZE(fcie_rates) - 1; i++)
			if (fcie_rates[i] <= mmc->clock)
				break;
		rate = fcie_rates[i];
		v = readw(h->clkgen) & ~(CLKGEN_GATE | CLKGEN_MUX);
		writew(v | CLKGEN_BOOT_SEL | i << CLKGEN_MUX_SHIFT, h->clkgen);
	} else if (h->clkgen) {
		writew(readw(h->clkgen) | CLKGEN_GATE, h->clkgen);
	}
	/* the vendor's wait before a command (Nrc), from the clock */
	h->nrc_us = rate >= 8000000 ? 1 : rate >= 1000000 ? 8 :
		    rate >= 400000 ? 20 : rate >= 100000 ? 81 : 100;

	h->sd_mode = mmc->clock ? SD_MODE_CLK_EN : 0;
	if (mmc->bus_width == 4)
		h->sd_mode |= SD_MODE_BUS_4;
	fcie_writew(h, h->sd_mode, FCIE_SD_MODE);
	return 0;
}

static int sstar_fcie_get_cd(struct udevice *dev)
{
	struct sstar_fcie *h = dev_get_priv(dev);

	/* without cd-gpios the slot is taken to hold a card */
	if (!CONFIG_IS_ENABLED(DM_GPIO) || !dm_gpio_is_valid(&h->cd_gpio))
		return 1;
	return dm_gpio_get_value(&h->cd_gpio);
}

static const struct dm_mmc_ops sstar_fcie_ops = {
	.send_cmd = sstar_fcie_send_cmd,
	.set_ios = sstar_fcie_set_ios,
	.get_cd = sstar_fcie_get_cd,
};

static int sstar_fcie_probe(struct udevice *dev)
{
	struct mmc_uclass_priv *upriv = dev_get_uclass_priv(dev);
	struct sstar_fcie_plat *plat = dev_get_plat(dev);
	struct mmc_config *cfg = &plat->cfg;
	struct sstar_fcie *h = dev_get_priv(dev);
	void __iomem *gp;
	int ret;

	h->base = dev_read_addr_index_ptr(dev, 0);
	if (!h->base)
		return -EINVAL;
	gp = dev_read_addr_index_ptr(dev, 1);
	h->clkgen = dev_read_addr_index_ptr(dev, 2);
	if (gp)
		writew(readw(gp) | SC_GP_SDIO_CLK_SEL, gp);

	cfg->name = dev->name;
	cfg->voltages = MMC_VDD_32_33 | MMC_VDD_33_34;
	cfg->f_min = 300000;
	cfg->f_max = dev_read_u32_default(dev, "max-frequency", 48000000);
	cfg->b_max = 256;
	ret = mmc_of_parse(dev, cfg);
	if (ret)
		return ret;
	cfg->host_caps &= MMC_MODE_1BIT | MMC_MODE_4BIT | MMC_MODE_HS |
			  MMC_MODE_HS_52MHz;

	if (CONFIG_IS_ENABLED(DM_GPIO))
		gpio_request_by_name(dev, "cd-gpios", 0, &h->cd_gpio,
				     GPIOD_IS_IN);

	fcie_reset(h);
	fcie_writew(h, 0, FCIE_MIE_INT_EN);
	fcie_clear(h);

	upriv->mmc = &plat->mmc;
	return 0;
}

static int sstar_fcie_bind(struct udevice *dev)
{
	struct sstar_fcie_plat *plat = dev_get_plat(dev);

	return mmc_bind(dev, &plat->mmc, &plat->cfg);
}

static const struct udevice_id sstar_fcie_ids[] = {
	{ .compatible = "sstar,infinity6c-fcie" },
	{ }
};

U_BOOT_DRIVER(sstar_fcie) = {
	.name = "sstar_fcie",
	.id = UCLASS_MMC,
	.of_match = sstar_fcie_ids,
	.ops = &sstar_fcie_ops,
	.bind = sstar_fcie_bind,
	.probe = sstar_fcie_probe,
	.priv_auto = sizeof(struct sstar_fcie),
	.plat_auto = sizeof(struct sstar_fcie_plat),
};
