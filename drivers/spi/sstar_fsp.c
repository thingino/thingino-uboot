// SPDX-License-Identifier: GPL-2.0+
/*
 * SigmaStar FSP-QSPI: the boot SPI NOR controller of the Infinity6C.
 *
 * The FSP is a small sequencer in RIU bank 0x0016: a 15-byte write buffer
 * (0x60-0x64, then 0x70-0x72), a 10-byte read buffer (0x65-0x69), write and
 * read counts in 0x6a and 0x6b, a fire at 0x6d, a done flag at 0x6e and its
 * clear at 0x6f. Each RIU register is 16 bits wide and four bytes apart. The
 * QSPI bank (0x0017) holds the software chip select at 0x0a: bit 0 enables
 * it, bit 1 drives it high. With it one SPI transfer spans as many fires as
 * it needs, so any spi-mem operation is sent as its opcode, address and
 * dummy bytes, then its data, fifteen bytes out or ten in at a time.
 *
 * Reads go through the XIU window instead, where the boot chain leaves the
 * NOR mapped for reading, which is far faster than ten bytes a fire.
 *
 * The register use follows the vendor's FSP_QSPI driver and the Linux
 * driver of the same name.
 */

#include <dm.h>
#include <errno.h>
#include <log.h>
#include <spi.h>
#include <spi-mem.h>
#include <asm/io.h>
#include <linux/bitops.h>
#include <linux/iopoll.h>
#include <linux/kernel.h>

#define FSP_WBF			0x60
#define FSP_RBF			0x65
#define FSP_WBF_SIZE		0x6a
#define FSP_RBF_SIZE		0x6b
#define FSP_CTRL		0x6c
#define  FSP_CTRL_ENABLE	BIT(0)
#define  FSP_CTRL_RESET		BIT(1)
#define FSP_TRIGGER		0x6d
#define FSP_DONE		0x6e
#define  FSP_DONE_FLAG		BIT(0)
#define FSP_DONE_CLR		0x6f
#define FSP_WBF2		0x70
#define FSP_OUTSIDE_SIZE	0x78
#define FSP_OUTSIDE_CTRL	0x79

#define QSPI_SW_CS		0x0a
#define  QSPI_SW_CS_EN		BIT(0)
#define  QSPI_SW_CS_HIGH	BIT(1)

#define FSP_WBF_LEN		15	/* 10 in WBF, 5 in WBF2 */
#define FSP_WBF1_LEN		10
#define FSP_RBF_LEN		10
#define FSP_TIMEOUT_US		100000

#define SPINOR_OP_READ		0x03
#define SPINOR_OP_READ_FAST	0x0b

struct sstar_fsp {
	void __iomem *fsp;
	void __iomem *qspi;
	void __iomem *xiu;
	fdt_size_t xiu_size;
};

/* RIU: 16-bit registers four bytes apart, each byte addressable */
static void fsp_writew(struct sstar_fsp *f, unsigned int reg, u16 val)
{
	writew(val, f->fsp + reg * 4);
}

static void fsp_wbf_byte(struct sstar_fsp *f, unsigned int i, u8 b)
{
	unsigned int reg = i < FSP_WBF1_LEN ? FSP_WBF + i / 2 :
			   FSP_WBF2 + (i - FSP_WBF1_LEN) / 2;

	writeb(b, f->fsp + reg * 4 + (i & 1));
}

static u8 fsp_rbf_byte(struct sstar_fsp *f, unsigned int i)
{
	return readb(f->fsp + (FSP_RBF + i / 2) * 4 + (i & 1));
}

static void fsp_cs(struct sstar_fsp *f, bool select)
{
	void __iomem *reg = f->qspi + QSPI_SW_CS * 4;
	u8 v = readb(reg) & ~(QSPI_SW_CS_EN | QSPI_SW_CS_HIGH);

	if (select) {
		/* take the chip select over, high, then pull it low */
		writeb(v | QSPI_SW_CS_EN | QSPI_SW_CS_HIGH, reg);
		writeb(v | QSPI_SW_CS_EN, reg);
	} else {
		writeb(v | QSPI_SW_CS_EN | QSPI_SW_CS_HIGH, reg);
		writeb(v, reg);
	}
}

/* One fire: ntx bytes out, then nrx bytes in, chip select left as it is. */
static int fsp_fire(struct sstar_fsp *f, const u8 *tx, unsigned int ntx,
		    u8 *rx, unsigned int nrx)
{
	unsigned int i;
	u16 done;
	int ret;

	for (i = 0; i < ntx; i++)
		fsp_wbf_byte(f, i, tx[i]);
	fsp_writew(f, FSP_CTRL, FSP_CTRL_ENABLE | FSP_CTRL_RESET);
	fsp_writew(f, FSP_WBF_SIZE, ntx);
	fsp_writew(f, FSP_RBF_SIZE, nrx);
	fsp_writew(f, FSP_TRIGGER, 1);
	ret = readw_poll_timeout(f->fsp + FSP_DONE * 4, done,
				 done & FSP_DONE_FLAG, FSP_TIMEOUT_US);
	if (!ret)
		for (i = 0; i < nrx; i++)
			rx[i] = fsp_rbf_byte(f, i);
	fsp_writew(f, FSP_DONE_CLR, 1);
	if (ret)
		log_err("FSP fire timed out\n");
	return ret;
}

static int fsp_send(struct sstar_fsp *f, const u8 *buf, unsigned int len)
{
	while (len) {
		unsigned int n = min_t(unsigned int, len, FSP_WBF_LEN);
		int ret = fsp_fire(f, buf, n, NULL, 0);

		if (ret)
			return ret;
		buf += n;
		len -= n;
	}
	return 0;
}

static int fsp_recv(struct sstar_fsp *f, u8 *buf, unsigned int len)
{
	while (len) {
		unsigned int n = min_t(unsigned int, len, FSP_RBF_LEN);
		int ret = fsp_fire(f, NULL, 0, buf, n);

		if (ret)
			return ret;
		buf += n;
		len -= n;
	}
	return 0;
}

static bool sstar_fsp_supports_op(struct spi_slave *slave,
				  const struct spi_mem_op *op)
{
	if (op->cmd.buswidth > 1 || op->cmd.nbytes != 1 ||
	    (op->addr.nbytes && op->addr.buswidth > 1) ||
	    (op->dummy.nbytes && op->dummy.buswidth > 1) ||
	    (op->data.nbytes && op->data.buswidth > 1))
		return false;
	if (op->addr.nbytes > 4 || op->dummy.nbytes > 8)
		return false;
	return spi_mem_default_supports_op(slave, op);
}

/* A plain or fast read of the mapped range: copy it out of the XIU window. */
static bool fsp_xiu_read(struct sstar_fsp *f, const struct spi_mem_op *op)
{
	u64 addr = op->addr.val;

	if (!f->xiu || op->data.dir != SPI_MEM_DATA_IN || !op->data.nbytes)
		return false;
	if (op->cmd.opcode != SPINOR_OP_READ &&
	    op->cmd.opcode != SPINOR_OP_READ_FAST)
		return false;
	if (op->addr.nbytes != 3 || addr + op->data.nbytes > f->xiu_size)
		return false;
	memcpy_fromio(op->data.buf.in, f->xiu + addr, op->data.nbytes);
	return true;
}

static int sstar_fsp_exec_op(struct spi_slave *slave,
			     const struct spi_mem_op *op)
{
	struct sstar_fsp *f = dev_get_priv(slave->dev->parent);
	u8 hdr[1 + 4 + 8];
	unsigned int n = 0, i;
	int ret;

	if (fsp_xiu_read(f, op))
		return 0;

	hdr[n++] = op->cmd.opcode;
	for (i = op->addr.nbytes; i > 0; i--)
		hdr[n++] = op->addr.val >> (8 * (i - 1));
	for (i = 0; i < op->dummy.nbytes; i++)
		hdr[n++] = 0xff;

	fsp_writew(f, FSP_OUTSIDE_CTRL, 0);
	fsp_writew(f, FSP_OUTSIDE_SIZE, 0);
	fsp_cs(f, true);
	ret = fsp_send(f, hdr, n);
	if (!ret && op->data.nbytes) {
		if (op->data.dir == SPI_MEM_DATA_OUT)
			ret = fsp_send(f, op->data.buf.out, op->data.nbytes);
		else
			ret = fsp_recv(f, op->data.buf.in, op->data.nbytes);
	}
	fsp_cs(f, false);
	return ret;
}

static const struct spi_controller_mem_ops sstar_fsp_mem_ops = {
	.supports_op = sstar_fsp_supports_op,
	.exec_op = sstar_fsp_exec_op,
};

static int sstar_fsp_set_speed(struct udevice *bus, uint hz)
{
	/* the IPL has set the clock; the FSP has no divider of its own here */
	return 0;
}

static int sstar_fsp_set_mode(struct udevice *bus, uint mode)
{
	return 0;
}

static int sstar_fsp_probe(struct udevice *dev)
{
	struct sstar_fsp *f = dev_get_priv(dev);
	fdt_addr_t addr;

	f->fsp = dev_read_addr_name_ptr(dev, "fsp");
	f->qspi = dev_read_addr_name_ptr(dev, "qspi");
	if (!f->fsp || !f->qspi)
		return -EINVAL;
	addr = dev_read_addr_size_name(dev, "xiu", &f->xiu_size);
	if (addr != FDT_ADDR_T_NONE)
		f->xiu = (void __iomem *)addr;
	return 0;
}

static const struct dm_spi_ops sstar_fsp_ops = {
	.mem_ops = &sstar_fsp_mem_ops,
	.set_speed = sstar_fsp_set_speed,
	.set_mode = sstar_fsp_set_mode,
};

static const struct udevice_id sstar_fsp_ids[] = {
	{ .compatible = "sstar,infinity6c-fsp-qspi" },
	{ }
};

U_BOOT_DRIVER(sstar_fsp) = {
	.name = "sstar_fsp_qspi",
	.id = UCLASS_SPI,
	.of_match = sstar_fsp_ids,
	.ops = &sstar_fsp_ops,
	.probe = sstar_fsp_probe,
	.priv_auto = sizeof(struct sstar_fsp),
};
