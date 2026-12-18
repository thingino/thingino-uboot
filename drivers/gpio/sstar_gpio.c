// SPDX-License-Identifier: GPL-2.0+
/*
 * SigmaStar Infinity6C pad GPIOs.
 *
 * Each pad of the PADGPIO bank has one 16-bit register (on a 32-bit
 * stride): IN in bit 0, OUT in bit 1, OEN (0 drives the pad) in bit 2 and
 * GPIO mode in bit 3, which takes the pad from whatever function the pad
 * mux gave it. The line numbers are the vendor's GPIO numbers; the table
 * gives each line's register. The SD pads (their GPIO mode is elsewhere),
 * the SAR pads and the Ethernet pads are not handled.
 */

#include <dm.h>
#include <asm/gpio.h>
#include <asm/io.h>
#include <errno.h>
#include <linux/bitops.h>

#define PAD_IN		BIT(0)
#define PAD_OUT		BIT(1)
#define PAD_OEN		BIT(2)
#define PAD_GPIO_MODE	BIT(3)

#define NONE		0xff

static const u8 sstar_i6c_pad_reg[] = {
	[0] = 0x00,	/* PAD_SD1_IO1 */
	[1] = 0x01,	/* PAD_SD1_IO0 */
	[2] = 0x02,	/* PAD_SD1_IO5 */
	[3] = 0x03,	/* PAD_SD1_IO4 */
	[4] = 0x04,	/* PAD_SD1_IO3 */
	[5] = 0x05,	/* PAD_SD1_IO2 */
	[6] = 0x06,	/* PAD_SD1_IO6 */
	[7] = 0x07,	/* PAD_UART1_RX */
	[8] = 0x08,	/* PAD_UART1_TX */
	[9] = 0x09,	/* PAD_SPI0_CZ */
	[10] = 0x0a,	/* PAD_SPI0_CK */
	[11] = 0x0b,	/* PAD_SPI0_DI */
	[12] = 0x0c,	/* PAD_SPI0_DO */
	[13] = 0x0d,	/* PAD_PWM0 */
	[14] = 0x0e,	/* PAD_PWM1 */
	[15] = NONE,	/* PAD_SD_CLK */
	[16] = NONE,	/* PAD_SD_CMD */
	[17] = NONE,	/* PAD_SD_D0 */
	[18] = NONE,	/* PAD_SD_D1 */
	[19] = NONE,	/* PAD_SD_D2 */
	[20] = NONE,	/* PAD_SD_D3 */
	[21] = 0x15,	/* PAD_USB_CID */
	[22] = 0x16,	/* PAD_PM_SD_CDZ */
	[23] = 0x17,	/* PAD_PM_IRIN */
	[24] = 0x19,	/* PAD_PM_UART_RX */
	[25] = 0x1a,	/* PAD_PM_UART_TX */
	[26] = 0x1b,	/* PAD_PM_GPIO0 */
	[27] = 0x1c,	/* PAD_PM_GPIO1 */
	[28] = 0x1d,	/* PAD_PM_GPIO2 */
	[29] = 0x1e,	/* PAD_PM_GPIO3 */
	[30] = 0x1f,	/* PAD_PM_GPIO4 */
	[31] = 0x20,	/* PAD_PM_GPIO7 */
	[32] = 0x21,	/* PAD_PM_GPIO8 */
	[33] = 0x22,	/* PAD_PM_GPIO9 */
	[34] = 0x23,	/* PAD_PM_SPI_CZ */
	[35] = 0x24,	/* PAD_PM_SPI_DI */
	[36] = 0x25,	/* PAD_PM_SPI_WPZ */
	[37] = 0x26,	/* PAD_PM_SPI_DO */
	[38] = 0x27,	/* PAD_PM_SPI_CK */
	[39] = 0x28,	/* PAD_PM_SPI_HLD */
	[40] = 0x29,	/* PAD_PM_LED0 */
	[41] = 0x2a,	/* PAD_PM_LED1 */
	[42] = 0x31,	/* PAD_FUART_RX */
	[43] = 0x32,	/* PAD_FUART_TX */
	[44] = 0x33,	/* PAD_FUART_CTS */
	[45] = 0x34,	/* PAD_FUART_RTS */
	[46] = 0x35,	/* PAD_GPIO0 */
	[47] = 0x36,	/* PAD_GPIO1 */
	[48] = 0x37,	/* PAD_GPIO2 */
	[49] = 0x38,	/* PAD_GPIO3 */
	[50] = 0x39,	/* PAD_GPIO4 */
	[51] = 0x3a,	/* PAD_GPIO5 */
	[52] = 0x3b,	/* PAD_GPIO6 */
	[53] = 0x3c,	/* PAD_GPIO7 */
	[54] = 0x3d,	/* PAD_GPIO14 */
	[55] = 0x3e,	/* PAD_GPIO15 */
	[56] = 0x3f,	/* PAD_I2C0_SCL */
	[57] = 0x40,	/* PAD_I2C0_SDA */
	[58] = 0x41,	/* PAD_I2C1_SCL */
	[59] = 0x42,	/* PAD_I2C1_SDA */
	[60] = 0x43,	/* PAD_SR_IO00 */
	[61] = 0x44,	/* PAD_SR_IO01 */
	[62] = 0x45,	/* PAD_SR_IO02 */
	[63] = 0x46,	/* PAD_SR_IO03 */
	[64] = 0x47,	/* PAD_SR_IO04 */
	[65] = 0x48,	/* PAD_SR_IO05 */
	[66] = 0x49,	/* PAD_SR_IO06 */
	[67] = 0x4a,	/* PAD_SR_IO07 */
	[68] = 0x4b,	/* PAD_SR_IO08 */
	[69] = 0x4c,	/* PAD_SR_IO09 */
	[70] = 0x4d,	/* PAD_SR_IO10 */
	[71] = 0x4e,	/* PAD_SR_IO11 */
	[72] = 0x4f,	/* PAD_SR_IO12 */
	[73] = 0x50,	/* PAD_SR_IO13 */
	[74] = 0x51,	/* PAD_SR_IO14 */
	[75] = 0x52,	/* PAD_SR_IO15 */
	[76] = 0x53,	/* PAD_SR_IO16 */
	[77] = 0x54,	/* PAD_SR_IO17 */
	[78] = NONE,	/* PAD_SAR_GPIO3 */
	[79] = NONE,	/* PAD_SAR_GPIO2 */
	[80] = NONE,	/* PAD_SAR_GPIO1 */
	[81] = NONE,	/* PAD_SAR_GPIO0 */
	[82] = NONE,	/* PAD_ETH_RN */
	[83] = NONE,	/* PAD_ETH_RP */
	[84] = NONE,	/* PAD_ETH_TN */
	[85] = NONE,	/* PAD_ETH_TP */
};

struct sstar_gpio_priv {
	void __iomem *base;
};

static void __iomem *sstar_gpio_reg(struct udevice *dev, unsigned int offset)
{
	struct sstar_gpio_priv *priv = dev_get_priv(dev);

	if (offset >= ARRAY_SIZE(sstar_i6c_pad_reg) ||
	    sstar_i6c_pad_reg[offset] == NONE)
		return NULL;
	return priv->base + sstar_i6c_pad_reg[offset] * 4;
}

static int sstar_gpio_direction_input(struct udevice *dev, unsigned int offset)
{
	void __iomem *reg = sstar_gpio_reg(dev, offset);

	if (!reg)
		return -EOPNOTSUPP;
	setbits_le16(reg, PAD_GPIO_MODE | PAD_OEN);
	return 0;
}

static int sstar_gpio_direction_output(struct udevice *dev, unsigned int offset,
				       int value)
{
	void __iomem *reg = sstar_gpio_reg(dev, offset);
	u16 v;

	if (!reg)
		return -EOPNOTSUPP;
	/* the level first, then drive, so the pad does not glitch */
	v = readw(reg) | PAD_GPIO_MODE;
	v = value ? v | PAD_OUT : v & ~PAD_OUT;
	writew(v, reg);
	writew(v & ~PAD_OEN, reg);
	return 0;
}

static int sstar_gpio_get_value(struct udevice *dev, unsigned int offset)
{
	void __iomem *reg = sstar_gpio_reg(dev, offset);

	if (!reg)
		return -EOPNOTSUPP;
	return !!(readw(reg) & PAD_IN);
}

static int sstar_gpio_set_value(struct udevice *dev, unsigned int offset,
				int value)
{
	void __iomem *reg = sstar_gpio_reg(dev, offset);

	if (!reg)
		return -EOPNOTSUPP;
	if (value)
		setbits_le16(reg, PAD_OUT);
	else
		clrbits_le16(reg, PAD_OUT);
	return 0;
}

static int sstar_gpio_get_function(struct udevice *dev, unsigned int offset)
{
	void __iomem *reg = sstar_gpio_reg(dev, offset);
	u16 v;

	if (!reg)
		return GPIOF_UNKNOWN;
	v = readw(reg);
	if (!(v & PAD_GPIO_MODE))
		return GPIOF_FUNC;
	return v & PAD_OEN ? GPIOF_INPUT : GPIOF_OUTPUT;
}

static const struct dm_gpio_ops sstar_gpio_ops = {
	.direction_input	= sstar_gpio_direction_input,
	.direction_output	= sstar_gpio_direction_output,
	.get_value		= sstar_gpio_get_value,
	.set_value		= sstar_gpio_set_value,
	.get_function		= sstar_gpio_get_function,
};

static int sstar_gpio_probe(struct udevice *dev)
{
	struct sstar_gpio_priv *priv = dev_get_priv(dev);
	struct gpio_dev_priv *uc_priv = dev_get_uclass_priv(dev);

	priv->base = dev_read_addr_ptr(dev);
	if (!priv->base)
		return -EINVAL;
	uc_priv->bank_name = "gpio";
	uc_priv->gpio_count = ARRAY_SIZE(sstar_i6c_pad_reg);
	return 0;
}

static const struct udevice_id sstar_gpio_ids[] = {
	{ .compatible = "sstar,infinity6c-gpio" },
	{ }
};

U_BOOT_DRIVER(sstar_gpio) = {
	.name		= "sstar_gpio",
	.id		= UCLASS_GPIO,
	.of_match	= sstar_gpio_ids,
	.ops		= &sstar_gpio_ops,
	.probe		= sstar_gpio_probe,
	.priv_auto	= sizeof(struct sstar_gpio_priv),
};
