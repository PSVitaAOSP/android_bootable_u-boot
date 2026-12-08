// SPDX-License-Identifier: GPL-2.0+
/*
 * PlayStation Vita buttons: Syscon's (Ernie's) command 0x101 over SPI0, with
 * GPIO0 port 3 to start a transfer and port 4's falling edge for the answer,
 * as the boot loader before U-Boot set them up. One transfer serves every
 * button for VITA_BUTTONS_MS; each child node is a button: label, linux,code
 * and sony,mask, its bit in SceCtrl's layout.
 */

#include <button.h>
#include <dm.h>
#include <dm/lists.h>
#include <errno.h>
#include <log.h>
#include <time.h>
#include <asm/io.h>

#define SPI_RX			0x00
#define SPI_TX			0x04
#define SPI_CTRL		0x08
#define SPI_START		0x10
#define SPI_RX_LEVEL		0x28
#define SPI_RX_END		0x2C
#define SPI_TX_START		0x24

#define GPIO_SET		0x08
#define GPIO_CLEAR		0x0C
#define GPIO_INT_MASK(g)	(0x1C + 4 * (g))
#define GPIO_INT_STATUS(g)	(0x38 + 4 * (g))
#define SYSCON_OUT		BIT(3)
#define SYSCON_IN		BIT(4)

#define SYSCON_RX_RESULT	2
#define SYSCON_RX_DATA		4

#define VITA_BUTTONS_MS		20
#define SYSCON_ANSWER_US	50000
#define SYSCON_BUSY_TRIES	100

struct vita_buttons_priv {
	void __iomem *spi;
	void __iomem *gpio;
	ulong read_at;
	u32 held;
	int err;
};

struct vita_button_priv {
	u32 mask;
	u32 code;
};

static bool syscon_answered(void __iomem *gpio)
{
	u32 pending = 0;
	int g;

	for (g = 0; g < 5; g++)
		pending |= readl(gpio + GPIO_INT_STATUS(g)) & ~readl(gpio + GPIO_INT_MASK(g));
	return pending & SYSCON_IN;
}

/* One command without data; rx gets the answer, its header included */
static int syscon_read(struct vita_buttons_priv *priv, u16 cmd, u8 *rx, int rx_size)
{
	u8 tx[4] = { cmd & 0xFF, cmd >> 8, 1 };
	ulong start;
	int tries, i, g;

	tx[3] = ~(tx[0] + tx[1] + tx[2]);
	for (tries = 0; tries < SYSCON_BUSY_TRIES; tries++) {
		writel(SYSCON_OUT, priv->gpio + GPIO_CLEAR);
		while (readl(priv->spi + SPI_RX_LEVEL))
			readl(priv->spi + SPI_RX);
		readl(priv->spi + SPI_RX_END);
		writel(0x600, priv->spi + SPI_TX_START);
		writel(tx[0] | tx[1] << 8, priv->spi + SPI_TX);
		writel(tx[2] | tx[3] << 8, priv->spi + SPI_TX);
		writel(0, priv->spi + SPI_CTRL);
		writel(1, priv->spi + SPI_START);
		readl(priv->spi + SPI_START);
		writel(SYSCON_OUT, priv->gpio + GPIO_SET);

		start = timer_get_us();
		while (!syscon_answered(priv->gpio))
			if (timer_get_us() - start > SYSCON_ANSWER_US) {
				writel(SYSCON_OUT, priv->gpio + GPIO_CLEAR);
				return -ETIMEDOUT;
			}
		for (g = 0; g < 5; g++)
			writel(SYSCON_IN, priv->gpio + GPIO_INT_STATUS(g));

		for (i = 0; readl(priv->spi + SPI_RX_LEVEL); i += 2) {
			u32 data = readl(priv->spi + SPI_RX);

			if (i < rx_size)
				rx[i] = data & 0xFF;
			if (i + 1 < rx_size)
				rx[i + 1] = data >> 8;
		}
		writel(0, priv->spi + SPI_START);
		readl(priv->spi + SPI_START);
		writel(SYSCON_OUT, priv->gpio + GPIO_CLEAR);
		if (rx[SYSCON_RX_RESULT] != 0x80 && rx[SYSCON_RX_RESULT] != 0x81)
			return 0;
	}
	return -EBUSY;
}

/* The held buttons in SceCtrl's layout, as SceCtrl decodes Syscon's 0x101 */
static int vita_buttons_held(struct udevice *dev, u32 *held)
{
	struct vita_buttons_priv *priv = dev_get_priv(dev);
	u8 r[SYSCON_RX_DATA + 10];
	u32 b0, b1, b2, b3;

	if (priv->read_at && get_timer(priv->read_at) < VITA_BUTTONS_MS) {
		*held = priv->held;
		return priv->err;
	}
	priv->read_at = get_timer(0) | 1;
	priv->err = syscon_read(priv, 0x101, r, sizeof(r));
	if (priv->err) {
		log_err("Syscon's buttons: %d\n", priv->err);
		return priv->err;
	}
	b0 = r[SYSCON_RX_DATA];
	b1 = r[SYSCON_RX_DATA + 1];
	b2 = r[SYSCON_RX_DATA + 2];
	b3 = r[SYSCON_RX_DATA + 3];
	priv->held = ((b1 & 0x40) << 24 | (b3 & 0x02) << 28 | (b1 & 0x09) | (b2 & 0x03) << 20 |
		      (b3 & 0x0c) << 16 | (b1 & 0x30) << 12 | (b0 & 0xf0) << 8 |
		      (b1 & 0x06) << 9 | (b0 & 0x0f) << 4) ^ 0x4037fcf9;
	*held = priv->held;
	return 0;
}

static enum button_state_t vita_button_get_state(struct udevice *dev)
{
	struct vita_button_priv *priv = dev_get_priv(dev);
	u32 held;
	int err;

	err = vita_buttons_held(dev_get_parent(dev), &held);
	if (err)
		return err;
	return held & priv->mask ? BUTTON_ON : BUTTON_OFF;
}

static int vita_button_get_code(struct udevice *dev)
{
	struct vita_button_priv *priv = dev_get_priv(dev);

	return priv->code;
}

static int vita_button_probe(struct udevice *dev)
{
	struct vita_button_priv *priv = dev_get_priv(dev);

	if (dev_read_u32(dev, "sony,mask", &priv->mask) ||
	    dev_read_u32(dev, "linux,code", &priv->code))
		return -EINVAL;
	return 0;
}

static const struct button_ops vita_button_ops = {
	.get_state = vita_button_get_state,
	.get_code = vita_button_get_code,
};

U_BOOT_DRIVER(button_vita) = {
	.name = "button_vita",
	.id = UCLASS_BUTTON,
	.ops = &vita_button_ops,
	.probe = vita_button_probe,
	.priv_auto = sizeof(struct vita_button_priv),
};

static int vita_buttons_probe(struct udevice *dev)
{
	struct vita_buttons_priv *priv = dev_get_priv(dev);

	priv->spi = dev_read_addr_index_ptr(dev, 0);
	priv->gpio = dev_read_addr_index_ptr(dev, 1);
	if (!priv->spi || !priv->gpio)
		return -EINVAL;
	return 0;
}

static int vita_buttons_bind(struct udevice *parent)
{
	struct udevice *dev;
	ofnode node;
	int ret;

	dev_for_each_subnode(node, parent) {
		struct button_uc_plat *uc_plat;
		const char *label = ofnode_read_string(node, "label");

		if (!label)
			return -EINVAL;
		ret = device_bind_driver_to_node(parent, "button_vita", ofnode_get_name(node),
						 node, &dev);
		if (ret)
			return ret;
		uc_plat = dev_get_uclass_plat(dev);
		uc_plat->label = label;
	}
	return 0;
}

static const struct udevice_id vita_buttons_ids[] = {
	{ .compatible = "sony,vita-syscon-buttons" },
	{ }
};

U_BOOT_DRIVER(buttons_vita) = {
	.name = "buttons_vita",
	.id = UCLASS_BUTTON,
	.of_match = vita_buttons_ids,
	.bind = vita_buttons_bind,
	.probe = vita_buttons_probe,
	.priv_auto = sizeof(struct vita_buttons_priv),
};
