// SPDX-License-Identifier: GPL-2.0+
/*
 * PlayStation Vita UART. The boot loader before U-Boot sets the port up
 * (115200 8N1); this driver only moves characters.
 */

#include <dm.h>
#include <errno.h>
#include <serial.h>
#include <time.h>
#include <asm/io.h>

#define VITA_UART_STATUS		0x28
#define VITA_UART_STATUS_TXREADY	BIT(8)
#define VITA_UART_RX_ACK		0x54
#define VITA_UART_READ_CNT		0x68
#define VITA_UART_READ_CNT_MASK		0x3F
#define VITA_UART_WRITE_FIFO		0x70
#define VITA_UART_READ_FIFO		0x78

/*
 * A character takes 87 us at 115200. A port that stays busy longer, such as
 * a DevKit UART1 the CP board does not clock, is given up on (as the
 * kernel's vita-uart does) instead of stopping every console write.
 */
#define VITA_UART_TX_WAIT_US		2000

struct vita_serial_priv {
	void __iomem *base;
	bool tx_dead;
};

static int vita_serial_putc(struct udevice *dev, const char ch)
{
	struct vita_serial_priv *priv = dev_get_priv(dev);
	ulong start;

	if (priv->tx_dead)
		return 0;
	start = timer_get_us();
	while (!(readl(priv->base + VITA_UART_STATUS) & VITA_UART_STATUS_TXREADY)) {
		if (timer_get_us() - start > VITA_UART_TX_WAIT_US) {
			priv->tx_dead = true;
			return 0;
		}
	}
	writel(ch, priv->base + VITA_UART_WRITE_FIFO);
	return 0;
}

static int vita_serial_getc(struct udevice *dev)
{
	struct vita_serial_priv *priv = dev_get_priv(dev);
	int ch;

	if (!(readl(priv->base + VITA_UART_READ_CNT) & VITA_UART_READ_CNT_MASK))
		return -EAGAIN;
	ch = readl(priv->base + VITA_UART_READ_FIFO) & 0xFF;
	writel(0x77F, priv->base + VITA_UART_RX_ACK);
	return ch;
}

static int vita_serial_pending(struct udevice *dev, bool input)
{
	struct vita_serial_priv *priv = dev_get_priv(dev);

	if (input)
		return readl(priv->base + VITA_UART_READ_CNT) & VITA_UART_READ_CNT_MASK;
	return !priv->tx_dead &&
	       !(readl(priv->base + VITA_UART_STATUS) & VITA_UART_STATUS_TXREADY);
}

static int vita_serial_setbrg(struct udevice *dev, int baudrate)
{
	return baudrate == 115200 ? 0 : -EINVAL;
}

static int vita_serial_probe(struct udevice *dev)
{
	struct vita_serial_priv *priv = dev_get_priv(dev);

	priv->base = dev_read_addr_ptr(dev);
	if (!priv->base)
		return -EINVAL;
	return 0;
}

static const struct dm_serial_ops vita_serial_ops = {
	.putc = vita_serial_putc,
	.getc = vita_serial_getc,
	.pending = vita_serial_pending,
	.setbrg = vita_serial_setbrg,
};

static const struct udevice_id vita_serial_ids[] = {
	{ .compatible = "vita,vita-uart" },
	{ }
};

U_BOOT_DRIVER(serial_vita) = {
	.name = "serial_vita",
	.id = UCLASS_SERIAL,
	.of_match = vita_serial_ids,
	.probe = vita_serial_probe,
	.ops = &vita_serial_ops,
	.priv_auto = sizeof(struct vita_serial_priv),
};
