// SPDX-License-Identifier: GPL-2.0+
/*
 * The card that holds the PlayStation Vita's ux0, with PIO as the boot loader before U-Boot
 * (LineageOS device/sony/vita/bootloader/src/msif_pio.c, sd_pio.c), which says which card it
 * is (vita,card) and leaves it on:
 *
 * - the memory card, on the MSIF controller (reg 0), authenticated and on its fast bus. One
 *   EX_SET_CMD for a run of up to 256 sectors, then for each BREQ one READ_LONG_DATA or
 *   WRITE_LONG_DATA TPC of 512 bytes, CED after the last.
 * - an SD card in the game card slot (an SD2Vita adapter's), on SceSdif1 (reg 1): selected,
 *   on the 4-bit bus at 24 MHz, its size, address and addressing given (vita,sd-*). One
 *   CMD17, CMD18, CMD24 or CMD25 for a run, the host's FIFO a sector at a time, the host's
 *   CMD12 after a run of more than one; after a write, CMD13 until the card has programmed it.
 *
 * Every wait is bounded; an error fails the transfer.
 *
 * msif 0 is the whole card. Each child of the node (the boot loader's /msif children,
 * board/sony/vita: emmc, sdcard) is one more disk, msif 1 on, in the kernel's binding: the
 * file's card sectors as vita,extents (start, count), a start of 0xFFFFFFFF a hole that
 * reads as zeros.
 *
 * Writes go to those disks alone, into their files' card sectors: one that reaches a hole
 * (a sparse image's gap, which has no card sectors), past the file or into a disk marked
 * read-only fails whole, before any sector is written. msif 0, which holds the Vita OS's
 * ux0 and its exFAT metadata, cannot be written.
 */

#include <blk.h>
#include <config.h>
#include <dm.h>
#include <log.h>
#include <part.h>
#include <asm/io.h>
#include <dm/device-internal.h>
#include <asm/unaligned.h>
#include <linux/errno.h>
#include <linux/string.h>
#include <mmc.h>
#include <sdhci.h>
#include <vita_msif.h>

#define MSIF_COMMAND		0x30
#define MSIF_DATA		0x34
#define MSIF_STATUS		0x38
#define STATUS_TIMEOUT		0x0100
#define STATUS_CRC_ERROR	0x0200
#define STATUS_READY		0x1000
#define STATUS_UNK1		0x2000
#define STATUS_FIFO_RW		0x4000

#define TPC_GET_INT		0x7000
#define TPC_READ_LONG_DATA	0x2000
#define TPC_EX_SET_CMD		0x9000
#define TPC_WRITE_LONG_DATA	0xD000
#define INT_CMDNK		0x01
#define INT_BREQ		0x20
#define INT_ERR			0x40
#define INT_CED			0x80
#define CMD_READ_DATA		0x20
#define CMD_WRITE_DATA		0x21

#define TIMEOUT_US		1000000
#define SECTOR			512
#define RUN_MAX			0x100

#define SCE_MAGIC		"Sony Computer Entertainment Inc."
#define SCE_SIZE		0x24

#define EXTENT_HOLE		0xFFFFFFFF

#define SD_MAX_BLOCKS		0xFFFF		/* the block count register */

struct vita_msif_priv {
	void __iomem *base;	/* MSIF, or SceSdif1 for an SD card */
	bool sd;
	u32 ux0;		/* the card sector ux0's exFAT volume starts at */
	u32 sd_sectors;
	u16 sd_rca;
	bool sd_block_addressing;	/* SDHC and SDXC: arguments in sectors, not bytes */
};

struct vita_msif_disk {
	const fdt32_t *ext;	/* start, count pairs */
	u32 nr;
	bool ro;
};

/*
 * Sony's 1 MHz system time, one read a poll as the boot loader's PIO does:
 * timer_get_us() costs a 64-bit division and gd's timebase stores every poll.
 */
static u32 now_us(void)
{
	return readl(CFG_SYS_TIMER_COUNTER);
}

static int wait_status(void __iomem *base, u16 bits)
{
	u32 start = now_us();
	u16 s;

	do {
		s = readw(base + MSIF_STATUS);
		if (s & (STATUS_TIMEOUT | STATUS_CRC_ERROR))
			return -EIO;
		if (now_us() - start > TIMEOUT_US)
			return -ETIMEDOUT;
	} while (!(s & bits));
	return 0;
}

static void tpc(void __iomem *base, u16 t, u16 size)
{
	writew(t | (size & 0x7FF), base + MSIF_COMMAND);
}

static int fifo_write(void __iomem *base, const u8 *buf, u32 size)
{
	for (u32 off = 0; off < size; off += 8) {
		u8 w[8] = { 0 };
		int ret;

		memcpy(w, buf + off, min(size - off, 8u));
		ret = wait_status(base, STATUS_FIFO_RW);
		if (ret)
			return ret;
		writel(get_unaligned_le32(w), base + MSIF_DATA);
		writel(get_unaligned_le32(w + 4), base + MSIF_DATA);
	}
	return 0;
}

static int fifo_read(void __iomem *base, u8 *buf, u32 size)
{
	for (u32 off = 0; off < size; off += 8) {
		int ret = wait_status(base, STATUS_FIFO_RW);

		if (ret)
			return ret;
		put_unaligned_le32(readl(base + MSIF_DATA), buf + off);
		put_unaligned_le32(readl(base + MSIF_DATA), buf + off + 4);
	}
	return 0;
}

/* The card's INT register until one of @want; ERR or CMDNK fail */
static int wait_int(void __iomem *base, u8 want)
{
	u32 start = now_us();

	for (;;) {
		u32 w;
		int ret;

		tpc(base, TPC_GET_INT, 1);
		ret = wait_status(base, STATUS_FIFO_RW);
		if (ret)
			return ret;
		w = readl(base + MSIF_DATA);
		readl(base + MSIF_DATA);
		ret = wait_status(base, STATUS_READY);
		if (ret)
			return ret;
		if ((u8)w & (INT_ERR | INT_CMDNK))
			return -EIO;
		if ((u8)w & want)
			return 0;
		if (now_us() - start > TIMEOUT_US)
			return -ETIMEDOUT;
	}
}

static int msif_rw(void __iomem *base, bool write, u32 sector, u32 count, u8 *buf)
{
	while (count) {
		u32 n = min(count, (u32)RUN_MAX);
		const u8 cmd[7] = {
			write ? CMD_WRITE_DATA : CMD_READ_DATA, n >> 8, n,
			sector >> 24, sector >> 16, sector >> 8, sector,
		};
		int ret;

		tpc(base, TPC_EX_SET_CMD, sizeof(cmd));
		ret = fifo_write(base, cmd, sizeof(cmd));
		ret = ret ?: wait_status(base, STATUS_READY);
		ret = ret ?: wait_status(base, STATUS_UNK1);
		for (u32 i = 0; !ret && i < n; i++, buf += SECTOR) {
			ret = wait_int(base, INT_BREQ);
			if (ret)
				break;
			tpc(base, write ? TPC_WRITE_LONG_DATA : TPC_READ_LONG_DATA, SECTOR);
			ret = write ? fifo_write(base, buf, SECTOR) : fifo_read(base, buf, SECTOR);
			ret = ret ?: wait_status(base, STATUS_READY);
			ret = ret ?: wait_status(base, STATUS_UNK1);
		}
		ret = ret ?: wait_int(base, INT_CED);
		if (ret) {
			log_err("Memory card: %s %u sectors at %u failed (%d)\n",
				write ? "writing" : "reading", n, sector, ret);
			return ret;
		}
		sector += n;
		count -= n;
	}
	return 0;
}

/* The command and data lines back to idle after an error */
static void sd_reset_lines(void __iomem *base)
{
	u32 start = now_us();

	writeb(SDHCI_RESET_CMD | SDHCI_RESET_DATA, base + SDHCI_SOFTWARE_RESET);
	while (readb(base + SDHCI_SOFTWARE_RESET) & (SDHCI_RESET_CMD | SDHCI_RESET_DATA))
		if (now_us() - start > TIMEOUT_US)
			break;
	writel(SDHCI_INT_ALL_MASK, base + SDHCI_INT_STATUS);
}

/* All of @bits in the interrupt status, cleared; an error status or a timeout fails */
static int sd_wait_int(void __iomem *base, u32 bits)
{
	u32 start = now_us(), s;

	do {
		s = readl(base + SDHCI_INT_STATUS);
		if (s & SDHCI_INT_ERROR || now_us() - start > TIMEOUT_US) {
			log_err("SD card: %s (status 0x%08x, waiting for 0x%08x)\n",
				s & SDHCI_INT_ERROR ? "error" : "timeout", s, bits);
			sd_reset_lines(base);
			return s & SDHCI_INT_ERROR ? -EIO : -ETIMEDOUT;
		}
	} while ((s & bits) != bits);
	writel(bits, base + SDHCI_INT_STATUS);
	return 0;
}

/* An R1 command, with @blocks sectors to move after it when @blocks is not 0 */
static int sd_cmd(void __iomem *base, u8 idx, u32 arg, u32 blocks, bool write, u32 *status)
{
	u32 start = now_us(), mask = SDHCI_CMD_INHIBIT | (blocks ? SDHCI_DATA_INHIBIT : 0);
	u32 flags = SDHCI_CMD_RESP_SHORT | SDHCI_CMD_CRC | SDHCI_CMD_INDEX;
	int ret;

	while (readl(base + SDHCI_PRESENT_STATE) & mask) {
		if (now_us() - start > TIMEOUT_US) {
			log_err("SD card: the lines stay busy (0x%08x)\n",
				readl(base + SDHCI_PRESENT_STATE));
			sd_reset_lines(base);
			return -ETIMEDOUT;
		}
	}
	if (blocks) {
		flags |= SDHCI_CMD_DATA;
		writew(SDHCI_MAKE_BLKSZ(0, SECTOR), base + SDHCI_BLOCK_SIZE);
		writew(blocks, base + SDHCI_BLOCK_COUNT);
		writew((write ? 0 : SDHCI_TRNS_READ) | (blocks > 1 ? SDHCI_TRNS_MULTI |
		       SDHCI_TRNS_BLK_CNT_EN | SDHCI_TRNS_ACMD12 : 0), base + SDHCI_TRANSFER_MODE);
	}
	writel(SDHCI_INT_ALL_MASK, base + SDHCI_INT_STATUS);
	writel(arg, base + SDHCI_ARGUMENT);
	writew(SDHCI_MAKE_CMD(idx, flags), base + SDHCI_COMMAND);
	ret = sd_wait_int(base, SDHCI_INT_RESPONSE);
	if (ret)
		return ret;
	*status = readl(base + SDHCI_RESPONSE);
	return 0;
}

/* CMD13 until the card is ready for data again: it has programmed what it took */
static int sd_wait_programmed(struct vita_msif_priv *p)
{
	u32 start = now_us(), status;
	int ret;

	do {
		ret = sd_cmd(p->base, MMC_CMD_SEND_STATUS, (u32)p->sd_rca << 16, 0, false, &status);
		if (ret)
			return ret;
		if (status & MMC_STATUS_MASK) {
			log_err("SD card: status 0x%08x after a write\n", status);
			return -EIO;
		}
		if (now_us() - start > TIMEOUT_US)
			return -ETIMEDOUT;
	} while (!(status & MMC_STATUS_RDY_FOR_DATA) ||
		 (status & MMC_STATUS_CURR_STATE) == MMC_STATE_PRG);
	return 0;
}

static int sd_rw(struct vita_msif_priv *p, bool write, u32 sector, u32 count, u8 *buf)
{
	void __iomem *base = p->base;

	while (count) {
		u32 n = min(count, (u32)SD_MAX_BLOCKS), status;
		u8 idx = write ? (n > 1 ? MMC_CMD_WRITE_MULTIPLE_BLOCK : MMC_CMD_WRITE_SINGLE_BLOCK)
			       : (n > 1 ? MMC_CMD_READ_MULTIPLE_BLOCK : MMC_CMD_READ_SINGLE_BLOCK);
		int ret;

		ret = sd_cmd(base, idx, p->sd_block_addressing ? sector : sector * SECTOR, n,
			     write, &status);
		for (u32 b = 0; !ret && b < n; b++, buf += SECTOR) {
			ret = sd_wait_int(base, write ? SDHCI_INT_SPACE_AVAIL : SDHCI_INT_DATA_AVAIL);
			for (u32 w = 0; !ret && w < SECTOR; w += 4) {
				if (write)
					writel(get_unaligned_le32(buf + w), base + SDHCI_BUFFER);
				else
					put_unaligned_le32(readl(base + SDHCI_BUFFER), buf + w);
			}
		}
		ret = ret ?: sd_wait_int(base, SDHCI_INT_DATA_END);
		if (!ret && write)
			ret = sd_wait_programmed(p);
		if (ret) {
			log_err("SD card: %s %u sectors at %u failed (%d)\n",
				write ? "writing" : "reading", n, sector, ret);
			return ret;
		}
		sector += n;
		count -= n;
	}
	return 0;
}

static int card_rw(struct vita_msif_priv *p, bool write, u32 sector, u32 count, u8 *buf)
{
	if (p->sd)
		return sd_rw(p, write, sector, count, buf);
	return msif_rw(p->base, write, sector, count, buf);
}

static const char *card_name(struct udevice *disk)
{
	return ((struct vita_msif_priv *)dev_get_priv(disk->parent))->sd ? "SD card" :
									      "Memory card";
}

static ulong vita_msif_blk_read(struct udevice *dev, lbaint_t start, lbaint_t blkcnt,
				void *buffer)
{
	struct vita_msif_priv *priv = dev_get_priv(dev->parent);
	struct blk_desc *desc = dev_get_uclass_plat(dev);

	if (start > desc->lba || blkcnt > desc->lba - start)
		return 0;
	return card_rw(priv, false, start, blkcnt, buffer) ? 0 : blkcnt;
}

/* The card's size: the SD card's as the boot loader found it, the memory card's master block's */
static int vita_msif_blk_probe(struct udevice *dev)
{
	struct vita_msif_priv *priv = dev_get_priv(dev->parent);
	struct blk_desc *desc = dev_get_uclass_plat(dev);
	u8 mb[SECTOR] __aligned(8);
	int ret;

	if (priv->sd) {
		desc->lba = priv->sd_sectors;
		desc->removable = 1;
		strcpy(desc->product, "SD card");
		return 0;
	}
	ret = msif_rw(priv->base, false, 0, 1, mb);
	if (ret)
		return ret;
	if (memcmp(mb, SCE_MAGIC, sizeof(SCE_MAGIC) - 1)) {
		log_err("Memory card: no SCE master block in sector 0\n");
		return -ENODEV;
	}
	desc->lba = get_unaligned_le32(mb + SCE_SIZE);
	desc->removable = 1;
	strcpy(desc->vendor, "Sony");
	strcpy(desc->product, "PS Vita memory card");
	return 0;
}

static const struct blk_ops vita_msif_blk_ops = {
	.read	= vita_msif_blk_read,
};

U_BOOT_DRIVER(vita_msif_blk) = {
	.name	= "vita_msif_blk",
	.id	= UCLASS_BLK,
	.ops	= &vita_msif_blk_ops,
	.probe	= vita_msif_blk_probe,
};

/* The extent that holds disk sector *rel, *rel made relative to its start */
static u32 vita_msif_extent(const struct vita_msif_disk *disk, u64 *rel)
{
	u32 i;

	for (i = 0; i < disk->nr && *rel >= fdt32_to_cpu(disk->ext[2 * i + 1]); i++)
		*rel -= fdt32_to_cpu(disk->ext[2 * i + 1]);
	return i;
}

/* One card command for each run inside an extent */
static ulong vita_msif_disk_read(struct udevice *dev, lbaint_t start, lbaint_t blkcnt,
				 void *buffer)
{
	struct vita_msif_priv *priv = dev_get_priv(dev->parent);
	struct vita_msif_disk *disk = dev_get_priv(dev);
	struct blk_desc *desc = dev_get_uclass_plat(dev);
	u64 rel = start, left = blkcnt;
	u8 *buf = buffer;
	u32 i;

	if (start > desc->lba || blkcnt > desc->lba - start)
		return 0;
	for (i = vita_msif_extent(disk, &rel); left; i++, rel = 0) {
		u32 first = fdt32_to_cpu(disk->ext[2 * i]);
		u32 n = min_t(u64, fdt32_to_cpu(disk->ext[2 * i + 1]) - rel, left);

		if (first == EXTENT_HOLE)
			memset(buf, 0, (size_t)n * SECTOR);
		else if (card_rw(priv, false, first + rel, n, buf))
			return 0;
		buf += (size_t)n * SECTOR;
		left -= n;
	}
	return blkcnt;
}

const char *vita_msif_disk_unwritable(struct udevice *dev, u64 start, u64 count)
{
	struct vita_msif_disk *disk = dev_get_priv(dev);
	struct blk_desc *desc = dev_get_uclass_plat(dev);
	const char *label = desc->product;
	u64 rel = start, left = count, pos = start;

	if (disk->ro) {
		log_err("%s: %s is read only\n", card_name(dev), label);
		return "read only";
	}
	if (start > desc->lba || count > desc->lba - start) {
		log_err("%s: %llu sectors at %llu are past %s's %llu sectors\n", card_name(dev),
			count, start, label, (u64)desc->lba);
		return "past the disk";
	}
	for (u32 i = vita_msif_extent(disk, &rel); left; i++, rel = 0) {
		u64 n = min_t(u64, fdt32_to_cpu(disk->ext[2 * i + 1]) - rel, left);

		if (fdt32_to_cpu(disk->ext[2 * i]) == EXTENT_HOLE) {
			log_err("%s: %s's sectors %llu-%llu are a hole of a sparse file, "
				"with no card sectors to write: flash the partition, which "
				"rewrites the file\n", card_name(dev), label, pos, pos + n - 1);
			return "a sparse file on the card: flash it instead";
		}
		pos += n;
		left -= n;
	}
	return NULL;
}

/* Into the file's card sectors only: all of the range is checked before a sector is written */
static ulong vita_msif_disk_write(struct udevice *dev, lbaint_t start, lbaint_t blkcnt,
				  const void *buffer)
{
	struct vita_msif_priv *priv = dev_get_priv(dev->parent);
	struct vita_msif_disk *disk = dev_get_priv(dev);
	struct blk_desc *desc = dev_get_uclass_plat(dev);
	u64 rel = start, left = blkcnt;
	u8 *buf = (u8 *)buffer;
	u32 i, first;

	if (vita_msif_disk_unwritable(dev, start, blkcnt))
		return 0;
	for (i = vita_msif_extent(disk, &rel); left; i++, rel = 0) {
		u32 n = min_t(u64, fdt32_to_cpu(disk->ext[2 * i + 1]) - rel, left);

		first = fdt32_to_cpu(disk->ext[2 * i]);
		log_debug("%s: %s: %u sectors at card sector %u\n", card_name(dev), desc->product,
			  n, first + (u32)rel);
		if (card_rw(priv, true, first + rel, n, buf))
			return 0;
		buf += (size_t)n * SECTOR;
		left -= n;
	}
	return blkcnt;
}

bool vita_msif_disk_is(struct udevice *dev)
{
	return dev->driver == DM_DRIVER_GET(vita_msif_disk);
}

bool vita_msif_disk_has_holes(struct udevice *dev, u64 start, u64 count)
{
	struct vita_msif_disk *disk = dev_get_priv(dev);
	u64 pos = start, left = count;

	for (u32 i = vita_msif_extent(disk, &pos); left && i < disk->nr; i++, pos = 0) {
		if (fdt32_to_cpu(disk->ext[2 * i]) == EXTENT_HOLE)
			return true;
		left -= min_t(u64, fdt32_to_cpu(disk->ext[2 * i + 1]) - pos, left);
	}
	return false;
}

int vita_msif_disk_first_data(struct udevice *dev, u64 start, u64 count, u64 *rel,
			      u32 *sector)
{
	struct vita_msif_disk *disk = dev_get_priv(dev);
	u64 pos = start, left = count;

	for (u32 i = vita_msif_extent(disk, &pos); left && i < disk->nr; i++, pos = 0) {
		u64 n = min_t(u64, fdt32_to_cpu(disk->ext[2 * i + 1]) - pos, left);

		if (fdt32_to_cpu(disk->ext[2 * i]) != EXTENT_HOLE) {
			*rel = (count - left) * SECTOR;
			*sector = fdt32_to_cpu(disk->ext[2 * i]) + (u32)pos;
			return 0;
		}
		left -= n;
	}
	return -ENOENT;
}

int vita_msif_card_rw(bool write, u32 sector, u32 count, void *buf)
{
	struct blk_desc *desc;
	struct udevice *card;
	int ret;

	ret = blk_get_device(UCLASS_MSIF, 0, &card);
	ret = ret ?: device_probe(card);
	if (ret)
		return ret;
	desc = dev_get_uclass_plat(card);
	if (sector >= desc->lba || count > desc->lba - sector)
		return -EINVAL;
	return card_rw(dev_get_priv(card->parent), write, sector, count, buf);
}

int vita_msif_ux0(u32 *sector)
{
	struct udevice *card;
	int ret;

	ret = blk_get_device(UCLASS_MSIF, 0, &card);
	ret = ret ?: device_probe(card);
	if (ret)
		return ret;
	*sector = ((struct vita_msif_priv *)dev_get_priv(card->parent))->ux0;
	return 0;
}

/* Every extent on the card (msif 0, whose probe reads the card's size) */
static int vita_msif_disk_probe(struct udevice *dev)
{
	struct vita_msif_disk *disk = dev_get_priv(dev);
	struct blk_desc *desc = dev_get_uclass_plat(dev);
	const char *label = ofnode_get_name(dev_ofnode(dev));
	struct blk_desc *card;
	struct udevice *cdev;
	int len, ret;

	ret = blk_get_device(UCLASS_MSIF, 0, &cdev);
	ret = ret ?: device_probe(cdev);
	if (ret)
		return ret;
	card = dev_get_uclass_plat(cdev);
	disk->ext = ofnode_get_property(dev_ofnode(dev), "vita,extents", &len);
	disk->nr = len / 8;
	disk->ro = ofnode_read_bool(dev_ofnode(dev), "read-only");
	for (u32 i = 0; i < disk->nr; i++) {
		u32 first = fdt32_to_cpu(disk->ext[2 * i]);
		u32 count = fdt32_to_cpu(disk->ext[2 * i + 1]);

		if (first != EXTENT_HOLE && (first >= card->lba || count > card->lba - first)) {
			log_err("%s: %s's extent %u (%u sectors at %u) is past the card's "
				"%llu sectors\n", card_name(dev), label, i, count, first,
				(u64)card->lba);
			return -EINVAL;
		}
	}
	if (!((struct vita_msif_priv *)dev_get_priv(dev->parent))->sd)
		strcpy(desc->vendor, "Sony");
	strlcpy(desc->product, label, sizeof(desc->product));
	return 0;
}

static const struct blk_ops vita_msif_disk_ops = {
	.read	= vita_msif_disk_read,
	.write	= vita_msif_disk_write,
};

U_BOOT_DRIVER(vita_msif_disk) = {
	.name		= "vita_msif_disk",
	.id		= UCLASS_BLK,
	.ops		= &vita_msif_disk_ops,
	.probe		= vita_msif_disk_probe,
	.priv_auto	= sizeof(struct vita_msif_disk),
};

/* The card the boot loader names (board/sony/vita copies its /msif properties here) */
static int vita_msif_of_to_plat(struct udevice *dev)
{
	struct vita_msif_priv *priv = dev_get_priv(dev);
	const char *card = dev_read_string(dev, "vita,card");

	if (!card || dev_read_u32(dev, "vita,ux0", &priv->ux0)) {
		log_err("The boot loader names no card: update vita-android-bootloader.bin\n");
		return -EINVAL;
	}
	priv->sd = !strcmp(card, "sd");
	if (!priv->sd && strcmp(card, "memory-card")) {
		log_err("The boot loader's card '%s' is none U-Boot knows\n", card);
		return -EINVAL;
	}
	if (priv->sd) {
		u32 rca;

		if (dev_read_u32(dev, "vita,sd-sectors", &priv->sd_sectors) ||
		    dev_read_u32(dev, "vita,sd-rca", &rca) || !priv->sd_sectors) {
			log_err("The boot loader's SD card has no size or address\n");
			return -EINVAL;
		}
		priv->sd_rca = rca;
		priv->sd_block_addressing = dev_read_bool(dev, "vita,sd-block-addressing");
	}
	priv->base = dev_read_addr_index_ptr(dev, priv->sd ? 1 : 0);
	return priv->base ? 0 : -EINVAL;
}

static int vita_msif_bind(struct udevice *dev)
{
	struct udevice *bdev;
	ofnode node;
	int ret;

	ret = blk_create_devicef(dev, "vita_msif_blk", "blk", UCLASS_MSIF, -1, SECTOR, 0,
				 &bdev);
	if (ret)
		return ret;
	dev_for_each_subnode(node, dev) {
		const fdt32_t *ext;
		u64 lba = 0;
		int len;

		ext = ofnode_get_property(node, "vita,extents", &len);
		if (!ext || !len || len % 8) {
			log_err("Memory card: disk %s has no vita,extents\n", ofnode_get_name(node));
			return -EINVAL;
		}
		for (int i = 0; i < len / 4; i += 2)
			lba += fdt32_to_cpu(ext[i + 1]);
		ret = blk_create_devicef(dev, "vita_msif_disk", ofnode_get_name(node),
					 UCLASS_MSIF, -1, SECTOR, lba, &bdev);
		if (ret)
			return ret;
		dev_set_ofnode(bdev, node);
	}
	return 0;
}

static const struct udevice_id vita_msif_ids[] = {
	{ .compatible = "vita,msif" },
	{ }
};

U_BOOT_DRIVER(vita_msif) = {
	.name		= "vita_msif",
	.id		= UCLASS_MSIF,
	.of_match	= vita_msif_ids,
	.of_to_plat	= vita_msif_of_to_plat,
	.bind		= vita_msif_bind,
	.priv_auto	= sizeof(struct vita_msif_priv),
};

UCLASS_DRIVER(msif) = {
	.id	= UCLASS_MSIF,
	.name	= "msif",
};
