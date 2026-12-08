/* SPDX-License-Identifier: GPL-2.0+ */
/*
 * The PlayStation Vita's card that holds ux0, the memory card or an SD card in the game card
 * slot (drivers/block/vita_msif.c), for the board's fastboot (board/sony/vita/fastboot.c):
 * the extent disks the boot loader hands over (emmc, sdcard) and the whole card, raw.
 */
#ifndef __VITA_MSIF_H
#define __VITA_MSIF_H

#include <linux/types.h>

struct udevice;

/* Whether dev is an extent disk (msif 1 and up) */
bool vita_msif_disk_is(struct udevice *dev);

/*
 * Why the extent disk cannot take a write of count sectors at start, in short (the
 * console gets it whole), or NULL: inside the disk, not read only, no hole in the range
 */
const char *vita_msif_disk_unwritable(struct udevice *dev, u64 start, u64 count);

/* Whether any of the extent disk's sectors start..start+count-1 is a hole */
bool vita_msif_disk_has_holes(struct udevice *dev, u64 start, u64 count);

/*
 * The first card sector of the extent disk's sectors start..start+count-1 that is not a
 * hole, and its byte offset from start; -ENOENT when they are all holes
 */
int vita_msif_disk_first_data(struct udevice *dev, u64 start, u64 count, u64 *rel,
			      u32 *sector);

/*
 * count sectors of the whole card at sector, read or written raw: for the exFAT writer
 * that rewrites a sparse partition's file only. msif 0 keeps no write operation.
 */
int vita_msif_card_rw(bool write, u32 sector, u32 count, void *buf);

/* The card sector ux0's exFAT volume starts at, as the boot loader found it */
int vita_msif_ux0(u32 *sector);

#endif
