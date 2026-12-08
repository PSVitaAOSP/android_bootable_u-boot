// SPDX-License-Identifier: GPL-2.0+
/*
 * fastboot's flash of emmc's partitions (msif 1) that the card keeps as sparse files: a
 * partition with holes has no card sectors to write in place, so its file
 * (ux0:data/android/NAME.img) is written anew through the boot loader's exFAT writer
 * (exfat.c, sparse_store.c), as the boot loader's fastboot does. The other partitions go
 * through the block writes, into their files' sectors.
 *
 * A rewritten file may lie elsewhere on the card: the extents the boot loader handed over
 * are stale from then on. Its partition is flashed only as a file again and never erased,
 * nothing boots from the card's disks (vita_files_rewritten), and a restart goes through
 * the Vita OS, whose loader maps the files again.
 */

#include <blk.h>
#include <dm.h>
#include <fastboot.h>
#include <fb_block.h>
#include <log.h>
#include <malloc.h>
#include <part.h>
#include <stdio.h>
#include <vita_msif.h>
#include <asm/cache.h>
#include <linux/kernel.h>
#include <linux/errno.h>
#include <linux/string.h>
#include "exfat.h"
#include "sparse_store.h"

#define CARD_DIR	"data/android/"
#define BITMAP_SIZE	(1 << 20)	/* exfat_mount's allocation bitmap, as the boot loader's */

static char rewritten[8][32];
static unsigned int nr_rewritten;
static void *bitmap, *work;

/* exfat.c's card */
int card_read(uint32_t sector, void *buf, uint32_t count)
{
	return vita_msif_card_rw(false, sector, count, buf);
}

int card_write(uint32_t sector, const void *buf, uint32_t count)
{
	return vita_msif_card_rw(true, sector, count, (void *)buf);
}

bool vita_files_rewritten(void)
{
	return nr_rewritten != 0;
}

static bool was_rewritten(const char *name)
{
	for (unsigned int i = 0; i < nr_rewritten; i++)
		if (!strcmp(rewritten[i], name))
			return true;
	return false;
}

static int ux0_mount(void)
{
	u32 ux0;

	if (bitmap)
		return 0;
	bitmap = memalign(ARCH_DMA_MINALIGN, BITMAP_SIZE);
	work = memalign(ARCH_DMA_MINALIGN, SPARSE_WORK);
	if (!bitmap || !work || vita_msif_ux0(&ux0) || exfat_mount(ux0, bitmap, BITMAP_SIZE)) {
		free(bitmap);
		free(work);
		bitmap = NULL;
		work = NULL;
		return -1;
	}
	return 0;
}

/*
 * Map a file on ux0 into contiguous (start, count) 512-byte card-sector extents
 * for Linux's vita-msif driver. Returns number of extents, 0 if missing, <0 on error.
 */
int vita_ux0_file_extents(const char *path, u32 *cells, int max_extents)
{
	struct exfat_file f;
	int n, i;

	if (ux0_mount())
		return -1;
	if (exfat_lookup(path, &f) != 0 || f.directory || f.length < 512)
		return 0;
	n = exfat_file_extents(&f, cells, max_extents);
	for (i = 0; i < n * 2; i++)
		cells[i] = cpu_to_fdt32(cells[i]);
	return n;
}
static void flash_file(struct blk_desc *desc, struct disk_partition *info, void *buffer,
		       u32 bytes, char *response)
{
	const char *name = (const char *)info->name, *why = "";
	u64 size = (u64)info->size * info->blksz, rel;
	char path[64];
	struct exfat_file f;
	u32 sector;

	if (strlen(name) > 31) {
		fastboot_fail("partition name too long", response);
		return;
	}
	snprintf(path, sizeof(path), CARD_DIR "%s.img", name);
	if (ux0_mount()) {
		fastboot_fail("cannot read the card's ux0 exFAT volume", response);
		return;
	}
	if (exfat_lookup(path, &f)) {
		fastboot_response("FAIL", response, "no ux0:%s", path);
		return;
	}
	/* the file the boot loader mapped: its first data sector is the partition's */
	if (!was_rewritten(name) &&
	    (vita_msif_disk_first_data(desc->bdev, info->start, info->size, &rel, &sector) ||
	     !sparse_file_maps(&f, rel, sector))) {
		fastboot_response("FAIL", response, "%s.img is not the file the loader mapped",
				  name);
		return;
	}
	printf("fastboot: writing ux0:%s (%u KiB downloaded)\n", path, bytes >> 10);
	if (exfat_set_dirty(1)) {
		fastboot_fail("writing the card failed", response);
		return;
	}
	if (!was_rewritten(name)) {
		if (nr_rewritten == ARRAY_SIZE(rewritten)) {
			exfat_set_dirty(0);
			fastboot_fail("too many files rewritten: restart first", response);
			return;
		}
		strcpy(rewritten[nr_rewritten++], name);
	}
	if (sparse_flash(&f, name, size, buffer, bytes, work, &why)) {
		exfat_set_dirty(0);
		fastboot_response("FAIL", response, "%s: %s", name, why);
		return;
	}
	if (exfat_set_dirty(0)) {
		fastboot_fail("writing the card failed", response);
		return;
	}
	printf("fastboot: ux0:%s now %u KiB; restart through the Vita OS before booting\n",
	       path, (u32)(f.length >> 10));
	fastboot_okay(NULL, response);
}

/* A partition with holes, or one rewritten in this session: its file */
int fastboot_block_flash_board(struct blk_desc *desc, struct disk_partition *info,
			       void *buffer, u32 bytes, char *response)
{
	if (!vita_msif_disk_is(desc->bdev) ||
	    (!was_rewritten((const char *)info->name) &&
	     !vita_msif_disk_has_holes(desc->bdev, info->start, info->size)))
		return 0;
	flash_file(desc, info, buffer, bytes, response);
	return 1;
}

/*
 * An erase, or a flash through the block writes: all of the partition writable in place,
 * and not a file rewritten in this session (its extents are stale)
 */
int fastboot_block_check_write(struct blk_desc *desc, struct disk_partition *info,
			       char *response)
{
	const char *why;

	if (!vita_msif_disk_is(desc->bdev))
		return 0;
	if (was_rewritten((const char *)info->name)) {
		fastboot_fail("its file was rewritten: flash it instead", response);
		return -EROFS;
	}
	why = vita_msif_disk_unwritable(desc->bdev, info->start, info->size);
	if (!why)
		return 0;
	fastboot_fail(why, response);
	return -EROFS;
}
