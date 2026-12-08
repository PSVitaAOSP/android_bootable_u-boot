// SPDX-License-Identifier: GPL-2.0+
/*
 * The PlayStation Vita's partition table (the SCE master block), as on its memory card.
 * Sector 0 starts "Sony Computer Entertainment Inc." and ends 0x55AA; from 0x50 come up
 * to 16 entries of 17 bytes: the start and size in sectors (little-endian), the code
 * (the partition's function: 8 is ux0), the type (6 FAT16, 7 exFAT, 0xDA raw), the active
 * flag, flags and two unknown bytes. A start of 0 ends the table.
 *
 * The four MBR slots at 0x1BE are zero, which the DOS driver takes for an empty MBR: it
 * must not be enabled beside this one.
 */

#include <blk.h>
#include <memalign.h>
#include <part.h>
#include <vsprintf.h>
#include <asm/unaligned.h>
#include <linux/errno.h>

#define SCE_MAGIC		"Sony Computer Entertainment Inc."
#define SCE_SIZE		0x24
#define SCE_ENTRIES		0x50
#define SCE_ENTRY_SIZE		17
#define SCE_MAX_ENTRIES		16

static const char *const sce_names[] = {
	[0x1] = "idstorage", [0x2] = "sloader", [0x3] = "os0", [0x4] = "vs0",
	[0x5] = "vd0", [0x6] = "tm0", [0x7] = "ur0", [0x8] = "ux0", [0x9] = "gro0",
	[0xA] = "grw0", [0xB] = "ud0", [0xC] = "sa0", [0xE] = "pd0",
};

static int sce_read_master(struct blk_desc *desc, u8 *mb)
{
	if (desc->blksz != 512 || blk_dread(desc, 0, 1, mb) != 1)
		return -EIO;
	if (memcmp(mb, SCE_MAGIC, sizeof(SCE_MAGIC) - 1) || mb[510] != 0x55 ||
	    mb[511] != 0xAA)
		return -ENOENT;
	return 0;
}

/* The entry of partition @part (1 = the first), or NULL past the table's end */
static const u8 *sce_entry(const u8 *mb, int part)
{
	const u8 *e;

	if (part < 1 || part > SCE_MAX_ENTRIES)
		return NULL;
	e = mb + SCE_ENTRIES + (part - 1) * SCE_ENTRY_SIZE;
	return get_unaligned_le32(e) ? e : NULL;
}

static void sce_info(const u8 *e, struct disk_partition *info)
{
	const char *name = e[8] < ARRAY_SIZE(sce_names) ? sce_names[e[8]] : NULL;

	info->start = get_unaligned_le32(e);
	info->size = get_unaligned_le32(e + 4);
	info->blksz = 512;
	if (name)
		snprintf((char *)info->name, sizeof(info->name), "%s", name);
	else
		snprintf((char *)info->name, sizeof(info->name), "code%02x", e[8]);
	snprintf((char *)info->type, sizeof(info->type), "%s",
		 e[9] == 6 ? "fat16" : e[9] == 7 ? "exfat" : e[9] == 0xDA ? "raw" : "unknown");
	info->bootable = e[10] ? PART_BOOTABLE : 0;
}

static int part_get_info_sce(struct blk_desc *desc, int part, struct disk_partition *info)
{
	ALLOC_CACHE_ALIGN_BUFFER(u8, mb, 512);
	const u8 *e;
	int ret;

	ret = sce_read_master(desc, mb);
	if (ret)
		return ret;
	for (int i = 1; i < part; i++)
		if (!sce_entry(mb, i))
			return -ENOENT;
	e = sce_entry(mb, part);
	if (!e)
		return -ENOENT;
	sce_info(e, info);
	return 0;
}

static void part_print_sce(struct blk_desc *desc)
{
	ALLOC_CACHE_ALIGN_BUFFER(u8, mb, 512);
	struct disk_partition info;
	const u8 *e;

	if (sce_read_master(desc, mb))
		return;
	printf("SCE master block: %u sectors\n", get_unaligned_le32(mb + SCE_SIZE));
	printf("Part\tStart Sector\tNum Sectors\tCode\tType\tName\n");
	for (int part = 1; (e = sce_entry(mb, part)); part++) {
		sce_info(e, &info);
		printf("%3d\t%-10u\t%-10u\t0x%02x\t0x%02x\t%s%s\n", part, (u32)info.start,
		       (u32)info.size, e[8], e[9], info.name, e[10] ? " (active)" : "");
	}
}

static int part_test_sce(struct blk_desc *desc)
{
	ALLOC_CACHE_ALIGN_BUFFER(u8, mb, 512);

	return sce_read_master(desc, mb);
}

U_BOOT_PART_TYPE(sce) = {
	.name		= "SCE",
	.part_type	= PART_TYPE_SCE,
	.max_entries	= SCE_MAX_ENTRIES,
	.get_info	= part_get_info_sce,
	.print		= part_print_sce,
	.test		= part_test_sce,
};
