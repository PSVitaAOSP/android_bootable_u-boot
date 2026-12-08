#ifndef EXFAT_H
#define EXFAT_H

#include <stdint.h>

/*
 * ux0's exFAT volume, read and written in place: fastboot's flash of the partitions the card
 * holds as sparse files (fastboot.c). Card sectors are 512 bytes; the caller provides
 * card_read() and card_write() (the memory card or the SD card on the Vita, a file in the
 * host test).
 */

int card_read(uint32_t sector, void *buf, uint32_t count);
int card_write(uint32_t sector, const void *buf, uint32_t count);

/* A file: where its directory entry set lies, and its stream */
#define EXFAT_MAX_SET	19		/* a file entry, a stream and up to 17 name entries */

struct exfat_file {
	uint32_t first_cluster;
	uint64_t length;		/* DataLength = ValidDataLength */
	int no_fat_chain;
	int directory;
	unsigned set_len;		/* entries in the set */
	uint32_t set_sector[EXFAT_MAX_SET];	/* each entry's card sector */
	uint16_t set_offset[EXFAT_MAX_SET];	/* and its byte offset there */
};

/* Mounts ux0's volume at card sector start (the loader's handoff gives it) and loads its
 * allocation bitmap into buf (size bytes: a bit a cluster) */
int exfat_mount(uint32_t start, void *buf, uint32_t size);
/* Looks up "a/b/c" from the root: 0, 1 when there is no such file, -1 on errors */
int exfat_lookup(const char *path, struct exfat_file *f);
/* Reads or writes count sectors from the file's sector n on; the file's clusters only */
int exfat_file_read(const struct exfat_file *f, uint64_t n, void *buf, uint32_t count);
int exfat_file_write(const struct exfat_file *f, uint64_t n, const void *buf, uint32_t count);
/* The card sector of the file's sector n; 0 past its clusters */
uint32_t exfat_file_card_sector(const struct exfat_file *f, uint64_t n);
/* Maps the file into contiguous (start_sector, count_sectors) extents; returns count or -1 */
int exfat_file_extents(const struct exfat_file *f, uint32_t *out, int max_extents);

/*
 * A new allocation for bytes: clusters marked used in the bitmap (not yet written), one
 * contiguous run where the volume has one, else a FAT chain. The file is a stream only
 * (no entry); exfat_commit() makes it the named file's, exfat_release() frees it.
 */
int exfat_allocate(uint64_t bytes, struct exfat_file *out);
/* Grows f's allocation to bytes: after its last cluster when free, else by FAT chain */
int exfat_extend(struct exfat_file *f, uint64_t bytes);
/*
 * Points the directory entry set of dst at src's clusters and length (the entry's
 * checksum recomputed), writes the bitmap and the FATs, then frees the clusters dst had,
 * unless they are src's. On return dst describes the file as it now is.
 */
int exfat_commit(struct exfat_file *dst, const struct exfat_file *src);
void exfat_release(struct exfat_file *f);

/* The volume's dirty flag around a change: set before the first write, cleared after */
int exfat_set_dirty(int dirty);

#endif
