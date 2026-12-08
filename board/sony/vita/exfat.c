/*
 * ux0's exFAT volume, read and written in place (exfat.h).
 *
 * ux0 starts where the loader found it (the baremetal loader): the
 * memory card's SCE master block partition of code 8, or an SD card's volume. Sony formats the
 * memory card's with two FATs and two
 * allocation bitmaps (TexFAT's layout) and keeps only the pair VolumeFlags.ActiveFat names:
 * on the DevKit's card the other pair differed from it in 116173 FAT entries and 202100
 * bitmap bits (an image of the card, DevKit tbk121). So does this: only the active FAT and
 * bitmap are read and written.
 *
 * The order keeps the volume whole if the power goes: new clusters are written before the
 * bitmap marks them and before an entry points at them, and the clusters a file had are
 * freed only after its entry points elsewhere. A cut in between leaves clusters marked used
 * that no file holds, which a check reclaims; no file ever points at unwritten clusters.
 * VolumeDirty is set for the length of a change.
 */

#include <stdint.h>
#include <string.h>
#include "exfat.h"

#define SECTOR		512

#define ENTRY_BITMAP	0x81
#define ENTRY_FILE	0x85
#define ENTRY_STREAM	0xc0
#define ENTRY_NAME	0xc1
#define ATTR_DIRECTORY	0x10
#define FLAG_ALLOCATION	0x01
#define FLAG_NO_FAT_CHAIN 0x02
#define FAT_EOC		0xffffffffu
#define FAT_FREE	0u

#define VOLUME_FLAGS	0x6a		/* outside the boot checksum */
#define FLAG_DIRTY	0x0002

#define MAX_BITMAP_CLUSTERS 512

static struct {
	uint32_t start;			/* card sector of the boot sector */
	unsigned clus_shift;		/* log2(sectors a cluster) */
	uint32_t fats[2];		/* card sectors of the FATs */
	unsigned nr_fats, active;
	uint32_t heap;			/* card sector of cluster 2 */
	uint32_t clusters;		/* ClusterCount */
	uint32_t root;
	/* the allocation bitmaps: their clusters, the active one loaded */
	uint32_t bitmap_clusters[2][MAX_BITMAP_CLUSTERS];
	unsigned bitmap_nr[2];
	uint8_t *bitmap;
	uint32_t bitmap_len;		/* bytes */
	uint8_t bitmap_dirty[(1u << 20) / SECTOR / 8];	/* a bit a bitmap sector */
	uint32_t hint;			/* where the last allocation ended */
} vol;

static uint8_t sec[SECTOR] __attribute__((aligned(64)));
static uint8_t fat_sec[SECTOR] __attribute__((aligned(64)));
static uint32_t fat_sec_n = 0xffffffffu;	/* FAT sector held in fat_sec (relative) */

static uint32_t rd32(const uint8_t *p) { return p[0] | p[1] << 8 | p[2] << 16 | (uint32_t)p[3] << 24; }
static uint16_t rd16(const uint8_t *p) { return p[0] | p[1] << 8; }
static uint64_t rd64(const uint8_t *p) { return rd32(p) | (uint64_t)rd32(p + 4) << 32; }
static void wr32(uint8_t *p, uint32_t v) { p[0] = v; p[1] = v >> 8; p[2] = v >> 16; p[3] = v >> 24; }
static void wr64(uint8_t *p, uint64_t v) { wr32(p, (uint32_t)v); wr32(p + 4, (uint32_t)(v >> 32)); }

static uint32_t cluster_bytes(void) { return SECTOR << vol.clus_shift; }
static int cluster_valid(uint32_t c) { return c >= 2 && c < vol.clusters + 2; }
static uint32_t cluster_sector(uint32_t c) { return vol.heap + ((c - 2) << vol.clus_shift); }
static uint64_t clusters_for(uint64_t bytes) { return (bytes + cluster_bytes() - 1) >> (vol.clus_shift + 9); }

/* ---- the FAT ---- */

/* a FAT read failed: fat_get ended the chain there */
static int fat_failed;

static uint32_t fat_get(uint32_t c)
{
	uint32_t n = c / (SECTOR / 4);

	if (n != fat_sec_n) {
		if (card_read(vol.fats[vol.active] + n, fat_sec, 1)) {
			fat_failed = 1;
			return FAT_EOC;
		}
		fat_sec_n = n;
	}
	return rd32(fat_sec + c % (SECTOR / 4) * 4);
}

/* Sets cluster c's FAT entry in the active FAT */
static int fat_set(uint32_t c, uint32_t v)
{
	uint32_t n = c / (SECTOR / 4);

	if (fat_get(c) == v && fat_sec_n == n)
		return 0;
	if (fat_sec_n != n)
		return -1;
	wr32(fat_sec + c % (SECTOR / 4) * 4, v);
	return card_write(vol.fats[vol.active] + n, fat_sec, 1);
}

/* The cluster after index i of f's chain (c being cluster i), FAT_EOC past its end */
static uint32_t chain_next(const struct exfat_file *f, uint32_t c, uint64_t i)
{
	if (i + 1 >= clusters_for(f->length))
		return FAT_EOC;
	return f->no_fat_chain ? c + 1 : fat_get(c);
}

/* Cluster index i of f */
static uint32_t chain_at(const struct exfat_file *f, uint64_t i)
{
	uint32_t c = f->first_cluster;

	if (f->no_fat_chain)
		return i < clusters_for(f->length) ? c + (uint32_t)i : FAT_EOC;
	for (uint64_t k = 0; k < i && cluster_valid(c); k++)
		c = fat_get(c);
	return c;
}

/* ---- the allocation bitmap ---- */

static int bit_used(uint32_t c)
{
	return vol.bitmap[(c - 2) / 8] >> ((c - 2) % 8) & 1;
}

static void bit_set(uint32_t c, int used)
{
	uint32_t byte = (c - 2) / 8;

	if (used)
		vol.bitmap[byte] |= 1u << ((c - 2) % 8);
	else
		vol.bitmap[byte] &= ~(1u << ((c - 2) % 8));
	vol.bitmap_dirty[byte / SECTOR / 8] |= 1u << (byte / SECTOR % 8);
}

/* Card sector of byte off of bitmap b */
static uint32_t bitmap_sector(unsigned b, uint32_t off)
{
	uint32_t ci = off >> (vol.clus_shift + 9);

	return cluster_sector(vol.bitmap_clusters[b][ci]) + (off >> 9) % (1u << vol.clus_shift);
}

/* Writes the changed sectors of the active bitmap */
static int bitmap_flush(void)
{
	for (uint32_t s = 0; s * SECTOR < vol.bitmap_len; s++) {
		if (!(vol.bitmap_dirty[s / 8] >> (s % 8) & 1))
			continue;
		if (card_write(bitmap_sector(vol.active, s * SECTOR), vol.bitmap + s * SECTOR, 1))
			return -1;
		vol.bitmap_dirty[s / 8] &= ~(1u << (s % 8));
	}
	return 0;
}

/* ---- mounting ---- */

static int load_chain(uint32_t first, uint64_t len, uint32_t *out, unsigned max, unsigned *n)
{
	struct exfat_file f = { .first_cluster = first, .length = len };
	uint32_t c = first;

	*n = 0;
	for (uint64_t i = 0; i < clusters_for(len); i++) {
		if (!cluster_valid(c) || *n == max)
			return -1;
		out[(*n)++] = c;
		c = chain_next(&f, c, i);
	}
	return 0;
}

int exfat_mount(uint32_t start, void *buf, uint32_t size)
{
	const uint8_t *b = sec;
	uint32_t c;
	int found[2] = { 0, 0 };

	memset(&vol, 0, sizeof(vol));
	fat_sec_n = 0xffffffffu;
	vol.start = start;
	if (card_read(vol.start, sec, 1) || memcmp(b + 3, "EXFAT   ", 8))
		return -1;
	/* card sectors are the volume's: 512 bytes */
	if (b[0x6c] != 9 || b[0x6d] > 16 || (b[0x6e] != 1 && b[0x6e] != 2))
		return -1;
	vol.clus_shift = b[0x6d];
	vol.nr_fats = b[0x6e];
	vol.active = vol.nr_fats == 2 && (rd16(b + VOLUME_FLAGS) & 1);
	vol.fats[0] = vol.start + rd32(b + 0x50);
	vol.fats[1] = vol.fats[0] + rd32(b + 0x54);
	vol.heap = vol.start + rd32(b + 0x58);
	vol.clusters = rd32(b + 0x5c);
	vol.root = rd32(b + 0x60);
	vol.bitmap_len = (vol.clusters + 7) / 8;
	if (vol.bitmap_len > size || vol.bitmap_len > sizeof(vol.bitmap_dirty) * 8 * SECTOR)
		return -1;
	vol.bitmap = buf;
	vol.hint = 2;

	/* the root directory's bitmap entries: BitmapFlags bit 0 names the FAT they go with */
	c = vol.root;
	for (uint64_t i = 0; cluster_valid(c) && !(found[0] && (vol.nr_fats == 1 || found[1]));
	     i++, c = fat_get(c)) {
		for (unsigned s = 0; s < (1u << vol.clus_shift); s++) {
			if (card_read(cluster_sector(c) + s, sec, 1))
				return -1;
			for (unsigned e = 0; e < SECTOR; e += 32) {
				const uint8_t *d = sec + e;
				unsigned which = d[1] & 1;

				if (d[0] != ENTRY_BITMAP || which >= vol.nr_fats || found[which])
					continue;
				if (rd64(d + 24) < vol.bitmap_len ||
				    load_chain(rd32(d + 20), rd64(d + 24), vol.bitmap_clusters[which],
					       MAX_BITMAP_CLUSTERS, &vol.bitmap_nr[which]))
					return -1;
				found[which] = 1;
			}
		}
	}
	if (!found[0] || (vol.nr_fats == 2 && !found[1]))
		return -1;
	for (uint32_t s = 0; s * SECTOR < vol.bitmap_len; s++)
		if (card_read(bitmap_sector(vol.active, s * SECTOR), vol.bitmap + s * SECTOR, 1))
			return -1;
	return 0;
}

int exfat_set_dirty(int dirty)
{
	uint16_t flags;

	if (card_read(vol.start, sec, 1))
		return -1;
	flags = rd16(sec + VOLUME_FLAGS);
	flags = dirty ? flags | FLAG_DIRTY : flags & ~FLAG_DIRTY;
	sec[VOLUME_FLAGS] = (uint8_t)flags;
	sec[VOLUME_FLAGS + 1] = (uint8_t)(flags >> 8);
	return card_write(vol.start, sec, 1);
}

/* ---- directories ---- */

static int name_equal(const uint16_t *name, unsigned len, const char *want, unsigned want_len)
{
	if (len != want_len)
		return 0;
	for (unsigned i = 0; i < len; i++) {
		uint16_t a = name[i], b = (uint8_t)want[i];

		if (a >= 'a' && a <= 'z')
			a -= 'a' - 'A';
		if (b >= 'a' && b <= 'z')
			b -= 'a' - 'A';
		if (a != b)
			return 0;
	}
	return 1;
}

/* One path component in directory dir */
static int dir_find(const struct exfat_file *dir, const char *want, unsigned want_len,
		    struct exfat_file *out)
{
	uint16_t name[255];
	unsigned name_len = 0, name_have = 0, secondaries = 0;
	struct exfat_file cur;
	uint32_t c = dir->first_cluster;

	memset(&cur, 0, sizeof(cur));
	fat_failed = 0;
	for (uint64_t i = 0; cluster_valid(c); i++, c = chain_next(dir, c, i - 1)) {
		for (unsigned s = 0; s < (1u << vol.clus_shift); s++) {
			uint32_t sector = cluster_sector(c) + s;

			if (card_read(sector, sec, 1))
				return -1;
			for (unsigned e = 0; e < SECTOR; e += 32) {
				const uint8_t *d = sec + e;

				if (d[0] == 0)
					return 1;		/* the end of the directory */
				if (d[0] == ENTRY_FILE) {
					memset(&cur, 0, sizeof(cur));
					secondaries = d[1];
					cur.directory = !!(rd16(d + 4) & ATTR_DIRECTORY);
					name_len = name_have = 0;
					if (secondaries + 1 > EXFAT_MAX_SET)
						secondaries = 0;
					else {
						cur.set_sector[0] = sector;
						cur.set_offset[0] = e;
						cur.set_len = 1;
					}
					continue;
				}
				if (!secondaries || !(d[0] & 0x80) || !(d[0] & 0x40)) {
					secondaries = 0;
					continue;
				}
				cur.set_sector[cur.set_len] = sector;
				cur.set_offset[cur.set_len++] = e;
				secondaries--;
				if (d[0] == ENTRY_STREAM) {
					cur.no_fat_chain = !!(d[1] & FLAG_NO_FAT_CHAIN);
					name_len = d[3];
					cur.first_cluster = rd32(d + 20);
					cur.length = rd64(d + 24);
					/* a tail that reads as zeros is not what the card holds */
					if (rd64(d + 8) != cur.length)
						cur.length = ~0ull;
				} else if (d[0] == ENTRY_NAME) {
					for (unsigned k = 0; k < 15 && name_have < name_len; k++)
						name[name_have++] = rd16(d + 2 + k * 2);
				}
				if (!secondaries && name_have == name_len &&
				    name_equal(name, name_len, want, want_len)) {
					if (cur.length == ~0ull)
						return -1;
					*out = cur;
					return 0;
				}
			}
		}
	}
	return fat_failed ? -1 : 1;
}

int exfat_lookup(const char *path, struct exfat_file *f)
{
	struct exfat_file cur;
	const char *p = path;
	int err;

	memset(&cur, 0, sizeof(cur));
	cur.first_cluster = vol.root;
	cur.directory = 1;
	cur.length = ~0ull >> 1;	/* the root's chain goes by the FAT to its end */
	while (*p) {
		const char *end;

		while (*p == '/')
			p++;
		if (!*p)
			break;
		for (end = p; *end && *end != '/'; end++)
			;
		if (!cur.directory)
			return 1;
		err = dir_find(&cur, p, (unsigned)(end - p), &cur);
		if (err)
			return err;
		p = end;
	}
	*f = cur;
	return 0;
}

/* ---- file data ---- */

static int file_io(const struct exfat_file *f, uint64_t n, uint8_t *buf, uint32_t count, int write)
{
	uint32_t per = 1u << vol.clus_shift;

	if ((n + count) * SECTOR > (clusters_for(f->length) << (vol.clus_shift + 9)))
		return -1;
	while (count) {
		uint64_t ci = n >> vol.clus_shift;
		uint32_t c = chain_at(f, ci), off = (uint32_t)(n & (per - 1)), run = per - off;

		if (!cluster_valid(c))
			return -1;
		/* a contiguous file goes in one command as far as it reaches */
		if (f->no_fat_chain)
			run = count;
		if (run > count)
			run = count;
		if (write ? card_write(cluster_sector(c) + off, buf, run)
			  : card_read(cluster_sector(c) + off, buf, run))
			return -1;
		buf += run * SECTOR;
		n += run;
		count -= run;
	}
	return 0;
}

uint32_t exfat_file_card_sector(const struct exfat_file *f, uint64_t n)
{
	uint32_t c;

	if (n >= clusters_for(f->length) << vol.clus_shift)
		return 0;
	c = chain_at(f, n >> vol.clus_shift);
	return cluster_valid(c) ? cluster_sector(c) + (uint32_t)(n & ((1u << vol.clus_shift) - 1)) : 0;
}

int exfat_file_extents(const struct exfat_file *f, uint32_t *out, int max_extents)
{
	uint64_t rem = f->length / SECTOR;
	uint32_t per = 1u << vol.clus_shift;
	uint32_t c = f->first_cluster;
	int n = 0;

	if (!rem || !cluster_valid(c))
		return 0;
	if (f->no_fat_chain) {
		if (max_extents < 1)
			return -1;
		out[0] = cluster_sector(c);
		out[1] = (uint32_t)rem;
		return 1;
	}
	for (uint64_t i = 0; rem > 0; i++) {
		uint32_t take = rem < per ? (uint32_t)rem : per;
		uint32_t sec_start;

		if (!cluster_valid(c))
			return -1;
		sec_start = cluster_sector(c);
		if (n > 0 && out[2 * (n - 1)] + out[2 * (n - 1) + 1] == sec_start) {
			out[2 * (n - 1) + 1] += take;
		} else {
			if (n >= max_extents)
				return -1;
			out[2 * n] = sec_start;
			out[2 * n + 1] = take;
			n++;
		}
		rem -= take;
		if (rem > 0)
			c = chain_next(f, c, i);
	}
	return n;
}

int exfat_file_read(const struct exfat_file *f, uint64_t n, void *buf, uint32_t count)
{
	return file_io(f, n, buf, count, 0);
}

int exfat_file_write(const struct exfat_file *f, uint64_t n, const void *buf, uint32_t count)
{
	return file_io(f, n, (uint8_t *)buf, count, 1);
}

/* ---- allocation ---- */

/* The longest free run: its start and length */
static uint32_t longest_free(uint32_t *len)
{
	uint32_t best = 0, best_len = 0, run_start = 0, run = 0;

	for (uint32_t c = 2; c < vol.clusters + 2; c++) {
		if (!bit_used(c)) {
			if (!run)
				run_start = c;
			run++;
			if (run > best_len) {
				best = run_start;
				best_len = run;
			}
		} else {
			run = 0;
		}
	}
	*len = best_len;
	return best;
}

/* The next free cluster from c on, 0 for none */
static uint32_t next_free(uint32_t c)
{
	for (uint32_t k = 0; k < vol.clusters; k++, c++) {
		if (c >= vol.clusters + 2)
			c = 2;
		if (!bit_used(c))
			return c;
	}
	return 0;
}

/* Links n free clusters after last (0: a new chain) by the FAT; the first of them */
static uint32_t chain_alloc(uint32_t last, uint64_t n)
{
	uint32_t first = 0, prev = last, c = vol.hint;

	for (uint64_t i = 0; i < n; i++) {
		c = next_free(c);
		if (!c)
			return 0;
		bit_set(c, 1);
		if (prev && fat_set(prev, c))
			return 0;
		if (!first)
			first = c;
		prev = c;
	}
	if (fat_set(prev, FAT_EOC))
		return 0;
	vol.hint = prev + 1;
	return first;
}

int exfat_allocate(uint64_t bytes, struct exfat_file *out)
{
	uint64_t n = clusters_for(bytes);
	uint32_t len, start;

	memset(out, 0, sizeof(*out));
	out->length = bytes;
	if (!n || n > vol.clusters)
		return -1;
	/* the start of the longest free run, which leaves room to grow */
	start = longest_free(&len);
	if (len >= n) {
		for (uint32_t c = start; c < start + n; c++)
			bit_set(c, 1);
		out->first_cluster = start;
		out->no_fat_chain = 1;
		return 0;
	}
	out->first_cluster = chain_alloc(0, n);
	return out->first_cluster ? 0 : -1;
}

int exfat_extend(struct exfat_file *f, uint64_t bytes)
{
	uint64_t have = clusters_for(f->length), want = clusters_for(bytes);
	uint32_t last = chain_at(f, have - 1);

	if (want <= have) {
		f->length = bytes;
		return 0;
	}
	if (f->no_fat_chain) {
		uint32_t c;

		for (c = last + 1; c < last + 1 + (want - have); c++)
			if (c >= vol.clusters + 2 || bit_used(c))
				break;
		if (c == last + 1 + (want - have)) {
			for (c = last + 1; c < last + 1 + (want - have); c++)
				bit_set(c, 1);
			f->length = bytes;
			return 0;
		}
		/* no room after the run: it becomes a FAT chain */
		for (uint64_t i = 0; i + 1 < have; i++)
			if (fat_set(f->first_cluster + (uint32_t)i, f->first_cluster + (uint32_t)i + 1))
				return -1;
		f->no_fat_chain = 0;
	}
	if (!chain_alloc(last, want - have))
		return -1;
	f->length = bytes;
	return 0;
}

/* Frees the clusters of a stream */
static void free_clusters(const struct exfat_file *f)
{
	uint32_t c = f->first_cluster;

	for (uint64_t i = 0; i < clusters_for(f->length) && cluster_valid(c); i++) {
		uint32_t next = chain_next(f, c, i);

		bit_set(c, 0);
		c = next;
	}
}

void exfat_release(struct exfat_file *f)
{
	free_clusters(f);
	bitmap_flush();
	memset(f, 0, sizeof(*f));
}

/* The entry set's checksum, the file entry's bytes 2 and 3 left out */
static uint16_t set_checksum(const uint8_t *set, unsigned len)
{
	uint16_t sum = 0;

	for (unsigned i = 0; i < len * 32; i++) {
		if (i == 2 || i == 3)
			continue;
		sum = (uint16_t)(((sum & 1) ? 0x8000 : 0) + (sum >> 1) + set[i]);
	}
	return sum;
}

int exfat_commit(struct exfat_file *dst, const struct exfat_file *src)
{
	uint8_t set[EXFAT_MAX_SET * 32];
	struct exfat_file old = *dst;
	uint16_t sum;

	if (dst->set_len < 2 || dst->directory)
		return -1;
	/* the new clusters marked used first */
	if (bitmap_flush())
		return -1;
	for (unsigned i = 0; i < dst->set_len; i++) {
		if (card_read(dst->set_sector[i], sec, 1))
			return -1;
		memcpy(set + i * 32, sec + dst->set_offset[i], 32);
	}
	if (set[0] != ENTRY_FILE || set[32] != ENTRY_STREAM)
		return -1;
	set[33] = FLAG_ALLOCATION | (src->no_fat_chain ? FLAG_NO_FAT_CHAIN : 0);
	wr64(set + 32 + 8, src->length);
	wr32(set + 32 + 20, src->first_cluster);
	wr64(set + 32 + 24, src->length);
	sum = set_checksum(set, dst->set_len);
	set[2] = (uint8_t)sum;
	set[3] = (uint8_t)(sum >> 8);
	/* sector by sector: the entries each holds */
	for (unsigned i = 0; i < dst->set_len; i++) {
		unsigned k;

		if (i && dst->set_sector[i] == dst->set_sector[i - 1])
			continue;
		if (card_read(dst->set_sector[i], sec, 1))
			return -1;
		for (k = i; k < dst->set_len && dst->set_sector[k] == dst->set_sector[i]; k++)
			memcpy(sec + dst->set_offset[k], set + k * 32, 32);
		if (card_write(dst->set_sector[i], sec, 1))
			return -1;
	}
	dst->first_cluster = src->first_cluster;
	dst->length = src->length;
	dst->no_fat_chain = src->no_fat_chain;
	/* the old clusters go last */
	if (old.first_cluster != src->first_cluster && cluster_valid(old.first_cluster))
		free_clusters(&old);
	return bitmap_flush();
}
