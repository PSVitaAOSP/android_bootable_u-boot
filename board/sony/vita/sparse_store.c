/*
 * A download written into the card file of a sparse partition (sparse_store.h).
 *
 * The download becomes runs of data and holes; neighbouring runs of one kind make one
 * output chunk, with a 512-byte header, so each data chunk's bytes start on a card sector.
 * The output goes through a work buffer to the file, sector by sector.
 *
 * An append grows the file after its end, commits the new length, and only then rewrites
 * the old trailing hole's header (the first sector of what is appended) and the file
 * header's chunk count. A cut before those two leaves an image the loader refuses (its
 * chunks do not end at the file's end), never a damaged volume: flashing again mends it.
 */

#include <stdint.h>
#include <string.h>
#include "sparse_store.h"

#define SECTOR		512
#define HDR		512		/* file and chunk headers, as the loader maps them */
#define SPARSE_MAGIC	0xED26FF3Au
#define CHUNK_RAW	0xCAC1
#define CHUNK_FILL	0xCAC2
#define CHUNK_DONT_CARE	0xCAC3
#define CHUNK_CRC32	0xCAC4
#define RAW_BLK		4096		/* the block of a raw download's image */
#define MAX_RUNS	8192

struct run {
	uint32_t blocks;
	uint8_t data;			/* data, else a hole */
	uint8_t fill;			/* data repeating fill_value, not from src */
	uint32_t fill_value;
	const uint8_t *src;
	uint64_t src_len;		/* bytes at src; a raw download's last block is short */
};

static struct run runs[MAX_RUNS];
static unsigned nruns;
static uint32_t blk, total_blks;

/* What the session's last flash left: the partition, its image, where its data ended */
static struct {
	char part[32];
	uint32_t blk, total, end;
	int valid;
} last;

static uint16_t rd16(const uint8_t *p) { return p[0] | p[1] << 8; }
static uint32_t rd32(const uint8_t *p) { return p[0] | p[1] << 8 | p[2] << 16 | (uint32_t)p[3] << 24; }
static void wr16(uint8_t *p, uint16_t v) { p[0] = v; p[1] = v >> 8; }
static void wr32(uint8_t *p, uint32_t v) { p[0] = v; p[1] = v >> 8; p[2] = v >> 16; p[3] = v >> 24; }

static int add_run(uint32_t blocks, int data, int fill, uint32_t value, const uint8_t *src,
		   uint64_t src_len)
{
	if (!blocks)
		return 0;
	if (nruns == MAX_RUNS)
		return -1;
	runs[nruns++] = (struct run){ blocks, (uint8_t)data, (uint8_t)fill, value, src, src_len };
	return 0;
}

static int parse(const uint8_t *dl, uint32_t size, uint64_t part_bytes, int *sparse,
		 const char **why)
{
	nruns = 0;
	if (size >= 28 && rd32(dl) == SPARSE_MAGIC) {
		uint16_t fh = rd16(dl + 8), ch = rd16(dl + 10);
		uint32_t chunks = rd32(dl + 20), pos = fh;
		uint64_t blocks = 0;

		*sparse = 1;
		blk = rd32(dl + 12);
		total_blks = rd32(dl + 16);
		if (rd16(dl + 4) != 1 || fh < 28 || ch < 12 || !blk || blk % SECTOR ||
		    blk > SPARSE_WORK) {
			*why = "not a sparse image this can write";
			return -1;
		}
		for (uint32_t i = 0; i < chunks; i++) {
			uint16_t type;
			uint32_t n, tot;

			if ((uint64_t)pos + ch > size) {
				*why = "the sparse image ends inside a chunk";
				return -1;
			}
			type = rd16(dl + pos);
			n = rd32(dl + pos + 4);
			tot = rd32(dl + pos + 8);
			if ((uint64_t)pos + tot > size) {
				*why = "the sparse image ends inside a chunk";
				return -1;
			}
			switch (type) {
			case CHUNK_RAW:
				if (tot != ch + (uint64_t)n * blk || add_run(n, 1, 0, 0, dl + pos + ch,
									     (uint64_t)n * blk))
					goto bad;
				break;
			case CHUNK_FILL: {
				uint32_t v;

				if (tot != ch + 4u)
					goto bad;
				v = rd32(dl + pos + ch);
				if (add_run(n, v != 0, v != 0, v, NULL, 0))
					goto bad;
				break;
			}
			case CHUNK_DONT_CARE:
				if (tot != ch || add_run(n, 0, 0, 0, NULL, 0))
					goto bad;
				break;
			case CHUNK_CRC32:
				n = 0;
				break;
			default:
				goto bad;
			}
			blocks += n;
			pos += tot;
		}
		if (blocks != total_blks) {
			*why = "the sparse chunks do not cover the image";
			return -1;
		}
	} else {
		uint32_t n = (size + RAW_BLK - 1) / RAW_BLK;

		*sparse = 0;
		blk = RAW_BLK;
		total_blks = (uint32_t)(part_bytes / RAW_BLK);
		if (n > total_blks || add_run(n, 1, 0, 0, dl, size) ||
		    add_run(total_blks - n, 0, 0, 0, NULL, 0)) {
			*why = "larger than the partition";
			return -1;
		}
	}
	if ((uint64_t)total_blks * blk > part_bytes) {
		*why = "larger than the partition";
		return -1;
	}
	return 0;
bad:
	*why = "a sparse chunk this cannot write";
	return -1;
}

/* Output chunks and bytes of runs[from..] */
static void measure(unsigned from, uint32_t *chunks, uint64_t *bytes)
{
	*chunks = 0;
	*bytes = 0;
	for (unsigned i = from; i < nruns; i++) {
		if (i == from || runs[i].data != runs[i - 1].data) {
			++*chunks;
			*bytes += HDR;
		}
		if (runs[i].data)
			*bytes += (uint64_t)runs[i].blocks * blk;
	}
}

/* ---- the output stream ---- */

static struct {
	struct exfat_file *f;
	uint8_t *work;
	uint64_t pos;			/* file offset of work[0] */
	uint32_t have;			/* bytes in work */
	uint64_t defer_below;		/* offsets below this go to deferred instead */
	uint8_t deferred[SECTOR];
	int err;
} out;

static void out_flush(void)
{
	uint32_t skip = 0;

	if (out.err || !out.have)
		return;
	/* the deferred sector (an append's first) is kept back */
	if (out.pos < out.defer_below) {
		skip = (uint32_t)(out.defer_below - out.pos);
		memcpy(out.deferred, out.work, SECTOR);
	}
	if (out.have > skip &&
	    exfat_file_write(out.f, (out.pos + skip) / SECTOR, out.work + skip, (out.have - skip) / SECTOR))
		out.err = 1;
	out.pos += out.have;
	out.have = 0;
}

static void out_put(const void *data, uint64_t len)
{
	const uint8_t *p = data;

	while (len && !out.err) {
		uint32_t n = SPARSE_WORK - out.have;

		if (n > len)
			n = (uint32_t)len;
		if (p)
			memcpy(out.work + out.have, p, n);
		else
			memset(out.work + out.have, 0, n);
		out.have += n;
		if (p)
			p += n;
		len -= n;
		if (out.have == SPARSE_WORK)
			out_flush();
	}
}

static void out_fill(uint32_t value, uint64_t len)
{
	uint8_t v[4];

	wr32(v, value);
	while (len && !out.err) {
		uint32_t n = SPARSE_WORK - out.have;

		if (n > len)
			n = (uint32_t)len;
		for (uint32_t k = 0; k < n; k++)
			out.work[out.have + k] = v[(out.have + k) & 3];
		out.have += n;
		len -= n;
		if (out.have == SPARSE_WORK)
			out_flush();
	}
}

static void chunk_header(int data, uint32_t blocks)
{
	uint8_t h[HDR];

	memset(h, 0, sizeof(h));
	wr16(h, data ? CHUNK_RAW : CHUNK_DONT_CARE);
	wr32(h + 4, blocks);
	wr32(h + 8, HDR + (data ? blocks * blk : 0));
	out_put(h, HDR);
}

/* runs[from..] as chunks */
static void put_runs(unsigned from)
{
	for (unsigned i = from; i < nruns;) {
		unsigned j;
		uint32_t blocks = 0;

		for (j = i; j < nruns && runs[j].data == runs[i].data; j++)
			blocks += runs[j].blocks;
		chunk_header(runs[i].data, blocks);
		for (; i < j && runs[i].data; i++) {
			uint64_t bytes = (uint64_t)runs[i].blocks * blk;

			if (runs[i].fill) {
				out_fill(runs[i].fill_value, bytes);
			} else {
				uint64_t n = runs[i].src_len < bytes ? runs[i].src_len : bytes;

				out_put(runs[i].src, n);
				out_put(NULL, bytes - n);	/* a raw download's short last block */
			}
		}
		i = j;
	}
}

static void file_header(uint32_t chunks)
{
	uint8_t h[HDR];

	memset(h, 0, sizeof(h));
	wr32(h, SPARSE_MAGIC);
	wr16(h + 4, 1);
	wr16(h + 8, HDR);
	wr16(h + 10, HDR);
	wr32(h + 12, blk);
	wr32(h + 16, total_blks);
	wr32(h + 20, chunks);
	out_put(h, HDR);
}

static void remember(const char *part)
{
	uint32_t end = total_blks;

	if (nruns && !runs[nruns - 1].data)
		end -= runs[nruns - 1].blocks;
	memset(&last, 0, sizeof(last));
	for (unsigned i = 0; part[i] && i < sizeof(last.part) - 1; i++)
		last.part[i] = part[i];
	last.blk = blk;
	last.total = total_blks;
	last.end = end;
	last.valid = 1;
}

int sparse_flash(struct exfat_file *f, const char *part, uint64_t part_bytes,
		 const uint8_t *dl, uint32_t dl_size, uint8_t *work, const char **why)
{
	uint32_t chunks, lead = 0;
	uint64_t bytes;
	unsigned first = 0;
	int sparse;

	if (parse(dl, dl_size, part_bytes, &sparse, why))
		return -1;
	for (; first < nruns && !runs[first].data; first++)
		lead += runs[first].blocks;
	memset(&out, 0, sizeof(out));
	out.f = f;
	out.work = work;

	if (sparse && first < nruns && last.valid && !strcmp(last.part, part) &&
	    last.blk == blk && last.total == total_blks && lead >= last.end) {
		/* the next piece: the old trailing hole becomes the gap up to it */
		uint8_t s[SECTOR];
		uint64_t old = f->length;
		uint32_t old_chunks, gap = lead - last.end;

		if (exfat_file_read(f, 0, s, 1) || rd32(s) != SPARSE_MAGIC ||
		    rd32(s + 12) != blk || rd32(s + 16) != total_blks || old < 2 * HDR) {
			*why = "the file is not the last piece's";
			return -1;
		}
		old_chunks = rd32(s + 20);
		if (exfat_file_read(f, old / SECTOR - 1, s, 1) || rd16(s) != CHUNK_DONT_CARE ||
		    rd32(s + 4) != total_blks - last.end) {
			*why = "the file does not end in the last piece's hole";
			return -1;
		}
		measure(first, &chunks, &bytes);
		if (exfat_extend(f, old - HDR + (gap ? HDR : 0) + bytes)) {
			*why = "no room on the card";
			return -1;
		}
		out.pos = old - HDR;
		out.defer_below = old;
		if (gap)
			chunk_header(0, gap);
		put_runs(first);
		out_flush();
		if (out.err || exfat_commit(f, f)) {
			*why = "writing the card failed";
			return -1;
		}
		/* now the two in-place sectors: the old hole's header, the chunk count */
		if (exfat_file_write(f, (old - HDR) / SECTOR, out.deferred, 1) ||
		    exfat_file_read(f, 0, s, 1)) {
			*why = "writing the card failed";
			return -1;
		}
		wr32(s + 20, old_chunks - 1 + (gap ? 1 : 0) + chunks);
		if (exfat_file_write(f, 0, s, 1)) {
			*why = "writing the card failed";
			return -1;
		}
	} else {
		struct exfat_file n;

		measure(0, &chunks, &bytes);
		if (exfat_allocate(HDR + bytes, &n)) {
			*why = "no room on the card";
			return -1;
		}
		out.f = &n;
		file_header(chunks);
		put_runs(0);
		out_flush();
		if (out.err || exfat_commit(f, &n)) {
			/* clusters the entry does not point at yet go back */
			if (f->first_cluster != n.first_cluster)
				exfat_release(&n);
			*why = "writing the card failed";
			return -1;
		}
	}
	remember(part);
	return 0;
}

int sparse_file_maps(const struct exfat_file *f, uint64_t rel, uint32_t sector)
{
	uint8_t s[SECTOR];
	uint64_t disk = 0, pos = HDR;
	uint32_t blk, chunks;

	if (exfat_file_read(f, 0, s, 1))
		return 0;
	if (rd32(s) != SPARSE_MAGIC)
		return rel < f->length && exfat_file_card_sector(f, rel / SECTOR) == sector;
	if (rd16(s + 8) != HDR || rd16(s + 10) != HDR)
		return 0;
	blk = rd32(s + 12);
	chunks = rd32(s + 20);
	for (uint32_t i = 0; i < chunks; i++) {
		uint64_t bytes;

		if (exfat_file_read(f, pos / SECTOR, s, 1))
			return 0;
		bytes = (uint64_t)rd32(s + 4) * blk;
		if (rd16(s) == CHUNK_RAW && rel >= disk && rel < disk + bytes)
			return exfat_file_card_sector(f, (pos + HDR + rel - disk) / SECTOR) == sector;
		pos += rd32(s + 8);
		disk += bytes;
	}
	return 0;
}
