#ifndef SPARSE_STORE_H
#define SPARSE_STORE_H

#include <stdint.h>
#include "exfat.h"

/*
 * A download (an Android sparse image, or raw bytes) written into a partition's card file
 * (sparse or raw before) as an Android sparse image with 512-byte file and chunk headers,
 * its data on card sectors, as the loader maps it in place (docs/devkit.md).
 * FILL chunks of zeros become holes, other FILL chunks data, CRC32 chunks go, neighbouring
 * data and holes merge.
 *
 * Host fastboot sends an image larger than max-download-size as pieces, each a sparse
 * image of the whole with the rest DONT_CARE, in order. A piece that starts at or after
 * where the same partition's last flash in this session ended is appended to the file; any
 * other download replaces it (a new allocation, the old clusters freed after).
 *
 * part: the partition's name (the session's pieces are matched by it); part_bytes its
 * size. work: SPARSE_WORK bytes of scratch. 0 on success; < 0 with *why set otherwise.
 */
#define SPARSE_WORK	(1u << 20)

int sparse_flash(struct exfat_file *f, const char *part, uint64_t part_bytes,
		 const uint8_t *dl, uint32_t dl_size, uint8_t *work, const char **why);

/*
 * Whether the card file f holds its partition's data at offset rel on card sector `sector`,
 * as the loader maps it: a sparse file's RAW chunks in place, any other file whole from the
 * partition's start (the rest of the partition a hole).
 */
int sparse_file_maps(const struct exfat_file *f, uint64_t rel, uint32_t sector);

#endif
