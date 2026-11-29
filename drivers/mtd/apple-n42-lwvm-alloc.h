/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _APPLE_N42_LWVM_ALLOC_H
#define _APPLE_N42_LWVM_ALLOC_H

/*
 * Rung-4 N42 Linux LwVM partition: the header change and the block-device
 * write fence derived from it. Shared by the kernel (apple-n42-map-audit.c
 * lwvm_create, apple-sftl-block.c), KUnit and the host replay.
 *
 * n42_lwvm_allocate() is Orchard's tests/lwvm.py allocate_free() (after
 * Shayne Legault's #94 allocate): one Linux entry (0fc63daf-..., name
 * "Linux", no attributes) appended after the others, its virtual range after
 * every other partition's, the free chunks mapped to it in order, the CRC
 * recomputed, the result decoded again. Nothing else in the header changes;
 * that is checked byte for byte.
 *
 * The N42 window is fixed: chunks 176..179 (16 MiB each), LBAs
 * [720896, 737280), freed by iOS's own LwVM tail release (Data shrunk to
 * 3 GiB, physical 180..371). They are the tail of the 36-chunk run 144..179
 * that Orchard's install plan does not use: its 512 MiB boot partition takes
 * 144..175 and its root the long run 372..952. The entry's virtual range
 * starts right after Data's new end, 5,605,498,880.
 */

#include <linux/crc32.h>
#include <linux/errno.h>
#include <linux/string.h>
#include <linux/types.h>
#include <linux/unaligned.h>

#include "apple-sftl-lwvm.h"

#define N42_FS_FIRST_CHUNK	176U
#define N42_FS_CHUNKS		4U
#define N42_FS_CHUNK_LBAS	4096U
#define N42_FS_LBA_START	(N42_FS_FIRST_CHUNK * N42_FS_CHUNK_LBAS)
#define N42_FS_LBA_END		((N42_FS_FIRST_CHUNK + N42_FS_CHUNKS) * N42_FS_CHUNK_LBAS)
#define N42_LWVM_PRIMARY_LBA	0U
#define N42_LWVM_BACKUP_LBA	(N42_FS_CHUNK_LBAS - 1U)	/* 16 MiB - 4 KiB */
/* Data's end after the 3 GiB release; the only layout lwvm_create accepts. */
#define N42_LWVM_DATA_END	5605498880ULL

#define N42_LWVM_BYTES		4096U
#define N42_LWVM_ID		0x10U
#define N42_LWVM_MEDIA		0x20U
#define N42_LWVM_COUNT		0x28U
#define N42_LWVM_CRC		0x2cU
#define N42_LWVM_PARTS		0x200U
#define N42_LWVM_PART_BYTES	0x80U
#define N42_LWVM_MAX_PARTS	8U
#define N42_LWVM_MAP		0x800U
#define N42_LWVM_FREE		0xf111U
#define N42_LWVM_HEAD		0xf000U
#define N42_LWVM_PAST		0xf3ffU

/* 0fc63daf-8483-4772-8e79-3d69d8477de4, network byte order as LwVM stores it. */
static const u8 n42_lwvm_linux_type[16] = {
	0x0f, 0xc6, 0x3d, 0xaf, 0x84, 0x83, 0x47, 0x72,
	0x8e, 0x79, 0x3d, 0x69, 0xd8, 0x47, 0x7d, 0xe4,
};

/* Fixed PARTUUID of the N42 test partition: 4e34324c-696e-7578-8000-6e3432667331 */
static const u8 n42_lwvm_fs_guid[16] = {
	0x4e, 0x34, 0x32, 0x4c, 0x69, 0x6e, 0x75, 0x78,
	0x80, 0x00, 0x6e, 0x34, 0x32, 0x66, 0x73, 0x31,
};

static inline u32 n42_lwvm_crc(const u8 *h)
{
	static const u8 zero[4];
	u32 crc = crc32_le(~0U, h, N42_LWVM_CRC);

	crc = crc32_le(crc, zero, sizeof(zero));
	crc = crc32_le(crc, h + N42_LWVM_CRC + 4, N42_LWVM_BYTES - N42_LWVM_CRC - 4);
	return ~crc;
}

static inline bool n42_lwvm_is_linux_entry(const u8 *entry)
{
	static const u8 name[12] = { 'L', 0, 'i', 0, 'n', 0, 'u', 0, 'x', 0, 0, 0 };

	return !memcmp(entry, n42_lwvm_linux_type, 16) && !memcmp(entry + 56, name, sizeof(name));
}

/*
 * Strict check of a header pair as Orchard's parse() does it: copies equal,
 * signature/CRC/size/count (the kernel decoder), non-zero media identity,
 * every partition fully and singly mapped with unique non-zero identities
 * and disjoint 4 KiB-aligned virtual ranges, and only the known sentinels.
 */
static inline int n42_lwvm_check(const u8 *primary, const u8 *backup, u64 media,
				 struct apple_sftl_lwvm *lw)
{
	u32 i, j, k;
	int ret;

	if (memcmp(primary, backup, N42_LWVM_BYTES))
		return -EUCLEAN;
	ret = apple_sftl_lwvm_decode(primary, media, lw);
	if (ret)
		return ret;
	if (!memchr_inv(primary + N42_LWVM_ID, 0, 16))
		return -EINVAL;
	for (i = 0; i < lw->nr_parts; i++) {
		const struct apple_sftl_lwvm_part *p = &lw->parts[i];
		const u8 *e = primary + N42_LWVM_PARTS + i * N42_LWVM_PART_BYTES;

		if (p->error || p->mapped != p->nr_chunks || !memchr_inv(e, 0, 16) ||
		    !memchr_inv(p->guid, 0, 16) || p->begin < N42_LWVM_BYTES ||
		    p->begin % N42_LWVM_BYTES || p->end % N42_LWVM_BYTES || p->end > media)
			return -EINVAL;
		for (j = 0; j < i; j++)
			if (!memcmp(p->guid, lw->parts[j].guid, 16) ||
			    (p->begin < lw->parts[j].end && p->end > lw->parts[j].begin))
				return -EINVAL;
	}
	for (k = 0; k < APPLE_SFTL_LWVM_CHUNKS; k++) {
		u16 w = get_unaligned_le16(primary + N42_LWVM_MAP + 2 * k);

		if (w >> 12 != 0xf)
			continue;
		if (!k ? w != N42_LWVM_HEAD :
		    k < lw->chunks ? w != N42_LWVM_FREE : w != N42_LWVM_PAST)
			return -EINVAL;
	}
	return 0;
}

/*
 * Build in @out the header with a Linux entry over chunks
 * [first, first + chunks). -EEXIST when exactly that Linux entry is already
 * there (nothing to write), -ENOSPC when the chunks are not free or there is
 * no descriptor or virtual room.
 */
static inline int n42_lwvm_allocate(const u8 *primary, const u8 *backup, u64 media,
				    u32 first, u32 chunks, const u8 *guid, u8 *out,
				    struct apple_sftl_lwvm *lw, u32 *slot_out)
{
	u64 chunk_bytes, begin = N42_LWVM_BYTES, end;
	u32 count, i, k;
	u8 *d;
	int ret;

	ret = n42_lwvm_check(primary, backup, media, lw);
	if (ret)
		return ret;
	chunk_bytes = 1ULL << lw->chunk_shift;
	count = lw->nr_parts;
	for (i = 0; i < count; i++) {
		const struct apple_sftl_lwvm_part *p = &lw->parts[i];

		if (n42_lwvm_is_linux_entry(primary + N42_LWVM_PARTS + i * N42_LWVM_PART_BYTES) &&
		    !p->pieced && p->nr_chunks == chunks && p->chunk[0] == first) {
			*slot_out = i;
			return -EEXIST;
		}
		if (!memcmp(p->guid, guid, 16))
			return -EINVAL;
		if (p->end > begin)
			begin = p->end;
	}
	if (count >= N42_LWVM_MAX_PARTS ||
	    memchr_inv(primary + N42_LWVM_PARTS + count * N42_LWVM_PART_BYTES, 0, N42_LWVM_PART_BYTES))
		return -ENOSPC;
	if (!chunks || !first || first + chunks > lw->chunks || !memchr_inv(guid, 0, 16))
		return -EINVAL;
	for (k = first; k < first + chunks; k++)
		if (get_unaligned_le16(primary + N42_LWVM_MAP + 2 * k) != N42_LWVM_FREE)
			return -ENOSPC;
	begin = (begin + N42_LWVM_BYTES - 1) / N42_LWVM_BYTES * N42_LWVM_BYTES;
	end = begin + (u64)chunks * chunk_bytes;
	if (end > media)
		return -ENOSPC;

	memcpy(out, primary, N42_LWVM_BYTES);
	put_unaligned_le32(count + 1, out + N42_LWVM_COUNT);
	d = out + N42_LWVM_PARTS + count * N42_LWVM_PART_BYTES;
	memset(d, 0, N42_LWVM_PART_BYTES);
	memcpy(d, n42_lwvm_linux_type, 16);
	memcpy(d + 16, guid, 16);
	put_unaligned_le64(begin, d + 32);
	put_unaligned_le64(end, d + 40);
	put_unaligned_le64(0, d + 48);
	memcpy(d + 56, "L\0i\0n\0u\0x\0", 10);
	for (i = 0; i < chunks; i++)
		put_unaligned_le16(count << 12 | i, out + N42_LWVM_MAP + 2 * (first + i));
	put_unaligned_le32(n42_lwvm_crc(out), out + N42_LWVM_CRC);

	/* Parse the result again; only the expected bytes may differ. */
	ret = n42_lwvm_check(out, out, media, lw);
	if (ret)
		return ret;
	if (lw->nr_parts != count + 1 || lw->parts[count].pieced ||
	    lw->parts[count].nr_chunks != chunks || lw->parts[count].chunk[0] != first ||
	    lw->parts[count].begin != begin || lw->parts[count].end != end)
		return -EBADMSG;
	for (k = 0; k < N42_LWVM_BYTES; k++) {
		bool expected = (k >= N42_LWVM_COUNT && k < N42_LWVM_CRC + 4) ||
				(k >= (u32)(d - out) && k < (u32)(d - out) + N42_LWVM_PART_BYTES) ||
				(k >= N42_LWVM_MAP + 2 * first && k < N42_LWVM_MAP + 2 * (first + chunks));

		if (!expected && out[k] != primary[k])
			return -EBADMSG;
	}
	*slot_out = count;
	return 0;
}

/*
 * The released layout rung 4 was planned on: exactly System and Data, with
 * Data ending at 5,605,498,880. -ESTALE for anything else (the header from
 * before the release included), so a stale or foreign table is never
 * extended.
 */
static inline int n42_lwvm_released_layout(const u8 *primary, u64 media,
					   struct apple_sftl_lwvm *lw)
{
	int ret = apple_sftl_lwvm_decode(primary, media, lw);

	if (ret)
		return ret;
	if (lw->nr_parts != 2 || lw->parts[1].end != N42_LWVM_DATA_END ||
	    lw->parts[1].pieced || lw->parts[0].end > lw->parts[1].begin)
		return -ESTALE;
	return 0;
}

/*
 * The write fence for the block device: the LBA range of the one Linux
 * entry stored in order inside chunks 176..179. -ENOENT when there is none.
 */
static inline int n42_lwvm_linux_range(const u8 *header, u64 media, struct apple_sftl_lwvm *lw,
				       u32 *start, u32 *end, u32 *slot)
{
	u32 i, found = 0, lbas_per_chunk;
	int ret;

	ret = apple_sftl_lwvm_decode(header, media, lw);
	if (ret)
		return ret;
	if (lw->chunk_shift < 12)
		return -EINVAL;
	lbas_per_chunk = 1U << (lw->chunk_shift - 12);
	for (i = 0; i < lw->nr_parts; i++) {
		const struct apple_sftl_lwvm_part *p = &lw->parts[i];

		if (!n42_lwvm_is_linux_entry(header + N42_LWVM_PARTS + i * N42_LWVM_PART_BYTES))
			continue;
		if (p->error || p->pieced || !p->nr_chunks ||
		    p->end - p->begin != (u64)p->nr_chunks << lw->chunk_shift ||
		    p->chunk[0] < N42_FS_FIRST_CHUNK ||
		    p->chunk[0] + p->nr_chunks > N42_FS_FIRST_CHUNK + N42_FS_CHUNKS)
			return -EPERM;
		*start = p->chunk[0] * lbas_per_chunk;
		*end = (p->chunk[0] + p->nr_chunks) * lbas_per_chunk;
		*slot = i;
		found++;
	}
	return found == 1 ? 0 : found ? -EEXIST : -ENOENT;
}

#endif
