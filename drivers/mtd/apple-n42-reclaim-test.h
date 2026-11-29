/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _APPLE_N42_RECLAIM_TEST_H
#define _APPLE_N42_RECLAIM_TEST_H

/*
 * Rung-5 N42 reclaim test: deterministic pattern writes into the free LwVM
 * root run (chunks 372..952, the run Orchard's install plan gives the root)
 * with the writer reusing only blank dirty-free blocks, which it erases and
 * verifies first. Shared by the debugfs reclaim_test (apple-n42-map-audit.c)
 * and the host replay.
 *
 * Every page's pattern depends only on its LBA and the seed, so a pad that
 * rewrites a range writes identical bytes and any later boot can verify any
 * sub-range.
 */

#include <linux/errno.h>
#include <linux/string.h>
#include <linux/types.h>
#include <linux/unaligned.h>

#include "apple-sftl.h"
#include "apple-sftl-lwvm.h"
#include "apple-n42-write-pattern.h"

#define N42_RT_FIRST_CHUNK	372U
#define N42_RT_LAST_CHUNK	952U
#define N42_RT_LBA_START	(N42_RT_FIRST_CHUNK * 4096U)
#define N42_RT_LBA_END		((N42_RT_LAST_CHUNK + 1U) * 4096U)
#define N42_RT_MAX_CHECKPOINTS	8U	/* 12H321 takes at most 32 base candidates */
#define N42_RT_MAX_CLAIMS	96U

static inline u32 n42_rt_index(u32 lba)
{
	return lba - N42_RT_LBA_START;
}

/*
 * The root run must be free LwVM space in both header copies: every map
 * word of chunks 372..952 is 0xf111, so no partition (iOS's or Linux's)
 * covers a page this test writes.
 */
static inline int n42_rt_root_free(const u8 *primary, const u8 *backup, u64 media,
				   struct apple_sftl_lwvm *lw)
{
	u32 k;
	int ret;

	if (memcmp(primary, backup, APPLE_SFTL_LWVM_HEADER_BYTES))
		return -EUCLEAN;
	ret = apple_sftl_lwvm_decode(primary, media, lw);
	if (ret)
		return ret;
	if (lw->chunk_shift != 24 || lw->chunks <= N42_RT_LAST_CHUNK)
		return -EINVAL;
	for (k = N42_RT_FIRST_CHUNK; k <= N42_RT_LAST_CHUNK; k++)
		if (get_unaligned_le16(primary + 0x800 + 2 * k) != 0xf111)
			return -EBUSY;
	return 0;
}

struct n42_rt_write_result {
	u32 written;		/* pages */
	u32 writes;		/* apple_sftl_write() calls */
	u32 nr_claims;
	u32 claims[N42_RT_MAX_CLAIMS];	/* blocks the writer opened, in order */
	u32 reused_before, reused_after;
	u32 fail_lba;
	int fail_err;
	bool closed;		/* pad only: the open block closed */
};

/* Write the pattern over [start, start + count), 4 pages per call. */
static inline int n42_rt_write(struct apple_sftl *ftl, u8 *batch, u32 start, u32 count,
			       u32 seed, bool pad, struct n42_rt_write_result *r)
{
	u32 lba, j, n, block, pos, reused, open_before;
	int ret;

	memset(r, 0, sizeof(*r));
	r->fail_lba = U32_MAX;
	if (start < N42_RT_LBA_START || !count || count > N42_RT_LBA_END - start)
		return -EINVAL;
	apple_sftl_append_state(ftl, &open_before, &pos, &r->reused_before);
	if (pad && open_before == U32_MAX)
		return -EALREADY;
	block = open_before;
	for (lba = start; lba < start + count; lba += n) {
		n = min(4U, start + count - lba);
		for (j = 0; j < n; j++)
			n42_write_pattern_fill(batch + j * N42_WRITE_TEST_PAGE_BYTES,
					       lba + j, seed, n42_rt_index(lba + j));
		ret = apple_sftl_write(ftl, lba, batch, n);
		if (ret) {
			r->fail_lba = lba;
			r->fail_err = ret;
			return ret;
		}
		r->written += n;
		r->writes++;
		apple_sftl_append_state(ftl, &block, &pos, &reused);
		if (block != U32_MAX && (!r->nr_claims || r->claims[r->nr_claims - 1] != block) &&
		    block != open_before) {
			if (r->nr_claims == N42_RT_MAX_CLAIMS)
				return -E2BIG;
			r->claims[r->nr_claims++] = block;
			open_before = U32_MAX;
		}
		if (pad && block == U32_MAX) {
			r->closed = true;
			break;
		}
	}
	apple_sftl_append_state(ftl, &block, &pos, &r->reused_after);
	if (pad && !r->closed)
		return -ENOSPC;
	return 0;
}

/*
 * Close the open block by rewriting the pattern of [start, ...) until the
 * writer writes its footer. The bytes do not change; the earlier copies
 * become obsolete.
 */
static inline int n42_rt_pad_close(struct apple_sftl *ftl, u8 *batch, u32 start, u32 seed,
				   struct n42_rt_write_result *r)
{
	int ret = n42_rt_write(ftl, batch, start, N42_RT_LBA_END - start, seed, true, r);

	/* A pad must not claim a new block. */
	if (!ret && r->nr_claims)
		return -EBADMSG;
	return ret;
}

struct n42_rt_verify_result {
	u32 matched, read_errors;
	u32 first_bad;
};

static inline int n42_rt_verify(struct apple_sftl *ftl, u8 *rbuf, u32 start, u32 count,
				u32 seed, struct n42_rt_verify_result *v)
{
	u32 lba;
	int ret;

	memset(v, 0, sizeof(*v));
	v->first_bad = U32_MAX;
	if (start < N42_RT_LBA_START || !count || count > N42_RT_LBA_END - start)
		return -EINVAL;
	for (lba = start; lba < start + count; lba++) {
		ret = apple_sftl_read(ftl, lba, rbuf);
		if (ret) {
			v->read_errors++;
			if (v->first_bad == U32_MAX)
				v->first_bad = lba;
			return ret;
		}
		if (n42_write_pattern_check(rbuf, lba, seed, n42_rt_index(lba), NULL, NULL))
			v->matched++;
		else if (v->first_bad == U32_MAX)
			v->first_bad = lba;
	}
	return v->matched == count ? 0 : -EBADMSG;
}

#endif
