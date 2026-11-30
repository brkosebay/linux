// SPDX-License-Identifier: GPL-2.0-only
/*
 * Read-only SFTL/VFL state audit and targeted PPNS capture for the iPhone 5
 * (N42, S5L8950X, 16 GB SanDisk PPN 1.5.5, iOS 8.4.1 / 12H321).
 *
 * Ported and extended from OrchardLinux's P105 map-audit module
 * (kernel/modules/p105/map-audit/p105_map_audit.c, Shayne Legault).
 *
 * Exposes read-only debugfs files under /sys/kernel/debug/n42_sftl/:
 *   - audit:          full text report of VFL bootstrap/tables, SFTL context,
 *                     statistics TLVs, 1046-block roles/flags/wear/reads/user_seq,
 *                     normal+SLC survey of non-data/free blocks, special LBAs,
 *                     13G36 planner comparison, and journal/summary inventory.
 *   - vfl.ppns:       raw PPNS v1 SLC records for the VFL bootstrap banks.
 *   - context.ppns:   raw PPNS v1 records for all SFTL context superblocks.
 *   - summaries.ppns: raw PPNS v1 records (head + last data + BTOC pages) for
 *                     a curated set of filled closed superblocks.
 *   - journal.ppns:   raw PPNS v1 records for all post-checkpoint journal
 *                     blocks (including DELETE token pages) plus LwVM/hidden
 *                     LBA pages, windowed by journal_skip / journal_limit.
 *
 * Strictly read-only: every media read passes through a local apple_ppn copy
 * whose ops table has only read_page populated (program_page and erase_block
 * are NULL), and the bound H2FMI provider is required to expose neither.
 */
#include <linux/bitops.h>
#include <linux/capability.h>
#include <linux/completion.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/ktime.h>
#include <linux/uuid.h>
#include <linux/module.h>
#include <linux/mtd/apple-ppn.h>
#include <linux/mtd/apple-ppn-access.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/sched.h>
#include <linux/seq_file.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/unaligned.h>
#include <linux/vmalloc.h>
#include <linux/workqueue.h>

#include "apple-sftl.h"
#include "apple-sftl-account.h"
#include "apple-sftl-lwvm.h"
#include "apple-sftl-reclaim.h"
#include "apple-sftl-vfl.h"
#if IS_ENABLED(CONFIG_MTD_APPLE_SFTL_N42_WRITE_TEST)
#include "apple-n42-write-pattern.h"
#endif
#if IS_ENABLED(CONFIG_MTD_APPLE_SFTL_N42_CLOSE_TEST)
#include "apple-n42-close-test.h"
#endif
#if IS_ENABLED(CONFIG_MTD_APPLE_SFTL_N42_FS_TEST)
#include <crypto/sha2.h>
#include "apple-n42-lwvm-alloc.h"
#endif
#if IS_ENABLED(CONFIG_MTD_APPLE_SFTL_N42_RECLAIM_TEST)
#include "apple-n42-reclaim-test.h"
#endif

#define N42_BUSES		2U
#define N42_CAUS		2U
#define N42_LANES		4U
#define N42_BLOCKS		1056U
#define N42_SUBBLOCKS		1046U
#define N42_NORMAL_PAGES	256U
#define N42_SLC_PAGES		128U
#define N42_STRIDE		4096U
#define N42_LPAGES		3906266U
#define N42_DISK_PAGES		3906250U
#define N42_VFL_GROUPS		2U
#define N42_VFL_COPIES		4U
#define N42_MAX_SUMMARY_PICKS	12U
#define N42_MAX_STATS_TLVS	128U
#define N42_MAX_PPNS_REQS	8192U
#define N42_SFTL_TRIM		0xffff0001U

enum n42_stream_kind {
	N42_STREAM_VFL,
	N42_STREAM_CONTEXT,
	N42_STREAM_SUMMARIES,
	N42_STREAM_JOURNAL,
};

static struct device *audit_parent, *audit_child;
static struct dentry *audit_dir;
static DEFINE_MUTEX(audit_cache_lock);
static struct n42_audit_data *audit_cache;
static u32 journal_skip;
static u32 journal_limit;

struct ppns_record {
	u8 magic[4];
	u8 version, bus, cau, status;
	__le32 row, length;
	u8 raw[APPLE_PPN_PAGE_SIZE + APPLE_PPN_OOB_SIZE];
};

struct n42_page_req {
	u16 block;
	u16 page;
	u8 bus;
	u8 cau;
	u8 slc;
	u8 pad;
};

struct n42_vfl_slot_info {
	u8 copies;
	u8 match;
	u8 tag;
	u8 meta2;
	u32 age;
};

struct n42_ctx_block_info {
	u32 block;
	u8 role;
	u16 lanes;
	u32 pages;
	u32 opaque;
	u32 map;
	u32 used_map;
	u32 empty_map;
	u32 tree_runs;
	u32 sentinel;
	u8 empty_head[16];
	u32 empty_tail_ff;
	u32 empty_tail_00;
	u64 first_seq;
	u64 last_seq;
};

struct n42_sb_audit {
	u8 role;
	u8 flags;
	u16 saved;
	u16 reserved;
	u16 wear;
	u16 mapped;
	u16 lanes;
	u32 read_count;
	u32 user[4];
	u8 head_status;
	u8 tail_status;
	bool head_blank;
	bool tail_blank;
	u8 head_meta[APPLE_SFTL_META];
	u8 tail_meta[APPLE_SFTL_META];
	bool surveyed;
	u8 survey_lane;
	u8 survey_status[2];
	bool survey_nonblank[2];
	u8 survey_meta[2][8];
};

struct n42_special_lba {
	u32 lba;
	u32 provider;
	u16 block;
	u16 offset;
	u8 status;
	bool mapped;
	u8 meta[APPLE_SFTL_META];
};

struct n42_summary_pick {
	u32 block;
	const char *reason;
	u16 lanes;
	u16 nb;
	u8 flags;
	u32 span;
	u32 capacity;
};

struct n42_journal_entry {
	u32 block;
	u8 role;
	bool closed;
	u16 lanes;
	u64 head_seq;
	u16 tail_nb;
	u32 tail_span;
	u32 est_pages;
};

struct n42_audit_data {
	struct apple_sftl_inspect info;
	u64 checkpoint_sequence;
	u64 journal_sequence;
	u64 sequence;
	u32 nr_runs;
	u32 nr_opaque;
	bool drain_ok;

	/* VFL details */
	struct n42_vfl_slot_info vfl_slots[N42_VFL_GROUPS][N42_SLC_PAGES];
	u32 vfl_header_words[4];
	u16 vfl_u16_10, vfl_u16_12, vfl_u16_14;
	u32 vfl_header_tail_nonzero;
	u8 vfl_refs_raw[N42_LANES][32];
	u16 vfl_tables[N42_LANES][N42_BLOCKS];
	u32 vfl_table_tail_nonff[N42_LANES];
	bool vfl_tables_valid;

	/* Context opaque prefix (24 records on 16 GB) */
	u8 opaque_meta[32][APPLE_SFTL_META];
	u32 base_names;
	u32 base_blocks[16];
	u32 base_tail_word;
	u32 base_extra_nonzero;
	u8 stats_page[APPLE_SFTL_CHUNK];
	u32 stats_tail_word;
	u32 stats_r5_r7_nonzero;
	struct n42_ctx_block_info ctx_blocks[16];
	u32 nr_ctx_blocks;

	/* 13G36 allocation planner comparison */
	struct apple_sftl_allocation plan_13g36;
	int plan_13g36_ret;
	u32 plan_clean_count;
	u32 plan_dirty_count;

	/* All 1046 superblocks */
	struct n42_sb_audit sb[N42_SUBBLOCKS];

	/* Special LBAs: 0, 4095, and 3906250..3906265 */
	struct n42_special_lba special[18];

	/* Curated summary picks and journal inventory */
	struct n42_summary_pick picks[N42_MAX_SUMMARY_PICKS];
	u32 nr_picks;
	struct n42_journal_entry journal[64];
	u32 nr_journal;
	u32 total_vfl_pages;
	u32 total_ctx_pages;
	u32 total_summary_pages;
	u32 total_journal_pages;
};

struct n42_ppns_stream {
	struct mutex lock;
	struct n42_page_req *reqs;
	u32 count;
	u32 next;
	size_t record_bytes;
	loff_t offset;
	int error;
	struct ppns_record record;
	u8 data[APPLE_PPN_PAGE_SIZE];
	u8 oob[APPLE_PPN_OOB_SIZE];
};

static int match_controller(struct device *dev, const void *ignored)
{
	return of_device_is_compatible(dev->of_node, "apple,s5l8950x-fmi");
}

static int match_child(struct device *dev, const void *parent)
{
	return dev->parent == parent &&
	       !strcmp(to_platform_device(dev)->name, "apple-sftl");
}

static bool is_erased(const u8 *buf, size_t len)
{
	return !memchr_inv(buf, 0xff, len);
}

static u64 meta_seq(const u8 *meta)
{
	return get_unaligned_le64(meta) >> 16;
}

static int n42_translate_pos(u16 lanes_mask, u32 pos, u8 *bus, u8 *cau, u16 *page)
{
	unsigned int count = hweight16(lanes_mask);
	unsigned int wanted, lane;

	if (!count || pos / count >= N42_NORMAL_PAGES)
		return -ERANGE;
	*page = pos / count;
	wanted = pos % count;
	for (lane = 0; lane < N42_LANES; lane++) {
		if (!(lanes_mask & BIT(lane)))
			continue;
		if (!wanted--) {
			*bus = lane & 1;
			*cau = lane >> 1;
			return 0;
		}
	}
	return -ERANGE;
}

static int n42_translate_addr(const u16 *block_lanes, u32 address,
			      u8 *bus, u8 *cau, u16 *block, u16 *page, u8 *chunk)
{
	u32 b = address / N42_STRIDE;
	u32 pos = (address % N42_STRIDE) / 4;

	if (b >= N42_SUBBLOCKS)
		return -ERANGE;
	*block = b;
	*chunk = address & 3;
	return n42_translate_pos(block_lanes[b], pos, bus, cau, page);
}

/*
 * Caller holds device_lock(audit_parent) and device_lock(audit_child).
 * Builds a strictly read-only apple_ppn wrapper with no write/erase callbacks.
 */
static int build_ro_reader(struct apple_ppn *reader, struct apple_ppn_ops *ro_ops,
			   struct apple_ppn_access **access_out)
{
	struct apple_ppn *live = dev_get_platdata(audit_child);

	if (!device_is_registered(audit_child) || !device_is_bound(audit_parent) ||
	    strcmp(dev_driver_string(audit_parent), "apple-h2fmi") ||
	    !device_is_bound(audit_child) ||
	    strcmp(dev_driver_string(audit_child), "apple-sftl") ||
	    !live || live->dev != audit_parent || !live->access || !live->ops ||
	    !live->ops->read_page ||
	    (!IS_ENABLED(CONFIG_MTD_APPLE_SFTL_N42_WRITE_TEST) && live->ops->program_page) ||
	    (!IS_ENABLED(CONFIG_MTD_APPLE_SFTL_N42_RECLAIM_TEST) && live->ops->erase_block) ||
	    live->buses != N42_BUSES || live->caus != N42_CAUS ||
	    live->blocks != N42_BLOCKS || live->pages != N42_NORMAL_PAGES)
		return -ENODEV;

	memset(ro_ops, 0, sizeof(*ro_ops));
	ro_ops->read_page = live->ops->read_page;
	*reader = *live;
	reader->ops = ro_ops;
	reader->access = NULL;
	if (access_out)
		*access_out = live->access;
	return 0;
}

struct claim_check {
	struct work_struct work;
	struct completion entered, finished;
	struct apple_ppn_access *access;
	int result;
};

static void attempt_claim(struct work_struct *work)
{
	struct claim_check *check = container_of(work, struct claim_check, work);

	complete(&check->entered);
	check->result = apple_ppn_claim_sftl(check->access);
	complete(&check->finished);
}

/* From p105_map_audit.c: prove raw-write semaphore contention without I/O. */
static int check_drain(struct apple_ppn_access *access)
{
	struct claim_check check = { .access = access };
	unsigned long until;
	bool queued;

	INIT_WORK(&check.work, attempt_claim);
	init_completion(&check.entered);
	init_completion(&check.finished);
	down_read(&access->lock);
	if (rwsem_is_contended(&access->lock)) {
		up_read(&access->lock);
		return -EAGAIN;
	}
	queue_work(system_unbound_wq, &check.work);
	queued = wait_for_completion_timeout(&check.entered, 2 * HZ) != 0;
	until = jiffies + 2 * HZ;
	while (queued && !rwsem_is_contended(&access->lock) &&
	       !completion_done(&check.finished) && time_before(jiffies, until))
		usleep_range(500, 1000);
	queued = queued && rwsem_is_contended(&access->lock) &&
		 !completion_done(&check.finished);
	up_read(&access->lock);
	flush_work(&check.work);
	return queued && check.result == -EBUSY ? 0 : -EIO;
}

/* Generalized 13G36 free-block allocation planner for comparison on 1046 SBs. */
static int plan_13g36_16gb(const struct n42_audit_data *d,
			   struct apple_sftl_allocation *plan,
			   u32 *clean_cnt, u32 *dirty_cnt)
{
	struct { u32 block, wear; } pool[APPLE_SFTL_CLEAN_POOL];
	struct { u32 block, wear; } clean = { U32_MAX, U32_MAX }, least = clean;
	struct apple_sftl_allocation res = {};
	u32 i, nr_clean = 0, nr_dirty = 0;
	bool erased = false;

	for (i = 0; i < ARRAY_SIZE(pool); i++) {
		pool[i].block = U32_MAX;
		pool[i].wear = 0xffff;
	}
	for (i = 0; i < N42_SUBBLOCKS; i++) {
		u8 role = d->sb[i].role;
		u32 wear = d->sb[i].wear;

		if (role != 1 && role != 2 && role != 9)
			continue;
		if (!i || d->sb[i].saved)
			return -EBADMSG;
		if (wear < least.wear) {
			least.block = i;
			least.wear = wear;
		}
		if (role == 1) {
			nr_clean++;
			if (wear < clean.wear) {
				clean.block = i;
				clean.wear = wear;
			}
		} else {
			u32 j, replace = 0;

			nr_dirty++;
			for (j = 0; j < ARRAY_SIZE(pool); j++) {
				if (pool[j].block == U32_MAX) {
					replace = j;
					break;
				}
				if (pool[j].wear > pool[replace].wear)
					replace = j;
			}
			if (wear < pool[replace].wear) {
				pool[replace].block = i;
				pool[replace].wear = wear;
			}
		}
	}
	*clean_cnt = nr_clean;
	*dirty_cnt = nr_dirty;
	if (least.block == U32_MAX)
		return -ENOSPC;
	res.landing = least.wear + 1 < clean.wear ? least.block : clean.block;
	for (i = 0; nr_clean < APPLE_SFTL_CLEAN_POOL && i < ARRAY_SIZE(pool); i++) {
		if (pool[i].block == U32_MAX)
			break;
		res.erase[res.nr_erase++] = pool[i].block;
		erased |= pool[i].block == res.landing;
		nr_clean++;
	}
	if (!erased && d->sb[res.landing].role != 1)
		res.erase[res.nr_erase++] = res.landing;
	*plan = res;
	return 0;
}

static bool add_summary_pick(struct n42_audit_data *d, u32 block, const char *reason)
{
	u32 i;
	const struct n42_sb_audit *sb = &d->sb[block];
	u16 nb;
	u32 cap;

	if (d->nr_picks >= N42_MAX_SUMMARY_PICKS)
		return false;
	for (i = 0; i < d->nr_picks; i++)
		if (d->picks[i].block == block)
			return false;
	nb = get_unaligned_le16(sb->tail_meta + 12);
	cap = hweight16(sb->lanes) * N42_NORMAL_PAGES * 4;
	d->picks[d->nr_picks++] = (struct n42_summary_pick) {
		.block = block,
		.reason = reason,
		.lanes = sb->lanes,
		.nb = nb,
		.flags = sb->tail_meta[1],
		.span = get_unaligned_le32(sb->tail_meta + 8),
		.capacity = cap,
	};
	return true;
}

static void select_summary_picks(struct n42_audit_data *d)
{
	u32 b;
	u32 cnt_nb4 = 0, cnt_nb8 = 0, cnt_static = 0, cnt_partial = 0;
	u32 cnt_gap = 0, cnt_post = 0;

	for (b = 1; b < N42_SUBBLOCKS && d->nr_picks < N42_MAX_SUMMARY_PICKS; b++) {
		const struct n42_sb_audit *sb = &d->sb[b];
		u16 nb;
		u32 span, cap;
		u64 base;

		if (!sb->lanes || sb->head_blank || sb->tail_blank ||
		    (sb->head_meta[0] != 1 && sb->head_meta[0] != 2) ||
		    sb->tail_meta[0] != 0x1c)
			continue;
		nb = get_unaligned_le16(sb->tail_meta + 12);
		span = get_unaligned_le32(sb->tail_meta + 8);
		base = meta_seq(sb->tail_meta);
		cap = hweight16(sb->lanes) * N42_NORMAL_PAGES * 4;

		if (base + span - 1 > d->checkpoint_sequence && cnt_post < 2) {
			if (add_summary_pick(d, b, "post_ckpt"))
				cnt_post++;
		} else if (hweight16(sb->lanes) < N42_LANES && cnt_partial < 2) {
			if (add_summary_pick(d, b, "partial_lane"))
				cnt_partial++;
		} else if ((sb->tail_meta[1] & 1) && cnt_static < 2) {
			if (add_summary_pick(d, b, "static"))
				cnt_static++;
		} else if (span != cap - nb && cnt_gap < 2) {
			if (add_summary_pick(d, b, span == cap ? "span_plus_nb" : "weave_gap"))
				cnt_gap++;
		} else if (nb == 8 && cnt_nb8 < 2) {
			if (add_summary_pick(d, b, "nb8"))
				cnt_nb8++;
		} else if (nb == 4 && cnt_nb4 < 2) {
			if (add_summary_pick(d, b, "nb4"))
				cnt_nb4++;
		}
	}
}

static int collect_vfl_details(struct apple_ppn *reader, struct n42_audit_data *d,
			       u8 *data, u8 *ref_data)
{
	const struct apple_sftl_vfl_source *src = &d->info.vfl_source;
	u8 oob[APPLE_PPN_OOB_SIZE], ref_oob[APPLE_PPN_OOB_SIZE];
	unsigned int g, p, c, lane;
	int ret;

	for (g = 0; g < N42_VFL_GROUPS; g++) {
		for (p = 0; p < N42_SLC_PAGES; p++) {
			struct n42_vfl_slot_info *slot = &d->vfl_slots[g][p];
			bool have_ref = false;

			slot->match = 1;
			for (c = 0; c < N42_VFL_COPIES; c++) {
				const struct apple_sftl_vfl_member *m =
					&src->members[g * N42_VFL_COPIES + c];
				u8 status = 0;

				ret = reader->ops->read_page(reader->priv,
							     m->lane & 1, m->lane >> 1,
							     m->block, p, true,
							     data, oob, &status);
				if (ret)
					return ret;
				if (status == 0x49 && is_erased(oob, sizeof(oob)))
					continue;
				slot->copies |= BIT(c);
				d->total_vfl_pages++;
				if (!have_ref) {
					memcpy(ref_data, data, APPLE_PPN_PAGE_SIZE);
					memcpy(ref_oob, oob, sizeof(oob));
					slot->tag = oob[1];
					slot->meta2 = oob[2];
					slot->age = get_unaligned_le32(oob + 4);
					have_ref = true;
				} else if (memcmp(ref_data, data, APPLE_PPN_PAGE_SIZE) ||
					   memcmp(ref_oob, oob, sizeof(oob))) {
					slot->match = 0;
				}
			}
			cond_resched();
		}
	}

	/* Read the active VFL header and its 4 referenced lane tables. */
	{
		const struct apple_sftl_vfl_member *m =
			&src->members[src->group * N42_VFL_COPIES];
		u8 status = 0;
		u32 i;

		ret = reader->ops->read_page(reader->priv, m->lane & 1, m->lane >> 1,
					     m->block, src->page, true,
					     ref_data, oob, &status);
		if (ret || (status != 0x40 && status != 0x42))
			return ret ? ret : -EIO;
		for (i = 0; i < 4; i++)
			d->vfl_header_words[i] = get_unaligned_le32(ref_data + i * 4);
		d->vfl_u16_10 = get_unaligned_le16(ref_data + 10);
		d->vfl_u16_12 = get_unaligned_le16(ref_data + 12);
		d->vfl_u16_14 = get_unaligned_le16(ref_data + 14);
		for (i = 0x400; i < APPLE_PPN_PAGE_SIZE; i++)
			d->vfl_header_tail_nonzero += !!ref_data[i];
		for (lane = 0; lane < N42_LANES; lane++) {
			u16 ref, row;
			u8 rg;
			const struct apple_sftl_vfl_member *tm;

			memcpy(d->vfl_refs_raw[lane], ref_data + 0x200 + 32 * lane, 32);
			ref = get_unaligned_le16(d->vfl_refs_raw[lane]);
			rg = ref >> 15;
			row = ref & 0x7fff;
			if (rg >= N42_VFL_GROUPS || row >= N42_SLC_PAGES)
				return -EBADMSG;
			tm = &src->members[rg * N42_VFL_COPIES];
			ret = reader->ops->read_page(reader->priv,
						     tm->lane & 1, tm->lane >> 1,
						     tm->block, row, true,
						     data, oob, &status);
			if (ret || (status != 0x40 && status != 0x42))
				return ret ? ret : -EIO;
			for (i = 0; i < N42_BLOCKS; i++)
				d->vfl_tables[lane][i] = get_unaligned_le16(data + i * 2);
			for (i = N42_BLOCKS * 2; i < APPLE_PPN_PAGE_SIZE; i++)
				d->vfl_table_tail_nonff[lane] += (data[i] != 0xff);
		}
		d->vfl_tables_valid = true;
	}
	return 0;
}

static int collect_context_blocks(struct apple_ppn *reader, struct n42_audit_data *d,
				  u8 *data)
{
	u8 oob[APPLE_PPN_OOB_SIZE];
	u32 idx;

	for (idx = 0; idx < d->info.nr_context_blocks && idx < ARRAY_SIZE(d->ctx_blocks); idx++) {
		u32 b = d->info.context_blocks[idx];
		u16 lanes = d->info.block_lanes[b];
		u32 nlanes = hweight16(lanes);
		u32 pages = nlanes * N42_NORMAL_PAGES;
		struct n42_ctx_block_info *ci = &d->ctx_blocks[d->nr_ctx_blocks++];
		u16 blank_lanes = 0;
		u32 pos;
		bool saw_empty = false;

		ci->block = b;
		ci->role = d->info.roles[b];
		ci->lanes = lanes;
		if (!nlanes)
			continue;

		for (pos = 0; pos < pages; pos++) {
			u8 bus, cau, status = 0;
			u16 pg;
			u32 chunk;
			int ret;

			if (n42_translate_pos(lanes, pos, &bus, &cau, &pg))
				break;
			ret = reader->ops->read_page(reader->priv, bus, cau, b, pg,
						     false, data, oob, &status);
			if (ret)
				break;
			if (status == 0x49 && is_erased(oob, sizeof(oob))) {
				blank_lanes |= BIT(pos % nlanes);
				if (hweight16(blank_lanes) == nlanes)
					break;
				continue;
			}
			ci->pages++;
			d->total_ctx_pages++;
			for (chunk = 0; chunk < 4; chunk++) {
				const u8 *m = oob + chunk * APPLE_SFTL_META;
				const u8 *p = data + chunk * APPLE_SFTL_CHUNK;
				u64 seq;

				if (is_erased(m, APPLE_SFTL_META))
					continue;
				seq = meta_seq(m);
				if (!ci->first_seq || seq < ci->first_seq)
					ci->first_seq = seq;
				if (seq > ci->last_seq)
					ci->last_seq = seq;
				if (m[0] == 0x1f && m[1] == 4) {
					u32 w0 = get_unaligned_le32(p);
					u32 w1 = get_unaligned_le32(p + 4);

					ci->map++;
					if (w0 == U32_MAX && w1 == U32_MAX) {
						ci->empty_map++;
						if (!saw_empty) {
							u32 k;

							saw_empty = true;
							memcpy(ci->empty_head, p, 16);
							for (k = 8; k < APPLE_SFTL_CHUNK; k++) {
								ci->empty_tail_ff += (p[k] == 0xff);
								ci->empty_tail_00 += (!p[k]);
							}
						}
					} else if (w1 == 0xfffffff0U) {
						u32 off;

						ci->used_map++;
						for (off = 8; off < APPLE_SFTL_CHUNK; off += 8) {
							u32 v = get_unaligned_le32(p + off);

							if (v == U32_MAX)
								break;
							ci->tree_runs++;
							if (v >= N42_SUBBLOCKS * N42_STRIDE && !ci->sentinel)
								ci->sentinel = v;
						}
					}
				} else if (m[0] == 0x1f) {
					ci->opaque++;
				}
			}
			cond_resched();
		}
		/* Account for trailing blank sentinel pages in context.ppns */
		d->total_ctx_pages += nlanes;
	}
	return 0;
}

static int collect_audit(struct n42_audit_data *d)
{
	struct apple_ppn reader;
	struct apple_ppn_ops ro_ops;
	struct apple_ppn_access *access;
	struct apple_sftl *cold = NULL;
	struct apple_sftl_snapshot *snap = NULL;
	u8 *data = NULL, *ref_data = NULL;
	u8 oob[APPLE_PPN_OOB_SIZE];
	u32 sb_recs, user_recs, read_recs, user_start, read_start, total_opaque;
	u32 i, b;
	int ret;

	data = kmalloc(APPLE_PPN_PAGE_SIZE, GFP_KERNEL);
	ref_data = kmalloc(APPLE_PPN_PAGE_SIZE, GFP_KERNEL);
	if (!data || !ref_data) {
		ret = -ENOMEM;
		goto free_bufs;
	}

	device_lock(audit_parent);
	device_lock(audit_child);
	ret = build_ro_reader(&reader, &ro_ops, &access);
	if (ret)
		goto unlock;

	/* Verify raw MTD writes are blocked while SFTL owns the disk. */
	ret = apple_ppn_begin_raw_write(access);
	if (!ret) {
		apple_ppn_end_raw_write(access);
		ret = -EPERM;
		goto unlock;
	}
	if (ret != -EBUSY)
		goto unlock;
	ret = check_drain(access);
	if (ret)
		goto unlock;
	d->drain_ok = true;

	ret = apple_sftl_load(&reader, &cold);
	if (ret)
		goto unlock;
	ret = apple_sftl_inspect(cold, 8 * SZ_1M, &d->info, &snap);
	if (ret)
		goto unlock;

	d->checkpoint_sequence = snap->checkpoint_sequence;
	d->journal_sequence = snap->journal_sequence;
	d->sequence = snap->sequence;
	d->nr_runs = snap->nr_runs;
	d->nr_opaque = snap->nr_opaque;

	for (i = 0; i < snap->nr_opaque && i < ARRAY_SIZE(d->opaque_meta); i++)
		memcpy(d->opaque_meta[i], snap->opaque[i].meta, APPLE_SFTL_META);

	sb_recs = round_up(DIV_ROUND_UP(N42_SUBBLOCKS, APPLE_SFTL_CHUNK / 8), 4);
	user_recs = round_up(DIV_ROUND_UP(N42_SUBBLOCKS, APPLE_SFTL_CHUNK / 16), 4);
	read_recs = round_up(DIV_ROUND_UP(N42_SUBBLOCKS, APPLE_SFTL_CHUNK / 4), 4);
	user_start = 8 + sb_recs;
	read_start = user_start + user_recs;
	total_opaque = read_start + read_recs;

	if (snap->nr_opaque >= total_opaque) {
		const u8 *base0 = snap->opaque[0].data;

		d->base_names = get_unaligned_le32(base0);
		for (i = 0; i < d->base_names && i < ARRAY_SIZE(d->base_blocks); i++)
			d->base_blocks[i] = get_unaligned_le32(base0 + 4 + i * 4);
		d->base_tail_word = get_unaligned_le32(snap->opaque[3].data +
						       APPLE_SFTL_CHUNK - 4);
		for (i = 0; i < 4; i++) {
			u32 off = (i == 0) ? 4 + min_t(u32, d->base_names, 16) * 4 : 0;
			u32 lim = (i == 3) ? APPLE_SFTL_CHUNK - 4 : APPLE_SFTL_CHUNK;

			for (; off < lim; off += 4)
				if (get_unaligned_le32(snap->opaque[i].data + off))
					d->base_extra_nonzero++;
		}

		memcpy(d->stats_page, snap->opaque[4].data, APPLE_SFTL_CHUNK);
		d->stats_tail_word = get_unaligned_le32(snap->opaque[7].data +
							APPLE_SFTL_CHUNK - 4);
		for (i = 5; i < 8; i++) {
			u32 off, lim = (i == 7) ? APPLE_SFTL_CHUNK - 4 : APPLE_SFTL_CHUNK;

			for (off = 0; off < lim; off++)
				d->stats_r5_r7_nonzero += !!snap->opaque[i].data[off];
		}

		for (b = 0; b < N42_SUBBLOCKS; b++) {
			const u8 *e = snap->opaque[8 + b / 512].data + 8 * (b % 512);
			const u8 *u = snap->opaque[user_start + b / 256].data + 16 * (b % 256);
			const u8 *rc = snap->opaque[read_start + b / 1024].data + 4 * (b % 1024);

			d->sb[b].role = e[0];
			d->sb[b].flags = e[1];
			d->sb[b].saved = get_unaligned_le16(e + 2);
			d->sb[b].reserved = get_unaligned_le16(e + 4);
			d->sb[b].wear = get_unaligned_le16(e + 6);
			d->sb[b].lanes = d->info.block_lanes[b];
			d->sb[b].read_count = get_unaligned_le32(rc);
			d->sb[b].user[0] = get_unaligned_le32(u);
			d->sb[b].user[1] = get_unaligned_le32(u + 4);
			d->sb[b].user[2] = get_unaligned_le32(u + 8);
			d->sb[b].user[3] = get_unaligned_le32(u + 12);
		}
	}

	/* Count live post-replay mappings per superblock and locate special LBAs. */
	d->special[0].lba = 0;
	d->special[1].lba = 4095;
	for (i = 0; i < 16; i++)
		d->special[2 + i].lba = N42_DISK_PAGES + i;

	for (i = 0; i < snap->nr_runs; i++) {
		const struct apple_sftl_extent *run = &snap->runs[i];
		u32 s;

		if (run->provider == APPLE_SFTL_NO_ADDRESS)
			continue;
		if ((u64)run->provider + run->length <= (u64)N42_SUBBLOCKS * N42_STRIDE) {
			u32 pos, end, lim = run->provider + run->length;

			for (pos = run->provider; pos < lim; pos = end) {
				u32 blk = pos / N42_STRIDE;

				end = min((blk + 1) * N42_STRIDE, lim);
				d->sb[blk].mapped += end - pos;
			}
		}
		for (s = 0; s < ARRAY_SIZE(d->special); s++) {
			u32 lba = d->special[s].lba;

			if (lba >= run->logical && lba < run->logical + run->length) {
				d->special[s].mapped = true;
				d->special[s].provider = run->provider + (lba - run->logical);
			}
		}
	}

	/* Read metadata of each mapped special LBA. */
	for (i = 0; i < ARRAY_SIZE(d->special); i++) {
		u8 bus, cau, chunk, status = 0;
		u16 blk, pg;

		if (!d->special[i].mapped)
			continue;
		if (n42_translate_addr(d->info.block_lanes, d->special[i].provider,
				       &bus, &cau, &blk, &pg, &chunk))
			continue;
		d->special[i].block = blk;
		d->special[i].offset = d->special[i].provider % N42_STRIDE;
		if (!reader.ops->read_page(reader.priv, bus, cau, blk, pg, false,
					   data, oob, &status)) {
			d->special[i].status = status;
			memcpy(d->special[i].meta, oob + chunk * APPLE_SFTL_META,
			       APPLE_SFTL_META);
		}
	}

	d->plan_13g36_ret = plan_13g36_16gb(d, &d->plan_13g36,
					    &d->plan_clean_count, &d->plan_dirty_count);

	ret = collect_vfl_details(&reader, d, data, ref_data);
	if (ret)
		goto unlock;

	ret = collect_context_blocks(&reader, d, data);
	if (ret)
		goto unlock;

	/* Scan head (pos 0) and tail (last pos) of every listed superblock,
	 * plus normal+SLC page-0 survey for all non-role-3 or 0-saved blocks.
	 */
	for (b = 1; b < N42_SUBBLOCKS; b++) {
		struct n42_sb_audit *sb = &d->sb[b];
		u32 nlanes = hweight16(sb->lanes);
		u8 bus, cau, status = 0;
		u16 pg;

		if (!nlanes)
			continue;
		if (!n42_translate_pos(sb->lanes, 0, &bus, &cau, &pg)) {
			if (!reader.ops->read_page(reader.priv, bus, cau, b, pg, false,
						   data, oob, &status)) {
				sb->head_status = status;
				sb->head_blank = (status == 0x49 &&
						  is_erased(oob, sizeof(oob)));
				memcpy(sb->head_meta, oob, APPLE_SFTL_META);
			}
		}
		if (!sb->head_blank && (sb->head_meta[0] == 1 || sb->head_meta[0] == 2)) {
			u32 last_pos = nlanes * N42_NORMAL_PAGES - 1;

			if (!n42_translate_pos(sb->lanes, last_pos, &bus, &cau, &pg)) {
				status = 0;
				if (!reader.ops->read_page(reader.priv, bus, cau, b, pg,
							   false, data, oob, &status)) {
					sb->tail_status = status;
					sb->tail_blank = (status == 0x49 &&
							  is_erased(oob, sizeof(oob)));
					memcpy(sb->tail_meta, oob, APPLE_SFTL_META);
				}
			}
		}

		/* Physical normal+SLC page-0 survey on free/non-closed-data blocks. */
		if (sb->role != 3 || !sb->saved || !sb->mapped) {
			unsigned int lane = __ffs(sb->lanes);
			unsigned int view;

			sb->surveyed = true;
			sb->survey_lane = lane;
			for (view = 0; view < 2; view++) {
				int r;

				status = 0;
				r = reader.ops->read_page(reader.priv, lane & 1, lane >> 1,
							  b, 0, view != 0,
							  data, oob, &status);
				sb->survey_status[view] = status;
				if (!r && (status == 0x40 || status == 0x42 ||
					   status == 0x49)) {
					sb->survey_nonblank[view] =
						!is_erased(data, APPLE_PPN_PAGE_SIZE) ||
						!is_erased(oob, sizeof(oob));
					memcpy(sb->survey_meta[view], oob, 8);
				}
			}
		}

		/* Identify post-checkpoint journal blocks for inventory. */
		if (!sb->head_blank && (sb->head_meta[0] == 1 || sb->head_meta[0] == 2)) {
			bool closed = (!sb->tail_blank && sb->tail_meta[0] == 0x1c);
			u16 nb = closed ? get_unaligned_le16(sb->tail_meta + 12) : 0;
			u32 span = closed ? get_unaligned_le32(sb->tail_meta + 8) : 0;
			u64 base = closed ? meta_seq(sb->tail_meta) : meta_seq(sb->head_meta);
			bool in_journal = (sb->role == 4 || sb->role == 5 || !closed ||
					   (closed && base + span - 1 > d->checkpoint_sequence));

			if (in_journal && d->nr_journal < ARRAY_SIZE(d->journal)) {
				u32 est = closed ? (1 + nb / 4) : (nlanes * N42_NORMAL_PAGES);

				d->journal[d->nr_journal++] = (struct n42_journal_entry) {
					.block = b,
					.role = sb->role,
					.closed = closed,
					.lanes = sb->lanes,
					.head_seq = meta_seq(sb->head_meta),
					.tail_nb = nb,
					.tail_span = span,
					.est_pages = est,
				};
				d->total_journal_pages += est;
			}
		}
		cond_resched();
	}

	select_summary_picks(d);
	for (i = 0; i < d->nr_picks; i++)
		d->total_summary_pages += 2 + d->picks[i].nb / 4;

unlock:
	apple_sftl_snapshot_free(snap);
	apple_sftl_free(cold);
	device_unlock(audit_child);
	device_unlock(audit_parent);
free_bufs:
	kfree(ref_data);
	kfree(data);
	return ret;
}

static void seq_hex(struct seq_file *seq, const u8 *buf, size_t len)
{
	size_t i;

	for (i = 0; i < len; i++)
		seq_printf(seq, "%02x", buf[i]);
}

static int audit_show(struct seq_file *seq, void *ignored)
{
	const struct n42_audit_data *d = seq->private;
	u32 i, b, g, p, lane;

	seq_printf(seq,
		   "geometry buses=%u caus=%u lanes=%u blocks=%u pages=%u subblocks=%u vfl_pages=%u vfl_first=%u map_batch=%u\n",
		   d->info.buses, d->info.caus, d->info.lanes, d->info.blocks,
		   d->info.pages, d->info.subblocks, d->info.vfl_pages,
		   d->info.vfl_first, d->info.map_batch);
	seq_printf(seq, "disk_pages %u\nlpages %u\nstride %u\n",
		   d->info.disk_pages, d->info.lpages, d->info.stride);
	seq_printf(seq,
		   "checkpoint_start %llu\ncheckpoint_sequence %llu\njournal_sequence %llu\nsequence %llu\n",
		   d->info.checkpoint_start, d->checkpoint_sequence,
		   d->journal_sequence, d->sequence);
	seq_printf(seq,
		   "runs %u\nnr_opaque %u\nnr_equal %u\nnr_torn %u\nvfl_degraded %u\ncontext_degraded %u\nnative_context %u\n",
		   d->nr_runs, d->nr_opaque, d->info.nr_equal, d->info.nr_torn,
		   d->info.vfl_degraded, d->info.context_degraded,
		   d->info.native_context);
	seq_printf(seq,
		   "raw_write_excluded 1\nbound_claim_waited_for_raw_semaphore %u\nprogram_callback 0\nerase_callback 0\n",
		   d->drain_ok);

	/* VFL bootstrap */
	seq_printf(seq, "vfl_source group=%u page=%u age=0x%08x\n",
		   d->info.vfl_source.group, d->info.vfl_source.page,
		   d->info.vfl_source.age);
	for (i = 0; i < 8; i++)
		seq_printf(seq, "vfl_member %u block=%u lane=%u\n",
			   i, d->info.vfl_source.members[i].block,
			   d->info.vfl_source.members[i].lane);
	for (g = 0; g < N42_VFL_GROUPS; g++) {
		u32 non_erased = 0;
		int first_erased = -1;

		for (p = 0; p < N42_SLC_PAGES; p++) {
			const struct n42_vfl_slot_info *s = &d->vfl_slots[g][p];

			if (s->copies) {
				non_erased++;
				seq_printf(seq,
					   "vfl_slot group=%u page=%u copies=0x%x match=%u tag=0x%02x meta2=0x%02x age=0x%08x\n",
					   g, p, s->copies, s->match, s->tag,
					   s->meta2, s->age);
			} else if (first_erased < 0) {
				first_erased = p;
			}
		}
		seq_printf(seq, "vfl_group_summary group=%u non_erased=%u first_erased=%d\n",
			   g, non_erased, first_erased);
	}
	seq_printf(seq,
		   "vfl_header w0=0x%08x w1=0x%08x w2=0x%08x w3=0x%08x u16_10=%u u16_12=%u u16_14=%u tail_nonzero=%u\n",
		   d->vfl_header_words[0], d->vfl_header_words[1],
		   d->vfl_header_words[2], d->vfl_header_words[3],
		   d->vfl_u16_10, d->vfl_u16_12, d->vfl_u16_14,
		   d->vfl_header_tail_nonzero);
	for (lane = 0; lane < N42_LANES; lane++) {
		seq_printf(seq, "vfl_ref lane=%u u16=0x%04x u32=0x%08x raw=",
			   lane, get_unaligned_le16(d->vfl_refs_raw[lane]),
			   get_unaligned_le32(d->vfl_refs_raw[lane]));
		seq_hex(seq, d->vfl_refs_raw[lane], 32);
		seq_putc(seq, '\n');
	}
	if (d->vfl_tables_valid) {
		for (lane = 0; lane < N42_LANES; lane++) {
			u32 c0 = 0, cbff0 = 0, cbffd = 0, cbffe = 0, coth = 0;

			for (b = 0; b < N42_BLOCKS; b++) {
				u16 v = d->vfl_tables[lane][b];

				if (!v)
					c0++;
				else if (v == 0xbff0)
					cbff0++;
				else if (v == 0xbffd)
					cbffd++;
				else if (v == 0xbffe)
					cbffe++;
				else
					coth++;
			}
			seq_printf(seq,
				   "vfl_table_counts lane=%u zero=%u bff0=%u bffd=%u bffe=%u other=%u tail_nonff=%u\n",
				   lane, c0, cbff0, cbffd, cbffe, coth,
				   d->vfl_table_tail_nonff[lane]);
		}
		for (b = 0; b < N42_BLOCKS; b++) {
			if (d->vfl_tables[0][b] || d->vfl_tables[1][b] ||
			    d->vfl_tables[2][b] || d->vfl_tables[3][b])
				seq_printf(seq,
					   "vfl_table block=%u l0=0x%04x l1=0x%04x l2=0x%04x l3=0x%04x\n",
					   b, d->vfl_tables[0][b], d->vfl_tables[1][b],
					   d->vfl_tables[2][b], d->vfl_tables[3][b]);
		}
	}

	/* Context opaque metadata, base, and map blocks */
	for (i = 0; i < d->nr_opaque && i < ARRAY_SIZE(d->opaque_meta); i++) {
		seq_printf(seq, "opaque_meta %u ", i);
		seq_hex(seq, d->opaque_meta[i], APPLE_SFTL_META);
		seq_putc(seq, '\n');
	}
	seq_printf(seq, "context_base names=%u tail_word=%u extra_nonzero_u32=%u blocks=",
		   d->base_names, d->base_tail_word, d->base_extra_nonzero);
	for (i = 0; i < d->base_names && i < ARRAY_SIZE(d->base_blocks); i++)
		seq_printf(seq, "%s%u", i ? "," : "", d->base_blocks[i]);
	seq_putc(seq, '\n');

	for (i = 0; i < d->nr_ctx_blocks; i++) {
		const struct n42_ctx_block_info *ci = &d->ctx_blocks[i];

		seq_printf(seq,
			   "context_block %u role=%u lanes=0x%x pages=%u opaque=%u map=%u used_map=%u empty_map=%u tree_runs=%u sentinel=0x%x empty_tail_ff=%u empty_tail_00=%u seq=%llu..%llu empty_head=",
			   ci->block, ci->role, ci->lanes, ci->pages, ci->opaque,
			   ci->map, ci->used_map, ci->empty_map, ci->tree_runs,
			   ci->sentinel, ci->empty_tail_ff, ci->empty_tail_00,
			   ci->first_seq, ci->last_seq);
		seq_hex(seq, ci->empty_head, sizeof(ci->empty_head));
		seq_putc(seq, '\n');
	}

	/* Statistics TLV table (subtype 2, records 4..7) */
	{
		u32 count = get_unaligned_le32(d->stats_page);
		u32 pos = 4;

		seq_printf(seq, "stats_header count=%u tail_word=%u r5_r7_nonzero=%u\n",
			   count, d->stats_tail_word, d->stats_r5_r7_nonzero);
		for (i = 0; i < count && i < N42_MAX_STATS_TLVS &&
			    pos <= APPLE_SFTL_CHUNK - 8; i++) {
			u32 id = get_unaligned_le32(d->stats_page + pos);
			u32 words = get_unaligned_le32(d->stats_page + pos + 4);

			pos += 8;
			if (words > (APPLE_SFTL_CHUNK - pos) / 4) {
				seq_printf(seq, "stat_tlv %u id=%u words=%u TRUNCATED\n",
					   i, id, words);
				break;
			}
			if (words == 2) {
				u64 val = get_unaligned_le64(d->stats_page + pos);

				seq_printf(seq, "stat_tlv %u id=%u words=2 u64=%llu hex=0x%016llx\n",
					   i, id, val, val);
			} else {
				seq_printf(seq, "stat_tlv %u id=%u words=%u hex=",
					   i, id, words);
				seq_hex(seq, d->stats_page + pos, words * 4);
				seq_putc(seq, '\n');
			}
			pos += words * 4;
		}
		seq_printf(seq, "stats_end_offset %u\n", pos);
	}

	/* Role summary and 13G36 planner comparison */
	for (i = 0; i < 16; i++) {
		u32 cnt = 0, saved_sum = 0, mapped_sum = 0;
		u32 min_w = U32_MAX, max_w = 0;

		for (b = 0; b < N42_SUBBLOCKS; b++) {
			if (d->sb[b].role != i)
				continue;
			cnt++;
			saved_sum += d->sb[b].saved;
			mapped_sum += d->sb[b].mapped;
			min_w = min_t(u32, min_w, d->sb[b].wear);
			max_w = max_t(u32, max_w, d->sb[b].wear);
		}
		if (cnt)
			seq_printf(seq,
				   "role_summary role=%u count=%u saved_sum=%u mapped_sum=%u wear=%u..%u\n",
				   i, cnt, saved_sum, mapped_sum, min_w, max_w);
	}
	seq_printf(seq,
		   "plan_13g36 ret=%d landing=%u role=%u wear=%u clean_count=%u dirty_count=%u nr_erase=%u\n",
		   d->plan_13g36_ret, d->plan_13g36.landing,
		   d->plan_13g36.landing < N42_SUBBLOCKS ? d->sb[d->plan_13g36.landing].role : 0,
		   d->plan_13g36.landing < N42_SUBBLOCKS ? d->sb[d->plan_13g36.landing].wear : 0,
		   d->plan_clean_count, d->plan_dirty_count, d->plan_13g36.nr_erase);
	for (i = 0; i < d->plan_13g36.nr_erase; i++) {
		u32 eb = d->plan_13g36.erase[i];

		seq_printf(seq, "plan_13g36_erase %u block=%u role=%u wear=%u\n",
			   i, eb, eb < N42_SUBBLOCKS ? d->sb[eb].role : 0,
			   eb < N42_SUBBLOCKS ? d->sb[eb].wear : 0);
	}

	/* Special LBAs (LwVM primary/backup + hidden LBAs 3906250..3906265) */
	for (i = 0; i < ARRAY_SIZE(d->special); i++) {
		const struct n42_special_lba *sp = &d->special[i];

		if (!sp->mapped) {
			seq_printf(seq, "special_lba %u unmapped\n", sp->lba);
		} else {
			seq_printf(seq,
				   "special_lba %u provider=0x%x block=%u off=%u status=0x%02x meta=",
				   sp->lba, sp->provider, sp->block, sp->offset, sp->status);
			seq_hex(seq, sp->meta, APPLE_SFTL_META);
			seq_putc(seq, '\n');
		}
	}

	/* Summary of physical normal+SLC survey by role */
	for (i = 0; i < 16; i++) {
		u32 n_total = 0, n_40 = 0, n_49 = 0, n_nb = 0;
		u32 s_40 = 0, s_49 = 0, s_61 = 0, s_nb = 0;

		for (b = 1; b < N42_SUBBLOCKS; b++) {
			const struct n42_sb_audit *sb = &d->sb[b];

			if (!sb->surveyed || sb->role != i)
				continue;
			n_total++;
			n_40 += (sb->survey_status[0] == 0x40);
			n_49 += (sb->survey_status[0] == 0x49);
			n_nb += sb->survey_nonblank[0];
			s_40 += (sb->survey_status[1] == 0x40);
			s_49 += (sb->survey_status[1] == 0x49);
			s_61 += (sb->survey_status[1] == 0x61);
			s_nb += sb->survey_nonblank[1];
		}
		if (n_total)
			seq_printf(seq,
				   "survey_role role=%u sampled=%u norm_40=%u norm_49=%u norm_nonblank=%u slc_40=%u slc_49=%u slc_61=%u slc_nonblank=%u\n",
				   i, n_total, n_40, n_49, n_nb, s_40, s_49, s_61, s_nb);
	}

	/* Journal & curated summary inventory */
	for (i = 0; i < d->nr_journal; i++) {
		const struct n42_journal_entry *je = &d->journal[i];

		seq_printf(seq,
			   "journal_block %u role=%u closed=%u lanes=0x%x head_seq=%llu tail_nb=%u tail_span=%u est_pages=%u\n",
			   je->block, je->role, je->closed, je->lanes, je->head_seq,
			   je->tail_nb, je->tail_span, je->est_pages);
	}
	for (i = 0; i < d->nr_picks; i++) {
		const struct n42_summary_pick *pk = &d->picks[i];

		seq_printf(seq,
			   "summary_pick %u reason=%s lanes=0x%x nb=%u flags=0x%02x span=%u cap=%u\n",
			   pk->block, pk->reason, pk->lanes, pk->nb, pk->flags,
			   pk->span, pk->capacity);
	}
	seq_printf(seq,
		   "totals vfl_pages=%u context_pages=%u summary_pages=%u journal_est_pages=%u\n",
		   d->total_vfl_pages, d->total_ctx_pages,
		   d->total_summary_pages, d->total_journal_pages);

	/* Full 1046-superblock table */
	for (b = 0; b < N42_SUBBLOCKS; b++) {
		const struct n42_sb_audit *sb = &d->sb[b];

		seq_printf(seq,
			   "usage %u role=%u flags=0x%02x saved=%u res=%u wear=%u mapped=%u reads=%u lanes=0x%x user=%u,%u,%u,%u hst=0x%02x hmeta=",
			   b, sb->role, sb->flags, sb->saved, sb->reserved, sb->wear,
			   sb->mapped, sb->read_count, sb->lanes,
			   sb->user[0], sb->user[1], sb->user[2], sb->user[3],
			   sb->head_status);
		if (sb->head_blank || !sb->lanes)
			seq_putc(seq, '-');
		else
			seq_hex(seq, sb->head_meta, APPLE_SFTL_META);
		seq_printf(seq, " tst=0x%02x tmeta=", sb->tail_status);
		if (sb->tail_blank || !sb->tail_status)
			seq_putc(seq, '-');
		else
			seq_hex(seq, sb->tail_meta, APPLE_SFTL_META);
		seq_putc(seq, '\n');
	}

	/* Per-block survey details for non-role-3 / zero-saved blocks */
	for (b = 1; b < N42_SUBBLOCKS; b++) {
		const struct n42_sb_audit *sb = &d->sb[b];

		if (!sb->surveyed)
			continue;
		seq_printf(seq, "survey %u role=%u lane=%u norm=0x%02x:%u:",
			   b, sb->role, sb->survey_lane,
			   sb->survey_status[0], sb->survey_nonblank[0]);
		if (sb->survey_nonblank[0])
			seq_hex(seq, sb->survey_meta[0], 8);
		else
			seq_putc(seq, '-');
		seq_printf(seq, " slc=0x%02x:%u:",
			   sb->survey_status[1], sb->survey_nonblank[1]);
		if (sb->survey_nonblank[1])
			seq_hex(seq, sb->survey_meta[1], 8);
		else
			seq_putc(seq, '-');
		seq_putc(seq, '\n');
	}
	return 0;
}

static int get_cached_audit(struct n42_audit_data **out)
{
	struct n42_audit_data *d;
	int ret = 0;

	mutex_lock(&audit_cache_lock);
	if (!audit_cache) {
		d = kvzalloc(sizeof(*d), GFP_KERNEL);
		if (!d) {
			ret = -ENOMEM;
		} else {
			ret = collect_audit(d);
			if (ret)
				kvfree(d);
			else
				audit_cache = d;
		}
	}
	*out = audit_cache;
	mutex_unlock(&audit_cache_lock);
	return ret;
}

static int audit_open(struct inode *inode, struct file *file)
{
	struct n42_audit_data *d;
	int ret;

	if (!capable(CAP_SYS_RAWIO))
		return -EPERM;
	if (file->f_mode & FMODE_WRITE)
		return -EROFS;
	ret = get_cached_audit(&d);
	if (ret)
		return ret;
	return single_open(file, audit_show, d);
}

static const struct file_operations audit_fops = {
	.owner = THIS_MODULE,
	.open = audit_open,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = single_release,
};

/* --- Streaming binary PPNS endpoints (vfl, context, summaries, journal) --- */

static int push_req(struct n42_ppns_stream *s, u32 *cap, u8 bus, u8 cau,
		    u16 block, u16 page, u8 slc)
{
	u32 i;

	if (!block || block >= N42_BLOCKS)
		return 0;
	for (i = 0; i < s->count; i++) {
		if (s->reqs[i].bus == bus && s->reqs[i].cau == cau &&
		    s->reqs[i].block == block && s->reqs[i].page == page &&
		    s->reqs[i].slc == slc)
			return 0;
	}
	if (s->count >= N42_MAX_PPNS_REQS)
		return -E2BIG;
	if (s->count == *cap) {
		u32 ncap = max_t(u32, 256, *cap * 2);
		struct n42_page_req *nreqs;

		ncap = min_t(u32, ncap, N42_MAX_PPNS_REQS);
		nreqs = kvzalloc(ncap * sizeof(*nreqs), GFP_KERNEL);
		if (!nreqs)
			return -ENOMEM;
		if (s->reqs) {
			memcpy(nreqs, s->reqs, s->count * sizeof(*nreqs));
			kvfree(s->reqs);
		}
		s->reqs = nreqs;
		*cap = ncap;
	}
	s->reqs[s->count++] = (struct n42_page_req) {
		.block = block,
		.page = page,
		.bus = bus,
		.cau = cau,
		.slc = slc,
	};
	return 0;
}

static int build_vfl_reqs(struct apple_ppn *reader, const struct apple_sftl_vfl_source *src,
			  struct n42_ppns_stream *s, u32 *cap, u8 *data)
{
	u8 oob[APPLE_PPN_OOB_SIZE];
	unsigned int g, c, p;
	int ret;

	for (g = 0; g < N42_VFL_GROUPS; g++) {
		for (c = 0; c < N42_VFL_COPIES; c++) {
			const struct apple_sftl_vfl_member *m =
				&src->members[g * N42_VFL_COPIES + c];
			bool saw_erased = false;

			for (p = 0; p < N42_SLC_PAGES; p++) {
				u8 status = 0;

				ret = reader->ops->read_page(reader->priv,
							     m->lane & 1, m->lane >> 1,
							     m->block, p, true,
							     data, oob, &status);
				if (ret)
					return ret;
				if (status == 0x49 && is_erased(oob, sizeof(oob))) {
					if (!saw_erased) {
						saw_erased = true;
						ret = push_req(s, cap, m->lane & 1,
							       m->lane >> 1, m->block,
							       p, 1);
						if (ret)
							return ret;
					}
					continue;
				}
				saw_erased = false;
				ret = push_req(s, cap, m->lane & 1, m->lane >> 1,
					       m->block, p, 1);
				if (ret)
					return ret;
			}
			cond_resched();
		}
	}
	return 0;
}

static int build_context_reqs(struct apple_ppn *reader, const struct apple_sftl_inspect *info,
			      struct n42_ppns_stream *s, u32 *cap, u8 *data)
{
	u8 oob[APPLE_PPN_OOB_SIZE];
	u32 idx;

	for (idx = 0; idx < info->nr_context_blocks; idx++) {
		u32 b = info->context_blocks[idx];
		u16 lanes = info->block_lanes[b];
		u32 nlanes = hweight16(lanes);
		u32 pages = nlanes * N42_NORMAL_PAGES;
		u16 blank_lanes = 0;
		u32 pos;

		if (!nlanes)
			continue;
		for (pos = 0; pos < pages; pos++) {
			u8 bus, cau, status = 0;
			u16 pg;
			int ret;

			if (n42_translate_pos(lanes, pos, &bus, &cau, &pg))
				break;
			ret = reader->ops->read_page(reader->priv, bus, cau, b, pg,
						     false, data, oob, &status);
			if (ret)
				return ret;
			ret = push_req(s, cap, bus, cau, b, pg, 0);
			if (ret)
				return ret;
			if (status == 0x49 && is_erased(oob, sizeof(oob))) {
				blank_lanes |= BIT(pos % nlanes);
				if (hweight16(blank_lanes) == nlanes)
					break;
			}
			cond_resched();
		}
	}
	return 0;
}

static int build_summary_reqs(struct apple_ppn *reader, const struct n42_audit_data *d,
			      struct n42_ppns_stream *s, u32 *cap)
{
	u32 i;

	for (i = 0; i < d->nr_picks; i++) {
		const struct n42_summary_pick *pk = &d->picks[i];
		u32 nlanes = hweight16(pk->lanes);
		u32 total_pages = nlanes * N42_NORMAL_PAGES;
		u32 btoc_pages = pk->nb / 4;
		u32 pos, start;
		u8 bus, cau;
		u16 pg;
		int ret;

		if (!nlanes || !btoc_pages || btoc_pages >= total_pages)
			continue;
		/* Head page (pos 0) */
		if (!n42_translate_pos(pk->lanes, 0, &bus, &cau, &pg)) {
			ret = push_req(s, cap, bus, cau, pk->block, pg, 0);
			if (ret)
				return ret;
		}
		/* Last data page before BTOC + all BTOC summary pages */
		start = total_pages - btoc_pages - 1;
		for (pos = start; pos < total_pages; pos++) {
			if (!n42_translate_pos(pk->lanes, pos, &bus, &cau, &pg)) {
				ret = push_req(s, cap, bus, cau, pk->block, pg, 0);
				if (ret)
					return ret;
			}
		}
	}
	return 0;
}

static int build_journal_reqs(struct apple_ppn *reader, const struct n42_audit_data *d,
			      struct n42_ppns_stream *s, u32 *cap, u8 *data)
{
	u8 oob[APPLE_PPN_OOB_SIZE];
	u32 i;
	int ret;

	/* First include the physical pages backing LwVM (0, 4095) and hidden LBAs. */
	for (i = 0; i < ARRAY_SIZE(d->special); i++) {
		u8 bus, cau, chunk;
		u16 blk, pg;

		if (!d->special[i].mapped)
			continue;
		if (!n42_translate_addr(d->info.block_lanes, d->special[i].provider,
					&bus, &cau, &blk, &pg, &chunk)) {
			ret = push_req(s, cap, bus, cau, blk, pg, 0);
			if (ret)
				return ret;
		}
	}

	for (i = 0; i < d->nr_journal; i++) {
		const struct n42_journal_entry *je = &d->journal[i];
		u32 nlanes = hweight16(je->lanes);
		u32 total_pages = nlanes * N42_NORMAL_PAGES;
		u8 bus, cau, status = 0;
		u16 pg;

		if (!nlanes)
			continue;

		if (je->closed && je->tail_nb >= 4 && je->tail_nb <= 32 &&
		    je->tail_nb % 4 == 0) {
			u32 btoc_pages = je->tail_nb / 4;
			u32 p, vba_pos = 0;

			/* Head page (pos 0) */
			if (!n42_translate_pos(je->lanes, 0, &bus, &cau, &pg)) {
				ret = push_req(s, cap, bus, cau, je->block, pg, 0);
				if (ret)
					return ret;
			}
			/* BTOC pages + scan for DELETE token pages (0xffff0001) */
			for (p = 0; p < btoc_pages; p++) {
				u32 pos = total_pages - btoc_pages + p;
				u32 off;

				if (n42_translate_pos(je->lanes, pos, &bus, &cau, &pg))
					break;
				ret = push_req(s, cap, bus, cau, je->block, pg, 0);
				if (ret)
					return ret;
				status = 0;
				if (reader->ops->read_page(reader->priv, bus, cau,
							   je->block, pg, false,
							   data, oob, &status) ||
				    (status != 0x40 && status != 0x42))
					continue;
				for (off = 0; off < APPLE_PPN_PAGE_SIZE; off += 16) {
					u32 lba = get_unaligned_le32(data + off + 8);
					u32 cnt = get_unaligned_le32(data + off + 12);
					u32 k;

					if (!cnt)
						break;
					if (lba == N42_SFTL_TRIM) {
						for (k = 0; k < cnt; k++) {
							u8 tbus, tcau;
							u16 tpg;

							if (!n42_translate_pos(je->lanes,
									       (vba_pos + k) / 4,
									       &tbus, &tcau, &tpg)) {
								ret = push_req(s, cap, tbus, tcau,
									       je->block, tpg, 0);
								if (ret)
									return ret;
							}
						}
					}
					vba_pos += cnt;
				}
			}
		} else {
			/* Open / type-4 / type-5 block: walk programmed pages until all lanes hit blank. */
			u16 blank_lanes = 0;
			u32 pos;

			for (pos = 0; pos < total_pages; pos++) {
				if (n42_translate_pos(je->lanes, pos, &bus, &cau, &pg))
					break;
				status = 0;
				ret = reader->ops->read_page(reader->priv, bus, cau,
							     je->block, pg, false,
							     data, oob, &status);
				if (ret)
					break;
				ret = push_req(s, cap, bus, cau, je->block, pg, 0);
				if (ret)
					return ret;
				if (status == 0x49 && is_erased(oob, sizeof(oob))) {
					blank_lanes |= BIT(pos % nlanes);
					if (hweight16(blank_lanes) == nlanes)
						break;
				}
				cond_resched();
			}
			/* Also include the last page of the block as non-closed proof. */
			if (!n42_translate_pos(je->lanes, total_pages - 1, &bus, &cau, &pg)) {
				ret = push_req(s, cap, bus, cau, je->block, pg, 0);
				if (ret)
					return ret;
			}
		}
	}

	/* Apply optional skip / limit windowing for multi-flight serial pulls. */
	{
		u32 skip = READ_ONCE(journal_skip);
		u32 lim = READ_ONCE(journal_limit);

		if (skip >= s->count) {
			s->count = 0;
		} else {
			if (skip) {
				memmove(s->reqs, s->reqs + skip,
					(s->count - skip) * sizeof(*s->reqs));
				s->count -= skip;
			}
			if (lim && lim < s->count)
				s->count = lim;
		}
	}
	return 0;
}

static int ppns_stream_open(struct inode *inode, struct file *file)
{
	enum n42_stream_kind kind = (uintptr_t)inode->i_private;
	struct n42_ppns_stream *s;
	struct n42_audit_data *d;
	struct apple_ppn reader;
	struct apple_ppn_ops ro_ops;
	u8 *data = NULL;
	u32 cap = 0;
	int ret;

	if (!capable(CAP_SYS_RAWIO))
		return -EPERM;
	if (file->f_mode & FMODE_WRITE)
		return -EROFS;

	ret = get_cached_audit(&d);
	if (ret)
		return ret;

	s = kvzalloc(sizeof(*s), GFP_KERNEL);
	data = kmalloc(APPLE_PPN_PAGE_SIZE, GFP_KERNEL);
	if (!s || !data) {
		ret = -ENOMEM;
		goto fail;
	}
	mutex_init(&s->lock);

	device_lock(audit_parent);
	device_lock(audit_child);
	ret = build_ro_reader(&reader, &ro_ops, NULL);
	if (!ret) {
		switch (kind) {
		case N42_STREAM_VFL:
			ret = build_vfl_reqs(&reader, &d->info.vfl_source, s, &cap, data);
			break;
		case N42_STREAM_CONTEXT:
			ret = build_context_reqs(&reader, &d->info, s, &cap, data);
			break;
		case N42_STREAM_SUMMARIES:
			ret = build_summary_reqs(&reader, d, s, &cap);
			break;
		case N42_STREAM_JOURNAL:
			ret = build_journal_reqs(&reader, d, s, &cap, data);
			break;
		default:
			ret = -EINVAL;
			break;
		}
	}
	device_unlock(audit_child);
	device_unlock(audit_parent);

	kfree(data);
	if (ret) {
		kvfree(s->reqs);
		kvfree(s);
		return ret;
	}
	file->private_data = s;
	return stream_open(inode, file);

fail:
	kfree(data);
	kvfree(s);
	return ret;
}

static int ppns_stream_next(struct n42_ppns_stream *s)
{
	const struct n42_page_req *req = &s->reqs[s->next];
	struct ppns_record *r = &s->record;
	struct apple_ppn reader;
	struct apple_ppn_ops ro_ops;
	int ret, i;

	device_lock(audit_parent);
	device_lock(audit_child);
	ret = build_ro_reader(&reader, &ro_ops, NULL);
	if (!ret) {
		r->status = 0;
		ret = reader.ops->read_page(reader.priv, req->bus, req->cau,
					    req->block, req->page, req->slc != 0,
					    s->data, s->oob, &r->status);
	}
	device_unlock(audit_child);
	device_unlock(audit_parent);

	memcpy(r->magic, "PPNS", 4);
	r->version = 1;
	r->bus = req->bus;
	r->cau = req->cau;
	r->row = cpu_to_le32((req->slc ? BIT(23) : 0) | ((u32)req->cau << 19) |
			     ((u32)req->block << 8) | req->page);

	if ((!ret && r->status == 0x45) ||
	    (ret == -EIO && req->slc && r->status == 0x61)) {
		r->length = cpu_to_le32(0);
		s->record_bytes = offsetof(struct ppns_record, raw);
		return 0;
	}
	if (ret)
		return ret;
	if (r->status != 0x40 && r->status != 0x42 && r->status != 0x49)
		return -EIO;

	r->length = cpu_to_le32(sizeof(r->raw));
	for (i = 0; i < 4; i++) {
		u8 *dst = r->raw + 4112 * i;
		const u8 *src = s->data + 4096 * i;

		memcpy(dst, src, 1024);
		memcpy(dst + 1024, s->oob + 16 * i, 16);
		memcpy(dst + 1040, src + 1024, 3072);
	}
	s->record_bytes = sizeof(s->record);
	return 0;
}

static ssize_t ppns_stream_read(struct file *file, char __user *out,
				size_t count, loff_t *pos)
{
	struct n42_ppns_stream *s = file->private_data;
	ssize_t ret;

	if (!count)
		return 0;
	if (mutex_lock_interruptible(&s->lock))
		return -ERESTARTSYS;
	ret = s->error;
	if (ret)
		goto out;
	if (s->offset == s->record_bytes) {
		if (s->next >= s->count)
			goto out;
		ret = ppns_stream_next(s);
		if (ret) {
			s->error = ret;
			goto out;
		}
		s->next++;
		s->offset = 0;
	}
	ret = simple_read_from_buffer(out, count, &s->offset,
				      &s->record, s->record_bytes);
out:
	mutex_unlock(&s->lock);
	return ret;
}

static int ppns_stream_release(struct inode *inode, struct file *file)
{
	struct n42_ppns_stream *s = file->private_data;

	if (s) {
		kvfree(s->reqs);
		kvfree(s);
	}
	return 0;
}

static const struct file_operations ppns_stream_fops = {
	.owner = THIS_MODULE,
	.open = ppns_stream_open,
	.read = ppns_stream_read,
	.release = ppns_stream_release,
};

#if IS_ENABLED(CONFIG_MTD_APPLE_SFTL_N42_WRITE_TEST)
#define N42_WT_REPORT_SIZE	8192U
#define N42_WT_LWVM_MAP_OFFSET	0x800U
#define N42_WT_LWVM_OWNER_FREE	0xfU

/*
 * Hard LBA fence parameters: DEFAULT EMPTY (0..0 = refuse every write with
 * -EPERM). Set via module params or /sys/kernel/debug/n42_sftl/write_fence_*
 * inside chunk 950 [3891200, 3895296) before echoing "run" to write_test.
 */
static u32 write_fence_start;
module_param(write_fence_start, uint, 0444);
MODULE_PARM_DESC(write_fence_start,
		 "Inclusive start LBA for Step-1 write_test (default 0 = disabled)");

static u32 write_fence_end;
module_param(write_fence_end, uint, 0444);
MODULE_PARM_DESC(write_fence_end,
		 "Exclusive end LBA for Step-1 write_test (default 0 = disabled)");

static u32 write_count = N42_WRITE_TEST_DEFAULT_COUNT;
module_param(write_count, uint, 0444);
MODULE_PARM_DESC(write_count,
		 "Number of 4 KiB pages for Step-1 write_test/verify_test (default 16)");

static u32 write_seed = N42_WRITE_TEST_DEFAULT_SEED;
module_param(write_seed, uint, 0444);
MODULE_PARM_DESC(write_seed,
		 "Deterministic 32-bit pattern seed for Step-1 write_test/verify_test");

static u32 verify_lba_start = N42_WRITE_TEST_LBA_START;
module_param(verify_lba_start, uint, 0444);
MODULE_PARM_DESC(verify_lba_start,
		 "Start LBA for read-only verify_test (default 3891200 = LwVM chunk 950)");

static DEFINE_MUTEX(n42_wt_lock);
static char *n42_wt_report;
static size_t n42_wt_report_len;

struct n42_wt_ctx {
	u32 fence_start;
	u32 fence_end;
	u32 count;
	u32 seed;
	char *report;
	size_t report_cap;
	size_t report_len;
	int err;
};

static void n42_wt_log(struct n42_wt_ctx *c, const char *fmt, ...)
{
	va_list ap;

	if (!c->report || c->report_len >= c->report_cap)
		return;
	va_start(ap, fmt);
	c->report_len += vscnprintf(c->report + c->report_len,
				    c->report_cap - c->report_len, fmt, ap);
	va_end(ap);
}

static int n42_wt_check_lwvm_chunk_free(struct apple_sftl *ftl, u64 media_bytes,
					u32 chunk, struct n42_wt_ctx *c)
{
	struct apple_sftl_lwvm *lwvm;
	u8 *hdr;
	u16 entry;
	u32 i, k;
	int ret;

	lwvm = kvzalloc(sizeof(*lwvm), GFP_KERNEL);
	hdr = kmalloc(APPLE_SFTL_LWVM_HEADER_BYTES, GFP_KERNEL);
	if (!lwvm || !hdr) {
		ret = -ENOMEM;
		goto out;
	}
	ret = apple_sftl_read(ftl, 0, hdr);
	if (ret) {
		n42_wt_log(c, "lwvm: read LBA 0 failed (%d)\n", ret);
		goto out;
	}
	ret = apple_sftl_lwvm_decode(hdr, media_bytes, lwvm);
	if (ret) {
		n42_wt_log(c, "lwvm: decode failed (%d)\n", ret);
		goto out;
	}
	if (lwvm->chunk_shift != N42_WRITE_TEST_CHUNK_SHIFT ||
	    chunk >= lwvm->chunks || chunk >= APPLE_SFTL_LWVM_CHUNKS) {
		n42_wt_log(c, "lwvm: unexpected chunk_shift=%u chunks=%u target=%u\n",
			   lwvm->chunk_shift, lwvm->chunks, chunk);
		ret = -EPERM;
		goto out;
	}
	entry = get_unaligned_le16(hdr + N42_WT_LWVM_MAP_OFFSET + 2U * chunk);
	if ((entry >> 12) != N42_WT_LWVM_OWNER_FREE) {
		n42_wt_log(c, "lwvm: chunk %u NOT FREE (map_entry=0x%04x owner=%u)\n",
			   chunk, entry, entry >> 12);
		ret = -EPERM;
		goto out;
	}
	for (i = 0; i < lwvm->nr_parts; i++) {
		const struct apple_sftl_lwvm_part *p = &lwvm->parts[i];

		for (k = 0; k < p->nr_chunks && k < APPLE_SFTL_LWVM_CHUNKS; k++) {
			if (p->chunk[k] == chunk) {
				n42_wt_log(c, "lwvm: chunk %u claimed by part %u \"%s\"\n",
					   chunk, i, p->name);
				ret = -EPERM;
				goto out;
			}
		}
	}
	n42_wt_log(c, "lwvm: verified chunk %u FREE (map_entry=0x%04x, media=%llu, parts=%u, shift=%u)\n",
		   chunk, entry, lwvm->media_bytes, lwvm->nr_parts, lwvm->chunk_shift);
	ret = 0;
out:
	kfree(hdr);
	kvfree(lwvm);
	return ret;
}

static int n42_wt_run_op(struct apple_sftl *ftl, void *priv)
{
	struct n42_wt_ctx *c = priv;
	struct apple_sftl_info before, after;
	struct apple_sftl_inspect *insp_before = NULL, *insp_after = NULL;
	u8 *batch = NULL, *rbuf = NULL;
	u32 i, matched = 0;
	int ret, f0, fb, fa;

	insp_before = kvzalloc(sizeof(*insp_before), GFP_KERNEL);
	insp_after = kvzalloc(sizeof(*insp_after), GFP_KERNEL);
	batch = kmalloc(APPLE_PPN_PAGE_SIZE, GFP_KERNEL);
	rbuf = kmalloc(N42_WRITE_TEST_PAGE_BYTES, GFP_KERNEL);
	if (!insp_before || !insp_after || !batch || !rbuf) {
		ret = -ENOMEM;
		goto out;
	}

	apple_sftl_get_info(ftl, &before);
	ret = apple_sftl_inspect(ftl, 0, insp_before, NULL);
	if (ret) {
		n42_wt_log(c, "pre-check: apple_sftl_inspect failed (%d)\n", ret);
		goto out;
	}
	n42_wt_log(c, "before: ckpt=%llu seq=%llu jseq=%llu runs=%u vfl_deg=%d ctx_deg=%d torn=%u eq=%u\n",
		   before.checkpoint_sequence, before.sequence, before.journal_sequence,
		   before.nr_runs, insp_before->vfl_degraded, insp_before->context_degraded,
		   insp_before->nr_torn, insp_before->nr_equal);
	if (before.read_only || insp_before->vfl_degraded || insp_before->context_degraded ||
	    before.sequence != before.journal_sequence) {
		n42_wt_log(c, "pre-check: REFUSED (ro=%d vfl_deg=%d ctx_deg=%d seq_match=%d)\n",
			   before.read_only, insp_before->vfl_degraded,
			   insp_before->context_degraded,
			   before.sequence == before.journal_sequence);
		ret = -EROFS;
		goto out;
	}

	ret = n42_wt_check_lwvm_chunk_free(ftl, (u64)before.disk_pages * N42_WRITE_TEST_PAGE_BYTES,
					   N42_WRITE_TEST_CHUNK, c);
	if (ret)
		goto out;

	/* Arm the hard LBA fence strictly to the requested subrange inside chunk 950. */
	apple_sftl_set_write_fence(ftl, c->fence_start, c->fence_end);

	/* Live fence self-check before touching flash: outside LBAs MUST return -EPERM. */
	memset(batch, 0, N42_WRITE_TEST_PAGE_BYTES);
	f0 = apple_sftl_write(ftl, 0, batch, 1);
	fb = apple_sftl_write(ftl, c->fence_start - 1U, batch, 1);
	fa = apple_sftl_write(ftl, c->fence_end, batch, 1);
	n42_wt_log(c, "fence_self_check: lba0=%d before=%d after=%d (expect all -1/-EPERM)\n",
		   f0, fb, fa);
	if (f0 != -EPERM || fb != -EPERM || fa != -EPERM) {
		ret = -EIO;
		goto disarm;
	}

	for (i = 0; i < c->count; ) {
		unsigned int n = min_t(unsigned int, 4U, c->count - i);
		unsigned int j;

		for (j = 0; j < n; j++)
			n42_write_pattern_fill(batch + j * N42_WRITE_TEST_PAGE_BYTES,
					       c->fence_start + i + j, c->seed, i + j);
		ret = apple_sftl_write(ftl, c->fence_start + i, batch, n);
		if (ret) {
			n42_wt_log(c, "write failed at lba=%u count=%u: %d\n",
				   c->fence_start + i, n, ret);
			goto disarm;
		}
		i += n;
	}

	ret = apple_sftl_flush(ftl);
	if (ret) {
		n42_wt_log(c, "flush failed: %d\n", ret);
		goto disarm;
	}

disarm:
	/* Immediately return to empty fence (no further writes possible). */
	apple_sftl_set_write_fence(ftl, 0, 0);
	if (ret)
		goto out;

	for (i = 0; i < c->count; i++) {
		u32 lba = c->fence_start + i;
		u32 got_crc = 0, want_crc = 0;

		ret = apple_sftl_read(ftl, lba, rbuf);
		if (ret) {
			n42_wt_log(c, "readback failed at lba=%u: %d\n", lba, ret);
			goto out;
		}
		if (!n42_write_pattern_check(rbuf, lba, c->seed, i, &got_crc, &want_crc)) {
			n42_wt_log(c, "readback MISMATCH at lba=%u idx=%u got_crc=%#010x calc_crc=%#010x\n",
				   lba, i, got_crc, want_crc);
			ret = -EIO;
			goto out;
		}
		matched++;
		if (i < 4 || i == c->count - 1)
			n42_wt_log(c, "  page[%u] lba=%u crc=%#010x OK\n", i, lba, got_crc);
	}

	apple_sftl_get_info(ftl, &after);
	ret = apple_sftl_inspect(ftl, 0, insp_after, NULL);
	if (ret) {
		n42_wt_log(c, "post-check: apple_sftl_inspect failed (%d)\n", ret);
		goto out;
	}
	n42_wt_log(c, "after: ckpt=%llu seq=%llu jseq=%llu runs=%u append_block=%u append_pos=%u torn=%u eq=%u\n",
		   after.checkpoint_sequence, after.sequence, after.journal_sequence,
		   after.nr_runs, insp_after->append_block, insp_after->append_position,
		   insp_after->nr_torn, insp_after->nr_equal);
	n42_wt_log(c, "RESULT: PASS (%u/%u pages written, flushed, read back verified; fence disarmed)\n",
		   matched, c->count);
	ret = 0;
out:
	kfree(rbuf);
	kfree(batch);
	kvfree(insp_after);
	kvfree(insp_before);
	return ret;
}

static ssize_t write_test_read(struct file *file, char __user *out,
			       size_t count, loff_t *pos)
{
	char *buf;
	size_t len;
	ssize_t ret;

	if (!capable(CAP_SYS_ADMIN))
		return -EPERM;
	buf = kvmalloc(N42_WT_REPORT_SIZE, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;

	mutex_lock(&n42_wt_lock);
	len = scnprintf(buf, N42_WT_REPORT_SIZE,
			"target_chunk=%u allowed_lba=[%u,%u) armed_fence=[%u,%u) count=%u seed=%#010x\n",
			N42_WRITE_TEST_CHUNK, N42_WRITE_TEST_LBA_START, N42_WRITE_TEST_LBA_END,
			write_fence_start, write_fence_end, write_count, write_seed);
	if (n42_wt_report && n42_wt_report_len)
		len += scnprintf(buf + len, N42_WT_REPORT_SIZE - len, "%.*s",
				 (int)n42_wt_report_len, n42_wt_report);
	else
		len += scnprintf(buf + len, N42_WT_REPORT_SIZE - len, "status: not run yet\n");
	mutex_unlock(&n42_wt_lock);

	ret = simple_read_from_buffer(out, count, pos, buf, len);
	kvfree(buf);
	return ret;
}

static ssize_t write_test_write(struct file *file, const char __user *in,
				size_t count, loff_t *pos)
{
	char cmd[16];
	struct n42_wt_ctx ctx = {};
	int ret;

	if (!capable(CAP_SYS_ADMIN))
		return -EPERM;
	if (!count || count >= sizeof(cmd))
		return -EINVAL;
	if (copy_from_user(cmd, in, count))
		return -EFAULT;
	cmd[count] = '\0';
	strim(cmd);
	if (strcmp(cmd, "run"))
		return -EINVAL;

	mutex_lock(&n42_wt_lock);
	ctx.fence_start = write_fence_start;
	ctx.fence_end = write_fence_end;
	ctx.count = write_count;
	ctx.seed = write_seed;
	ctx.report = kvzalloc(N42_WT_REPORT_SIZE, GFP_KERNEL);
	if (!ctx.report) {
		mutex_unlock(&n42_wt_lock);
		return -ENOMEM;
	}
	ctx.report_cap = N42_WT_REPORT_SIZE;

	n42_wt_log(&ctx, "write_test: chunk=%u fence=[%u,%u) count=%u seed=%#010x\n",
		   N42_WRITE_TEST_CHUNK, ctx.fence_start, ctx.fence_end, ctx.count, ctx.seed);

	if (ctx.fence_start >= ctx.fence_end) {
		n42_wt_log(&ctx, "RESULT: REFUSED (-EPERM: write fence is empty; set write_fence_start/end)\n");
		ret = -EPERM;
		goto store;
	}
	if (ctx.fence_start < N42_WRITE_TEST_LBA_START ||
	    ctx.fence_end > N42_WRITE_TEST_LBA_END) {
		n42_wt_log(&ctx, "RESULT: REFUSED (-EPERM: fence [%u,%u) outside allowed chunk %u [%u,%u))\n",
			   ctx.fence_start, ctx.fence_end, N42_WRITE_TEST_CHUNK,
			   N42_WRITE_TEST_LBA_START, N42_WRITE_TEST_LBA_END);
		ret = -EPERM;
		goto store;
	}
	if (!ctx.count || ctx.count > ctx.fence_end - ctx.fence_start) {
		n42_wt_log(&ctx, "RESULT: REFUSED (-EINVAL: count %u exceeds fenced span %u)\n",
			   ctx.count, ctx.fence_end - ctx.fence_start);
		ret = -EINVAL;
		goto store;
	}

	device_lock(audit_parent);
	device_lock(audit_child);
	ret = apple_sftl_block_exec(audit_child, n42_wt_run_op, &ctx);
	device_unlock(audit_child);
	device_unlock(audit_parent);

	/* Invalidate cached audit so a subsequent audit read does a fresh cold NAND reload. */
	mutex_lock(&audit_cache_lock);
	kvfree(audit_cache);
	audit_cache = NULL;
	mutex_unlock(&audit_cache_lock);

	if (ret)
		n42_wt_log(&ctx, "RESULT: FAIL (%d)\n", ret);
store:
	kvfree(n42_wt_report);
	n42_wt_report = ctx.report;
	n42_wt_report_len = ctx.report_len;
	pr_info("n42_sftl write_test: %s (rc=%d)\n", ret ? "FAIL" : "PASS", ret);
	mutex_unlock(&n42_wt_lock);
	return ret ? ret : (ssize_t)count;
}

static const struct file_operations write_test_fops = {
	.owner = THIS_MODULE,
	.read = write_test_read,
	.write = write_test_write,
	.llseek = default_llseek,
};

static int n42_verify_op(struct apple_sftl *ftl, void *priv)
{
	struct n42_wt_ctx *c = priv;
	struct apple_sftl_info info;
	struct apple_sftl_inspect *insp;
	u8 *rbuf;
	u32 i, matched = 0, mismatched = 0;
	int ret;

	insp = kvzalloc(sizeof(*insp), GFP_KERNEL);
	rbuf = kmalloc(N42_WRITE_TEST_PAGE_BYTES, GFP_KERNEL);
	if (!insp || !rbuf) {
		kfree(rbuf);
		kvfree(insp);
		return -ENOMEM;
	}
	apple_sftl_get_info(ftl, &info);
	ret = apple_sftl_inspect(ftl, 0, insp, NULL);
	if (ret) {
		n42_wt_log(c, "verify_test: inspect failed (%d)\n", ret);
		goto out;
	}
	n42_wt_log(c, "verify_test: start_lba=%u count=%u seed=%#010x\n",
		   c->fence_start, c->count, c->seed);
	n42_wt_log(c, "sftl: ckpt=%llu seq=%llu jseq=%llu runs=%u vfl_deg=%d ctx_deg=%d native=%d torn=%u eq=%u append_block=%u append_pos=%u\n",
		   info.checkpoint_sequence, info.sequence, info.journal_sequence,
		   info.nr_runs, insp->vfl_degraded, insp->context_degraded,
		   insp->native_context, insp->nr_torn, insp->nr_equal,
		   insp->append_block, insp->append_position);

	for (i = 0; i < c->count; i++) {
		u32 lba = c->fence_start + i;
		u32 got_crc = 0, want_crc = 0;

		ret = apple_sftl_read(ftl, lba, rbuf);
		if (ret) {
			n42_wt_log(c, "  page[%u] lba=%u READ_ERR (%d)\n", i, lba, ret);
			mismatched++;
			continue;
		}
		if (n42_write_pattern_check(rbuf, lba, c->seed, i, &got_crc, &want_crc)) {
			matched++;
			if (i < 4 || i == c->count - 1)
				n42_wt_log(c, "  page[%u] lba=%u crc=%#010x OK\n", i, lba, got_crc);
		} else {
			mismatched++;
			if (mismatched <= 4)
				n42_wt_log(c, "  page[%u] lba=%u MISMATCH magic=%8ph got_crc=%#010x calc_crc=%#010x\n",
					   i, lba, rbuf, got_crc, want_crc);
		}
	}
	n42_wt_log(c, "RESULT: %s (matched=%u/%u mismatched=%u torn=%u vfl_deg=%d ctx_deg=%d)\n",
		   (matched == c->count && !mismatched && !insp->nr_torn &&
		    !insp->vfl_degraded && !insp->context_degraded) ? "PASS" : "FAIL",
		   matched, c->count, mismatched, insp->nr_torn,
		   insp->vfl_degraded, insp->context_degraded);
	ret = 0;
out:
	kfree(rbuf);
	kvfree(insp);
	return ret;
}

static int verify_test_show(struct seq_file *m, void *unused)
{
	struct n42_wt_ctx ctx = {};
	int err;

	if (!write_count || verify_lba_start >= N42_DISK_PAGES ||
	    write_count > N42_DISK_PAGES - verify_lba_start)
		return -EINVAL;
	ctx.fence_start = verify_lba_start;
	ctx.count = write_count;
	ctx.seed = write_seed;
	ctx.report = kvzalloc(N42_WT_REPORT_SIZE, GFP_KERNEL);
	if (!ctx.report)
		return -ENOMEM;
	ctx.report_cap = N42_WT_REPORT_SIZE;

	device_lock(audit_parent);
	device_lock(audit_child);
	err = apple_sftl_block_exec(audit_child, n42_verify_op, &ctx);
	device_unlock(audit_child);
	device_unlock(audit_parent);

	if (err)
		n42_wt_log(&ctx, "RESULT: FAIL (%d)\n", err);
	seq_write(m, ctx.report, ctx.report_len);
	kvfree(ctx.report);
	return 0;
}

static int verify_test_open(struct inode *inode, struct file *file)
{
	if (!capable(CAP_SYS_ADMIN))
		return -EPERM;
	return single_open(file, verify_test_show, NULL);
}

static const struct file_operations verify_test_fops = {
	.owner = THIS_MODULE,
	.open = verify_test_open,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = single_release,
};

#if IS_ENABLED(CONFIG_MTD_APPLE_SFTL_N42_CLOSE_TEST)
/*
 * Rung 2: fill chunk 950 until the freshly claimed superblock closes with
 * its native BTOC, then stop. close_block / close_written / close_base keep
 * the last result (settable for a later boot's cold_verify).
 */
#define N42_CT_WRITE_SECS	60U

static u32 close_block = U32_MAX;
static u32 close_written;
static u64 close_base;

struct n42_ct_ctx {
	struct n42_wt_ctx wt;
	struct n42_close_result r;
	unsigned long deadline;
};

static bool n42_ct_stop(void *priv)
{
	struct n42_ct_ctx *c = priv;

	return time_after(jiffies, c->deadline);
}

static int n42_ct_run_op(struct apple_sftl *ftl, void *priv)
{
	struct n42_ct_ctx *c = priv;
	struct n42_wt_ctx *w = &c->wt;
	struct apple_sftl_info before, after;
	struct apple_sftl_inspect *insp;
	u8 *batch = NULL, *rbuf = NULL;
	unsigned long t0, t1, t2;
	u32 matched = 0, bad = U32_MAX;
	int ret, f0, fb, fa;

	insp = kvzalloc(sizeof(*insp), GFP_KERNEL);
	batch = kmalloc(APPLE_PPN_PAGE_SIZE, GFP_KERNEL);
	rbuf = kmalloc(N42_WRITE_TEST_PAGE_BYTES, GFP_KERNEL);
	if (!insp || !batch || !rbuf) {
		ret = -ENOMEM;
		goto out;
	}
	apple_sftl_get_info(ftl, &before);
	ret = apple_sftl_inspect(ftl, 0, insp, NULL);
	if (ret)
		goto out;
	n42_wt_log(w, "before: ckpt=%llu seq=%llu jseq=%llu runs=%u vfl_deg=%d ctx_deg=%d torn=%u eq=%u append_block=%d\n",
		   before.checkpoint_sequence, before.sequence, before.journal_sequence,
		   before.nr_runs, insp->vfl_degraded, insp->context_degraded,
		   insp->nr_torn, insp->nr_equal, (int)insp->append_block);
	if (before.read_only || insp->vfl_degraded || insp->context_degraded ||
	    before.sequence != before.journal_sequence || insp->nr_torn ||
	    insp->append_block != U32_MAX) {
		n42_wt_log(w, "pre-check: REFUSED (ro=%d vfl_deg=%d ctx_deg=%d seq_match=%d torn=%u append_block=%d)\n",
			   before.read_only, insp->vfl_degraded, insp->context_degraded,
			   before.sequence == before.journal_sequence, insp->nr_torn,
			   (int)insp->append_block);
		ret = -EROFS;
		goto out;
	}
	ret = n42_wt_check_lwvm_chunk_free(ftl, (u64)before.disk_pages * N42_WRITE_TEST_PAGE_BYTES,
					   N42_WRITE_TEST_CHUNK, w);
	if (ret)
		goto out;

	apple_sftl_set_write_fence(ftl, w->fence_start, w->fence_end);
	memset(batch, 0, N42_WRITE_TEST_PAGE_BYTES);
	f0 = apple_sftl_write(ftl, 0, batch, 1);
	fb = apple_sftl_write(ftl, w->fence_start - 1U, batch, 1);
	fa = apple_sftl_write(ftl, w->fence_end, batch, 1);
	n42_wt_log(w, "fence_self_check: lba0=%d before=%d after=%d (expect all -1/-EPERM)\n",
		   f0, fb, fa);
	if (f0 != -EPERM || fb != -EPERM || fa != -EPERM) {
		ret = -EIO;
		goto disarm;
	}
	t0 = jiffies;
	c->deadline = t0 + N42_CT_WRITE_SECS * HZ;
	ret = n42_close_fill(ftl, insp, batch, w->fence_start, w->fence_end, w->seed,
			     n42_ct_stop, c, &c->r);
	t1 = jiffies;
	n42_wt_log(w, "fill: ret=%d block=%u lanes=0x%x slots=%u written=%u writes=%u nb=%u closed=%d timed_out=%d fail_lba=%d fail_err=%d seq=%llu->%llu ms=%u\n",
		   ret, c->r.block, c->r.lanes, c->r.slots, c->r.written, c->r.writes,
		   c->r.nb, c->r.closed, c->r.timed_out, (int)c->r.fail_lba, c->r.fail_err,
		   c->r.seq_before, c->r.seq_after, jiffies_to_msecs(t1 - t0));
disarm:
	apple_sftl_set_write_fence(ftl, 0, 0);
	/* Whatever happened, later verifies cover what was written. */
	close_block = c->r.closed ? c->r.block : U32_MAX;
	close_written = c->r.written;
	close_base = c->r.seq_before + 1;
	write_count = c->r.written;
	verify_lba_start = w->fence_start;
	if (ret) {
		if (c->r.timed_out)
			n42_wt_log(w, "RESULT: INCOMPLETE (deadline %us hit after %u pages; block %u left open, step-1 state)\n",
				   N42_CT_WRITE_SECS, c->r.written, c->r.block);
		goto out;
	}
	ret = apple_sftl_flush(ftl);
	if (ret) {
		n42_wt_log(w, "flush failed: %d\n", ret);
		goto out;
	}
	ret = n42_close_verify(ftl, rbuf, w->fence_start, c->r.written, w->seed, &matched, &bad);
	t2 = jiffies;
	n42_wt_log(w, "readback: matched=%u/%u first_bad=%d ms=%u\n",
		   matched, c->r.written, (int)bad, jiffies_to_msecs(t2 - t1));
	if (ret)
		goto out;
	apple_sftl_get_info(ftl, &after);
	ret = apple_sftl_inspect(ftl, 0, insp, NULL);
	if (ret)
		goto out;
	n42_wt_log(w, "after: ckpt=%llu seq=%llu jseq=%llu runs=%u append_block=%d torn=%u\n",
		   after.checkpoint_sequence, after.sequence, after.journal_sequence,
		   after.nr_runs, (int)insp->append_block, insp->nr_torn);
	if (insp->append_block != U32_MAX || after.sequence != c->r.seq_after) {
		ret = -EIO;
		goto out;
	}
	n42_wt_log(w, "RESULT: PASS (close block=%u written=%u nb=%u base=%llu; fence disarmed)\n",
		   c->r.block, c->r.written, c->r.nb, c->r.seq_before + 1);
out:
	kfree(rbuf);
	kfree(batch);
	kvfree(insp);
	return ret;
}

static ssize_t close_test_write(struct file *file, const char __user *in,
				size_t count, loff_t *pos)
{
	struct n42_ct_ctx *c;
	char cmd[16];
	int ret;

	if (!capable(CAP_SYS_ADMIN))
		return -EPERM;
	if (!count || count >= sizeof(cmd))
		return -EINVAL;
	if (copy_from_user(cmd, in, count))
		return -EFAULT;
	cmd[count] = '\0';
	strim(cmd);
	if (strcmp(cmd, "run"))
		return -EINVAL;
	c = kvzalloc(sizeof(*c), GFP_KERNEL);
	if (!c)
		return -ENOMEM;

	mutex_lock(&n42_wt_lock);
	c->wt.fence_start = write_fence_start;
	c->wt.fence_end = write_fence_end;
	c->wt.seed = write_seed;
	c->wt.report = kvzalloc(N42_WT_REPORT_SIZE, GFP_KERNEL);
	if (!c->wt.report) {
		mutex_unlock(&n42_wt_lock);
		kvfree(c);
		return -ENOMEM;
	}
	c->wt.report_cap = N42_WT_REPORT_SIZE;
	n42_wt_log(&c->wt, "close_test: chunk=%u fence=[%u,%u) seed=%#010x\n",
		   N42_WRITE_TEST_CHUNK, c->wt.fence_start, c->wt.fence_end, c->wt.seed);
	if (c->wt.fence_start >= c->wt.fence_end ||
	    c->wt.fence_start < N42_WRITE_TEST_LBA_START ||
	    c->wt.fence_end > N42_WRITE_TEST_LBA_END) {
		n42_wt_log(&c->wt, "RESULT: REFUSED (-EPERM: fence [%u,%u) empty or outside chunk %u [%u,%u))\n",
			   c->wt.fence_start, c->wt.fence_end, N42_WRITE_TEST_CHUNK,
			   N42_WRITE_TEST_LBA_START, N42_WRITE_TEST_LBA_END);
		ret = -EPERM;
		goto store;
	}
	device_lock(audit_parent);
	device_lock(audit_child);
	ret = apple_sftl_block_exec(audit_child, n42_ct_run_op, c);
	device_unlock(audit_child);
	device_unlock(audit_parent);

	mutex_lock(&audit_cache_lock);
	kvfree(audit_cache);
	audit_cache = NULL;
	mutex_unlock(&audit_cache_lock);
	if (ret && !c->r.timed_out)
		n42_wt_log(&c->wt, "RESULT: FAIL (%d)\n", ret);
store:
	kvfree(n42_wt_report);
	n42_wt_report = c->wt.report;
	n42_wt_report_len = c->wt.report_len;
	pr_info("n42_sftl close_test: %s (rc=%d)\n", ret ? "FAIL" : "PASS", ret);
	mutex_unlock(&n42_wt_lock);
	kvfree(c);
	return ret ? ret : (ssize_t)count;
}

static const struct file_operations close_test_fops = {
	.owner = THIS_MODULE,
	.read = write_test_read,
	.write = close_test_write,
	.llseek = default_llseek,
};

static int n42_cv_live_info(struct apple_sftl *ftl, void *priv)
{
	apple_sftl_get_info(ftl, priv);
	return 0;
}

/*
 * Load a second, read-only SFTL instance straight from flash (as the next
 * boot would) and check every written page plus the BTOC bytes of
 * close_block. Compares its sequences with the live instance's.
 */
static int cold_verify_show(struct seq_file *m, void *unused)
{
	struct n42_wt_ctx w = {};
	struct apple_ppn reader;
	struct apple_ppn_ops ro_ops;
	struct apple_sftl *cold = NULL;
	struct apple_sftl_info ci, li;
	struct apple_sftl_inspect *insp;
	struct n42_btoc_info bi = {};
	u8 *data, *rbuf;
	u8 oob[APPLE_PPN_OOB_SIZE];
	u32 matched = 0, bad = U32_MAX, count = write_count, start = verify_lba_start;
	unsigned long t0;
	bool btoc_ok = false, btoc_checked = false;
	int ret;

	if (!count || start >= N42_DISK_PAGES || count > N42_DISK_PAGES - start)
		return -EINVAL;
	w.report = kvzalloc(N42_WT_REPORT_SIZE, GFP_KERNEL);
	insp = kvzalloc(sizeof(*insp), GFP_KERNEL);
	data = kmalloc(APPLE_PPN_PAGE_SIZE, GFP_KERNEL);
	rbuf = kmalloc(APPLE_PPN_PAGE_SIZE, GFP_KERNEL);
	if (!w.report || !insp || !data || !rbuf) {
		ret = -ENOMEM;
		goto free;
	}
	w.report_cap = N42_WT_REPORT_SIZE;
	n42_wt_log(&w, "cold_verify: start_lba=%u count=%u seed=%#010x close_block=%d close_written=%u close_base=%llu\n",
		   start, count, write_seed, (int)close_block, close_written, close_base);

	t0 = jiffies;
	device_lock(audit_parent);
	device_lock(audit_child);
	ret = build_ro_reader(&reader, &ro_ops, NULL);
	if (!ret)
		ret = apple_sftl_load(&reader, &cold);
	if (ret) {
		n42_wt_log(&w, "cold load failed (%d)\n", ret);
		goto unlock;
	}
	apple_sftl_get_info(cold, &ci);
	ret = apple_sftl_inspect(cold, 0, insp, NULL);
	if (ret)
		goto unlock;
	n42_wt_log(&w, "cold: ckpt=%llu seq=%llu jseq=%llu runs=%u vfl_deg=%d ctx_deg=%d native=%d torn=%u eq=%u append_block=%d load_ms=%u\n",
		   ci.checkpoint_sequence, ci.sequence, ci.journal_sequence, ci.nr_runs,
		   insp->vfl_degraded, insp->context_degraded, insp->native_context,
		   insp->nr_torn, insp->nr_equal, (int)insp->append_block,
		   jiffies_to_msecs(jiffies - t0));
	/* The live instance's sequences, through the block driver. */
	ret = apple_sftl_block_exec(audit_child, n42_cv_live_info, &li);
	if (ret) {
		n42_wt_log(&w, "live info failed (%d)\n", ret);
		goto unlock;
	}
	n42_wt_log(&w, "live: ckpt=%llu seq=%llu jseq=%llu match=%d\n",
		   li.checkpoint_sequence, li.sequence, li.journal_sequence,
		   li.sequence == ci.sequence && li.journal_sequence == ci.journal_sequence &&
		   li.checkpoint_sequence == ci.checkpoint_sequence);

	t0 = jiffies;
	ret = n42_close_verify(cold, rbuf, start, count, write_seed, &matched, &bad);
	n42_wt_log(&w, "cold pages: matched=%u/%u first_bad=%d ms=%u\n",
		   matched, count, (int)bad, jiffies_to_msecs(jiffies - t0));

	if (close_block != U32_MAX && close_block < N42_SUBBLOCKS && close_written) {
		u16 lanes = insp->block_lanes[close_block];
		u32 slots = hweight16(lanes) * N42_NORMAL_PAGES * 4;

		btoc_checked = true;
		if (slots > close_written) {
			int bret = n42_close_check_btoc(&reader, lanes, N42_NORMAL_PAGES,
							close_block, start, close_written,
							slots - close_written, close_base,
							data, oob, &bi);
			btoc_ok = !bret;
			n42_wt_log(&w, "btoc: block=%u lanes=0x%x ret=%d type=0x%02x flags=0x%02x nb=%u span=%u base=%llu runs=%u run_total=%u pages=%u role_in_ckpt=%u\n",
				   close_block, lanes, bret, bi.type, bi.flags, bi.nb, bi.span,
				   bi.base, bi.runs, bi.run_total, bi.pages,
				   insp->roles[close_block]);
		}
	}
	n42_wt_log(&w, "RESULT: %s (matched=%u/%u torn=%d vfl_deg=%d ctx_deg=%d seq_match=%d btoc=%s)\n",
		   (!ret && matched == count && !insp->nr_torn && !insp->vfl_degraded &&
		    !insp->context_degraded && li.sequence == ci.sequence &&
		    (!btoc_checked || btoc_ok)) ? "PASS" : "FAIL",
		   matched, count, insp->nr_torn, insp->vfl_degraded, insp->context_degraded,
		   li.sequence == ci.sequence,
		   !btoc_checked ? "skipped" : btoc_ok ? "ok" : "BAD");
	ret = 0;
unlock:
	device_unlock(audit_child);
	device_unlock(audit_parent);
	apple_sftl_free(cold);
	if (ret)
		n42_wt_log(&w, "RESULT: FAIL (%d)\n", ret);
	seq_write(m, w.report, w.report_len);
free:
	kfree(rbuf);
	kfree(data);
	kvfree(insp);
	kvfree(w.report);
	return 0;
}

static int cold_verify_open(struct inode *inode, struct file *file)
{
	if (!capable(CAP_SYS_ADMIN))
		return -EPERM;
	return single_open(file, cold_verify_show, NULL);
}

static const struct file_operations cold_verify_fops = {
	.owner = THIS_MODULE,
	.open = cold_verify_open,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = single_release,
};
#endif /* CONFIG_MTD_APPLE_SFTL_N42_CLOSE_TEST */

#if IS_ENABLED(CONFIG_MTD_APPLE_SFTL_N42_CHECKPOINT_TEST)
/* Rung 3: one program-only native checkpoint of the live map. */
static int n42_ckpt_op(struct apple_sftl *ftl, void *priv)
{
	struct n42_wt_ctx *w = priv;
	struct apple_sftl_checkpoint_report rep;
	struct apple_sftl_info before, after;
	struct apple_sftl_inspect *insp;
	unsigned long t0;
	int ret;

	insp = kvzalloc(sizeof(*insp), GFP_KERNEL);
	if (!insp)
		return -ENOMEM;
	apple_sftl_get_info(ftl, &before);
	ret = apple_sftl_inspect(ftl, 0, insp, NULL);
	if (ret)
		goto out;
	n42_wt_log(w, "before: ckpt=%llu seq=%llu jseq=%llu runs=%u vfl_deg=%d ctx_deg=%d native=%d torn=%u eq=%u append_block=%d ctx_blocks=%u:%d,%d\n",
		   before.checkpoint_sequence, before.sequence, before.journal_sequence,
		   before.nr_runs, insp->vfl_degraded, insp->context_degraded,
		   insp->native_context, insp->nr_torn, insp->nr_equal,
		   (int)insp->append_block, insp->nr_context_blocks,
		   insp->nr_context_blocks > 0 ? (int)insp->context_blocks[0] : -1,
		   insp->nr_context_blocks > 1 ? (int)insp->context_blocks[1] : -1);
	if (before.read_only || insp->vfl_degraded || insp->context_degraded ||
	    !insp->native_context || insp->nr_torn || insp->append_block != U32_MAX ||
	    before.sequence != before.journal_sequence) {
		n42_wt_log(w, "RESULT: REFUSED (writer state not clean)\n");
		ret = -EROFS;
		goto out;
	}
	t0 = jiffies;
	ret = apple_sftl_write_checkpoint(ftl, &rep);
	n42_wt_log(w, "checkpoint: ret=%d old_ctx=%d new_ctx=%d records=%u pages=%u runs=%u reconciled_closed=%u reconciled_open=%u ckpt=%llu->%llu seq=%llu->%llu ms=%u\n",
		   ret, (int)rep.old_ctx, (int)rep.new_ctx, rep.nr_records, rep.nr_pages,
		   rep.nr_runs, rep.reconciled_closed, rep.reconciled_open,
		   rep.old_ckpt_seq, rep.new_ckpt_seq, rep.seq_before, rep.seq_after,
		   jiffies_to_msecs(jiffies - t0));
	if (ret)
		goto out;
	apple_sftl_get_info(ftl, &after);
	ret = apple_sftl_inspect(ftl, 0, insp, NULL);
	if (ret)
		goto out;
	n42_wt_log(w, "after: ckpt=%llu seq=%llu jseq=%llu runs=%u ctx_deg=%d torn=%u\n",
		   after.checkpoint_sequence, after.sequence, after.journal_sequence,
		   after.nr_runs, insp->context_degraded, insp->nr_torn);
	if (after.checkpoint_sequence != rep.new_ckpt_seq || after.nr_runs != before.nr_runs) {
		ret = -EIO;
		goto out;
	}
	n42_wt_log(w, "RESULT: PASS (checkpoint old_ctx=%u new_ctx=%u ckpt=%llu; old context left programmed for iOS to erase)\n",
		   rep.old_ctx, rep.new_ctx, rep.new_ckpt_seq);
out:
	kvfree(insp);
	return ret;
}

static ssize_t checkpoint_test_write(struct file *file, const char __user *in,
				     size_t count, loff_t *pos)
{
	struct n42_wt_ctx ctx = {};
	char cmd[16];
	int ret;

	if (!capable(CAP_SYS_ADMIN))
		return -EPERM;
	if (!count || count >= sizeof(cmd))
		return -EINVAL;
	if (copy_from_user(cmd, in, count))
		return -EFAULT;
	cmd[count] = '\0';
	strim(cmd);
	if (strcmp(cmd, "run"))
		return -EINVAL;
	mutex_lock(&n42_wt_lock);
	ctx.report = kvzalloc(N42_WT_REPORT_SIZE, GFP_KERNEL);
	if (!ctx.report) {
		mutex_unlock(&n42_wt_lock);
		return -ENOMEM;
	}
	ctx.report_cap = N42_WT_REPORT_SIZE;
	n42_wt_log(&ctx, "checkpoint_test: program-only native 12H321 checkpoint\n");
	device_lock(audit_parent);
	device_lock(audit_child);
	ret = apple_sftl_block_exec(audit_child, n42_ckpt_op, &ctx);
	device_unlock(audit_child);
	device_unlock(audit_parent);
	mutex_lock(&audit_cache_lock);
	kvfree(audit_cache);
	audit_cache = NULL;
	mutex_unlock(&audit_cache_lock);
	if (ret)
		n42_wt_log(&ctx, "RESULT: FAIL (%d)\n", ret);
	kvfree(n42_wt_report);
	n42_wt_report = ctx.report;
	n42_wt_report_len = ctx.report_len;
	pr_info("n42_sftl checkpoint_test: %s (rc=%d)\n", ret ? "FAIL" : "PASS", ret);
	mutex_unlock(&n42_wt_lock);
	return ret ? ret : (ssize_t)count;
}

static const struct file_operations checkpoint_test_fops = {
	.owner = THIS_MODULE,
	.read = write_test_read,
	.write = checkpoint_test_write,
	.llseek = default_llseek,
};
#endif /* CONFIG_MTD_APPLE_SFTL_N42_CHECKPOINT_TEST */

#if IS_ENABLED(CONFIG_MTD_APPLE_SFTL_N42_FS_TEST)
/*
 * Rung 4: add the Linux LwVM entry over chunks 176..179 (backup copy first,
 * then the primary, each read back), then set the write fence to exactly
 * that partition. The block device re-reads the table on BLKRRPART.
 *
 * The entry is only added to the header iOS wrote when it released Data's
 * tail (3 GiB Data, verified on the phone on 2026-11-29): both copies must
 * be that header, byte for byte.
 */
static const u8 n42_lwvm_released_sha256[SHA256_DIGEST_SIZE] = {
	0x13, 0x39, 0x8e, 0xf4, 0x3e, 0x72, 0xeb, 0x33, 0xa5, 0x48, 0x09, 0x95,
	0xc5, 0x10, 0xad, 0x03, 0xc0, 0x53, 0xaf, 0xe7, 0x72, 0xdf, 0x64, 0xf0,
	0x98, 0x3d, 0x1a, 0xaa, 0xd2, 0x5f, 0xc8, 0x92,
};

/*
 * A fence probe: rewrite the bytes just read, so that a fence bug would
 * leave the LBA as it was instead of destroying it.
 */
static int n42_lwvm_fence_probe(struct apple_sftl *ftl, u32 lba, u8 *buf)
{
	int ret = apple_sftl_read(ftl, lba, buf);

	return ret ? ret : apple_sftl_write(ftl, lba, buf, 1);
}

static int n42_lwvm_write_copy(struct apple_sftl *ftl, struct n42_wt_ctx *w, u32 lba,
			       const u8 *hdr, u8 *rbuf)
{
	int ret;

	apple_sftl_set_write_fence(ftl, lba, lba + 1);
	ret = apple_sftl_write(ftl, lba, hdr, 1);
	apple_sftl_set_write_fence(ftl, 0, 0);
	if (!ret)
		ret = apple_sftl_flush(ftl);
	if (!ret)
		ret = apple_sftl_read(ftl, lba, rbuf);
	if (!ret && memcmp(rbuf, hdr, N42_LWVM_BYTES))
		ret = -EIO;
	n42_wt_log(w, "lwvm: wrote LBA %u (%s copy) ret=%d crc=%#010x\n", lba,
		   lba ? "backup" : "primary", ret, get_unaligned_le32(hdr + N42_LWVM_CRC));
	return ret;
}

static int n42_lwvm_create_op(struct apple_sftl *ftl, void *priv)
{
	struct n42_wt_ctx *w = priv;
	struct apple_sftl_info info;
	struct apple_sftl_inspect *insp;
	struct apple_sftl_lwvm *lw;
	u8 *p, *b, *out, *rbuf;
	u8 digest[SHA256_DIGEST_SIZE];
	u32 slot = 0, start = 0, end = 0;
	u64 media;
	int ret, f0, fb, fa;

	insp = kvzalloc(sizeof(*insp), GFP_KERNEL);
	lw = kvzalloc(sizeof(*lw), GFP_KERNEL);
	p = kmalloc(N42_LWVM_BYTES, GFP_KERNEL);
	b = kmalloc(N42_LWVM_BYTES, GFP_KERNEL);
	out = kmalloc(N42_LWVM_BYTES, GFP_KERNEL);
	rbuf = kmalloc(N42_LWVM_BYTES, GFP_KERNEL);
	if (!insp || !lw || !p || !b || !out || !rbuf) {
		ret = -ENOMEM;
		goto free;
	}
	apple_sftl_get_info(ftl, &info);
	ret = apple_sftl_inspect(ftl, 0, insp, NULL);
	if (ret)
		goto free;
	media = (u64)info.disk_pages * N42_WRITE_TEST_PAGE_BYTES;
	n42_wt_log(w, "before: ckpt=%llu seq=%llu jseq=%llu torn=%u vfl_deg=%d ctx_deg=%d ro=%d\n",
		   info.checkpoint_sequence, info.sequence, info.journal_sequence,
		   insp->nr_torn, insp->vfl_degraded, insp->context_degraded, info.read_only);
	if (info.read_only || (insp->nr_torn && !insp->torn_in_place) || insp->vfl_degraded ||
	    insp->context_degraded || info.sequence != info.journal_sequence) {
		n42_wt_log(w, "RESULT: REFUSED (writer not clean)\n");
		ret = -EROFS;
		goto free;
	}
	ret = apple_sftl_read(ftl, N42_LWVM_PRIMARY_LBA, p);
	if (!ret)
		ret = apple_sftl_read(ftl, N42_LWVM_BACKUP_LBA, b);
	if (ret)
		goto free;
	sha256(p, N42_LWVM_BYTES, digest);
	n42_wt_log(w, "lwvm: primary sha256 %*phN\n", SHA256_DIGEST_SIZE, digest);
	ret = n42_lwvm_allocate(p, b, media, N42_FS_FIRST_CHUNK, N42_FS_CHUNKS,
				n42_lwvm_fs_guid, out, lw, &slot);
	n42_wt_log(w, "lwvm: allocate chunks %u..%u ret=%d slot=%u old_crc=%#010x new_crc=%#010x\n",
		   N42_FS_FIRST_CHUNK, N42_FS_FIRST_CHUNK + N42_FS_CHUNKS - 1, ret, slot,
		   get_unaligned_le32(p + N42_LWVM_CRC),
		   ret ? 0 : get_unaligned_le32(out + N42_LWVM_CRC));
	if (ret == -EEXIST) {
		memcpy(out, p, N42_LWVM_BYTES);
		n42_wt_log(w, "lwvm: Linux entry already present, nothing written\n");
	} else if (ret) {
		goto free;
	} else {
		ret = n42_lwvm_released_layout(p, media, lw);
		if (!ret && memcmp(digest, n42_lwvm_released_sha256, SHA256_DIGEST_SIZE))
			ret = -ESTALE;
		if (ret) {
			n42_wt_log(w, "RESULT: REFUSED (not the released header, %d)\n", ret);
			goto free;
		}
		ret = n42_lwvm_write_copy(ftl, w, N42_LWVM_BACKUP_LBA, out, rbuf);
		if (!ret)
			ret = n42_lwvm_write_copy(ftl, w, N42_LWVM_PRIMARY_LBA, out, rbuf);
		if (ret)
			goto free;
	}
	ret = n42_lwvm_linux_range(out, media, lw, &start, &end, &slot);
	if (ret || start != N42_FS_LBA_START || end != N42_FS_LBA_END) {
		n42_wt_log(w, "lwvm: fence range check failed ret=%d [%u,%u)\n", ret, start, end);
		ret = ret ?: -EBADMSG;
		goto free;
	}
	apple_sftl_set_write_fence(ftl, start, end);
	f0 = n42_lwvm_fence_probe(ftl, 0, rbuf);
	fb = n42_lwvm_fence_probe(ftl, start - 1, rbuf);
	fa = n42_lwvm_fence_probe(ftl, end, rbuf);
	n42_wt_log(w, "fence_self_check: lba0=%d before=%d after=%d (expect all -1/-EPERM)\n",
		   f0, fb, fa);
	if (f0 != -EPERM || fb != -EPERM || fa != -EPERM) {
		apple_sftl_set_write_fence(ftl, 0, 0);
		ret = -EIO;
		goto free;
	}
	apple_sftl_get_info(ftl, &info);
	n42_wt_log(w, "RESULT: PASS (LwVM partition %u \"Linux\" chunks %u..%u, write fence [%u,%u), seq=%llu)\n",
		   slot + 1, N42_FS_FIRST_CHUNK, N42_FS_FIRST_CHUNK + N42_FS_CHUNKS - 1,
		   start, end, info.sequence);
	ret = 0;
free:
	kfree(rbuf);
	kfree(out);
	kfree(b);
	kfree(p);
	kvfree(lw);
	kvfree(insp);
	return ret;
}

static ssize_t lwvm_create_write(struct file *file, const char __user *in,
				 size_t count, loff_t *pos)
{
	struct n42_wt_ctx ctx = {};
	char cmd[16];
	int ret;

	if (!capable(CAP_SYS_ADMIN))
		return -EPERM;
	if (!count || count >= sizeof(cmd))
		return -EINVAL;
	if (copy_from_user(cmd, in, count))
		return -EFAULT;
	cmd[count] = '\0';
	strim(cmd);
	if (strcmp(cmd, "run"))
		return -EINVAL;
	mutex_lock(&n42_wt_lock);
	ctx.report = kvzalloc(N42_WT_REPORT_SIZE, GFP_KERNEL);
	if (!ctx.report) {
		mutex_unlock(&n42_wt_lock);
		return -ENOMEM;
	}
	ctx.report_cap = N42_WT_REPORT_SIZE;
	n42_wt_log(&ctx, "lwvm_create: chunks %u..%u LBAs [%u,%u) backup LBA %u then primary LBA %u\n",
		   N42_FS_FIRST_CHUNK, N42_FS_FIRST_CHUNK + N42_FS_CHUNKS - 1,
		   N42_FS_LBA_START, N42_FS_LBA_END, N42_LWVM_BACKUP_LBA, N42_LWVM_PRIMARY_LBA);
	device_lock(audit_parent);
	device_lock(audit_child);
	ret = apple_sftl_block_exec(audit_child, n42_lwvm_create_op, &ctx);
	device_unlock(audit_child);
	device_unlock(audit_parent);
	if (ret)
		n42_wt_log(&ctx, "RESULT: FAIL (%d)\n", ret);
	kvfree(n42_wt_report);
	n42_wt_report = ctx.report;
	n42_wt_report_len = ctx.report_len;
	pr_info("n42_sftl lwvm_create: %s (rc=%d)\n", ret ? "FAIL" : "PASS", ret);
	mutex_unlock(&n42_wt_lock);
	return ret ? ret : (ssize_t)count;
}

static const struct file_operations lwvm_create_fops = {
	.owner = THIS_MODULE,
	.read = write_test_read,
	.write = lwvm_create_write,
	.llseek = default_llseek,
};
#endif /* CONFIG_MTD_APPLE_SFTL_N42_FS_TEST */

#if IS_ENABLED(CONFIG_MTD_APPLE_SFTL_N42_RECLAIM_TEST)
/*
 * Rung 5: erase and dirty-free reuse. Each command runs with the block
 * device held, the SFTL write fence moved to the free LwVM root run
 * (chunks 372..952) and put back afterwards:
 *
 *   show <block>                saved role, flags, wear and lanes
 *   plan                        the block the next claim would erase
 *   probe <lba> <seed>          one block: claim (erase + full read-back),
 *                               fill to its footer, checkpoint, verify
 *   write <lba> <count> <seed>  pattern pages
 *   pad <lba> <seed>            rewrite the pattern from <lba> until the
 *                               open block closes (same bytes)
 *   checkpoint                  native checkpoint (at most 8 per boot)
 *   verify <lba> <count> <seed> read back
 */
struct n42_rt_cmd {
	struct n42_wt_ctx *w;
	char op[12];
	u32 a, b, c;
};

static u32 n42_rt_checkpoints;

static void n42_rt_log_claims(struct n42_wt_ctx *w, struct apple_sftl *ftl,
			      const struct n42_rt_write_result *r)
{
	u32 i;

	n42_wt_log(w, "claims=%u reused %u->%u:", r->nr_claims, r->reused_before,
		   r->reused_after);
	for (i = 0; i < r->nr_claims; i++)
		n42_wt_log(w, " %u", r->claims[i]);
	n42_wt_log(w, "\n");
}

static int n42_rt_checkpoint(struct apple_sftl *ftl, struct n42_wt_ctx *w)
{
	struct apple_sftl_checkpoint_report rep;
	int ret;

	struct apple_sftl_info info;

	apple_sftl_get_info(ftl, &info);
	if (info.tolerated) {
		n42_wt_log(w, "checkpoint: refused, the load went past journal anomalies\n");
		return -EPERM;
	}
	if (n42_rt_checkpoints >= N42_RT_MAX_CHECKPOINTS) {
		n42_wt_log(w, "checkpoint: refused, %u already this boot\n", n42_rt_checkpoints);
		return -EMLINK;
	}
	ret = apple_sftl_write_checkpoint(ftl, &rep);
	if (!ret)
		n42_rt_checkpoints++;
	n42_wt_log(w, "checkpoint: ret=%d ctx %u -> %u records=%u pages=%u runs=%u reconciled closed=%u open=%u ckpt %llu -> %llu (#%u this boot)\n",
		   ret, rep.old_ctx, rep.new_ctx, rep.nr_records, rep.nr_pages, rep.nr_runs,
		   rep.reconciled_closed, rep.reconciled_open, rep.old_ckpt_seq,
		   rep.new_ckpt_seq, n42_rt_checkpoints);
	return ret;
}

static int n42_rt_probe(struct apple_sftl *ftl, struct n42_rt_cmd *c,
			struct apple_sftl_inspect *insp, u8 *batch)
{
	struct n42_wt_ctx *w = c->w;
	struct n42_rt_write_result r;
	struct n42_rt_verify_result v;
	u32 block, open, pos, reused, count;
	u16 lanes, wear;
	int ret;

	apple_sftl_append_state(ftl, &open, &pos, &reused);
	if (open != U32_MAX)
		return -EBUSY;
	ret = apple_sftl_reuse_plan(ftl, &block, &lanes, &wear);
	n42_wt_log(w, "probe: plan ret=%d block=%u lanes=%#x wear=%u\n", ret, block, lanes, wear);
	if (ret)
		return ret;
	/*
	 * No raw reads of the neighbour blocks: on N42 one failed PPN
	 * transaction stops H2FMI for the boot (no SDR reset), and a raw
	 * read of a page the FTL does not own can fail. The erase footprint
	 * rests on the row (the page-0 row of this block) and on the full
	 * read-back of every page of this block after the erase.
	 */
	count = hweight16(lanes) * 256 * 4 - 4;
	ret = n42_rt_write(ftl, batch, c->a, count, c->b, false, &r);
	n42_rt_log_claims(w, ftl, &r);
	apple_sftl_append_state(ftl, &open, &pos, &reused);
	n42_wt_log(w, "probe: wrote %u pages ret=%d fail_lba=%d err=%d open_after=%d\n",
		   r.written, ret, (int)r.fail_lba, r.fail_err, (int)open);
	if (ret)
		return ret;
	if (r.nr_claims != 1 || r.claims[0] != block || open != U32_MAX ||
	    r.reused_after != r.reused_before + 1)
		return -EBADMSG;
	ret = n42_rt_checkpoint(ftl, w);
	if (ret)
		return ret;
	ret = apple_sftl_inspect(ftl, 0, insp, NULL);
	if (ret)
		return ret;
	n42_wt_log(w, "probe: saved block %u role=%u flags=%#x wear %u -> %u\n", block,
		   insp->roles[block], insp->block_flags[block], wear, insp->wear[block]);
	if (insp->roles[block] != 3 || insp->wear[block] != wear + 1)
		return -EBADMSG;
	ret = n42_rt_verify(ftl, batch, c->a, count, c->b, &v);
	n42_wt_log(w, "probe: verify %u/%u first_bad=%d ret=%d\n", v.matched, count,
		   (int)v.first_bad, ret);
	return ret;
}

static int n42_rt_op(struct apple_sftl *ftl, void *priv)
{
	struct n42_rt_cmd *c = priv;
	struct n42_wt_ctx *w = c->w;
	struct apple_sftl_info info;
	struct apple_sftl_inspect *insp;
	struct apple_sftl_lwvm *lw;
	struct n42_rt_write_result r;
	struct n42_rt_verify_result v;
	u32 fences[4][2], nr_fences, block, pos, reused;
	u16 lanes, wear;
	u8 *p, *b, *batch;
	u64 t0 = ktime_get_ns();
	int ret;

	insp = kvzalloc(sizeof(*insp), GFP_KERNEL);
	lw = kvzalloc(sizeof(*lw), GFP_KERNEL);
	p = kmalloc(N42_LWVM_BYTES, GFP_KERNEL);
	b = kmalloc(N42_LWVM_BYTES, GFP_KERNEL);
	batch = kmalloc(4 * N42_WRITE_TEST_PAGE_BYTES, GFP_KERNEL);
	if (!insp || !lw || !p || !b || !batch) {
		ret = -ENOMEM;
		goto free;
	}
	apple_sftl_get_info(ftl, &info);
	ret = apple_sftl_inspect(ftl, 0, insp, NULL);
	if (ret)
		goto free;
	if (info.read_only || (insp->nr_torn && !insp->torn_in_place) || insp->vfl_degraded ||
	    insp->context_degraded) {
		n42_wt_log(w, "RESULT: REFUSED (writer not clean)\n");
		ret = -EROFS;
		goto free;
	}
	ret = apple_sftl_read(ftl, N42_LWVM_PRIMARY_LBA, p);
	if (!ret)
		ret = apple_sftl_read(ftl, N42_LWVM_BACKUP_LBA, b);
	if (!ret)
		ret = n42_rt_root_free(p, b, (u64)info.disk_pages * N42_WRITE_TEST_PAGE_BYTES, lw);
	if (ret) {
		n42_wt_log(w, "RESULT: REFUSED (LwVM root run 372..952 not free in both copies, %d)\n", ret);
		goto free;
	}
	ret = apple_sftl_set_reuse_dirty(ftl, true);
	if (ret) {
		n42_wt_log(w, "RESULT: REFUSED (dirty-free reuse unavailable, %d)\n", ret);
		goto free;
	}
	nr_fences = apple_sftl_get_write_fences(ftl, fences);
	apple_sftl_set_write_fence(ftl, N42_RT_LBA_START, N42_RT_LBA_END);
	if (!strcmp(c->op, "show")) {
		block = c->a;
		ret = block && block < insp->subblocks ? 0 : -EINVAL;
		if (!ret)
			n42_wt_log(w, "show: block %u role=%u flags=%#x wear=%u lanes=%#x ckpt_start=%llu\n",
				   block, insp->roles[block], insp->block_flags[block],
				   insp->wear[block], insp->block_lanes[block], insp->checkpoint_start);
	} else if (!strcmp(c->op, "plan")) {
		ret = apple_sftl_reuse_plan(ftl, &block, &lanes, &wear);
		n42_wt_log(w, "plan: ret=%d block=%u lanes=%#x wear=%u\n", ret, block, lanes, wear);
	} else if (!strcmp(c->op, "probe")) {
		ret = n42_rt_probe(ftl, c, insp, batch);
	} else if (!strcmp(c->op, "write")) {
		ret = n42_rt_write(ftl, batch, c->a, c->b, c->c, false, &r);
		n42_rt_log_claims(w, ftl, &r);
		n42_wt_log(w, "write: [%u,+%u) seed=%#x wrote=%u ret=%d fail_lba=%d err=%d\n",
			   c->a, c->b, c->c, r.written, ret, (int)r.fail_lba, r.fail_err);
	} else if (!strcmp(c->op, "pad")) {
		ret = n42_rt_pad_close(ftl, batch, c->a, c->b, &r);
		n42_wt_log(w, "pad: from %u seed=%#x rewrote=%u closed=%d ret=%d\n",
			   c->a, c->b, r.written, r.closed, ret);
	} else if (!strcmp(c->op, "checkpoint")) {
		ret = n42_rt_checkpoint(ftl, w);
	} else if (!strcmp(c->op, "verify")) {
		ret = n42_rt_verify(ftl, batch, c->a, c->b, c->c, &v);
		n42_wt_log(w, "verify: [%u,+%u) seed=%#x matched=%u first_bad=%d ret=%d\n",
			   c->a, c->b, c->c, v.matched, (int)v.first_bad, ret);
	} else {
		ret = -EINVAL;
	}
	apple_sftl_set_write_fences(ftl, (const u32 (*)[2])fences, nr_fences);
	apple_sftl_append_state(ftl, &block, &pos, &reused);
	apple_sftl_get_info(ftl, &info);
	n42_wt_log(w, "state: open=%d pos=%u reused=%u seq=%llu ckpt=%llu ms=%llu fence back [%u,%u) +%u\n",
		   (int)block, pos, reused, info.sequence, info.checkpoint_sequence,
		   div_u64(ktime_get_ns() - t0, NSEC_PER_MSEC), fences[0][0], fences[0][1],
		   nr_fences - 1);
	n42_wt_log(w, "RESULT: %s (%s %d)\n", ret ? "FAIL" : "PASS", c->op, ret);
free:
	kfree(batch);
	kfree(b);
	kfree(p);
	kvfree(lw);
	kvfree(insp);
	return ret;
}

static ssize_t reclaim_test_write(struct file *file, const char __user *in,
				  size_t count, loff_t *pos)
{
	struct n42_wt_ctx ctx = {};
	struct n42_rt_cmd c = { .w = &ctx };
	char cmd[80];
	int ret, n;

	if (!capable(CAP_SYS_ADMIN))
		return -EPERM;
	if (!count || count >= sizeof(cmd))
		return -EINVAL;
	if (copy_from_user(cmd, in, count))
		return -EFAULT;
	cmd[count] = '\0';
	n = sscanf(strim(cmd), "%11s %i %i %i", c.op, &c.a, &c.b, &c.c);
	if (n < 1 ||
	    (!strcmp(c.op, "probe") && n != 3) || (!strcmp(c.op, "pad") && n != 3) ||
	    (!strcmp(c.op, "show") && n != 2) ||
	    ((!strcmp(c.op, "write") || !strcmp(c.op, "verify")) && n != 4))
		return -EINVAL;
	mutex_lock(&n42_wt_lock);
	ctx.report = kvzalloc(N42_WT_REPORT_SIZE, GFP_KERNEL);
	if (!ctx.report) {
		mutex_unlock(&n42_wt_lock);
		return -ENOMEM;
	}
	ctx.report_cap = N42_WT_REPORT_SIZE;
	n42_wt_log(&ctx, "reclaim_test: %s %u %u %#x (root run [%u,%u))\n", c.op, c.a, c.b,
		   c.c, N42_RT_LBA_START, N42_RT_LBA_END);
	device_lock(audit_parent);
	device_lock(audit_child);
	ret = apple_sftl_block_exec(audit_child, n42_rt_op, &c);
	device_unlock(audit_child);
	device_unlock(audit_parent);
	kvfree(n42_wt_report);
	n42_wt_report = ctx.report;
	n42_wt_report_len = ctx.report_len;
	pr_info("n42_sftl reclaim_test %s: %s (rc=%d)\n", c.op, ret ? "FAIL" : "PASS", ret);
	mutex_unlock(&n42_wt_lock);
	return ret ? ret : (ssize_t)count;
}

static const struct file_operations reclaim_test_fops = {
	.owner = THIS_MODULE,
	.read = write_test_read,
	.write = reclaim_test_write,
	.llseek = default_llseek,
};
#endif /* CONFIG_MTD_APPLE_SFTL_N42_RECLAIM_TEST */

#if IS_ENABLED(CONFIG_MTD_APPLE_SFTL_N42_RECLAIM_TEST)
/*
 * The Orchard install on N42. The host plans the new LwVM header with
 * Orchard's planner (boot XBOOTLDR + root Linux over free chunks); it is
 * written to lwvm_plan (4096 bytes), then lwvm_install takes
 *   <sha256 of the header now> <boot#> <boot first chunk> <boot chunks> <boot partuuid>
 *   <root#> <root first chunk> <root chunks> <root partuuid>
 * and, like Orchard's USB receiver (do_plan_lwvm), writes it only if it
 * adds exactly those entries over free chunks and changes nothing else:
 * the copy at the end of chunk 0 first, then the primary, each read back.
 * The write fence then covers every Linux/XBOOTLDR entry.
 *
 * install_ctl: reuse | pad <lba> | checkpoint | show <block>.
 */
static u8 *n42_install_plan;
static size_t n42_install_plan_len;

static ssize_t lwvm_plan_write(struct file *file, const char __user *in, size_t count,
			       loff_t *pos)
{
	ssize_t ret;

	if (!capable(CAP_SYS_ADMIN))
		return -EPERM;
	mutex_lock(&n42_wt_lock);
	if (!n42_install_plan)
		n42_install_plan = kzalloc(N42_LWVM_BYTES, GFP_KERNEL);
	if (!n42_install_plan) {
		ret = -ENOMEM;
	} else {
		if (!*pos)
			n42_install_plan_len = 0;
		ret = simple_write_to_buffer(n42_install_plan, N42_LWVM_BYTES, pos, in, count);
		if (ret > 0)
			n42_install_plan_len = max_t(size_t, n42_install_plan_len, *pos);
	}
	mutex_unlock(&n42_wt_lock);
	return ret;
}

static ssize_t lwvm_plan_read(struct file *file, char __user *out, size_t count, loff_t *pos)
{
	ssize_t ret;

	mutex_lock(&n42_wt_lock);
	ret = n42_install_plan ? simple_read_from_buffer(out, count, pos, n42_install_plan,
							 n42_install_plan_len) : 0;
	mutex_unlock(&n42_wt_lock);
	return ret;
}

static const struct file_operations lwvm_plan_fops = {
	.owner = THIS_MODULE,
	.read = lwvm_plan_read,
	.write = lwvm_plan_write,
	.llseek = default_llseek,
};

struct n42_install_cmd {
	struct n42_wt_ctx *w;
	struct n42_install_spec spec;
	u8 pre[SHA256_DIGEST_SIZE];
	char op[12];
	u32 arg;
};

static int n42_install_op(struct apple_sftl *ftl, void *priv)
{
	struct n42_install_cmd *c = priv;
	struct n42_wt_ctx *w = c->w;
	struct apple_sftl_info info;
	struct apple_sftl_inspect *insp;
	struct apple_sftl_lwvm *lw;
	u32 ranges[N42_INSTALL_MAX_RANGES][2], slots[N42_INSTALL_MAX_RANGES], nr = 0, i;
	u8 digest[SHA256_DIGEST_SIZE];
	u8 *p, *b, *rbuf;
	u64 media;
	int ret;

	insp = kvzalloc(sizeof(*insp), GFP_KERNEL);
	lw = kvzalloc(sizeof(*lw), GFP_KERNEL);
	p = kmalloc(N42_LWVM_BYTES, GFP_KERNEL);
	b = kmalloc(N42_LWVM_BYTES, GFP_KERNEL);
	rbuf = kmalloc(N42_LWVM_BYTES, GFP_KERNEL);
	if (!insp || !lw || !p || !b || !rbuf) {
		ret = -ENOMEM;
		goto free;
	}
	apple_sftl_get_info(ftl, &info);
	media = (u64)info.disk_pages * N42_WRITE_TEST_PAGE_BYTES;
	ret = apple_sftl_inspect(ftl, 0, insp, NULL);
	if (ret)
		goto free;
	if (info.read_only || (insp->nr_torn && !insp->torn_in_place && !info.tolerated) ||
	    insp->vfl_degraded || insp->context_degraded) {
		n42_wt_log(w, "RESULT: REFUSED (writer not clean)\n");
		ret = -EROFS;
		goto free;
	}
	/*
	 * A load that went past journal anomalies (diag_journal) may only repair
	 * the LwVM header and close the block it wrote: no checkpoint, no install.
	 */
	if (info.tolerated && strcmp(c->op, "fix") && strcmp(c->op, "pad") && strcmp(c->op, "show")) {
		n42_wt_log(w, "RESULT: REFUSED (%s after a tolerated load)\n", c->op);
		ret = -EPERM;
		goto free;
	}
	if (!strcmp(c->op, "fix")) {
		/* Shorten the last LwVM entry to iOS's limit (n42_lwvm_fix_check). */
		ret = apple_sftl_read(ftl, N42_LWVM_PRIMARY_LBA, p);
		if (!ret)
			ret = apple_sftl_read(ftl, N42_LWVM_BACKUP_LBA, b);
		if (ret)
			goto free;
		sha256(p, N42_LWVM_BYTES, digest);
		n42_wt_log(w, "fix: header now %*phN\n", SHA256_DIGEST_SIZE, digest);
		if (memcmp(digest, c->pre, SHA256_DIGEST_SIZE)) {
			n42_wt_log(w, "RESULT: REFUSED (the header is not the one the fix was made for)\n");
			ret = -ESTALE;
			goto free;
		}
		if (n42_install_plan_len != N42_LWVM_BYTES) {
			n42_wt_log(w, "RESULT: REFUSED (no 4096-byte header in lwvm_plan)\n");
			ret = -ENODATA;
			goto free;
		}
		sha256(n42_install_plan, N42_LWVM_BYTES, digest);
		ret = n42_lwvm_fix_check(p, b, n42_install_plan, media, lw);
		n42_wt_log(w, "fix: new %*phN check=%d\n", SHA256_DIGEST_SIZE, digest, ret);
		if (ret) {
			n42_wt_log(w, "RESULT: REFUSED (the new header does more than shorten the last entry to iOS's limit)\n");
			goto free;
		}
		ret = n42_lwvm_write_copy(ftl, w, N42_LWVM_BACKUP_LBA, n42_install_plan, rbuf);
		if (!ret)
			ret = n42_lwvm_write_copy(ftl, w, N42_LWVM_PRIMARY_LBA, n42_install_plan, rbuf);
		if (ret) {
			n42_wt_log(w, "RESULT: FAIL (header write, the table is in an uncertain state)\n");
			goto free;
		}
		ret = n42_lwvm_install_ranges(n42_install_plan, media, lw, ranges, slots, &nr);
		if (!ret)
			ret = apple_sftl_set_write_fences(ftl, (const u32 (*)[2])ranges, nr);
		for (i = 0; i < nr; i++)
			n42_wt_log(w, "fix: write fence [%u,%u) = LwVM partition %u\n",
				   ranges[i][0], ranges[i][1], slots[i]);
		if (!ret)
			ret = apple_sftl_set_reuse_dirty(ftl, true);
	} else if (!strcmp(c->op, "install")) {
		ret = apple_sftl_read(ftl, N42_LWVM_PRIMARY_LBA, p);
		if (!ret)
			ret = apple_sftl_read(ftl, N42_LWVM_BACKUP_LBA, b);
		if (ret)
			goto free;
		sha256(p, N42_LWVM_BYTES, digest);
		n42_wt_log(w, "install: header now %*phN\n", SHA256_DIGEST_SIZE, digest);
		if (memcmp(digest, c->pre, SHA256_DIGEST_SIZE)) {
			n42_wt_log(w, "RESULT: REFUSED (the header changed since it was planned)\n");
			ret = -ESTALE;
			goto free;
		}
		if (n42_install_plan_len != N42_LWVM_BYTES) {
			n42_wt_log(w, "RESULT: REFUSED (no 4096-byte plan in lwvm_plan)\n");
			ret = -ENODATA;
			goto free;
		}
		sha256(n42_install_plan, N42_LWVM_BYTES, digest);
		ret = n42_lwvm_install_check(p, b, n42_install_plan, media, &c->spec, lw);
		n42_wt_log(w, "install: plan %*phN check=%d boot #%u %u..%u root #%u %u..%u\n",
			   SHA256_DIGEST_SIZE, digest, ret, c->spec.boot_number, c->spec.boot_first,
			   c->spec.boot_first + c->spec.boot_chunks - 1, c->spec.root_number,
			   c->spec.root_first, c->spec.root_first + c->spec.root_chunks - 1);
		if (ret) {
			n42_wt_log(w, "RESULT: REFUSED (the plan does more than add the planned entries over free space)\n");
			goto free;
		}
		ret = n42_lwvm_write_copy(ftl, w, N42_LWVM_BACKUP_LBA, n42_install_plan, rbuf);
		if (!ret)
			ret = n42_lwvm_write_copy(ftl, w, N42_LWVM_PRIMARY_LBA, n42_install_plan, rbuf);
		if (ret) {
			n42_wt_log(w, "RESULT: FAIL (header write, the table is in an uncertain state)\n");
			goto free;
		}
		ret = n42_lwvm_install_ranges(n42_install_plan, media, lw, ranges, slots, &nr);
		if (!ret)
			ret = apple_sftl_set_write_fences(ftl, (const u32 (*)[2])ranges, nr);
		for (i = 0; i < nr; i++)
			n42_wt_log(w, "install: write fence [%u,%u) = LwVM partition %u\n",
				   ranges[i][0], ranges[i][1], slots[i]);
		if (!ret)
			ret = apple_sftl_set_reuse_dirty(ftl, true);
	} else if (!strcmp(c->op, "reuse")) {
		ret = apple_sftl_set_reuse_dirty(ftl, true);
	} else if (!strcmp(c->op, "pad")) {
		u32 block, pos, reused, lba = c->arg, n = 0;

		apple_sftl_append_state(ftl, &block, &pos, &reused);
		ret = block == U32_MAX ? -EALREADY : 0;
		/* Rewrite pages with their own bytes until the open block closes. */
		while (!ret && block != U32_MAX && n < 4096) {
			ret = apple_sftl_read(ftl, lba, rbuf);
			if (!ret)
				ret = apple_sftl_write(ftl, lba, rbuf, 1);
			apple_sftl_append_state(ftl, &block, &pos, &reused);
			lba++;
			n++;
		}
		if (!ret && block != U32_MAX)
			ret = -ENOSPC;
		n42_wt_log(w, "pad: from %u rewrote %u pages, closed=%d ret=%d\n", c->arg, n,
			   block == U32_MAX, ret);
	} else if (!strcmp(c->op, "checkpoint")) {
		ret = n42_rt_checkpoint(ftl, w);
	} else if (!strcmp(c->op, "show")) {
		ret = c->arg && c->arg < insp->subblocks ? 0 : -EINVAL;
		if (!ret)
			n42_wt_log(w, "show: block %u role=%u flags=%#x wear=%u lanes=%#x\n", c->arg,
				   insp->roles[c->arg], insp->block_flags[c->arg],
				   insp->wear[c->arg], insp->block_lanes[c->arg]);
	} else {
		ret = -EINVAL;
	}
	apple_sftl_get_info(ftl, &info);
	n42_wt_log(w, "RESULT: %s (%s %d) seq=%llu ckpt=%llu\n", ret ? "FAIL" : "PASS", c->op, ret,
		   info.sequence, info.checkpoint_sequence);
free:
	kfree(rbuf);
	kfree(b);
	kfree(p);
	kvfree(lw);
	kvfree(insp);
	return ret;
}

static ssize_t n42_install_run(struct n42_install_cmd *c, size_t count)
{
	struct n42_wt_ctx *ctx = c->w;
	int ret;

	mutex_lock(&n42_wt_lock);
	ctx->report = kvzalloc(N42_WT_REPORT_SIZE, GFP_KERNEL);
	if (!ctx->report) {
		mutex_unlock(&n42_wt_lock);
		return -ENOMEM;
	}
	ctx->report_cap = N42_WT_REPORT_SIZE;
	device_lock(audit_parent);
	device_lock(audit_child);
	ret = apple_sftl_block_exec(audit_child, n42_install_op, c);
	device_unlock(audit_child);
	device_unlock(audit_parent);
	kvfree(n42_wt_report);
	n42_wt_report = ctx->report;
	n42_wt_report_len = ctx->report_len;
	pr_info("n42_sftl install %s: %s (rc=%d)\n", c->op, ret ? "FAIL" : "PASS", ret);
	mutex_unlock(&n42_wt_lock);
	return ret ? ret : (ssize_t)count;
}

static ssize_t lwvm_install_write(struct file *file, const char __user *in, size_t count,
				  loff_t *pos)
{
	struct n42_wt_ctx ctx = {};
	struct n42_install_cmd c = { .w = &ctx };
	char cmd[256], pre[65], bg[37], rg[37];

	if (!capable(CAP_SYS_ADMIN))
		return -EPERM;
	if (!count || count >= sizeof(cmd))
		return -EINVAL;
	if (copy_from_user(cmd, in, count))
		return -EFAULT;
	cmd[count] = '\0';
	if (sscanf(strim(cmd), "%64s %u %u %u %36s %u %u %u %36s", pre, &c.spec.boot_number,
		   &c.spec.boot_first, &c.spec.boot_chunks, bg, &c.spec.root_number,
		   &c.spec.root_first, &c.spec.root_chunks, rg) != 9 ||
	    strlen(pre) != 64 || hex2bin(c.pre, pre, SHA256_DIGEST_SIZE) ||
	    uuid_parse(bg, (uuid_t *)c.spec.boot_guid) || uuid_parse(rg, (uuid_t *)c.spec.root_guid))
		return -EINVAL;
	strscpy(c.op, "install", sizeof(c.op));
	return n42_install_run(&c, count);
}

static ssize_t install_ctl_write(struct file *file, const char __user *in, size_t count,
				 loff_t *pos)
{
	struct n42_wt_ctx ctx = {};
	struct n42_install_cmd c = { .w = &ctx };
	char cmd[128];
	int n;

	if (!capable(CAP_SYS_ADMIN))
		return -EPERM;
	if (!count || count >= sizeof(cmd))
		return -EINVAL;
	if (copy_from_user(cmd, in, count))
		return -EFAULT;
	cmd[count] = '\0';
	if (!strncmp(strim(cmd), "fix ", 4)) {
		char pre[65];

		if (sscanf(strim(cmd), "fix %64s", pre) != 1 || strlen(pre) != 64 ||
		    hex2bin(c.pre, pre, SHA256_DIGEST_SIZE))
			return -EINVAL;
		strscpy(c.op, "fix", sizeof(c.op));
		return n42_install_run(&c, count);
	}
	n = sscanf(strim(cmd), "%11s %i", c.op, &c.arg);
	if (n < 1 || !strcmp(c.op, "install") || !strcmp(c.op, "fix") ||
	    ((!strcmp(c.op, "pad") || !strcmp(c.op, "show")) && n != 2))
		return -EINVAL;
	return n42_install_run(&c, count);
}

static const struct file_operations lwvm_install_fops = {
	.owner = THIS_MODULE,
	.read = write_test_read,
	.write = lwvm_install_write,
	.llseek = default_llseek,
};

static const struct file_operations install_ctl_fops = {
	.owner = THIS_MODULE,
	.read = write_test_read,
	.write = install_ctl_write,
	.llseek = default_llseek,
};
#endif /* CONFIG_MTD_APPLE_SFTL_N42_RECLAIM_TEST (install) */
#endif /* CONFIG_MTD_APPLE_SFTL_N42_WRITE_TEST */

static int __init n42_map_audit_init(void)
{
	static_assert(sizeof(struct ppns_record) == 16 + 16448);
	if (!of_machine_is_compatible("apple,n42ap"))
		return 0;
	audit_parent = bus_find_device(&platform_bus_type, NULL, NULL, match_controller);
	if (!audit_parent)
		return 0;
	audit_child = bus_find_device(&platform_bus_type, NULL, audit_parent, match_child);
	if (!audit_child) {
		put_device(audit_parent);
		audit_parent = NULL;
		return 0;
	}
	audit_dir = debugfs_create_dir("n42_sftl", NULL);
	if (IS_ERR_OR_NULL(audit_dir)) {
		put_device(audit_child);
		put_device(audit_parent);
		audit_child = NULL;
		audit_parent = NULL;
		return PTR_ERR_OR_ZERO(audit_dir);
	}
	debugfs_create_file("audit", 0400, audit_dir, NULL, &audit_fops);
	debugfs_create_file("vfl.ppns", 0400, audit_dir,
			    (void *)(uintptr_t)N42_STREAM_VFL, &ppns_stream_fops);
	debugfs_create_file("context.ppns", 0400, audit_dir,
			    (void *)(uintptr_t)N42_STREAM_CONTEXT, &ppns_stream_fops);
	debugfs_create_file("summaries.ppns", 0400, audit_dir,
			    (void *)(uintptr_t)N42_STREAM_SUMMARIES, &ppns_stream_fops);
	debugfs_create_file("journal.ppns", 0400, audit_dir,
			    (void *)(uintptr_t)N42_STREAM_JOURNAL, &ppns_stream_fops);
	debugfs_create_u32("journal_skip", 0600, audit_dir, &journal_skip);
	debugfs_create_u32("journal_limit", 0600, audit_dir, &journal_limit);
#if IS_ENABLED(CONFIG_MTD_APPLE_SFTL_N42_WRITE_TEST)
	debugfs_create_u32("write_fence_start", 0600, audit_dir, &write_fence_start);
	debugfs_create_u32("write_fence_end", 0600, audit_dir, &write_fence_end);
	debugfs_create_u32("write_count", 0600, audit_dir, &write_count);
	debugfs_create_u32("write_seed", 0600, audit_dir, &write_seed);
	debugfs_create_u32("verify_lba_start", 0600, audit_dir, &verify_lba_start);
	debugfs_create_file("write_test", 0600, audit_dir, NULL, &write_test_fops);
	debugfs_create_file("verify_test", 0400, audit_dir, NULL, &verify_test_fops);
#endif
#if IS_ENABLED(CONFIG_MTD_APPLE_SFTL_N42_CLOSE_TEST)
	debugfs_create_u32("close_block", 0600, audit_dir, &close_block);
	debugfs_create_u32("close_written", 0600, audit_dir, &close_written);
	debugfs_create_u64("close_base", 0600, audit_dir, &close_base);
	debugfs_create_file("close_test", 0600, audit_dir, NULL, &close_test_fops);
	debugfs_create_file("cold_verify", 0400, audit_dir, NULL, &cold_verify_fops);
#endif
#if IS_ENABLED(CONFIG_MTD_APPLE_SFTL_N42_CHECKPOINT_TEST)
	debugfs_create_file("checkpoint_test", 0600, audit_dir, NULL, &checkpoint_test_fops);
#endif
#if IS_ENABLED(CONFIG_MTD_APPLE_SFTL_N42_FS_TEST)
	debugfs_create_file("lwvm_create", 0600, audit_dir, NULL, &lwvm_create_fops);
#endif
#if IS_ENABLED(CONFIG_MTD_APPLE_SFTL_N42_RECLAIM_TEST)
	debugfs_create_file("reclaim_test", 0600, audit_dir, NULL, &reclaim_test_fops);
	debugfs_create_file("lwvm_plan", 0600, audit_dir, NULL, &lwvm_plan_fops);
	debugfs_create_file("lwvm_install", 0600, audit_dir, NULL, &lwvm_install_fops);
	debugfs_create_file("install_ctl", 0600, audit_dir, NULL, &install_ctl_fops);
#endif
	return 0;
}

static void __exit n42_map_audit_exit(void)
{
	if (!audit_child)
		return;
	debugfs_remove_recursive(audit_dir);
#if IS_ENABLED(CONFIG_MTD_APPLE_SFTL_N42_WRITE_TEST)
	mutex_lock(&n42_wt_lock);
	kvfree(n42_wt_report);
	n42_wt_report = NULL;
	n42_wt_report_len = 0;
	mutex_unlock(&n42_wt_lock);
#endif
	mutex_lock(&audit_cache_lock);
	kvfree(audit_cache);
	audit_cache = NULL;
	mutex_unlock(&audit_cache_lock);
	put_device(audit_child);
	put_device(audit_parent);
}

late_initcall(n42_map_audit_init);
module_exit(n42_map_audit_exit);
MODULE_DESCRIPTION("Read-only iPhone 5 (N42) SFTL/VFL state audit and PPNS capture");
MODULE_LICENSE("GPL");
