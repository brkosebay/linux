/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_MTD_APPLE_PPN_H
#define _LINUX_MTD_APPLE_PPN_H

#include <linux/types.h>

struct device;
struct apple_ppn_access;

#define APPLE_PPN_PAGE_SIZE 16384
#define APPLE_PPN_OOB_SIZE 64

/* One page of a program_pages call. ret is set by the provider. */
struct apple_ppn_program {
	unsigned int bus, cau, block, page;
	const u8 *data, *oob;
	int ret;
};

/* All buffers have canonical data/OOB layout, including context reads. */
struct apple_ppn_ops {
	/* Success means the complete page and metadata passed exact readback,
	 * or, while status_only() is true, that the package reported the
	 * program good (as iOS's PPNVFL judges it).
	 */
	int (*program_page)(void *priv, unsigned int bus, unsigned int cau,
			    unsigned int block, unsigned int page,
			    const u8 *data, const u8 *oob);
	int (*read_page)(void *priv, unsigned int bus, unsigned int cau,
			 unsigned int block, unsigned int page, bool context,
			 u8 *data, u8 *oob, u8 *status);
	/* Optional. Caller owns the complete physical erase extent in all views.
	 * Success means one normal-view CAU/block was erased and every byte
	 * of data and OOB read back blank. On failure the extent may have
	 * changed and must not be returned to the allocator.
	 */
	int (*erase_block)(void *priv, unsigned int bus, unsigned int cau,
			   unsigned int block);
	/* Optional, read at every use. True: program and erase are judged by
	 * the package's status alone, with no read-back (the provider's
	 * verify switch is off). The caller then also skips its own blank
	 * check after an erase. NULL: false.
	 */
	bool (*status_only)(void *priv);
	/* Optional. @n pages, each programmed as program_page would, with
	 * the same meaning of success. Pages on one bus go in array order;
	 * the buses may run at the same time. Every page's ret is set; after a
	 * failure on a bus its later pages are not attempted (-ECANCELED).
	 * Returns 0, or the error of the first failed page in array order.
	 */
	int (*program_pages)(void *priv, struct apple_ppn_program *pages,
			     unsigned int n);
};

struct apple_ppn {
	struct device *dev;
	const struct apple_ppn_ops *ops;
	void *priv;
	u16 buses;
	u16 caus;
	u16 blocks;
	u16 pages;
	/* Shared by all raw writers on media also exposed through SFTL. */
	struct apple_ppn_access *access;
};

#endif
