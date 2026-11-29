/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _APPLE_SEP_A9_INTERNAL_H
#define _APPLE_SEP_A9_INTERNAL_H

#include <linux/types.h>

/*
 * In-kernel SBIO bridge used by the A9 Mesa sensor driver.  The caller never
 * sees endpoint IDs, OOL buffers or mailbox tags: those remain owned by
 * sep-a9 and the same cfg_lock/GenericTransfer engine as debugfs xfer.
 */
int apple_sep_a9_sbio_transfer(u8 command, const void *input, size_t input_len,
			       void *output, size_t output_capacity,
			       size_t *output_len, u32 *sep_status);

/*
 * One unsolicited SBIO service word.  The SEP transport owns the queue; Mesa
 * may pop it only from process context, after SBIO has been selected.  There
 * is no payload pointer: the service word itself carries the complete event.
 */
struct apple_sep_a9_notification {
	u64 sequence;
	u32 data;
	u16 value;
	u8 tag;
};

int apple_sep_a9_sbio_next_notification(
	struct apple_sep_a9_notification *notification);

#endif /* _APPLE_SEP_A9_INTERNAL_H */
