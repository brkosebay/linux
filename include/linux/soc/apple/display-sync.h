/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Frame boundaries of the Apple A9 display pipe, for the touch controller's
 * display sync while the panel runs above its stock refresh rate.
 */
#ifndef __LINUX_SOC_APPLE_DISPLAY_SYNC_H
#define __LINUX_SOC_APPLE_DISPLAY_SYNC_H

#include <linux/ktime.h>
#include <linux/types.h>

struct apple_display_sync_client {
	/*
	 * A frame boundary, in hard interrupt context. Only called while the
	 * last rate() had num > den.
	 */
	void (*vblank)(struct apple_display_sync_client *client, ktime_t now);
	/*
	 * The refresh rate, in process context; also called at registration.
	 * num == 0: the pixel clock is about to change, the display's own
	 * sync is not usable until the next call. num == den: stock rate, the
	 * display's sync is the one the touch controller expects. num > den:
	 * the panel runs num / den times faster and one frame takes frame_ns.
	 */
	void (*rate)(struct apple_display_sync_client *client, u32 num, u32 den,
		     u32 frame_ns);
};

int apple_display_sync_register(struct apple_display_sync_client *client);
void apple_display_sync_unregister(struct apple_display_sync_client *client);

#endif
