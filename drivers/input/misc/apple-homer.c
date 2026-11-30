// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Apple "Homer" solid-state Home button controller (iPhone 7 / 7 Plus)
 *
 * Homer is a small STM32 microcontroller behind UART7. It samples the
 * button's position sensor over I2C: two channels whose sum drops when the
 * button is pushed in. Its firmware and calibration live in its own flash
 * and are written by Apple's restore, never at boot. After reset it sits in
 * a loader that speaks the STM32 serial bootloader protocol and has to be
 * told to jump to the firmware.
 *
 * The firmware talks Apple's "HID transport over UART": framed packets with
 * get and set report requests from the host, and input reports from the
 * controller.
 *
 * The controller does not decide the press. It sends every sample to the
 * haptics FPGA over SPI, and on iOS the press is decided behind that (which
 * needs the FPGA and the AOP). Here the host reads the samples instead,
 * either by polling report 0x20 on interface 1 or from the controller's
 * sample stream (report 0x51, input report 0x50), tracks the resting level
 * and turns a drop below it into KEY_HOMEPAGE, and the depth of the drop
 * into ABS_PRESSURE on a second input device.
 *
 * Report 0x23 on interface 2 is not a force: it is the sensor's temperature
 * in degrees Celsius, with a trip and a release limit the controller checks
 * itself (72 and 57 by default). It is shown in sysfs and never changed.
 *
 * The firmware starts with its sensor asleep and no sample clock. On iOS the
 * haptics FPGA's side wakes it through a wake line; here the host starts
 * sampling itself through interface 1: sensor on (report 0x15), samples per
 * temperature reading (0x44), sample period (0x43).
 *
 * The click is not made here.
 */

#include <linux/completion.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/kstrtox.h>
#include <linux/ktime.h>
#include <linux/math.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_irq.h>
#include <linux/seq_file.h>
#include <linux/serdev.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/sysfs.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

/* Values of the "Config" entry of Apple's firmware image for this controller */
#define HOMER_BL_BAUD			1000000
#define HOMER_APP_BAUD			2000000
#define HOMER_CHIP_BOOT_MS		50
#define HOMER_FW_BOOT_MS		50
#define HOMER_BREAK_US			300
#define HOMER_WAKE_DELAY_US		800
/* Its "Jump" entry: where the firmware starts in the controller's flash */
#define HOMER_FW_ADDRESS		0x08001000

/* Apple holds reset for this long, and gives each reply a second */
#define HOMER_RESET_MS			100
#define HOMER_TIMEOUT_MS		1000
#define HOMER_BOOT_TRIES		5
#define HOMER_XFER_TRIES		3

/* STM32 serial bootloader protocol */
#define STMB_SYNC			0x7f
#define STMB_ACK			0x79
#define STMB_CMD_GET			0x00
#define STMB_CMD_GO			0x21

/* HID transport framing */
#define HOMER_SYNC			0x0f
#define HOMER_HDR_LEN			6
#define HOMER_MAX_PAYLOAD		0x15e
#define HOMER_MAX_DATA			60	/* largest report this driver moves */
#define HOMER_XFER_HOST			0x80
#define HOMER_TYPE_SET			1
#define HOMER_TYPE_GET			2

/*
 * Interface 1 is diagnostics and sampling control. The firmware boots with
 * the sensor's front end asleep (mode 0) and its sample timer stopped.
 */
#define HOMER_IFACE_CONTROL		1
#define HOMER_REPORT_AFE_MODE		0x15	/* u8: 1 on, 2 off */
#define HOMER_REPORT_SCAN_PERIOD	0x43	/* le16 us: 0 stops, else >= 125, needs mode 1 */
#define HOMER_REPORT_SCAN_DIVIDER	0x44	/* le16, 0 or >= 4: a temperature reading every (n - 1) samples */
#define HOMER_REPORT_SAMPLE		0x20	/* get: s16 channel 0, channel 1, corrected sum */
#define HOMER_REPORT_FRAME_MODE		0x51	/* u8: stream every sample as input report 0x50 */
#define HOMER_REPORT_FRAME		0x50	/* input: mode, record size, count, records */
#define HOMER_FRAME_RECORD		13	/* u8 seq, s16 ch0, ch1, u16 temp raw, aux, s16 sum, u16 temp median */
#define HOMER_FRAME_SUM_OFFSET		9
#define HOMER_AFE_ON			1
#define HOMER_SCAN_PERIOD_MIN		125
#define HOMER_SCAN_DIVIDER_MIN		4

/*
 * Interface 2 is the temperature monitor. The names keep the first reading
 * of the firmware, in which the value was taken for the button's force.
 */
#define HOMER_IFACE_BUTTON		2
#define HOMER_REPORT_FORCE		0x23	/* s8 degrees Celsius, u8 reading counter */
#define HOMER_REPORT_RELEASE_THRESHOLD	0x24	/* s8: over-temperature ends below this */
#define HOMER_REPORT_PRESS_THRESHOLD	0x25	/* s8: over-temperature starts above this */
#define HOMER_REPORT_BUTTON_ENABLE	0x26	/* bool: check the limits */
#define HOMER_REPORT_FORCE_STREAM	0x27	/* bool: send 0x23 with every reading */

#define HOMER_SOURCE_NONE		0
#define HOMER_SOURCE_POLL		1
#define HOMER_SOURCE_FRAMES		2
#define HOMER_BASE_SHIFT		8	/* fixed point of the resting level */
#define HOMER_HELD_MAX_MS		30000

/* Raw frame log in debugfs */
#define HOMER_LOG_ENTRIES		1024
#define HOMER_LOG_BYTES			48

static unsigned int scan_period_us = 2000;
module_param(scan_period_us, uint, 0444);
MODULE_PARM_DESC(scan_period_us, "Sensor sample period in microseconds (>= 125; 0 leaves sampling to the wake line)");

static unsigned int scan_divider = 500;
module_param(scan_divider, uint, 0444);
MODULE_PARM_DESC(scan_divider, "Controller report 0x44 (>= 4): one temperature reading every (scan_divider - 1) samples");

static unsigned int press_source = HOMER_SOURCE_POLL;
module_param(press_source, uint, 0444);
MODULE_PARM_DESC(press_source, "Where the press comes from: 0 nowhere, 1 polled report 0x20, 2 the controller's sample stream (report 0x51; stops the temperature reports)");

static unsigned int poll_ms = 20;
module_param(poll_ms, uint, 0644);
MODULE_PARM_DESC(poll_ms, "Poll interval for press_source=1 in milliseconds");

static int press_delta = 16;
module_param(press_delta, int, 0644);
MODULE_PARM_DESC(press_delta, "Pressed when the sample sum is this far from its resting level (negative: the other direction)");

static int release_delta = 9;
module_param(release_delta, int, 0644);
MODULE_PARM_DESC(release_delta, "Released when the sample sum is closer than this to its resting level");

static unsigned int press_debounce = 2;
module_param(press_debounce, uint, 0644);
MODULE_PARM_DESC(press_debounce, "Values in a row beyond a threshold before the state changes");

static unsigned int baseline_shift = 7;
module_param(baseline_shift, uint, 0644);
MODULE_PARM_DESC(baseline_shift, "The resting level follows the sum by 1/2^n of the difference per value, while not pressed");

struct homer_log_entry {
	u64 ns;
	u16 len;
	char dir;
	u8 data[HOMER_LOG_BYTES];
};

struct apple_homer {
	struct serdev_device *serdev;
	struct input_dev *input;
	struct input_dev *force_input;
	struct gpio_desc *reset;
	struct gpio_desc *bootstrap;
	struct work_struct reboot_work;
	struct dentry *debugfs;
	int irq;

	/* Serialises control transfers and controller restarts */
	struct mutex lock;
	u8 last_status;
	char dbg_result[256];

	/* Protects everything below, shared with the receive path */
	spinlock_t rx_lock;
	bool app_mode;

	/* Bootloader replies */
	u8 bl_buf[32];
	unsigned int bl_len;
	wait_queue_head_t bl_wait;

	/* Frame parser, only touched by the receive path */
	u8 hdr[HOMER_HDR_LEN];
	u8 payload[HOMER_MAX_PAYLOAD + 1];
	unsigned int pos;
	unsigned int len;

	/* Control transfer in flight */
	bool waiting;
	u8 xfer_id;
	u8 xfer_iface;
	u8 resp[HOMER_MAX_DATA + 4];
	unsigned int resp_len;
	struct completion resp_done;

	s8 press;
	s8 release;
	s8 force;
	bool pressed;

	/* Press detection on the sample sum */
	struct delayed_work poll_work;
	bool have_base;
	int base;		/* resting level << HOMER_BASE_SHIFT */
	int sum;
	int depth;
	unsigned int run;
	unsigned long pressed_since;
	unsigned long samples;
	unsigned long poll_errors;

	/* Receive statistics, for debugfs */
	unsigned long rx_bytes;
	unsigned long rx_junk;
	unsigned long rx_frames;
	unsigned long rx_hdr_errors;
	unsigned long rx_csum_errors;
	unsigned long rx_force_reports;
	unsigned long rx_counter_gaps;
	u8 last_counter;

	/* Raw frame log; log_lock nests inside rx_lock */
	spinlock_t log_lock;
	struct homer_log_entry *log;
	unsigned int log_head;
};

static u8 homer_sum(const u8 *buf, size_t len)
{
	u8 sum = 0;

	while (len--)
		sum += *buf++;

	return sum;
}

/*
 * Record raw bytes, in two pieces so a frame's header and payload can go in
 * one entry. Safe in any context; never prints.
 */
static void homer_log2(struct apple_homer *homer, char dir, const u8 *a,
		       size_t alen, const u8 *b, size_t blen)
{
	struct homer_log_entry *e;
	unsigned long flags;
	size_t n;

	if (!homer->log)
		return;

	spin_lock_irqsave(&homer->log_lock, flags);
	e = &homer->log[homer->log_head++ % HOMER_LOG_ENTRIES];
	e->ns = ktime_get_ns();
	e->dir = dir;
	e->len = min_t(size_t, alen + blen, U16_MAX);
	n = min_t(size_t, alen, HOMER_LOG_BYTES);
	if (n)
		memcpy(e->data, a, n);
	if (blen && n < HOMER_LOG_BYTES)
		memcpy(e->data + n, b, min_t(size_t, blen, HOMER_LOG_BYTES - n));
	spin_unlock_irqrestore(&homer->log_lock, flags);
}

static void homer_log(struct apple_homer *homer, char dir, const u8 *buf,
		      size_t len)
{
	homer_log2(homer, dir, buf, len, NULL, 0);
}

static void homer_set_mode(struct apple_homer *homer, bool app_mode)
{
	unsigned long flags;

	spin_lock_irqsave(&homer->rx_lock, flags);
	homer->app_mode = app_mode;
	homer->bl_len = 0;
	homer->pos = 0;
	spin_unlock_irqrestore(&homer->rx_lock, flags);
}

static int homer_write(struct apple_homer *homer, const u8 *buf, size_t len)
{
	ssize_t ret;

	homer_log(homer, READ_ONCE(homer->app_mode) ? 'T' : 't', buf, len);

	ret = serdev_device_write(homer->serdev, buf, len,
				  msecs_to_jiffies(HOMER_TIMEOUT_MS));
	if (ret < 0)
		return ret;
	if (ret != len)
		return -EIO;

	serdev_device_wait_until_sent(homer->serdev,
				      msecs_to_jiffies(HOMER_TIMEOUT_MS));
	return 0;
}

/* The controller tolerates no baud rate error worth the name */
static int homer_set_baud(struct apple_homer *homer, unsigned int baud)
{
	unsigned int actual = serdev_device_set_baudrate(homer->serdev, baud);

	if (abs_diff(actual, baud) > baud / 50)
		return dev_err_probe(&homer->serdev->dev, -EINVAL,
				     "UART gives %u baud instead of %u\n",
				     actual, baud);
	return 0;
}

/* Bootloader */

static int homer_bl_read(struct apple_homer *homer, u8 *buf, unsigned int len)
{
	unsigned long flags;

	if (!wait_event_timeout(homer->bl_wait,
				READ_ONCE(homer->bl_len) >= len,
				msecs_to_jiffies(HOMER_TIMEOUT_MS)))
		return -ETIMEDOUT;

	spin_lock_irqsave(&homer->rx_lock, flags);
	memcpy(buf, homer->bl_buf, len);
	homer->bl_len -= len;
	memmove(homer->bl_buf, homer->bl_buf + len, homer->bl_len);
	spin_unlock_irqrestore(&homer->rx_lock, flags);

	return 0;
}

static int homer_bl_ack(struct apple_homer *homer)
{
	u8 ack;
	int ret;

	ret = homer_bl_read(homer, &ack, 1);
	if (ret)
		return ret;

	return ack == STMB_ACK ? 0 : -EIO;
}

static int homer_bl_command(struct apple_homer *homer, u8 command)
{
	u8 buf[2] = { command, ~command };
	int ret;

	ret = homer_write(homer, buf, sizeof(buf));
	if (ret)
		return ret;

	return homer_bl_ack(homer);
}

static int homer_bl_sync(struct apple_homer *homer)
{
	u8 sync = STMB_SYNC;
	int ret;

	ret = homer_write(homer, &sync, 1);
	if (ret)
		return ret;

	return homer_bl_ack(homer);
}

static int homer_bl_get_version(struct apple_homer *homer, u8 *version)
{
	u8 count, discard;
	int ret;

	ret = homer_bl_command(homer, STMB_CMD_GET);
	if (ret)
		return ret;

	/* Count of command bytes that follow the version, then the version */
	ret = homer_bl_read(homer, &count, 1);
	if (ret)
		return ret;
	ret = homer_bl_read(homer, version, 1);
	if (ret)
		return ret;

	while (count--) {
		ret = homer_bl_read(homer, &discard, 1);
		if (ret)
			return ret;
	}

	return homer_bl_ack(homer);
}

static int homer_bl_go(struct apple_homer *homer, u32 address)
{
	u8 buf[5];
	int ret;

	ret = homer_bl_command(homer, STMB_CMD_GO);
	if (ret)
		return ret;

	buf[0] = address >> 24;
	buf[1] = address >> 16;
	buf[2] = address >> 8;
	buf[3] = address;
	buf[4] = buf[0] ^ buf[1] ^ buf[2] ^ buf[3];

	ret = homer_write(homer, buf, sizeof(buf));
	if (ret)
		return ret;

	return homer_bl_ack(homer);
}

/* HID transport */

/* Called with rx_lock held: a temperature reading */
static void homer_report_force(struct apple_homer *homer, s8 force, u8 counter)
{
	if (homer->rx_force_reports++ && counter != (u8)(homer->last_counter + 1))
		homer->rx_counter_gaps++;
	homer->last_counter = counter;
	homer->force = force;
}

/*
 * One value of the controller's sample sum (channel 0 + channel 1 - offset).
 * Pushing the button moves it away from its resting level, downwards on the
 * phones measured so far. The resting level follows the sum slowly while
 * the button is up, and is taken anew if a press never ends. Called with
 * rx_lock held.
 */
static void homer_sample(struct apple_homer *homer, int sum)
{
	unsigned int shift = min(baseline_shift, 16U);
	int press = READ_ONCE(press_delta);
	int release = READ_ONCE(release_delta);
	bool pressed = homer->pressed;
	int depth;

	homer->samples++;
	homer->sum = sum;

	if (!homer->have_base) {
		homer->base = sum * (1 << HOMER_BASE_SHIFT);
		homer->have_base = true;
	}

	depth = (homer->base >> HOMER_BASE_SHIFT) - sum;
	if (press < 0) {
		depth = -depth;
		press = -press;
		release = -release;
	}
	homer->depth = depth;

	if (pressed ? depth < release : depth > press)
		homer->run++;
	else
		homer->run = 0;

	if (homer->run >= max(READ_ONCE(press_debounce), 1U)) {
		pressed = !pressed;
		homer->run = 0;
		homer->pressed_since = jiffies;
	}

	if (!pressed) {
		homer->base += ((sum * (1 << HOMER_BASE_SHIFT)) - homer->base) >> shift;
	} else if (time_after(jiffies, homer->pressed_since +
			      msecs_to_jiffies(HOMER_HELD_MAX_MS))) {
		/* Not a finger: the resting level has moved */
		homer->base = sum * (1 << HOMER_BASE_SHIFT);
		pressed = false;
	}

	input_report_abs(homer->force_input, ABS_PRESSURE, clamp(depth, 0, 255));
	input_sync(homer->force_input);

	if (pressed == homer->pressed)
		return;

	homer->pressed = pressed;
	input_report_key(homer->input, KEY_HOMEPAGE, pressed);
	input_sync(homer->input);
}

/* Called with rx_lock held: ten samples; their mean is one value */
static void homer_report_frame(struct apple_homer *homer, const u8 *data,
			       unsigned int len)
{
	unsigned int count, i;
	int total = 0;

	if (len < 3 || data[1] != HOMER_FRAME_RECORD || !data[2])
		return;

	count = min_t(unsigned int, data[2], (len - 3) / HOMER_FRAME_RECORD);
	if (!count)
		return;

	for (i = 0; i < count; i++) {
		const u8 *rec = data + 3 + i * HOMER_FRAME_RECORD +
				HOMER_FRAME_SUM_OFFSET;

		total += (s16)(rec[0] | rec[1] << 8);
	}

	homer_sample(homer, total / (int)count);
}

/* Called with rx_lock held; payload is type, status, report, data */
static void homer_handle_frame(struct apple_homer *homer)
{
	const u8 *payload = homer->payload;
	unsigned int len = homer->len;
	u8 iface = homer->hdr[1];
	u8 xfer_id = homer->hdr[2];

	if (len < 3)
		return;

	/* A reply repeats the request's type; an input report has none */
	if (payload[0]) {
		if (!homer->waiting || iface != homer->xfer_iface ||
		    (xfer_id ^ homer->xfer_id) & ~HOMER_XFER_HOST)
			return;

		homer->resp_len = min_t(unsigned int, len, sizeof(homer->resp));
		memcpy(homer->resp, payload, homer->resp_len);
		homer->waiting = false;
		complete(&homer->resp_done);
		return;
	}

	if (iface == HOMER_IFACE_BUTTON && payload[1] == 0 &&
	    payload[2] == HOMER_REPORT_FORCE && len >= 5)
		homer_report_force(homer, payload[3], payload[4]);
	else if (iface == HOMER_IFACE_CONTROL && payload[1] == 0 &&
		 payload[2] == HOMER_REPORT_FRAME &&
		 press_source == HOMER_SOURCE_FRAMES)
		homer_report_frame(homer, payload + 3, len - 3);
}

/* Called with rx_lock held */
static void homer_parse(struct apple_homer *homer, u8 byte)
{
	if (homer->pos == 0 && byte != HOMER_SYNC) {
		homer->rx_junk++;
		return;
	}

	if (homer->pos < HOMER_HDR_LEN) {
		homer->hdr[homer->pos++] = byte;
		if (homer->pos < HOMER_HDR_LEN)
			return;

		homer->len = homer->hdr[3] << 8 | homer->hdr[4];
		if (homer_sum(homer->hdr, HOMER_HDR_LEN) ||
		    homer->len > HOMER_MAX_PAYLOAD) {
			homer->rx_hdr_errors++;
			homer_log(homer, 'H', homer->hdr, HOMER_HDR_LEN);
			homer->pos = 0;
		}
		return;
	}

	/* The payload is followed by one byte that brings its sum to zero */
	homer->payload[homer->pos++ - HOMER_HDR_LEN] = byte;
	if (homer->pos <= HOMER_HDR_LEN + homer->len)
		return;

	if (!homer_sum(homer->payload, homer->len + 1)) {
		homer->rx_frames++;
		homer_log2(homer, 'R', homer->hdr, HOMER_HDR_LEN,
			   homer->payload, homer->len + 1);
		homer_handle_frame(homer);
	} else {
		homer->rx_csum_errors++;
		homer_log2(homer, 'C', homer->hdr, HOMER_HDR_LEN,
			   homer->payload, homer->len + 1);
	}
	homer->pos = 0;
}

static size_t homer_receive_buf(struct serdev_device *serdev, const u8 *data,
				size_t count)
{
	struct apple_homer *homer = serdev_device_get_drvdata(serdev);
	unsigned long flags;
	bool app_mode;
	size_t i;

	spin_lock_irqsave(&homer->rx_lock, flags);
	homer->rx_bytes += count;
	app_mode = homer->app_mode;
	if (app_mode) {
		for (i = 0; i < count; i++)
			homer_parse(homer, data[i]);
	} else {
		size_t room = sizeof(homer->bl_buf) - homer->bl_len;
		size_t n = min(count, room);

		homer_log(homer, 'r', data, count);
		memcpy(homer->bl_buf + homer->bl_len, data, n);
		homer->bl_len += n;
	}
	spin_unlock_irqrestore(&homer->rx_lock, flags);

	if (!app_mode)
		wake_up(&homer->bl_wait);

	return count;
}

static const struct serdev_device_ops homer_serdev_ops = {
	.receive_buf = homer_receive_buf,
	.write_wakeup = serdev_device_write_wakeup,
};

/* A break wakes the controller's UART; Apple sends one before every packet */
static void homer_wake(struct apple_homer *homer)
{
	homer_log(homer, 'W', NULL, 0);
	serdev_device_break_ctl(homer->serdev, -1);
	usleep_range(HOMER_BREAK_US, HOMER_BREAK_US + 100);
	serdev_device_break_ctl(homer->serdev, 0);
	usleep_range(HOMER_WAKE_DELAY_US, HOMER_WAKE_DELAY_US + 200);
}

/*
 * One get or set report. For a set, @len bytes of @data are sent. For a get,
 * up to @len bytes of the reply's data, after the report number, are copied
 * to @data; with @actual the reply may be shorter and its length is returned
 * there, without it the reply must hold @len bytes. The controller's status
 * byte is left in last_status; a nonzero status gives -EIO. Called with the
 * lock held.
 */
static int homer_xfer(struct apple_homer *homer, u8 iface, u8 type, u8 report,
		      u8 *data, unsigned int len, unsigned int *actual)
{
	unsigned int out_len = type == HOMER_TYPE_SET ? len : 0;
	unsigned int payload_len = out_len + 3;
	u8 frame[HOMER_HDR_LEN + 3 + HOMER_MAX_DATA + 1];
	unsigned int got = 0;
	unsigned long flags;
	unsigned int try;
	int ret = 0;

	if (len > HOMER_MAX_DATA)
		return -EINVAL;

	homer->xfer_id = (homer->xfer_id + 1) | HOMER_XFER_HOST;
	homer->last_status = 0xff;

	frame[0] = HOMER_SYNC;
	frame[1] = iface;
	frame[2] = homer->xfer_id;
	frame[3] = payload_len >> 8;
	frame[4] = payload_len;
	frame[5] = -homer_sum(frame, 5);
	frame[6] = type;
	frame[7] = 0;
	frame[8] = report;
	if (out_len)
		memcpy(frame + 9, data, out_len);
	frame[HOMER_HDR_LEN + payload_len] =
		-homer_sum(frame + HOMER_HDR_LEN, payload_len);

	for (try = 0; try < HOMER_XFER_TRIES; try++) {
		spin_lock_irqsave(&homer->rx_lock, flags);
		homer->xfer_iface = iface;
		homer->waiting = true;
		reinit_completion(&homer->resp_done);
		spin_unlock_irqrestore(&homer->rx_lock, flags);

		homer_wake(homer);
		ret = homer_write(homer, frame, HOMER_HDR_LEN + payload_len + 1);
		if (ret)
			break;

		if (wait_for_completion_timeout(&homer->resp_done,
				msecs_to_jiffies(HOMER_TIMEOUT_MS))) {
			ret = 0;
			break;
		}
		ret = -ETIMEDOUT;
	}

	spin_lock_irqsave(&homer->rx_lock, flags);
	homer->waiting = false;
	if (!ret) {
		if (homer->resp_len < 3 || homer->resp[2] != report) {
			ret = -EPROTO;
		} else {
			homer->last_status = homer->resp[1];
			got = homer->resp_len - 3;
			if (homer->resp[1])
				ret = -EIO;
		}
	}
	if (!ret && type == HOMER_TYPE_GET) {
		if (!actual && got < len)
			ret = -EPROTO;
		else
			memcpy(data, homer->resp + 3, min(got, len));
	}
	spin_unlock_irqrestore(&homer->rx_lock, flags);

	if (actual)
		*actual = ret ? 0 : min(got, len);

	return ret;
}

static int homer_get_u8(struct apple_homer *homer, u8 iface, u8 report,
			u8 *value)
{
	return homer_xfer(homer, iface, HOMER_TYPE_GET, report, value, 1, NULL);
}

static int homer_set_u8(struct apple_homer *homer, u8 iface, u8 report,
			u8 value)
{
	return homer_xfer(homer, iface, HOMER_TYPE_SET, report, &value, 1, NULL);
}

static int homer_set_u16(struct apple_homer *homer, u8 iface, u8 report,
			 u16 value)
{
	u8 buf[2] = { value, value >> 8 };	/* little-endian */

	return homer_xfer(homer, iface, HOMER_TYPE_SET, report, buf,
			  sizeof(buf), NULL);
}

/*
 * Start the controller's sampling from the host: sensor front end on, then
 * samples per temperature reading, then the sample period, which the firmware
 * refuses unless the front end is on. Called with the lock held.
 */
static int homer_start_scan(struct apple_homer *homer)
{
	struct device *dev = &homer->serdev->dev;
	u8 report;
	int ret;

	if (!scan_period_us)
		return 0;

	if (scan_period_us < HOMER_SCAN_PERIOD_MIN || scan_period_us > U16_MAX ||
	    scan_divider < HOMER_SCAN_DIVIDER_MIN || scan_divider > U16_MAX) {
		dev_warn(dev, "scan period %u us or divider %u out of range\n",
			 scan_period_us, scan_divider);
		return -EINVAL;
	}

	/*
	 * Status 3 on 0x15 means the sensor did not answer its power-on write
	 * (the firmware still records mode 1); on 0x43 it means mode is not 1
	 * or the period is too short.
	 */
	report = HOMER_REPORT_AFE_MODE;
	ret = homer_set_u8(homer, HOMER_IFACE_CONTROL, report, HOMER_AFE_ON);
	if (ret)
		goto err;
	report = HOMER_REPORT_SCAN_DIVIDER;
	ret = homer_set_u16(homer, HOMER_IFACE_CONTROL, report, scan_divider);
	if (ret)
		goto err;
	report = HOMER_REPORT_SCAN_PERIOD;
	ret = homer_set_u16(homer, HOMER_IFACE_CONTROL, report, scan_period_us);
	if (ret)
		goto err;

	/* RAM only in the controller; it stops the temperature reports */
	if (press_source == HOMER_SOURCE_FRAMES) {
		report = HOMER_REPORT_FRAME_MODE;
		ret = homer_set_u8(homer, HOMER_IFACE_CONTROL, report, 1);
		if (ret)
			goto err;
	}

	dev_dbg(dev, "sampling every %u us, a temperature reading every %u samples\n",
		scan_period_us, scan_divider - 1);
	return 0;

err:
	dev_warn(dev, "cannot start sampling: report %#04x: %d, controller status %u\n",
		 report, ret, homer->last_status);
	return ret;
}

static int homer_configure(struct apple_homer *homer)
{
	u8 press, release;
	int ret;

	/* The firmware's own temperature limits (72 and 57 degrees Celsius) */
	ret = homer_get_u8(homer, HOMER_IFACE_BUTTON,
			   HOMER_REPORT_PRESS_THRESHOLD, &press);
	if (ret)
		return ret;
	ret = homer_get_u8(homer, HOMER_IFACE_BUTTON,
			   HOMER_REPORT_RELEASE_THRESHOLD, &release);
	if (ret)
		return ret;

	homer->press = press;
	homer->release = release;

	ret = homer_set_u8(homer, HOMER_IFACE_BUTTON,
			   HOMER_REPORT_BUTTON_ENABLE, 1);
	if (ret)
		return ret;
	ret = homer_set_u8(homer, HOMER_IFACE_BUTTON,
			   HOMER_REPORT_FORCE_STREAM, 1);
	if (ret)
		return ret;

	/* Without sampling the button stays silent, but the link is fine */
	homer_start_scan(homer);

	/* The controller restarted: take the resting level anew */
	spin_lock_irq(&homer->rx_lock);
	homer->have_base = false;
	homer->run = 0;
	spin_unlock_irq(&homer->rx_lock);

	return 0;
}

/* Reset the controller and start its firmware. Called with the lock held. */
static int homer_boot_once(struct apple_homer *homer)
{
	struct device *dev = &homer->serdev->dev;
	u8 version;
	int ret;

	homer_set_mode(homer, false);
	ret = homer_set_baud(homer, HOMER_BL_BAUD);
	if (ret)
		return ret;
	ret = serdev_device_set_parity(homer->serdev, SERDEV_PARITY_EVEN);
	if (ret)
		return ret;

	gpiod_set_value_cansleep(homer->reset, 1);
	msleep(HOMER_RESET_MS);
	gpiod_set_value_cansleep(homer->reset, 0);
	msleep(HOMER_CHIP_BOOT_MS);

	/* Drop whatever the line picked up while the controller was in reset */
	homer_set_mode(homer, false);

	ret = homer_bl_sync(homer);
	if (ret)
		return dev_err_probe(dev, ret, "bootloader does not answer\n");

	ret = homer_bl_get_version(homer, &version);
	if (ret)
		return dev_err_probe(dev, ret, "cannot read the bootloader version\n");
	dev_dbg(dev, "bootloader version %#x\n", version);

	ret = homer_bl_go(homer, HOMER_FW_ADDRESS);
	if (ret)
		return dev_err_probe(dev, ret, "bootloader refused to start the firmware\n");

	ret = homer_set_baud(homer, HOMER_APP_BAUD);
	if (ret)
		return ret;
	ret = serdev_device_set_parity(homer->serdev, SERDEV_PARITY_NONE);
	if (ret)
		return ret;
	homer_set_mode(homer, true);
	msleep(HOMER_FW_BOOT_MS);

	ret = homer_configure(homer);
	if (ret)
		return dev_err_probe(dev, ret, "firmware does not answer (status %u)\n",
				     homer->last_status);

	return 0;
}

static int homer_boot(struct apple_homer *homer)
{
	unsigned int try;
	int ret;

	mutex_lock(&homer->lock);
	for (try = 0; try < HOMER_BOOT_TRIES; try++) {
		ret = homer_boot_once(homer);
		if (!ret)
			break;
	}
	if (ret)
		gpiod_set_value_cansleep(homer->reset, 1);
	mutex_unlock(&homer->lock);

	return ret;
}

/* press_source=1: read the latest sample and feed the press detection */
static void homer_poll_work(struct work_struct *work)
{
	struct apple_homer *homer =
		container_of(to_delayed_work(work), struct apple_homer, poll_work);
	unsigned int delay = clamp(READ_ONCE(poll_ms), 5U, 1000U);
	u8 buf[6];
	int ret;

	mutex_lock(&homer->lock);
	ret = homer_xfer(homer, HOMER_IFACE_CONTROL, HOMER_TYPE_GET,
			 HOMER_REPORT_SAMPLE, buf, sizeof(buf), NULL);
	mutex_unlock(&homer->lock);

	spin_lock_irq(&homer->rx_lock);
	if (ret)
		homer->poll_errors++;
	else
		homer_sample(homer, (s16)(buf[4] | buf[5] << 8));
	spin_unlock_irq(&homer->rx_lock);

	/* A controller that does not answer is not asked 50 times a second */
	schedule_delayed_work(&homer->poll_work,
			      msecs_to_jiffies(ret ? 1000 : delay));
}

static void homer_reboot_work(struct work_struct *work)
{
	struct apple_homer *homer =
		container_of(work, struct apple_homer, reboot_work);
	unsigned long flags;

	spin_lock_irqsave(&homer->rx_lock, flags);
	if (homer->pressed) {
		homer->pressed = false;
		input_report_key(homer->input, KEY_HOMEPAGE, 0);
		input_sync(homer->input);
	}
	spin_unlock_irqrestore(&homer->rx_lock, flags);

	/* Our own reset must not count as another one */
	if (homer->irq > 0)
		disable_irq(homer->irq);
	if (homer_boot(homer))
		dev_err(&homer->serdev->dev, "controller did not come back\n");
	if (homer->irq > 0)
		enable_irq(homer->irq);
}

/* The controller raises this line when it reset on its own */
static irqreturn_t homer_reset_irq(int irq, void *data)
{
	struct apple_homer *homer = data;

	dev_warn(&homer->serdev->dev, "controller reset itself\n");
	schedule_work(&homer->reboot_work);

	return IRQ_HANDLED;
}

/* Degrees Celsius, from the controller's last reading */
static ssize_t temperature_show(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	struct apple_homer *homer = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", READ_ONCE(homer->force));
}
static DEVICE_ATTR_RO(temperature);

/* The controller's over-temperature limits: "<start> <end>". Never written. */
static ssize_t temperature_limits_show(struct device *dev,
				       struct device_attribute *attr, char *buf)
{
	struct apple_homer *homer = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d %d\n", homer->press, homer->release);
}
static DEVICE_ATTR_RO(temperature_limits);

/* Sample sum, its resting level, and how far the button is pushed in */
static ssize_t deflection_show(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	struct apple_homer *homer = dev_get_drvdata(dev);
	int sum, base, depth;

	spin_lock_irq(&homer->rx_lock);
	sum = homer->sum;
	base = homer->base >> HOMER_BASE_SHIFT;
	depth = homer->depth;
	spin_unlock_irq(&homer->rx_lock);

	return sysfs_emit(buf, "%d %d %d\n", sum, base, depth);
}
static DEVICE_ATTR_RO(deflection);

static struct attribute *homer_attrs[] = {
	&dev_attr_temperature.attr,
	&dev_attr_temperature_limits.attr,
	&dev_attr_deflection.attr,
	NULL
};
ATTRIBUTE_GROUPS(homer);

/* debugfs: raw frames, statistics and a raw get/set report tool */

static int homer_frames_show(struct seq_file *s, void *unused)
{
	struct apple_homer *homer = s->private;
	struct homer_log_entry e;
	unsigned long flags;
	unsigned int head, i, n;
	u32 rem;
	u64 sec;

	spin_lock_irqsave(&homer->log_lock, flags);
	head = homer->log_head;
	spin_unlock_irqrestore(&homer->log_lock, flags);

	n = min_t(unsigned int, head, HOMER_LOG_ENTRIES);
	for (i = head - n; i != head; i++) {
		spin_lock_irqsave(&homer->log_lock, flags);
		e = homer->log[i % HOMER_LOG_ENTRIES];
		spin_unlock_irqrestore(&homer->log_lock, flags);

		sec = div_u64_rem(e.ns, NSEC_PER_SEC, &rem);
		seq_printf(s, "%5llu.%06u %c %3u: %*ph\n", sec,
			   rem / (u32)NSEC_PER_USEC, e.dir, e.len,
			   (int)min_t(unsigned int, e.len, HOMER_LOG_BYTES),
			   e.data);
	}

	return 0;
}

static int homer_frames_open(struct inode *inode, struct file *file)
{
	return single_open(file, homer_frames_show, inode->i_private);
}

/* Any write empties the log */
static ssize_t homer_frames_write(struct file *file, const char __user *ubuf,
				  size_t count, loff_t *ppos)
{
	struct seq_file *s = file->private_data;
	struct apple_homer *homer = s->private;
	unsigned long flags;

	spin_lock_irqsave(&homer->log_lock, flags);
	homer->log_head = 0;
	spin_unlock_irqrestore(&homer->log_lock, flags);

	return count;
}

static const struct file_operations homer_frames_fops = {
	.owner = THIS_MODULE,
	.open = homer_frames_open,
	.read = seq_read,
	.write = homer_frames_write,
	.llseek = seq_lseek,
	.release = single_release,
};

static int homer_stats_show(struct seq_file *s, void *unused)
{
	struct apple_homer *homer = s->private;
	unsigned long flags;

	spin_lock_irqsave(&homer->rx_lock, flags);
	seq_printf(s, "app_mode %d\nrx_bytes %lu\nrx_junk %lu\nrx_frames %lu\n"
		   "rx_hdr_errors %lu\nrx_csum_errors %lu\nforce_reports %lu\n"
		   "counter_gaps %lu\nlast_counter %u\nforce %d\npressed %d\n"
		   "press %d\nrelease %d\n"
		   "samples %lu\npoll_errors %lu\nsum %d\nbase %d\ndepth %d\n",
		   homer->app_mode, homer->rx_bytes, homer->rx_junk,
		   homer->rx_frames, homer->rx_hdr_errors,
		   homer->rx_csum_errors, homer->rx_force_reports,
		   homer->rx_counter_gaps, homer->last_counter, homer->force,
		   homer->pressed, homer->press, homer->release,
		   homer->samples, homer->poll_errors, homer->sum,
		   homer->base >> HOMER_BASE_SHIFT, homer->depth);
	spin_unlock_irqrestore(&homer->rx_lock, flags);
	/* force, press and release are the temperature and its two limits */
	seq_printf(s, "scan_period_us %u\nscan_divider %u\npress_source %u\n"
		   "poll_ms %u\npress_delta %d\nrelease_delta %d\n",
		   scan_period_us, scan_divider, press_source, poll_ms,
		   press_delta, release_delta);

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(homer_stats);

static int homer_report_show(struct seq_file *s, void *unused)
{
	struct apple_homer *homer = s->private;

	mutex_lock(&homer->lock);
	seq_puts(s, homer->dbg_result);
	mutex_unlock(&homer->lock);

	return 0;
}

static int homer_report_open(struct inode *inode, struct file *file)
{
	return single_open(file, homer_report_show, inode->i_private);
}

static char *homer_next_token(char **cur)
{
	char *tok;

	do {
		tok = strsep(cur, " \t\n");
	} while (tok && !*tok);

	return tok;
}

/*
 * "get <iface> <report> [<len>]" or "set <iface> <report> <byte>...", numbers
 * in C notation (0x.. for hex). Reading the file gives the last result.
 */
static ssize_t homer_report_write(struct file *file, const char __user *ubuf,
				  size_t count, loff_t *ppos)
{
	struct seq_file *s = file->private_data;
	struct apple_homer *homer = s->private;
	u8 data[HOMER_MAX_DATA];
	unsigned int len = 0, got = 0;
	char *buf, *cur, *tok;
	u8 iface, report, type;
	int ret;

	if (count > 512)
		return -EINVAL;

	buf = memdup_user_nul(ubuf, count);
	if (IS_ERR(buf))
		return PTR_ERR(buf);
	cur = buf;

	ret = -EINVAL;
	tok = homer_next_token(&cur);
	if (!tok)
		goto out;
	if (!strcmp(tok, "get"))
		type = HOMER_TYPE_GET;
	else if (!strcmp(tok, "set"))
		type = HOMER_TYPE_SET;
	else
		goto out;

	tok = homer_next_token(&cur);
	if (!tok || kstrtou8(tok, 0, &iface))
		goto out;
	tok = homer_next_token(&cur);
	if (!tok || kstrtou8(tok, 0, &report))
		goto out;

	if (type == HOMER_TYPE_GET) {
		len = HOMER_MAX_DATA;
		tok = homer_next_token(&cur);
		if (tok && (kstrtouint(tok, 0, &len) || !len ||
			    len > HOMER_MAX_DATA))
			goto out;
	} else {
		while ((tok = homer_next_token(&cur))) {
			if (len == HOMER_MAX_DATA || kstrtou8(tok, 0, &data[len]))
				goto out;
			len++;
		}
	}

	mutex_lock(&homer->lock);
	ret = homer_xfer(homer, iface, type, report, data, len, &got);
	if (ret == 0 || ret == -EIO)
		scnprintf(homer->dbg_result, sizeof(homer->dbg_result),
			  "%s iface %u report %#04x: status %u, %u bytes: %*ph\n",
			  type == HOMER_TYPE_GET ? "get" : "set", iface, report,
			  homer->last_status, got, (int)got, data);
	else
		scnprintf(homer->dbg_result, sizeof(homer->dbg_result),
			  "%s iface %u report %#04x: error %d\n",
			  type == HOMER_TYPE_GET ? "get" : "set", iface, report,
			  ret);
	mutex_unlock(&homer->lock);

	/* A refusal by the controller is a result, not a write error */
	if (ret == -EIO)
		ret = 0;
out:
	kfree(buf);
	return ret ?: count;
}

static const struct file_operations homer_report_fops = {
	.owner = THIS_MODULE,
	.open = homer_report_open,
	.read = seq_read,
	.write = homer_report_write,
	.llseek = seq_lseek,
	.release = single_release,
};

static void homer_debugfs_remove(void *data)
{
	struct apple_homer *homer = data;

	debugfs_remove_recursive(homer->debugfs);
}

static int homer_debugfs_init(struct apple_homer *homer)
{
	struct device *dev = &homer->serdev->dev;
	char name[64];

	snprintf(name, sizeof(name), "apple-homer-%s", dev_name(dev));
	homer->debugfs = debugfs_create_dir(name, NULL);
	debugfs_create_file("frames", 0600, homer->debugfs, homer,
			    &homer_frames_fops);
	debugfs_create_file("stats", 0400, homer->debugfs, homer,
			    &homer_stats_fops);
	debugfs_create_file("report", 0600, homer->debugfs, homer,
			    &homer_report_fops);

	return devm_add_action_or_reset(dev, homer_debugfs_remove, homer);
}

static void homer_power_off(void *data)
{
	struct apple_homer *homer = data;

	cancel_delayed_work_sync(&homer->poll_work);
	cancel_work_sync(&homer->reboot_work);
	gpiod_set_value_cansleep(homer->reset, 1);
}

static int homer_probe(struct serdev_device *serdev)
{
	struct device *dev = &serdev->dev;
	struct apple_homer *homer;
	int ret;

	homer = devm_kzalloc(dev, sizeof(*homer), GFP_KERNEL);
	if (!homer)
		return -ENOMEM;

	homer->serdev = serdev;
	mutex_init(&homer->lock);
	spin_lock_init(&homer->rx_lock);
	spin_lock_init(&homer->log_lock);
	init_waitqueue_head(&homer->bl_wait);
	init_completion(&homer->resp_done);
	INIT_WORK(&homer->reboot_work, homer_reboot_work);
	INIT_DELAYED_WORK(&homer->poll_work, homer_poll_work);
	serdev_device_set_drvdata(serdev, homer);

	/* Only a debugging aid: the driver works without it */
	homer->log = devm_kcalloc(dev, HOMER_LOG_ENTRIES, sizeof(*homer->log),
				  GFP_KERNEL);

	homer->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(homer->reset))
		return dev_err_probe(dev, PTR_ERR(homer->reset),
				     "cannot get the reset GPIO\n");

	/*
	 * High at reset, this line sends the chip into ST's ROM loader, which
	 * Apple only uses to rewrite the flash. Keep it low.
	 */
	homer->bootstrap = devm_gpiod_get_optional(dev, "bootstrap",
						   GPIOD_OUT_LOW);
	if (IS_ERR(homer->bootstrap))
		return dev_err_probe(dev, PTR_ERR(homer->bootstrap),
				     "cannot get the bootstrap GPIO\n");

	homer->input = devm_input_allocate_device(dev);
	if (!homer->input)
		return -ENOMEM;

	homer->input->name = "Apple Home Button";
	homer->input->phys = "apple-homer/input0";
	homer->input->id.bustype = BUS_RS232;
	input_set_capability(homer->input, EV_KEY, KEY_HOMEPAGE);

	/*
	 * How far the button is pushed in, in sensor counts below the resting
	 * level (press_delta is in the same units). A separate device, so that
	 * the key device stays a plain keyboard for user space.
	 */
	homer->force_input = devm_input_allocate_device(dev);
	if (!homer->force_input)
		return -ENOMEM;

	homer->force_input->name = "Apple Home Button Force";
	homer->force_input->phys = "apple-homer/input1";
	homer->force_input->id.bustype = BUS_RS232;
	input_set_abs_params(homer->force_input, ABS_PRESSURE, 0, 255, 0, 0);

	serdev_device_set_client_ops(serdev, &homer_serdev_ops);
	ret = devm_serdev_device_open(dev, serdev);
	if (ret)
		return dev_err_probe(dev, ret, "cannot open the UART\n");
	serdev_device_set_flow_control(serdev, false);

	ret = devm_add_action_or_reset(dev, homer_power_off, homer);
	if (ret)
		return ret;

	ret = input_register_device(homer->input);
	if (ret)
		return ret;
	ret = input_register_device(homer->force_input);
	if (ret)
		return ret;

	ret = homer_debugfs_init(homer);
	if (ret)
		return ret;

	ret = homer_boot(homer);
	if (ret)
		return ret;

	homer->irq = of_irq_get(dev->of_node, 0);
	if (homer->irq == -EPROBE_DEFER)
		return homer->irq;
	if (homer->irq > 0) {
		ret = devm_request_threaded_irq(dev, homer->irq, NULL,
						homer_reset_irq,
						IRQF_ONESHOT, "apple-homer",
						homer);
		if (ret)
			return dev_err_probe(dev, ret,
					     "cannot request the reset interrupt\n");
	}

	if (press_source == HOMER_SOURCE_POLL)
		schedule_delayed_work(&homer->poll_work, 0);

	dev_info(dev, "Home button ready, press source %u, temperature limits %d/%d\n",
		 press_source, homer->press, homer->release);

	return 0;
}

static const struct of_device_id homer_of_match[] = {
	{ .compatible = "apple,homer" },
	{ }
};
MODULE_DEVICE_TABLE(of, homer_of_match);

static struct serdev_device_driver homer_driver = {
	.probe = homer_probe,
	.driver = {
		.name = "apple-homer",
		.of_match_table = homer_of_match,
		.dev_groups = homer_groups,
	},
};
module_serdev_device_driver(homer_driver);

MODULE_DESCRIPTION("Apple Homer solid-state Home button controller");
MODULE_LICENSE("Dual MIT/GPL");
