// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Apple "Maggie" FPGA: the iPhone 7's loudspeaker frame and Taptic Engine
 *
 * The iPhone 7's loudspeakers and Taptic Engine sit behind a Lattice iCE5LP4K
 * FPGA ("Maggie") on SPI1 chip select 1. It provides the TDM clocks of MCA1
 * (fifteen 16-bit slots and ten idle bit clocks per frame, 12 MHz at
 * 48 kHz) and passes the bottom speaker's slot to its amplifier, a CS35L25
 * that the Always-On Processor drives, and the top speaker's slot to the
 * CS35L26 on the AP's I2C bus.
 *
 * The FPGA has no flash. Its bitstream is the payload of the restore image's
 * Firmware/Maggie/AppleMaggieFirmwareImage.im4p, and it is loaded the way
 * iOS loads it: CRESET_B low, the chip select low with eight clocks,
 * CRESET_B high, the image, then a CRC check, its read back, the re-sync and
 * wake-up commands, and dummy clocks until CDONE goes high. It then runs
 * while the AOP provides its MCLK and its enable.
 *
 * Its registers have 16-bit addresses and data. A write is {A_hi, A_lo, 0,
 * D_hi, D_lo, ...}, with the address counting up for bursts of up to 128
 * words, and a read is {A_hi, A_lo, 0x80}, followed by the value. Everything
 * below 0x7000 is write-only. The register port is slower than the
 * configuration port: above 6 MHz a read comes back one to three bits late,
 * so the registers are accessed at 4 MHz.
 *
 * The Home button's click: Maggie also runs the Taptic Engine's control
 * loop, regulated on the position sensor that the Homer controller samples,
 * and holds four waveform slots. The AOP decides each click and tells Maggie
 * over a UART which slot to play. After the bitstream the driver does what
 * iOS's AppleMaggieArcAudio and AppleMaggie do:
 *
 *  - the configuration: the filter coefficients of the Apple device tree,
 *    fixed values, and the calibration that maggie-cal.c computes from the
 *    unit's factory blobs (syscfg PSCl and TCal, which m1n1 copies from the
 *    Apple device tree) and the tables in AppleMaggieARCAudio's
 *    __TEXT,__const (apple/maggie-t8010-arcaudio.bin). Like iOS, it does
 *    not calibrate while Homer is not running, and it holds the actuator
 *    output at zero when the calibration fails;
 *  - the four waveform slots: a register program converted from the
 *    restore image's /Library/Audio/Tunings/<board>/ButtonHaptics files
 *    (apple/maggie-t8010-click<variant>.bin);
 *  - "ready" and the click table are the button driver's: it gets the two
 *    steps on a notifier chain (<linux/soc/apple/maggie.h>).
 *
 * The register program format: "MGRP", le16 version 1, le16 kind (2 for the
 * waveforms), le32 payload length, le32 CRC-32 of the payload; the payload
 * is records of le16 register, le16 count and count le16 values.
 */

#include <linux/clk.h>
#include <linux/crc32.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/fpu.h>
#include <linux/gpio/consumer.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/soc/apple/aop-spuapp.h>
#include <linux/soc/apple/homer.h>
#include <linux/soc/apple/maggie.h>
#include <linux/spi/spi.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>
#include <sound/soc.h>

#include "maggie-cal.h"

#define MAGGIE_CRC		0x70ac
#define MAGGIE_REG_VERSION	0x7000
#define MAGGIE_REG_ID		0x7002
#define MAGGIE_REG_FAULTS	0x7050
#define MAGGIE_ID		0x2e8b
#define MAGGIE_REG_HZ		4000000
#define MAGGIE_LOAD_TRIES	5
#define MAGGIE_FW_WAITS		60	/* seconds for the root file system */

#define MAGGIE_TUNING_FW	"apple/maggie-t8010-arcaudio.bin"
#define MAGGIE_CLICK_FW		"apple/maggie-t8010-click%u.bin"
#define MAGGIE_HOMER_WAITS	30	/* seconds; iOS waits as long for Homer */
#define MAGGIE_BURST		0x80	/* registers per chip select */
#define MAGGIE_WORD_GAP_US	125
#define MAGGIE_AOP_WRITES	4

#define MAGGIE_REG_COEFFICIENTS	0x0000
#define MAGGIE_REG_CAL_END	0x46
#define MAGGIE_REG_SENSOR_TABLE	0x1000
/* Per waveform slot: lengths and audio lead-in, then the samples */
#define MAGGIE_REG_HAPTIC_LEAD	0x3000
#define MAGGIE_REG_HAPTIC_TAIL	0x3001
#define MAGGIE_REG_HAPTIC_LEN	0x3010
#define MAGGIE_REG_AUDIO_LEN	0x3020
#define MAGGIE_REG_AUDIO_LEAD	0x3030
#define MAGGIE_REG_HAPTIC	0x4000
#define MAGGIE_REG_AUDIO	0x5000
#define MAGGIE_SLOTS		4
#define MAGGIE_HAPTIC_MAX	0x200
#define MAGGIE_AUDIO_MAX	0x100

#define MAGGIE_PROG_VERSION	1
#define MAGGIE_PROG_CLICK	2
#define MAGGIE_VARIANTS		3

static bool haptics = true;
module_param(haptics, bool, 0444);
MODULE_PARM_DESC(haptics, "Set up the Home button's click (default on)");

static unsigned int click_variant = 1;
module_param(click_variant, uint, 0444);
MODULE_PARM_DESC(click_variant,
		 "Home button click, 1 (softest, default) to 3, as in iOS's settings");

struct maggie {
	struct spi_device *spi;
	struct device *dev;
	struct gpio_desc *reset, *cdone;
	struct clk *mclk, *enable;
	struct apple_spuapp *spuapp;
	const char *fw_name;
	struct mutex lock;		/* loading the FPGA, register sequences */
	struct delayed_work load_work;
	unsigned int load_waits;
	bool loaded;

	/* The click */
	enum maggie_cal_set cal_set;
	struct device_node *homer;
	struct delayed_work haptics_work;
	unsigned int homer_waits;
	struct {
		struct regmap *map;
		u32 reg, val;
	} aop[MAGGIE_AOP_WRITES];
	unsigned int n_aop;
	__le16 *cal;			/* MAGGIE_CAL_PROG_WORDS words */
	size_t cal_words;
	struct maggie_cal_out cal_out;
	__le16 *click;
	size_t click_words;
	char click_name[40];
	bool calibrated;
	bool waveforms;
	struct dentry *debugfs;
};

/*
 * The click's state for the button driver: one Maggie per phone. The chain
 * and the state outlive the device, so a registered notifier stays valid.
 */
static DEFINE_MUTEX(maggie_state_lock);
static BLOCKING_NOTIFIER_HEAD(maggie_chain);
static struct maggie *maggie_dev;
static unsigned long maggie_state;	/* the last event, 0 for none */

static int maggie_xfer(struct maggie *mg, const void *tx, void *rx, size_t len, bool keep_cs)
{
	struct spi_transfer t = {
		.tx_buf = tx, .rx_buf = rx, .len = len, .cs_change = keep_cs,
	};
	struct spi_message m;

	spi_message_init_with_transfers(&m, &t, 1);
	return spi_sync_locked(mg->spi, &m);
}

/*
 * Apple's image ends with the CRC check and wake-up commands, 22 <CRC> 01 06
 * 00. The load sends them itself, with a read back of the CRC in between,
 * so they stay out of the image and the CRC comes from them. An image
 * without them is sent whole and checked against the known CRC.
 */
static size_t maggie_image_size(const struct firmware *fw, u16 *crc)
{
	const u8 *tail = fw->data + fw->size - 6;

	if (fw->size > 6 && tail[0] == 0x22 && tail[3] == 0x01 && tail[4] == 0x06 &&
	    !tail[5]) {
		*crc = get_unaligned_be16(tail + 1);
		return fw->size - 6;
	}
	*crc = MAGGIE_CRC;
	return fw->size;
}

static int maggie_load_once(struct maggie *mg, const struct firmware *fw)
{
	static const u8 crc_rd[] = { 0x01, 0x0c, 0x00, 0xff, 0xff };
	static const u8 resync[] = { 0x7e, 0xaa, 0x99, 0x7e, 0x01, 0x0b };
	static const u8 wakeup[] = { 0x01, 0x06 };
	u8 *buf, *crc, rx[5] = {};
	bool done = false;
	size_t size;
	int ret, i;
	u16 want;
	u32 back;

	/* 15 zero bytes of dummy clocks, then the CRC check command */
	buf = kzalloc(16 + 3, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;
	size = maggie_image_size(fw, &want);
	crc = buf + 16;
	crc[0] = 0x22;
	put_unaligned_be16(want, crc + 1);
	spi_bus_lock(mg->spi->controller);
	gpiod_set_value_cansleep(mg->reset, 1);			/* CRESET_B low */
	usleep_range(1000, 1500);
	ret = maggie_xfer(mg, buf, NULL, 1, true);		/* CS low, 8 clocks */
	udelay(1);
	gpiod_set_value_cansleep(mg->reset, 0);			/* SPI configuration mode */
	usleep_range(1000, 1500);
	ret = ret ?: maggie_xfer(mg, fw->data, NULL, size, true);
	ret = ret ?: maggie_xfer(mg, crc, NULL, 3, true);
	ret = ret ?: maggie_xfer(mg, crc_rd, rx, sizeof(crc_rd), true);
	ret = ret ?: maggie_xfer(mg, resync, NULL, sizeof(resync), true);
	ret = ret ?: maggie_xfer(mg, wakeup, NULL, sizeof(wakeup), true);
	for (i = 0; !ret && i < 5 && !done; i++) {
		ret = maggie_xfer(mg, buf, NULL, 15, true);	/* 120 dummy clocks */
		done = gpiod_get_value_cansleep(mg->cdone) == 1;
		if (!done)
			usleep_range(10000, 11000);
	}
	maggie_xfer(mg, NULL, NULL, 0, false);			/* CS high */
	spi_bus_unlock(mg->spi->controller);
	kfree(buf);
	if (ret)
		return ret;

	back = ((rx[2] << 16 | rx[3] << 8 | rx[4]) >> 6) & 0xffff;
	if (back != want)
		dev_warn(mg->dev, "CRC read back %#x, expected %#x\n", back, want);
	return done ? 0 : -EIO;
}

static int maggie_read(struct maggie *mg, u16 addr, u16 *val)
{
	u8 tx[5] = { addr >> 8, addr & 0xff, 0x80 }, rx[5];
	struct spi_transfer t = {
		.tx_buf = tx, .rx_buf = rx, .len = sizeof(tx), .speed_hz = MAGGIE_REG_HZ,
	};
	int ret = spi_sync_transfer(mg->spi, &t, 1);

	if (!ret)
		*val = rx[3] << 8 | rx[4];
	return ret;
}

/*
 * The fault register, read the way the loudspeaker path checks the FPGA:
 * the first read after the enable returns 0, so a throwaway read comes
 * first, and the ID must read back before 0x7050 is believed. The clocks
 * must be on.
 */
static int maggie_read_faults(struct maggie *mg, u16 *faults)
{
	u16 id = 0, ver;
	int ret;

	maggie_read(mg, MAGGIE_REG_VERSION, &ver);
	ret = maggie_read(mg, MAGGIE_REG_ID, &id);
	if (!ret && id != MAGGIE_ID) {
		dev_err(mg->dev, "ID %#06x instead of %#06x: faults unknown\n", id, MAGGIE_ID);
		ret = -EIO;
	}
	return ret ?: maggie_read(mg, MAGGIE_REG_FAULTS, faults);
}

/*
 * A burst of register writes under one chip select, 125 us between the
 * words as iOS writes them. The clocks must be on.
 */
static int maggie_write_burst(struct maggie *mg, u16 reg, const u16 *val, unsigned int count)
{
	struct spi_transfer *t;
	struct spi_message msg;
	unsigned int i;
	u8 *buf;
	int ret;

	t = kcalloc(count, sizeof(*t), GFP_KERNEL);
	buf = kmalloc(3 + 2 * count, GFP_KERNEL);
	if (!t || !buf) {
		ret = -ENOMEM;
		goto out;
	}

	buf[0] = reg >> 8;
	buf[1] = reg;
	buf[2] = 0;
	spi_message_init(&msg);
	for (i = 0; i < count; i++) {
		put_unaligned_be16(val[i], &buf[3 + 2 * i]);
		t[i].tx_buf = i ? &buf[3 + 2 * i] : buf;
		t[i].len = i ? 2 : 5;
		t[i].speed_hz = MAGGIE_REG_HZ;
		if (i + 1 < count) {
			t[i].delay.value = MAGGIE_WORD_GAP_US;
			t[i].delay.unit = SPI_DELAY_UNIT_USECS;
		}
		spi_message_add_tail(&t[i], &msg);
	}
	ret = spi_sync(mg->spi, &msg);
out:
	kfree(buf);
	kfree(t);
	return ret;
}

static int maggie_write_regs(struct maggie *mg, u16 reg, const u16 *val, unsigned int count)
{
	int ret = 0;

	while (count && !ret) {
		unsigned int n = min_t(unsigned int, count, MAGGIE_BURST);

		ret = maggie_write_burst(mg, reg, val, n);
		reg += n;
		val += n;
		count -= n;
	}
	if (ret)
		dev_err(mg->dev, "write of register %#06x: %d\n", reg, ret);
	return ret;
}

static int maggie_write(struct maggie *mg, u16 reg, u16 val)
{
	return maggie_write_regs(mg, reg, &val, 1);
}

static void maggie_load_work(struct work_struct *work)
{
	struct maggie *mg = container_of(to_delayed_work(work), struct maggie, load_work);
	const struct firmware *fw;
	int ret, i;

	ret = request_firmware_direct(&fw, mg->fw_name, mg->dev);
	if (ret == -ENOENT && ++mg->load_waits < MAGGIE_FW_WAITS) {
		schedule_delayed_work(&mg->load_work, HZ);	/* no root file system yet */
		return;
	}
	if (ret) {
		dev_err(mg->dev, "firmware %s: %d\n", mg->fw_name, ret);
		return;
	}

	mutex_lock(&mg->lock);
	for (i = 0; i < MAGGIE_LOAD_TRIES; i++) {
		ret = maggie_load_once(mg, fw);
		if (!ret)
			break;
	}
	if (ret) {
		dev_err(mg->dev, "configuration failed: %d\n", ret);
	} else {
		WRITE_ONCE(mg->loaded, true);
		dev_info(mg->dev, "FPGA configured (%zu bytes)\n", fw->size);
	}
	mutex_unlock(&mg->lock);
	release_firmware(fw);

	if (!ret && haptics && mg->homer)
		schedule_delayed_work(&mg->haptics_work, 0);
}

static int maggie_wait_loaded(struct maggie *mg)
{
	int i;

	for (i = 0; i < 100 && !READ_ONCE(mg->loaded); i++)
		msleep(50);
	return READ_ONCE(mg->loaded) ? 0 : -ENODEV;
}

/* The AOP's MCLK and enable for the FPGA, and the frame with them */
static int maggie_power(struct maggie *mg, bool on)
{
	int ret;

	if (!on) {
		clk_disable_unprepare(mg->enable);
		clk_disable_unprepare(mg->mclk);
		return 0;
	}
	ret = clk_prepare_enable(mg->mclk);
	if (ret)
		return ret;
	ret = clk_prepare_enable(mg->enable);
	if (ret)
		clk_disable_unprepare(mg->mclk);
	return ret;
}

/*
 * Register programs
 */
typedef int (*maggie_record_fn)(struct maggie *mg, unsigned int index, u16 reg,
				const __le16 *val, u16 count, void *ctx);

static int maggie_prog_for_each(struct maggie *mg, const __le16 *prog, size_t words,
				maggie_record_fn fn, void *ctx)
{
	unsigned int index = 0;
	size_t pos = 0;
	int ret;

	while (pos < words) {
		u16 reg, count;

		if (words - pos < 3)
			return -EINVAL;
		reg = le16_to_cpu(prog[pos]);
		count = le16_to_cpu(prog[pos + 1]);
		if (!count || count > words - pos - 2)
			return -EINVAL;
		ret = fn(mg, index++, reg, &prog[pos + 2], count, ctx);
		if (ret)
			return ret;
		pos += 2 + count;
	}
	return index ? 0 : -EINVAL;
}

struct maggie_cal_check {
	u16 val[MAGGIE_REG_CAL_END];
	DECLARE_BITMAP(seen, MAGGIE_REG_CAL_END);
};

/*
 * The coefficients first, then only what iOS's calibration writes: the
 * configuration registers up to 0x45 and the position sensor's table.
 */
static int maggie_cal_check_record(struct maggie *mg, unsigned int index, u16 reg,
				   const __le16 *val, u16 count, void *ctx)
{
	struct maggie_cal_check *c = ctx;
	unsigned int i;

	if (!index)
		return reg == MAGGIE_REG_COEFFICIENTS &&
		       count == MAGGIE_COEFFICIENTS_LEN / 2 ? 0 : -EINVAL;
	if (reg == MAGGIE_REG_SENSOR_TABLE && count == 0x100)
		return 0;
	if (reg >= MAGGIE_REG_CAL_END || count > MAGGIE_REG_CAL_END - reg)
		return -EINVAL;
	for (i = 0; i < count; i++) {
		c->val[reg + i] = le16_to_cpu(val[i]);
		__set_bit(reg + i, c->seen);
	}
	return 0;
}

/*
 * iOS writes the drive and limit registers in pairs, a value and its
 * negative. A program without them, or with a pair that does not mirror,
 * was not made the way iOS makes it.
 */
static int maggie_cal_check(struct maggie *mg)
{
	static const u8 pairs[][2] = { { 0x10, 0x17 }, { 0x40, 0x41 }, { 0x42, 0x43 } };
	static const u8 needed[] = { 0x15, 0x16, 0x18, 0x27 };
	struct maggie_cal_check *c;
	unsigned int i;
	int ret;

	c = kzalloc_obj(*c);
	if (!c)
		return -ENOMEM;
	ret = maggie_prog_for_each(mg, mg->cal, mg->cal_words, maggie_cal_check_record, c);
	for (i = 0; !ret && i < ARRAY_SIZE(needed); i++)
		if (!test_bit(needed[i], c->seen))
			ret = -EINVAL;
	for (i = 0; !ret && i < ARRAY_SIZE(pairs); i++) {
		u8 pos = pairs[i][0], neg = pairs[i][1];

		if (!test_bit(pos, c->seen) || !test_bit(neg, c->seen) ||
		    !c->val[pos] || (c->val[pos] & 0x8000) ||
		    c->val[neg] != (u16)-c->val[pos])
			ret = -EINVAL;
	}
	kfree(c);
	return ret;
}

/* Only the registers of the four slots, and no more samples than a slot holds */
static int maggie_click_check_record(struct maggie *mg, unsigned int index, u16 reg,
				     const __le16 *val, u16 count, void *ctx)
{
	u16 first = le16_to_cpu(val[0]);

	if (count == 1) {
		if (reg == MAGGIE_REG_HAPTIC_LEAD || reg == MAGGIE_REG_HAPTIC_TAIL)
			return 0;
		if (reg >= MAGGIE_REG_AUDIO_LEAD && reg < MAGGIE_REG_AUDIO_LEAD + MAGGIE_SLOTS)
			return 0;
		if (reg >= MAGGIE_REG_HAPTIC_LEN && reg < MAGGIE_REG_HAPTIC_LEN + MAGGIE_SLOTS)
			return first <= MAGGIE_HAPTIC_MAX ? 0 : -EINVAL;
		if (reg >= MAGGIE_REG_AUDIO_LEN && reg < MAGGIE_REG_AUDIO_LEN + MAGGIE_SLOTS)
			return first <= MAGGIE_AUDIO_MAX ? 0 : -EINVAL;
	}
	if (reg >= MAGGIE_REG_HAPTIC &&
	    reg < MAGGIE_REG_HAPTIC + MAGGIE_SLOTS * MAGGIE_HAPTIC_MAX &&
	    !(reg % MAGGIE_HAPTIC_MAX) && count <= MAGGIE_HAPTIC_MAX)
		return 0;
	if (reg >= MAGGIE_REG_AUDIO &&
	    reg < MAGGIE_REG_AUDIO + MAGGIE_SLOTS * MAGGIE_AUDIO_MAX &&
	    !(reg % MAGGIE_AUDIO_MAX) && count <= MAGGIE_AUDIO_MAX)
		return 0;
	return -EINVAL;
}

static int maggie_prog_write_record(struct maggie *mg, unsigned int index, u16 reg,
				    const __le16 *val, u16 count, void *ctx)
{
	unsigned int first = *(unsigned int *)ctx, i;
	u16 *words;
	int ret;

	if (index < first)
		return 0;
	words = kmalloc_array(count, sizeof(*words), GFP_KERNEL);
	if (!words)
		return -ENOMEM;
	for (i = 0; i < count; i++)
		words[i] = le16_to_cpu(val[i]);
	ret = maggie_write_regs(mg, reg, words, count);
	kfree(words);
	return ret;
}

/* Write the records of a program from record @first on */
static int maggie_prog_write(struct maggie *mg, const __le16 *prog, size_t words,
			     unsigned int first)
{
	return maggie_prog_for_each(mg, prog, words, maggie_prog_write_record, &first);
}

/* Load and check the waveform program of the chosen click variant */
static int maggie_click_load(struct maggie *mg)
{
	struct {
		u8 magic[4];
		__le16 version;
		__le16 kind;
		__le32 len;
		__le32 crc;
	} __packed hdr;
	const struct firmware *fw;
	size_t len;
	int ret;

	snprintf(mg->click_name, sizeof(mg->click_name), MAGGIE_CLICK_FW,
		 clamp(click_variant, 1U, (unsigned int)MAGGIE_VARIANTS));
	ret = request_firmware_direct(&fw, mg->click_name, mg->dev);
	if (ret)
		return ret;

	ret = -EINVAL;
	if (fw->size < sizeof(hdr))
		goto out;
	memcpy(&hdr, fw->data, sizeof(hdr));
	len = fw->size - sizeof(hdr);
	if (memcmp(hdr.magic, "MGRP", 4) || le16_to_cpu(hdr.version) != MAGGIE_PROG_VERSION ||
	    le16_to_cpu(hdr.kind) != MAGGIE_PROG_CLICK || le32_to_cpu(hdr.len) != len ||
	    (len & 1) || (crc32_le(~0, fw->data + sizeof(hdr), len) ^ ~0U) != le32_to_cpu(hdr.crc))
		goto out;
	mg->click = devm_kmemdup(mg->dev, fw->data + sizeof(hdr), len, GFP_KERNEL);
	if (!mg->click) {
		ret = -ENOMEM;
		goto out;
	}
	mg->click_words = len / 2;
	ret = maggie_prog_for_each(mg, mg->click, mg->click_words, maggie_click_check_record, NULL);
	if (ret) {
		devm_kfree(mg->dev, mg->click);
		mg->click = NULL;
		mg->click_words = 0;
	}
out:
	release_firmware(fw);
	return ret;
}

/* The unit's calibration as the boot loader passes it on, with its sizes */
static const u8 *maggie_dt_blob(struct maggie *mg, const char *name, int len)
{
	int got;
	const u8 *blob = of_get_property(mg->dev->of_node, name, &got);

	return blob && got == len ? blob : NULL;
}

/* Compute the calibration program from the unit's blobs and Apple's tables */
static int maggie_cal_prepare(struct maggie *mg)
{
	struct maggie_cal_in in = { .set = mg->cal_set };
	const struct firmware *fw;
	int ret;

	in.coefficients = maggie_dt_blob(mg, "apple,maggie-coefficients",
					 MAGGIE_COEFFICIENTS_LEN);
	in.pscl = maggie_dt_blob(mg, "apple,maggie-calibration", MAGGIE_PSCL_LEN);
	in.tcal = maggie_dt_blob(mg, "apple,actuator-calibration", MAGGIE_TCAL_LEN);
	if (!in.coefficients || !in.pscl || !in.tcal) {
		dev_info(mg->dev, "no calibration from the boot loader: no click\n");
		return -ENODATA;
	}

	ret = request_firmware_direct(&fw, MAGGIE_TUNING_FW, mg->dev);
	if (ret) {
		dev_info(mg->dev, "no %s: no click\n", MAGGIE_TUNING_FW);
		return ret;
	}

	if (!mg->cal)
		mg->cal = devm_kcalloc(mg->dev, MAGGIE_CAL_PROG_WORDS, sizeof(*mg->cal),
				       GFP_KERNEL);
	if (!mg->cal) {
		ret = -ENOMEM;
		goto out;
	}
	in.tuning = fw->data;
	in.tuning_len = fw->size;
	if (!kernel_fpu_available()) {
		ret = -EOPNOTSUPP;
		goto out;
	}
	kernel_fpu_begin();
	ret = maggie_cal_build(&in, mg->cal, &mg->cal_out);
	kernel_fpu_end();
	if (ret > 0) {
		mg->cal_words = ret;
		ret = maggie_cal_check(mg);
	}
	if (ret) {
		mg->cal_words = 0;
		dev_err(mg->dev, "calibration refused: %d\n", ret);
	}
out:
	release_firmware(fw);
	return ret;
}

/* iOS's state for a phone it cannot configure: drive limits at zero */
static int maggie_park(struct maggie *mg)
{
	int ret;

	ret = maggie_write(mg, 0x6002, 3);
	ret = ret ?: maggie_write(mg, 0x6001, 4);
	ret = ret ?: maggie_write(mg, 0x42, 0);
	ret = ret ?: maggie_write(mg, 0x43, 0);
	ret = ret ?: maggie_write(mg, 0x10, 0);
	ret = ret ?: maggie_write(mg, 0x17, 0);
	return ret;
}

/*
 * AppleMaggieArcAudio's configuration, in its order: coefficients, fixed
 * values, calibration; then the AOP i2s-switch words of the Apple device
 * tree's aop-i2s-switch, which iOS writes at start. Called with the lock
 * held and the clocks on.
 */
static int maggie_configure(struct maggie *mg)
{
	static const u16 fixed[][2] = {
		{ 0x6001, 0 }, { 0x46, 0xffff }, { 0x47, 1 }, { 0x48, 1 }, { 0x49, 3 },
		{ MAGGIE_REG_HAPTIC_LEAD, 0xff }, { MAGGIE_REG_HAPTIC_TAIL, 0xff },
	};
	unsigned int i;
	u16 faults;
	int ret = 0;

	for (i = 0; i < mg->n_aop && !ret; i++) {
		unsigned int old = 0;

		regmap_read(mg->aop[i].map, mg->aop[i].reg, &old);
		ret = regmap_write(mg->aop[i].map, mg->aop[i].reg, mg->aop[i].val);
		dev_info(mg->dev, "AOP i2s-switch word %u (+%#x): %#010x -> %#010x\n", i,
			 mg->aop[i].reg, old, mg->aop[i].val);
	}
	if (ret)
		return ret;

	/* The program's first record is the coefficients */
	ret = maggie_prog_write(mg, mg->cal, 2 + MAGGIE_COEFFICIENTS_LEN / 2, 0);
	for (i = 0; i < ARRAY_SIZE(fixed) && !ret; i++)
		ret = maggie_write(mg, fixed[i][0], fixed[i][1]);
	if (ret)
		return ret;

	/* From here on the control loop can drive the actuator */
	ret = maggie_prog_write(mg, mg->cal, mg->cal_words, 1);
	ret = ret ?: maggie_read_faults(mg, &faults);
	if (!ret && faults) {
		dev_err(mg->dev, "fault bits %#06x after the calibration\n", faults);
		ret = -EIO;
	}
	if (ret) {
		/* iOS's "unable to configure" state */
		if (maggie_park(mg))
			dev_err(mg->dev, "cannot hold the actuator output at zero\n");
		return ret;
	}
	return 0;
}

static int maggie_notify(struct maggie *mg, unsigned long event)
{
	int ret;

	mutex_lock(&maggie_state_lock);
	maggie_state = event;
	ret = blocking_notifier_call_chain(&maggie_chain, event, mg->dev);
	mutex_unlock(&maggie_state_lock);
	return notifier_to_errno(ret);
}

static void maggie_haptics_work(struct work_struct *work)
{
	struct maggie *mg = container_of(to_delayed_work(work), struct maggie, haptics_work);
	int ret;

	/* iOS does not calibrate Maggie without Homer, and waits 30 s for it */
	if (!apple_homer_running(mg->homer)) {
		if (++mg->homer_waits < MAGGIE_HOMER_WAITS) {
			schedule_delayed_work(&mg->haptics_work, HZ);
			return;
		}
		dev_warn(mg->dev, "Homer is not running: no calibration, no click\n");
		return;
	}
	if (!mg->cal_words && maggie_cal_prepare(mg))
		return;

	mutex_lock(&mg->lock);
	ret = maggie_power(mg, true);
	if (!ret) {
		ret = maggie_configure(mg);
		maggie_power(mg, false);
	}
	mg->calibrated = !ret;
	mutex_unlock(&mg->lock);
	if (ret) {
		dev_err(mg->dev, "configuration: %d: actuator output held at zero\n", ret);
		return;
	}
	dev_info(mg->dev, "calibrated: resonance %u Hz, row %u, %u registers\n",
		 mg->cal_out.f0, mg->cal_out.row, mg->cal_out.writes);

	/* iOS's button driver reports Maggie ready now, before the waveforms */
	ret = maggie_notify(mg, APPLE_MAGGIE_CALIBRATED);
	if (ret) {
		dev_err(mg->dev, "the button driver refused: %d: no waveforms\n", ret);
		return;
	}

	ret = maggie_click_load(mg);
	if (ret) {
		dev_info(mg->dev, "no waveform program %s (%d): no click\n", mg->click_name, ret);
		return;
	}
	mutex_lock(&mg->lock);
	ret = maggie_power(mg, true);
	if (!ret) {
		ret = maggie_prog_write(mg, mg->click, mg->click_words, 0);
		maggie_power(mg, false);
	}
	mg->waveforms = !ret;
	mutex_unlock(&mg->lock);
	if (ret) {
		dev_err(mg->dev, "waveforms: %d\n", ret);
		return;
	}
	dev_info(mg->dev, "waveforms loaded from %s\n", mg->click_name);
	maggie_notify(mg, APPLE_MAGGIE_WAVEFORMS);
}

int apple_maggie_register_notifier(const struct device_node *np, struct notifier_block *nb)
{
	struct device *dev;
	int ret;

	mutex_lock(&maggie_state_lock);
	dev = maggie_dev ? maggie_dev->dev : NULL;
	if (dev && dev->of_node != np) {
		mutex_unlock(&maggie_state_lock);
		return -ENODEV;
	}
	ret = blocking_notifier_chain_register(&maggie_chain, nb);
	if (!ret && maggie_state == APPLE_MAGGIE_CALIBRATED)
		nb->notifier_call(nb, APPLE_MAGGIE_CALIBRATED, dev);
	if (!ret && maggie_state == APPLE_MAGGIE_WAVEFORMS) {
		nb->notifier_call(nb, APPLE_MAGGIE_CALIBRATED, dev);
		nb->notifier_call(nb, APPLE_MAGGIE_WAVEFORMS, dev);
	}
	mutex_unlock(&maggie_state_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_maggie_register_notifier);

void apple_maggie_unregister_notifier(const struct device_node *np, struct notifier_block *nb)
{
	mutex_lock(&maggie_state_lock);
	blocking_notifier_chain_unregister(&maggie_chain, nb);
	mutex_unlock(&maggie_state_lock);
}
EXPORT_SYMBOL_GPL(apple_maggie_unregister_notifier);

/*
 * debugfs, read only
 *
 * status:     what the click setup reached, and the fault register
 * plan_cal:   the calibration program, one "register value" line per write
 * plan_click: the same for the waveform program
 */
static int maggie_status_show(struct seq_file *s, void *unused)
{
	struct maggie *mg = s->private;
	u16 faults = 0;
	int ret = -ENODEV;

	mutex_lock(&mg->lock);
	seq_printf(s, "loaded %d calibrated %d waveforms %d\n", READ_ONCE(mg->loaded),
		   mg->calibrated, mg->waveforms);
	if (mg->cal_words)
		seq_printf(s, "resonance %u Hz row %u\n", mg->cal_out.f0, mg->cal_out.row);
	if (mg->click)
		seq_printf(s, "waveforms %s\n", mg->click_name);
	if (READ_ONCE(mg->loaded)) {
		ret = maggie_power(mg, true);
		if (!ret) {
			ret = maggie_read_faults(mg, &faults);
			maggie_power(mg, false);
		}
	}
	if (ret)
		seq_printf(s, "reg %#06x: error %d\n", MAGGIE_REG_FAULTS, ret);
	else
		seq_printf(s, "reg %#06x: %#06x\n", MAGGIE_REG_FAULTS, faults);
	mutex_unlock(&mg->lock);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(maggie_status);

static int maggie_plan_record(struct maggie *mg, unsigned int index, u16 reg,
			      const __le16 *val, u16 count, void *ctx)
{
	unsigned int i;

	for (i = 0; i < count; i++)
		seq_printf(ctx, "0x%04x 0x%04x\n", reg + i, le16_to_cpu(val[i]));
	return 0;
}

static int maggie_plan_cal_show(struct seq_file *s, void *unused)
{
	struct maggie *mg = s->private;

	if (!mg->cal_words)
		return 0;
	return maggie_prog_for_each(mg, mg->cal, mg->cal_words, maggie_plan_record, s);
}
DEFINE_SHOW_ATTRIBUTE(maggie_plan_cal);

static int maggie_plan_click_show(struct seq_file *s, void *unused)
{
	struct maggie *mg = s->private;

	if (!mg->click)
		return 0;
	return maggie_prog_for_each(mg, mg->click, mg->click_words, maggie_plan_record, s);
}
DEFINE_SHOW_ATTRIBUTE(maggie_plan_click);

static int maggie_frame_event(struct snd_soc_dapm_widget *w, struct snd_kcontrol *kc,
			      int event)
{
	struct maggie *mg = snd_soc_component_get_drvdata(snd_soc_dapm_to_component(w->dapm));
	u16 id = 0, ver = 0;
	int ret;

	if (!SND_SOC_DAPM_EVENT_ON(event))
		return maggie_power(mg, false);

	ret = maggie_wait_loaded(mg);
	if (ret)
		return ret;
	ret = maggie_power(mg, true);
	if (ret)
		return ret;
	/* the first read after the enable returns 0 */
	maggie_read(mg, MAGGIE_REG_VERSION, &ver);
	if (!maggie_read(mg, MAGGIE_REG_ID, &id) && id != MAGGIE_ID) {
		maggie_read(mg, MAGGIE_REG_VERSION, &ver);
		dev_warn(mg->dev, "ID %#06x, version %#06x\n", id, ver);
	}
	return 0;
}

/* The bottom speaker's amplifier, which the AOP drives */
static int maggie_bottom_event(struct snd_soc_dapm_widget *w, struct snd_kcontrol *kc,
			       int event)
{
	struct maggie *mg = snd_soc_component_get_drvdata(snd_soc_dapm_to_component(w->dapm));

	return apple_spuapp_amp_state(mg->spuapp, "btmspk",
				      SND_SOC_DAPM_EVENT_ON(event) ? APPLE_SPUAPP_AMP_PLAY :
								     APPLE_SPUAPP_AMP_OFF);
}

static const struct snd_soc_dapm_widget maggie_widgets[] = {
	SND_SOC_DAPM_AIF_IN("TDM RX", "Speaker Playback", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_PGA_E("Frame", SND_SOC_NOPM, 0, 0, NULL, 0, maggie_frame_event,
			   SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_OUT_DRV_E("Bottom Amp", SND_SOC_NOPM, 0, 0, NULL, 0, maggie_bottom_event,
			       SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_PRE_PMD),
	SND_SOC_DAPM_OUTPUT("BOTSPK"),
	SND_SOC_DAPM_OUTPUT("TDMOUT"),
};

static const struct snd_soc_dapm_route maggie_routes[] = {
	{ "Frame", NULL, "TDM RX" },
	{ "Bottom Amp", NULL, "Frame" },
	{ "BOTSPK", NULL, "Bottom Amp" },
	{ "TDMOUT", NULL, "Frame" },
};

static const struct snd_soc_component_driver maggie_component = {
	.name = "maggie",
	.dapm_widgets = maggie_widgets,
	.num_dapm_widgets = ARRAY_SIZE(maggie_widgets),
	.dapm_routes = maggie_routes,
	.num_dapm_routes = ARRAY_SIZE(maggie_routes),
	.endianness = 1,
};

static struct snd_soc_dai_driver maggie_dai = {
	.name = "maggie-tdm",
	.playback = {
		.stream_name = "Speaker Playback",
		.channels_min = 2,
		.channels_max = 2,
		.rates = SNDRV_PCM_RATE_48000,
		.formats = SNDRV_PCM_FMTBIT_S16_LE,
	},
};

/* The AOP i2s-switch words of the click, as apple,aop-i2s-route of the MCAs */
static int maggie_get_aop_route(struct maggie *mg)
{
	struct of_phandle_args args;
	struct regmap *map;
	unsigned int i;

	for (i = 0; ; i++) {
		if (of_parse_phandle_with_fixed_args(mg->dev->of_node, "apple,aop-i2s-route",
						     2, i, &args))
			break;
		if (i >= MAGGIE_AOP_WRITES) {
			of_node_put(args.np);
			return dev_err_probe(mg->dev, -EINVAL,
					     "too many apple,aop-i2s-route entries\n");
		}
		map = syscon_node_to_regmap(args.np);
		of_node_put(args.np);
		if (IS_ERR(map))
			return dev_err_probe(mg->dev, PTR_ERR(map),
					     "AOP i2s-switch register\n");
		mg->aop[i].map = map;
		mg->aop[i].reg = args.args[0];
		mg->aop[i].val = args.args[1];
	}
	mg->n_aop = i;
	return 0;
}

static void maggie_debugfs_remove(void *data)
{
	debugfs_remove_recursive(data);
}

static void maggie_put_homer(void *data)
{
	of_node_put(data);
}

/* The button driver hears that the click is gone before the device is */
static void maggie_forget(void *data)
{
	struct maggie *mg = data;

	mutex_lock(&maggie_state_lock);
	if (maggie_dev == mg) {
		if (maggie_state)
			blocking_notifier_call_chain(&maggie_chain, APPLE_MAGGIE_STOPPED, mg->dev);
		maggie_state = 0;
		maggie_dev = NULL;
	}
	mutex_unlock(&maggie_state_lock);
}

static int maggie_haptics_probe(struct maggie *mg)
{
	int ret;

	mg->cal_set = (uintptr_t)device_get_match_data(mg->dev);
	mg->homer = of_parse_phandle(mg->dev->of_node, "apple,homer", 0);
	if (!mg->homer) {
		dev_info(mg->dev, "no apple,homer: no click\n");
		return 0;
	}
	ret = devm_add_action_or_reset(mg->dev, maggie_put_homer, mg->homer);
	if (ret)
		return ret;
	ret = maggie_get_aop_route(mg);
	if (ret)
		return ret;

	mg->debugfs = debugfs_create_dir("apple-maggie", NULL);
	debugfs_create_file("status", 0400, mg->debugfs, mg, &maggie_status_fops);
	debugfs_create_file("plan_cal", 0400, mg->debugfs, mg, &maggie_plan_cal_fops);
	debugfs_create_file("plan_click", 0400, mg->debugfs, mg, &maggie_plan_click_fops);
	ret = devm_add_action_or_reset(mg->dev, maggie_debugfs_remove, mg->debugfs);
	if (ret)
		return ret;

	mutex_lock(&maggie_state_lock);
	if (maggie_dev) {
		mutex_unlock(&maggie_state_lock);
		return dev_err_probe(mg->dev, -EBUSY, "a second Maggie\n");
	}
	maggie_dev = mg;
	maggie_state = 0;
	mutex_unlock(&maggie_state_lock);
	return devm_add_action_or_reset(mg->dev, maggie_forget, mg);
}

static int maggie_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct maggie *mg;
	int ret;

	mg = devm_kzalloc(dev, sizeof(*mg), GFP_KERNEL);
	if (!mg)
		return -ENOMEM;
	mg->spi = spi;
	mg->dev = dev;
	mutex_init(&mg->lock);
	INIT_DELAYED_WORK(&mg->load_work, maggie_load_work);
	INIT_DELAYED_WORK(&mg->haptics_work, maggie_haptics_work);
	spi_set_drvdata(spi, mg);

	ret = of_property_read_string(dev->of_node, "firmware-name", &mg->fw_name);
	if (ret)
		return dev_err_probe(dev, ret, "firmware-name\n");
	mg->spuapp = devm_apple_spuapp_get(dev);
	if (IS_ERR(mg->spuapp))
		return dev_err_probe(dev, PTR_ERR(mg->spuapp), "AOP SPUApp service\n");
	mg->mclk = devm_clk_get(dev, "mclk");
	if (IS_ERR(mg->mclk))
		return dev_err_probe(dev, PTR_ERR(mg->mclk), "MCLK\n");
	mg->enable = devm_clk_get(dev, "enable");
	if (IS_ERR(mg->enable))
		return dev_err_probe(dev, PTR_ERR(mg->enable), "enable\n");
	/* iOS holds the FPGA in reset (CRESET_B low) until it loads it */
	mg->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(mg->reset))
		return dev_err_probe(dev, PTR_ERR(mg->reset), "reset GPIO\n");
	mg->cdone = devm_gpiod_get(dev, "cdone", GPIOD_IN);
	if (IS_ERR(mg->cdone))
		return dev_err_probe(dev, PTR_ERR(mg->cdone), "CDONE GPIO\n");

	if (haptics) {
		ret = maggie_haptics_probe(mg);
		if (ret)
			return ret;
	}

	ret = devm_snd_soc_register_component(dev, &maggie_component, &maggie_dai, 1);
	if (ret)
		return ret;
	schedule_delayed_work(&mg->load_work, 0);
	return 0;
}

static void maggie_remove(struct spi_device *spi)
{
	struct maggie *mg = spi_get_drvdata(spi);

	cancel_delayed_work_sync(&mg->load_work);
	cancel_delayed_work_sync(&mg->haptics_work);
}

static const struct of_device_id maggie_of_match[] = {
	{ .compatible = "apple,d11-maggie", .data = (void *)MAGGIE_CAL_SET_D11 },
	{ .compatible = "apple,t8010-maggie", .data = (void *)MAGGIE_CAL_SET_D10 },
	{}
};
MODULE_DEVICE_TABLE(of, maggie_of_match);

static const struct spi_device_id maggie_spi_id[] = {
	{ "d11-maggie" },
	{ "t8010-maggie" },
	{}
};
MODULE_DEVICE_TABLE(spi, maggie_spi_id);

static struct spi_driver maggie_driver = {
	.driver = {
		.name = "apple-maggie",
		.of_match_table = maggie_of_match,
	},
	.id_table = maggie_spi_id,
	.probe = maggie_probe,
	.remove = maggie_remove,
};
module_spi_driver(maggie_driver);

MODULE_FIRMWARE(MAGGIE_TUNING_FW);
MODULE_FIRMWARE("apple/maggie-t8010-click*.bin");
MODULE_DESCRIPTION("Apple Maggie FPGA (iPhone 7 loudspeakers and Taptic Engine)");
MODULE_LICENSE("Dual MIT/GPL");
