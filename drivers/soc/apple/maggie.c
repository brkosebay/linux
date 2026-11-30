// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Apple "Maggie": the haptics FPGA of the iPhone 7
 *
 * Maggie is a Lattice iCE5LP4K between the Home button's controller, the
 * Always-On Processor and the Taptic Engine's amplifier. It holds the click
 * waveforms and runs the actuator's control loop; the AOP tells it over a
 * UART which waveform to play. The AP loads its bitstream over SPI after
 * every power-up and then writes its registers: filter coefficients,
 * calibration, waveforms.
 *
 * This driver does what iOS's AppleMaggieArcAudio does up to the calibration:
 * the bitstream download with Apple's check of the CRC the FPGA reports, the
 * register protocol and the fixed part of the configuration. It does not yet
 * write the calibration (two factory blobs plus tables that are Apple data)
 * or the waveforms. As iOS does for a phone whose calibration is missing, it
 * then writes the values that keep the actuator output at zero and does not
 * report Maggie ready to the AOP. So this driver alone cannot move the
 * actuator.
 *
 * Everything here is read from the iOS 15.8.8 kernel (see
 * docs/iphone7/haptic-click-re.md in the linux-a9 workspace) and has not run
 * on a phone. Not read: the SPI mode and clock rate (the device tree gives
 * those of an iCE40's configuration port). iOS holds the reset 200 ns and
 * waits 800 us after it; the delays here are longer.
 *
 * Module parameter stop_after ends the bring-up after a given step (see
 * enum maggie_step), each step being logged before it runs. The default, 0,
 * binds the device and touches nothing.
 *
 * Firmware file: the payload of Apple's AppleMaggieFirmwareImage.im4p, which
 * is the bitstream followed by six bytes: 0x22, the expected CRC (two bytes,
 * high first), 0x01 0x06, 0x00.
 */

#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/kstrtox.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/soc/apple/spuapp.h>
#include <linux/spi/spi.h>
#include <linux/string.h>
#include <linux/uaccess.h>

#define MAGGIE_FIRMWARE			"apple/maggie-d10.bin"
#define MAGGIE_TRAILER			6
#define MAGGIE_DOWNLOAD_TRIES		5
#define MAGGIE_DONE_TRIES		6
#define MAGGIE_BURST			0x80	/* registers per chip select */
#define MAGGIE_WORD_GAP_US		125
#define MAGGIE_CHUNK			4096

#define MAGGIE_REG_COEFFICIENTS		0x0000
#define MAGGIE_REG_STATUS0		0x7000
#define MAGGIE_REG_STATUS1		0x7002
#define MAGGIE_REG_FAULTS		0x7050

/*
 * Bring-up steps. Each is logged before it touches the hardware, and
 * "stop_after" ends the sequence, successfully, after the given step.
 */
enum maggie_step {
	MAGGIE_STEP_BIND,	/* no GPIO, no SPI, no AOP call */
	MAGGIE_STEP_RESET_GPIO,
	MAGGIE_STEP_DONE_GPIO,
	MAGGIE_STEP_FIRMWARE,
	MAGGIE_STEP_SPI_FIRST,
	MAGGIE_STEP_RESET_RELEASE,
	MAGGIE_STEP_IMAGE,
	MAGGIE_STEP_CRC,
	MAGGIE_STEP_WAKE_DONE,
	MAGGIE_STEP_AOP_MCLK,
	MAGGIE_STEP_AOP_ENABLE,
	MAGGIE_STEP_REGISTERS,
};

/* Positive: the sequence was ended on purpose by stop_after. */
#define MAGGIE_STOPPED			1

static unsigned int stop_after = MAGGIE_STEP_BIND;
module_param(stop_after, uint, 0644);
MODULE_PARM_DESC(stop_after,
		 "end the bring-up after this step (0 = bind only, 11 = all; default 0)");

struct maggie {
	struct spi_device *spi;
	struct device *spuapp;
	struct gpio_desc *reset;
	struct gpio_desc *done;
	struct dentry *debugfs;

	struct mutex lock;	/* SPI sequences, power count, state */
	unsigned int power;
	bool loaded;
	bool crc_ok;
	u16 crc_read, crc_expected;
	u16 dbg_reg;
};

/* Log step @n before it runs; false if stop_after says to end before it. */
static bool maggie_step(struct maggie *m, unsigned int n, const char *what)
{
	if (n > READ_ONCE(stop_after)) {
		dev_info(&m->spi->dev, "stopped after step %u (stop_after)\n", n - 1);
		return false;
	}
	dev_info(&m->spi->dev, "step %u: %s\n", n, what);
	return true;
}

/* iOS: clock first, then enable; the other way round to switch off. */
static int maggie_power(struct maggie *m, bool on)
{
	int ret;

	lockdep_assert_held(&m->lock);
	if (on) {
		if (m->power) {
			m->power++;
			return 0;
		}
		/* No AOP request behind stop_after's back (status, reg). */
		if (READ_ONCE(stop_after) < MAGGIE_STEP_REGISTERS) {
			dev_warn(&m->spi->dev, "AOP clock and enable refused: stop_after %u\n",
				 READ_ONCE(stop_after));
			return -EPERM;
		}
		m->power++;
		ret = apple_spuapp_mclk(m->spuapp, true);
		if (!ret) {
			ret = apple_spuapp_maggie_enable(m->spuapp, true);
			if (ret)
				apple_spuapp_mclk(m->spuapp, false);
		}
		if (ret)
			m->power--;
		return ret;
	}
	if (WARN_ON(!m->power) || --m->power)
		return 0;
	apple_spuapp_maggie_enable(m->spuapp, false);
	apple_spuapp_mclk(m->spuapp, false);
	return 0;
}

/*
 * One transfer with the bus locked. With @hold the chip select stays low
 * after it, which the download needs across the reset and all its steps.
 */
static int maggie_xfer(struct maggie *m, const void *tx, void *rx, size_t len, bool hold)
{
	struct spi_transfer t = {
		.tx_buf = tx,
		.rx_buf = rx,
		.len = len,
		.cs_change = hold,
	};
	struct spi_message msg;

	spi_message_init_with_transfers(&msg, &t, 1);
	return spi_sync_locked(m->spi, &msg);
}

static int maggie_download(struct maggie *m, const u8 *image, size_t len, u16 crc)
{
	struct spi_controller *ctlr = m->spi->controller;
	bool selected = false;
	u8 *buf;
	size_t off;
	u32 word;
	int ret, i;

	buf = kmalloc(MAGGIE_CHUNK, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;

	spi_bus_lock(ctlr);

	/* Reset with the chip select low puts the FPGA into SPI slave loading. */
	gpiod_set_value_cansleep(m->reset, 1);
	ret = MAGGIE_STOPPED;
	if (!maggie_step(m, MAGGIE_STEP_SPI_FIRST,
			 "first SPI transfer: chip select 1 low, one zero byte"))
		goto out;
	buf[0] = 0;
	selected = true;
	ret = maggie_xfer(m, buf, NULL, 1, true);
	if (ret)
		goto out;
	/* iOS: IOPause(200) (ns) here and IODelay(800) (us) after the release. */
	usleep_range(200, 300);
	ret = MAGGIE_STOPPED;
	if (!maggie_step(m, MAGGIE_STEP_RESET_RELEASE, "release reset (GPIO 22)"))
		goto out;
	gpiod_set_value_cansleep(m->reset, 0);
	usleep_range(1200, 1500);

	ret = MAGGIE_STOPPED;
	if (!maggie_step(m, MAGGIE_STEP_IMAGE, "bitstream, in 4096-byte transfers"))
		goto out;
	for (off = 0; off < len; off += MAGGIE_CHUNK) {
		size_t n = min_t(size_t, len - off, MAGGIE_CHUNK);

		memcpy(buf, image + off, n);
		ret = maggie_xfer(m, buf, NULL, n, true);
		if (ret)
			goto out;
	}

	ret = MAGGIE_STOPPED;
	if (!maggie_step(m, MAGGIE_STEP_CRC, "CRC command and read-back"))
		goto out;
	buf[0] = 0x22;
	buf[1] = crc >> 8;
	buf[2] = crc;
	ret = maggie_xfer(m, buf, NULL, 3, true);
	if (ret)
		goto out;

	/*
	 * Read back the CRC the FPGA computed: one exchange of five bytes,
	 * the answer in the last three (as iOS's register reads, which take
	 * their value from the same exchange as the address).
	 */
	memset(buf, 0, 10);
	buf[0] = 0x01;
	buf[1] = 0x0c;
	ret = maggie_xfer(m, buf, buf + 5, 5, true);
	if (ret)
		goto out;
	memmove(buf, buf + 5, 5);
	word = buf[2] << 16 | buf[3] << 8 | buf[4];
	m->crc_read = word >> 6;
	m->crc_expected = crc;
	m->crc_ok = m->crc_read == crc;
	/* iOS logs a mismatch and carries on; so does this. */
	if (!m->crc_ok)
		dev_warn(&m->spi->dev, "FPGA reports CRC %#06x, expected %#06x\n", m->crc_read,
			 crc);

	/* Wake-up */
	ret = MAGGIE_STOPPED;
	if (!maggie_step(m, MAGGIE_STEP_WAKE_DONE, "wake-up commands, poll done (GPIO 26)"))
		goto out;
	memcpy(buf, "\x7e\xaa\x99\x7e\x01\x0b", 6);
	ret = maggie_xfer(m, buf, NULL, 6, true);
	if (ret)
		goto out;
	buf[0] = 0x01;
	buf[1] = 0x06;
	ret = maggie_xfer(m, buf, NULL, 2, true);
	if (ret)
		goto out;

	ret = -EIO;
	for (i = 0; i < MAGGIE_DONE_TRIES; i++) {
		memset(buf, 0, 15);
		if (maggie_xfer(m, buf, NULL, 15, true))
			break;
		if (gpiod_get_value_cansleep(m->done) == 1) {
			ret = 0;
			break;
		}
		msleep(10);
	}
out:
	/* Release the chip select, if a transfer took it. */
	if (selected) {
		dev_info(&m->spi->dev, "releasing chip select: one zero byte\n");
		buf[0] = 0;
		maggie_xfer(m, buf, NULL, 1, false);
	}
	spi_bus_unlock(ctlr);
	kfree(buf);
	return ret;
}

/*
 * Registers are 16 bits wide at 16 bit addresses. A write is address (high
 * byte first), a zero byte, then the value, high byte first; with the chip
 * select held, further values go to the following addresses, 125 us apart.
 */
static int maggie_write_burst(struct maggie *m, u16 reg, const u16 *val, unsigned int count)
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
		buf[3 + 2 * i] = val[i] >> 8;
		buf[4 + 2 * i] = val[i];
		t[i].tx_buf = i ? &buf[3 + 2 * i] : buf;
		t[i].len = i ? 2 : 5;
		if (i + 1 < count) {
			t[i].delay.value = MAGGIE_WORD_GAP_US;
			t[i].delay.unit = SPI_DELAY_UNIT_USECS;
		}
		spi_message_add_tail(&t[i], &msg);
	}
	ret = spi_sync(m->spi, &msg);
out:
	kfree(buf);
	kfree(t);
	return ret;
}

static int maggie_write_regs(struct maggie *m, u16 reg, const u16 *val, unsigned int count)
{
	int ret;

	lockdep_assert_held(&m->lock);
	ret = maggie_power(m, true);
	if (ret)
		return ret;
	while (count && !ret) {
		unsigned int n = min_t(unsigned int, count, MAGGIE_BURST);

		ret = maggie_write_burst(m, reg, val, n);
		reg += n;
		val += n;
		count -= n;
	}
	maggie_power(m, false);
	if (ret)
		dev_err(&m->spi->dev, "write of register %#06x: %d\n", reg, ret);
	return ret;
}

static int maggie_write(struct maggie *m, u16 reg, u16 val)
{
	return maggie_write_regs(m, reg, &val, 1);
}

/* A read is address, 0x80, then two bytes clocked out, high byte first. */
static int maggie_read(struct maggie *m, u16 reg, u16 *val)
{
	u8 tx[5] = { reg >> 8, reg, 0x80 }, rx[5] = {};
	struct spi_transfer t = { .tx_buf = tx, .rx_buf = rx, .len = sizeof(tx) };
	int ret;

	lockdep_assert_held(&m->lock);
	ret = maggie_power(m, true);
	if (ret)
		return ret;
	ret = spi_sync_transfer(m->spi, &t, 1);
	maggie_power(m, false);
	if (ret)
		return ret;
	*val = rx[3] << 8 | rx[4];
	return 0;
}

/*
 * AppleMaggieArcAudio's configuration, in its order. The calibration step is
 * missing here, so this always ends the way iOS ends when the calibration is
 * missing: drive limits and gains at zero.
 */
static int maggie_configure(struct maggie *m)
{
	struct device *dev = &m->spi->dev;
	const __le16 *coef;
	int len, ret, i;

	lockdep_assert_held(&m->lock);
	if (m->power) {
		dev_err(dev, "AOP clock and enable still held by an earlier stop\n");
		return -EBUSY;
	}

	/*
	 * maggie_power() by hand, one step per AOP call. A stop leaves what
	 * was switched on switched on: that is the state under test.
	 */
	if (!maggie_step(m, MAGGIE_STEP_AOP_MCLK, "AOP: master clock on (SPUApp 0xd0 = 1)"))
		return MAGGIE_STOPPED;
	ret = apple_spuapp_mclk(m->spuapp, true);
	if (ret)
		return ret;
	if (!maggie_step(m, MAGGIE_STEP_AOP_ENABLE, "AOP: Maggie enable on (SPUApp 0xd1 = 1)"))
		return MAGGIE_STOPPED;
	ret = apple_spuapp_maggie_enable(m->spuapp, true);
	if (ret) {
		apple_spuapp_mclk(m->spuapp, false);
		return ret;
	}
	m->power = 1;

	if (!maggie_step(m, MAGGIE_STEP_REGISTERS,
			 "register writes: coefficients, fixed values, safe state"))
		return MAGGIE_STOPPED;

	coef = of_get_property(dev->of_node, "apple,maggie-coefficients", &len);
	if (coef && len >= 2 && !(len & 1)) {
		unsigned int count = len / 2;
		u16 *words = kmalloc_array(count, sizeof(*words), GFP_KERNEL);

		if (!words) {
			ret = -ENOMEM;
			goto out;
		}
		for (i = 0; i < count; i++)
			words[i] = le16_to_cpu(coef[i]);
		ret = maggie_write_regs(m, MAGGIE_REG_COEFFICIENTS, words, count);
		kfree(words);
		if (ret)
			goto out;
	} else {
		dev_warn(dev, "no apple,maggie-coefficients: filter coefficients not written\n");
	}

	ret = maggie_write(m, 0x6001, 0);
	ret = ret ?: maggie_write(m, 0x46, 0xffff);
	ret = ret ?: maggie_write(m, 0x47, 1);
	ret = ret ?: maggie_write(m, 0x48, 1);
	ret = ret ?: maggie_write(m, 0x49, 3);
	ret = ret ?: maggie_write(m, 0x3000, 0xff);
	ret = ret ?: maggie_write(m, 0x3001, 0xff);
	if (ret)
		goto out;

	/* No calibration: iOS's "unable to configure" state. */
	/*
	 * iOS sets bits 0-1 of 0x6002 and bit 2 of 0x6001 in its own copy of
	 * these write-only registers, which holds 0 for both at this point.
	 */
	ret = maggie_write(m, 0x6002, 3);
	ret = ret ?: maggie_write(m, 0x6001, 4);
	ret = ret ?: maggie_write(m, 0x42, 0);
	ret = ret ?: maggie_write(m, 0x43, 0);
	ret = ret ?: maggie_write(m, 0x10, 0);
	ret = ret ?: maggie_write(m, 0x17, 0);
	if (!ret)
		dev_info(dev, "configured without calibration: output held at zero, not ready\n");
out:
	maggie_power(m, false);
	return ret;
}

static int maggie_load(struct maggie *m)
{
	struct device *dev = &m->spi->dev;
	const struct firmware *fw;
	const u8 *tail;
	size_t len;
	int ret, i;
	u16 crc;

	if (!m->reset || !m->done)
		return -ENODEV;
	if (!maggie_step(m, MAGGIE_STEP_FIRMWARE, "read " MAGGIE_FIRMWARE))
		return MAGGIE_STOPPED;
	ret = request_firmware(&fw, MAGGIE_FIRMWARE, dev);
	if (ret) {
		dev_err(dev, "no firmware %s: %d\n", MAGGIE_FIRMWARE, ret);
		return ret;
	}
	if (fw->size <= MAGGIE_TRAILER) {
		ret = -EINVAL;
		goto out;
	}
	len = fw->size - MAGGIE_TRAILER;
	tail = fw->data + len;
	if (tail[0] != 0x22 || tail[3] != 0x01 || tail[4] != 0x06) {
		dev_err(dev, "%s does not end in Apple's trailer\n", MAGGIE_FIRMWARE);
		ret = -EINVAL;
		goto out;
	}
	crc = tail[1] << 8 | tail[2];

	mutex_lock(&m->lock);
	m->loaded = false;
	for (i = 1; i <= MAGGIE_DOWNLOAD_TRIES; i++) {
		ret = maggie_download(m, fw->data, len, crc);
		if (ret >= 0)	/* loaded, or ended by stop_after */
			break;
		dev_warn(dev, "bitstream download failed (try %d): %d\n", i, ret);
	}
	if (!ret) {
		m->loaded = true;
		dev_info(dev, "bitstream loaded (%zu bytes), DONE high, CRC %#06x %s\n", len,
			 m->crc_read, m->crc_ok ? "ok" : "MISMATCH");
		ret = maggie_configure(m);
		if (ret < 0)
			dev_err(dev, "configuration failed: %d\n", ret);
	}
	mutex_unlock(&m->lock);
out:
	release_firmware(fw);
	return ret;
}

/*
 * debugfs
 *
 * status:  download state and Maggie's three status registers.
 * reg:     write "<reg>" to choose a register to read back, "<reg> <value>"
 *          to write one (hex). Writes go straight to the FPGA: the waveform
 *          and gain registers are not for experiments.
 * reload:  write 1 to load the bitstream and configure again.
 */
static int maggie_status_show(struct seq_file *s, void *unused)
{
	static const u16 regs[] = { MAGGIE_REG_STATUS0, MAGGIE_REG_STATUS1, MAGGIE_REG_FAULTS };
	struct maggie *m = s->private;
	int i;

	mutex_lock(&m->lock);
	seq_printf(s, "loaded %d done %d crc_read %#06x crc_expected %#06x\n", m->loaded,
		   gpiod_get_value_cansleep(m->done), m->crc_read, m->crc_expected);
	for (i = 0; m->loaded && i < ARRAY_SIZE(regs); i++) {
		u16 val;
		int ret = maggie_read(m, regs[i], &val);

		if (ret)
			seq_printf(s, "reg %#06x: error %d\n", regs[i], ret);
		else
			seq_printf(s, "reg %#06x: %#06x\n", regs[i], val);
	}
	mutex_unlock(&m->lock);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(maggie_status);

static int maggie_reg_show(struct seq_file *s, void *unused)
{
	struct maggie *m = s->private;
	u16 val;
	int ret;

	mutex_lock(&m->lock);
	ret = m->loaded ? maggie_read(m, m->dbg_reg, &val) : -ENODEV;
	if (!ret)
		seq_printf(s, "%#06x: %#06x\n", m->dbg_reg, val);
	mutex_unlock(&m->lock);
	return ret;
}

static int maggie_reg_open(struct inode *inode, struct file *file)
{
	return single_open(file, maggie_reg_show, inode->i_private);
}

static ssize_t maggie_reg_write(struct file *file, const char __user *ubuf, size_t count,
				loff_t *ppos)
{
	struct maggie *m = file_inode(file)->i_private;
	unsigned int reg, val;
	char buf[32] = {};
	int n, ret = 0;

	if (count >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, count))
		return -EFAULT;
	n = sscanf(buf, "%x %x", &reg, &val);
	if (n < 1 || reg > 0xffff || (n == 2 && val > 0xffff))
		return -EINVAL;

	mutex_lock(&m->lock);
	m->dbg_reg = reg;
	if (n == 2)
		ret = m->loaded ? maggie_write(m, reg, val) : -ENODEV;
	mutex_unlock(&m->lock);
	return ret ? ret : count;
}

static const struct file_operations maggie_reg_fops = {
	.owner = THIS_MODULE,
	.open = maggie_reg_open,
	.read = seq_read,
	.write = maggie_reg_write,
	.llseek = seq_lseek,
	.release = single_release,
};

static ssize_t maggie_reload_write(struct file *file, const char __user *ubuf, size_t count,
				   loff_t *ppos)
{
	struct maggie *m = file_inode(file)->i_private;
	bool on;
	int ret;

	ret = kstrtobool_from_user(ubuf, count, &on);
	if (ret)
		return ret;
	if (!on)
		return -EINVAL;
	ret = maggie_load(m);
	return ret < 0 ? ret : count;
}

static const struct file_operations maggie_reload_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.write = maggie_reload_write,
	.llseek = noop_llseek,
};

static void maggie_debugfs_remove(void *data)
{
	debugfs_remove_recursive(data);
}

static void maggie_put_spuapp(void *data)
{
	put_device(data);
}

static int maggie_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct maggie *m;
	int ret;

	m = devm_kzalloc(dev, sizeof(*m), GFP_KERNEL);
	if (!m)
		return -ENOMEM;
	m->spi = spi;
	mutex_init(&m->lock);
	spi_set_drvdata(spi, m);

	m->spuapp = apple_spuapp_get(dev->of_node);
	if (IS_ERR(m->spuapp))
		return dev_err_probe(dev, PTR_ERR(m->spuapp), "no SPUApp service\n");
	ret = devm_add_action_or_reset(dev, maggie_put_spuapp, m->spuapp);
	if (ret)
		return ret;

	m->debugfs = debugfs_create_dir("apple-maggie", NULL);
	debugfs_create_file("status", 0400, m->debugfs, m, &maggie_status_fops);
	debugfs_create_file("reg", 0600, m->debugfs, m, &maggie_reg_fops);
	debugfs_create_file("reload", 0200, m->debugfs, m, &maggie_reload_fops);
	ret = devm_add_action_or_reset(dev, maggie_debugfs_remove, m->debugfs);
	if (ret)
		return ret;

	if (!maggie_step(m, MAGGIE_STEP_BIND, "bound, nothing touched"))
		return 0;

	if (!maggie_step(m, MAGGIE_STEP_RESET_GPIO, "reset GPIO 22: output, reset released"))
		return 0;
	m->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(m->reset))
		return dev_err_probe(dev, PTR_ERR(m->reset), "no reset GPIO\n");
	if (!maggie_step(m, MAGGIE_STEP_DONE_GPIO, "done GPIO 26: input"))
		return 0;
	m->done = devm_gpiod_get(dev, "done", GPIOD_IN);
	if (IS_ERR(m->done))
		return dev_err_probe(dev, PTR_ERR(m->done), "no done GPIO\n");

	/* A failed download leaves the device bound, for "reload" and "status". */
	ret = maggie_load(m);
	if (ret < 0)
		dev_err(dev, "Maggie not running: %d\n", ret);
	return 0;
}

static const struct of_device_id maggie_of_match[] = {
	{ .compatible = "apple,maggie-d10" },
	{}
};
MODULE_DEVICE_TABLE(of, maggie_of_match);

static const struct spi_device_id maggie_spi_id[] = {
	{ "maggie-d10" },
	{}
};
MODULE_DEVICE_TABLE(spi, maggie_spi_id);

static struct spi_driver maggie_driver = {
	.driver = {
		.name = "apple-maggie",
		.of_match_table = maggie_of_match,
	},
	.probe = maggie_probe,
	.id_table = maggie_spi_id,
};
module_spi_driver(maggie_driver);

MODULE_FIRMWARE(MAGGIE_FIRMWARE);
MODULE_DESCRIPTION("Apple Maggie haptics FPGA (iPhone 7)");
MODULE_LICENSE("Dual MIT/GPL");
