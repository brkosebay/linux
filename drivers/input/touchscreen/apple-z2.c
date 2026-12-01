/*
 * Driver for multi-touch panels found on S5L8940X (Apple A5) SoC-base mobile devices.
 *
 * Copyright (C) 2020 Corellium LLC
 *
 * Based on: surface3_spi.c
 *   Copyright (c) 2016 Red Hat Inc.
 */

#include <linux/kernel.h>
#include <linux/kref.h>

#include <linux/delay.h>
#include <linux/completion.h>
#include <linux/clk.h>
#include <linux/gpio/consumer.h>
#include <linux/regulator/consumer.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/input/touchscreen.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/of.h>
#include <linux/spi/spi.h>
#include <linux/miscdevice.h>
#include <linux/uaccess.h>
#include <linux/math64.h>
#include <linux/firmware.h>
#include <linux/workqueue.h>
#include <linux/unaligned.h>

struct hxt_metrics {
    int left, right;
    int top, bottom;
};

#define HXT_IOC_MAGIC           'h'
#define HXT_IOC_SET_CS          _IOW(HXT_IOC_MAGIC, 1, __u32)
#define HXT_IOC_RESET           _IO(HXT_IOC_MAGIC, 2)
#define HXT_IOC_READY           _IO(HXT_IOC_MAGIC, 3)
#define HXT_IOC_SETUP_IRQ       _IO(HXT_IOC_MAGIC, 4)
#define HXT_IOC_WAIT_IRQ        _IOW(HXT_IOC_MAGIC, 5, __u32)
#define HXT_IOC_METRICS         _IOW(HXT_IOC_MAGIC, 6, struct hxt_metrics)
#define HXT_IOC_SET_DL          _IOW(HXT_IOC_MAGIC, 7, __u32)

#define MAX_DATA_CHUNK          16384

/* Tracing for the bring-up: every command sent after the firmware upload and
 * the digitizer's answer, every ATTN with the phase it arrived in, every frame
 * read and every touch in it, until the budget runs out.  Off now that it all
 * works; on demand:
 *     echo 300 > /sys/module/apple_z2/parameters/debug */
static int hxt_dbg;
module_param_named(debug, hxt_dbg, int, 0644);
MODULE_PARM_DESC(debug, "lines of boot/report tracing left to print");

#define hxt_trace(hxt, fmt, ...) do {                                   \
        if(hxt_dbg > 0) {                                               \
            hxt_dbg--;                                                  \
            dev_info(&(hxt)->spi->dev, fmt, ##__VA_ARGS__);             \
        }                                                               \
    } while(0)

/* Report bf, which starts the scan after an in-kernel bootload.  iOS's
 * userspace (MultitouchSupport) sets it, and its value is the device's:
 * 9b 0b 0b 02 on the iPad mini (P105), 9f 0b 0b 02 on the iPad 2 and 3.  The
 * iPhone 5's has not been traced yet, so the mini's is the default and
 * apple_z2.bf=0x... on the command line tries another. */
static uint z2_bf = 0x9b0b0b02;
module_param_named(bf, z2_bf, uint, 0644);
MODULE_PARM_DESC(bf, "report bf (4 bytes, big-endian) that starts the scan after an in-kernel boot");

struct hx_touch_data {
    struct kref ref;
    struct mutex mutex;
    bool detached;
    bool powered;
    struct clk *clk;
    struct spi_device *spi;
    struct miscdevice misc_dev;
    struct gpio_desc *gpiod_reset;
    struct gpio_desc *gpiod_cs;
    struct gpio_desc *gpiod_irq;
    struct gpio_desc *gpiod_dl;
    struct input_dev *input_dev;
    struct regulator *regu_hv;
    struct regulator *regu_core;
    struct regulator *regu_pmuclk;
    struct completion irq_done;
    u32 generation;
    int misc_dev_inuse;
    int ready;
    int virq;
    u8 tx_data[MAX_DATA_CHUNK];
    u8 rx_data[MAX_DATA_CHUNK];
    unsigned rx_size, rx_rdptr;
    struct hxt_metrics metrics;
    struct touchscreen_properties prop;
    unsigned read_tag;
    unsigned nirq, nxfer, nbytes, nframes, nretries;

    /* In-kernel N1 bootload (DT firmware-name), see hx_touch_n1_boot() */
    bool kboot;
    const char *fw_name;
    u32 fll_mval, ref_clk_div, clk32_val;
    struct work_struct boot_work;
};

#define miscdev_to_hxt(md) container_of(md, struct hx_touch_data, misc_dev)

/* A frame's payload, as P105's digitizer sends it and iOS 8.4.1 reads it
 * (logs/ios-mtlog1.txt; docs/research/p105-z2-boot.md): [16] is the number
 * of touches, and from [24] each touch is 30 bytes -- [0] id, [1] state,
 * [4..5] x, [6..7] y (signed, the units of report d9's surface), [12..13]
 * and [14..15] the major and minor width, [16..17] the angle.  States are
 * Apple's path stages: 3 make-touch and 4 touching mean a finger on the
 * glass, anything else is on its way off.  There are no frames without a
 * finger: the last one of a touch carries its lift.
 *
 * The iPad 2's Z2F13 (family 0x13) sends 28 bytes a touch: frames of
 * 24 + 28 n bytes, seen on the K93 2026-11-09, which the 30-byte stride
 * rejected outright.  The record is taken to be the same one without its
 * last field, so the stride comes from the frame and the offsets stay (iOS
 * 8.4.1's Z2F13 firmware sends the 30-byte one again); the first frames with
 * touches are dumped once, with dynamic debug on, so that can be checked. */
static void hx_touch_process_report(struct hx_touch_data *hxt, u8 *data, unsigned len)
{
    static unsigned dumped;
    unsigned ntouch, i, finger, state, down, stride;
    u8 *touch;
    long long posx, posy;
    unsigned widthm, widthu;
    s16 angle;
    int slot;

    if(len < 24) {
        input_mt_sync_frame(hxt->input_dev);
        input_sync(hxt->input_dev);
        return;
    }

    ntouch = data[16];
    stride = ntouch ? (len - 24) / ntouch : 30;
    stride = stride >= 30 ? 30 : 28;
    if(len < 24 + ntouch * stride) {
        dev_warn_ratelimited(&hxt->spi->dev, "frame too short for %u touches (%u bytes)\n", ntouch, len);
        return;
    }
    if(ntouch && dumped < 6) {
        dumped++;
        dev_info(&hxt->spi->dev, "frame, %u touch(es) of %u bytes (%u): %*ph\n",
                 ntouch, stride, len, min(len, 24u), data);
        for(i = 0; i < ntouch && i < 2; i++)
            dev_info(&hxt->spi->dev, "  touch %u: %*ph\n", i, stride, data + 24 + stride * i);
    }

    for(i=0; i<ntouch; i++) {
        touch = data + 24 + stride * i;
        finger = touch[0];
        state = touch[1];
        down = state == 3 || state == 4;
        posx = (s16)(touch[4] | ((unsigned)touch[5] << 8));
        posy = (s16)(touch[6] | ((unsigned)touch[7] << 8));
        widthm = touch[12] | ((unsigned)touch[13] << 8);
        widthu = touch[14] | ((unsigned)touch[15] << 8);
        angle = touch[16] | ((unsigned)touch[17] << 8);

        hxt_trace(hxt, "touch id %u state %u x %lld y %lld w %u/%u\n",
                  finger, state, posx, posy, widthm, widthu);

        posx = div_s64((s64)4096 * (posx - hxt->metrics.left), hxt->metrics.right - hxt->metrics.left);
        posy = div_s64((s64)4096 * (posy - hxt->metrics.top), hxt->metrics.bottom - hxt->metrics.top);
        posx = clamp_val(posx, 0, 4096);
        posy = clamp_val(posy, 0, 4096);
        angle = 0x4000 - angle;

        slot = input_mt_get_slot_by_key(hxt->input_dev, finger);
        if(slot < 0)
            continue;
        input_mt_slot(hxt->input_dev, slot);
        input_mt_report_slot_state(hxt->input_dev, MT_TOOL_FINGER, down);
        if(down) {
            /* the panel's y grows bottom to top -- touchscreen-inverted-y */
            touchscreen_report_pos(hxt->input_dev, &hxt->prop, posx, posy, true);
            input_report_abs(hxt->input_dev, ABS_MT_WIDTH_MAJOR, widthm);
            input_report_abs(hxt->input_dev, ABS_MT_WIDTH_MINOR, widthu);
            input_report_abs(hxt->input_dev, ABS_MT_ORIENTATION, angle);
        }
    }

    input_mt_sync_frame(hxt->input_dev);
    input_sync(hxt->input_dev);
}

static u16 hx_touch_sum16(const u8 *p, unsigned n)
{
    u16 s = 0;

    while(n--)
        s += *p++;
    return s;
}

/* The digitizer owns its CS GPIO. Apply its SPI timings at the edges;
 * boards without specified timings use the original z2-boot window. */
static int hx_touch_xfer(struct hx_touch_data *hxt, const u8 *tx, u8 *rx, unsigned n)
{
    struct spi_transfer xfer = { .tx_buf = tx, .rx_buf = rx, .len = n };
    int ret;

    gpiod_direction_output(hxt->gpiod_cs, 0);
    if(hxt->spi->cs_setup.value)
        spi_delay_exec(&hxt->spi->cs_setup, &xfer);
    else
        usleep_range(1000, 1200);
    ret = spi_sync_transfer(hxt->spi, &xfer, 1);
    if(hxt->spi->cs_hold.value)
        spi_delay_exec(&hxt->spi->cs_hold, &xfer);
    gpiod_direction_output(hxt->gpiod_cs, 1);
    if(!hxt->spi->cs_hold.value)
        usleep_range(1000, 1200);
    return ret;
}

#define Z2_MAX_PACKET   1944    /* device info e2: 0x798 */

/* A frame, the way AppleMultitouchZ2SPI reads one (12H321: result length
 * 0x80605be0, result data 0x80605d5c), which the old read -- a 16-byte
 * header, then the rest with no command and no checksum, frames capped at
 * 326 bytes -- was not:
 *   eb seq 00.. csum16([0..13]) at [14..15]    -> eX LL.. csum at [14..15]
 *   eb seq 01 00.. csum16([0..13]) at the end, LL + 5 bytes
 *                                              -> ea seq LL hcsum payload csum
 * the first five answer bytes sum to 0, the payload's sum16 is in the last
 * two; seq goes 1, 2, 1, ... after each good read.  -ENOENT: nothing to read. */
static int hx_touch_read_report(struct hx_touch_data *hxt)
{
    u8 *q = hxt->tx_data, *r = hxt->rx_data;
    unsigned seq = 1 + hxt->read_tag, len, n, plen, tries;
    u16 s;
    int ret;

    /* A query answered with a length, then the data answered with the
     * status again (e1 38 00 eb 01 ..: the chip still on the query) is a
     * frame not ready yet -- ask for the length again and read again, as
     * AppleMultitouchZ2SPI does after a failed read (its +0x823). */
    for(tries = 0; tries < 4; tries++) {
        memset(q, 0, 16);
        q[0] = 0xeb;
        q[1] = seq;
        s = hx_touch_sum16(q, 14);
        q[14] = s;
        q[15] = s >> 8;
        ret = hx_touch_xfer(hxt, q, r, 16);
        if(ret)
            return ret;
        hxt_trace(hxt, "q %u: %16ph\n", seq, r);
        if((r[0] & 0xf0) != 0xe0 || (r[14] | r[15] << 8) != hx_touch_sum16(r, 14))
            continue;
        len = r[1] | r[2] << 8;
        if(!len)
            return -ENOENT;
        if(len > Z2_MAX_PACKET) {
            dev_warn_ratelimited(&hxt->spi->dev, "result length %u, more than %u\n", len, Z2_MAX_PACKET);
            return -EIO;
        }

        n = len + 5;
        memset(q, 0, n);
        q[0] = 0xeb;
        q[1] = seq;
        q[2] = 1;
        s = hx_touch_sum16(q, 14);
        q[n - 2] = s;
        q[n - 1] = s >> 8;
        ret = hx_touch_xfer(hxt, q, r, n);
        if(ret)
            return ret;
        hxt_trace(hxt, "d %u: %16ph (%u)\n", seq, r, n);
        if(r[0] == 0xea || r[0] == 0xeb)
            break;
        hxt->nretries++;
    }
    if(tries == 4) {
        dev_warn_ratelimited(&hxt->spi->dev, "no frame after 4 tries: %5ph\n", r);
        return -EIO;
    }

    plen = r[2] | r[3] << 8;
    if(r[1] != seq || ((r[0] + r[1] + r[2] + r[3] + r[4]) & 0xff) || plen < 2 || plen + 5 > n) {
        dev_warn_ratelimited(&hxt->spi->dev, "bad frame header %5ph (asked %u)\n", r, n);
        return -EIO;
    }
    if(hx_touch_sum16(r + 5, plen - 2) != (r[plen + 3] | r[plen + 4] << 8)) {
        dev_warn_ratelimited(&hxt->spi->dev, "bad frame checksum (%u bytes)\n", plen);
        return -EIO;
    }
    hxt->read_tag = !hxt->read_tag;
    hxt->nframes++;
    hx_touch_process_report(hxt, r + 5, plen - 2);
    return 0;
}

/* Read while ATTN stays asserted: the interrupt is on its falling edge, and
 * a frame left unread leaves the line low with no edge to come -- which is
 * also why a failed read does not end the loop while the line is down. */
static void hx_touch_read_all_reports(struct hx_touch_data *hxt)
{
    int i, ret;

    for(i = 0; i < 16; i++) {
        ret = hx_touch_read_report(hxt);
        if(gpiod_get_value(hxt->gpiod_irq) <= 0)
            break;
        if(ret)
            usleep_range(1000, 2000);
    }
}

static irqreturn_t hx_touch_irq_handler(int irq, void *dev_id)
{
    struct hx_touch_data *hxt = dev_id;

    mutex_lock(&hxt->mutex);

    if(!hxt->powered) {
        mutex_unlock(&hxt->mutex);
        return IRQ_HANDLED;
    }

    hxt->nirq++;
    hxt_trace(hxt, "ATTN #%u, %s\n", hxt->nirq, hxt->ready ? "reading reports" : "boot phase");
    if(hxt->ready) {
        hx_touch_read_all_reports(hxt);
    } else
        complete(&hxt->irq_done);

    mutex_unlock(&hxt->mutex);

    return IRQ_HANDLED;
}

static int hx_touch_power_on(struct hx_touch_data *hxt)
{
    int ret;

    /* Rails first (over I2C, through the PMU), then reset and chip select,
     * then the 32 kHz clock.  An older note here said reset "clobbers SCL":
     * that was reset being put on GPIO 5, which is not the digitizer's reset
     * at all -- the ADT's 0x0205 is pin 21.  See pinctrl-s5l8940x-gpio.c. */

    /* The ADT's function-clock_enable-pmu, the one enable in the digitizer's
     * bring-up list we used to skip.  It is PMU GPIO0, and the register is not
     * in the LDO range at all: AppleD1946PMU::_setGPIOFunction in the 12H321
     * kernelcache computes it as gpio + 0x61, so GPIO0 is register 0x61.  In
     * that register 0x60 is the direction/enable field, 0x02 is the output
     * level and 0x1d is preserved configuration.  (An earlier note in
     * docs/research had this as 0x200/0x201 -- that is the LDO range, which is
     * why writing there changed nothing.)
     *
     * Without this the Z2 comes up powered and clocked but never runs its
     * bootloader: it drives nothing on MISO, so reads come back as our own TX,
     * and it never pulls ATTN, so hx-touchd times out on the boot IRQ. */
    if(hxt->regu_pmuclk) {
        dev_dbg(&hxt->spi->dev, "Z2-OPEN: regulator_enable pmuclk (clock_enable-pmu, PMU GPIO0 @ 0x61)\n");
        ret = regulator_enable(hxt->regu_pmuclk);
        dev_dbg(&hxt->spi->dev, "Z2-OPEN: regu_pmuclk ret=%d\n", ret);
        if(ret)
            return ret;
        usleep_range(5000, 6000);
    }

    dev_dbg(&hxt->spi->dev, "Z2-OPEN: regulator_enable hv\n");
    ret = regulator_enable(hxt->regu_hv);
    dev_dbg(&hxt->spi->dev, "Z2-OPEN: regu_hv ret=%d\n", ret);
    if(ret)
        goto disable_pmuclk;
    usleep_range(5000, 6000);
    dev_dbg(&hxt->spi->dev, "Z2-OPEN: regulator_enable core\n");
    ret = regulator_enable(hxt->regu_core);
    dev_dbg(&hxt->spi->dev, "Z2-OPEN: regu_core ret=%d\n", ret);
    if(ret)
        goto disable_hv;
    usleep_range(5000, 6000);

    dev_dbg(&hxt->spi->dev, "Z2-OPEN: reset=0\n");
    gpiod_direction_output(hxt->gpiod_reset, 0);

    dev_dbg(&hxt->spi->dev, "Z2-OPEN: cs=1\n");
    gpiod_direction_output(hxt->gpiod_cs, 1);

    dev_dbg(&hxt->spi->dev, "Z2-OPEN: clk_prepare_enable (Cmwp!)\n");
    ret = clk_prepare_enable(hxt->clk);
    dev_dbg(&hxt->spi->dev, "Z2-OPEN: clk ret=%d\n", ret);
    if(ret < 0)
        goto disable_core;

    usleep_range(2000, 2500);
    dev_dbg(&hxt->spi->dev, "Z2-OPEN: enable_irq\n");
    hxt->powered = true;
    enable_irq(hxt->virq);

    hxt->nirq = hxt->nxfer = hxt->nbytes = hxt->nframes = hxt->nretries = 0;
    return 0;

disable_core:
    regulator_disable(hxt->regu_core);
disable_hv:
    regulator_disable(hxt->regu_hv);
disable_pmuclk:
    if(hxt->regu_pmuclk)
        regulator_disable(hxt->regu_pmuclk);
    return ret;
}

static void hx_touch_power_off(struct hx_touch_data *hxt)
{
    /* The threaded IRQ also takes mutex and will skip a powered-down panel. */
    hxt->powered = false;
    disable_irq_nosync(hxt->virq);
    gpiod_direction_output(hxt->gpiod_reset, 0);
    usleep_range(2000, 2500);
    gpiod_direction_output(hxt->gpiod_cs, 0);

    clk_disable_unprepare(hxt->clk);

    usleep_range(2000, 2500);
    regulator_disable(hxt->regu_core);
    usleep_range(2000, 2500);
    regulator_disable(hxt->regu_hv);
    if(hxt->regu_pmuclk) {
        usleep_range(2000, 2500);
        regulator_disable(hxt->regu_pmuclk);
    }

    hxt->rx_size = hxt->rx_rdptr = 0;
    hxt->ready = 0;
}

/* Chip select off, then a 2 ms reset pulse. */
static void hx_touch_reset(struct hx_touch_data *hxt)
{
    hxt->ready = 0;
    gpiod_direction_output(hxt->gpiod_cs, 1);
    usleep_range(1000, 1500);
    gpiod_direction_output(hxt->gpiod_reset, 0);
    usleep_range(2000, 2500);
    gpiod_direction_output(hxt->gpiod_reset, 1);
}

static void hx_touch_free(struct kref *ref)
{
    kfree(container_of(ref, struct hx_touch_data, ref));
}

static void hx_touch_put(void *data)
{
    struct hx_touch_data *hxt = data;

    kref_put(&hxt->ref, hx_touch_free);
}

static int hx_touch_misc_dev_open(struct inode *inode, struct file *filp)
{
    struct hx_touch_data *hxt = miscdev_to_hxt(filp->private_data);
    int ret;

    guard(mutex)(&hxt->mutex);
    dev_dbg(&hxt->spi->dev, "Z2-OPEN: enter\n");
    if(hxt->misc_dev_inuse)
        return -EBUSY;

    ret = hx_touch_power_on(hxt);
    if(ret)
        return ret;
    hxt->misc_dev_inuse = 1;
    kref_get(&hxt->ref);
    dev_dbg(&hxt->spi->dev, "Z2-OPEN: done\n");
    return 0;
}

static int hx_touch_misc_dev_release(struct inode *inode, struct file *filp)
{
    struct hx_touch_data *hxt = miscdev_to_hxt(filp->private_data);

    scoped_guard(mutex, &hxt->mutex) {
        if(!hxt->detached)
            hx_touch_power_off(hxt);
        hxt->misc_dev_inuse = 0;
    }
    hx_touch_put(hxt);
    return 0;
}

static ssize_t hx_touch_misc_dev_write(struct file *filp, const char __user *udata, size_t sz, loff_t *offp)
{
    struct hx_touch_data *hxt = miscdev_to_hxt(filp->private_data);
    struct spi_transfer xfer = { 0 };
    unsigned long retsz;
    int ret;

    guard(mutex)(&hxt->mutex);
    if(hxt->detached)
        return -ENODEV;
    if(hxt->ready)
        return -EINVAL;

    if(sz > MAX_DATA_CHUNK || sz + hxt->rx_size > MAX_DATA_CHUNK)
        return -ENOSPC;

    retsz = copy_from_user(hxt->tx_data, udata, sz);
    if(retsz)
        return -EFAULT;

    xfer.tx_buf = hxt->tx_data;
    xfer.rx_buf = hxt->rx_data + hxt->rx_size;
    xfer.len = sz;
    ret = spi_sync_transfer(hxt->spi, &xfer, 1);
    if(ret < 0) {
        dev_warn(&hxt->spi->dev, "spi_sync_transfer returned %d.\n", ret);
        return ret;
    }

    /* The commands hx-touchd sends once the firmware is in (0xE1..0xEE, 16
     * bytes each) and what comes back; the upload itself is only counted. */
    if(sz == 16 && hxt->tx_data[0] >= 0xE0)
        hxt_trace(hxt, "cmd %16ph -> %16ph\n", hxt->tx_data, hxt->rx_data + hxt->rx_size);
    else {
        hxt->nxfer++;
        hxt->nbytes += sz;
    }

    hxt->rx_size += sz;
    return sz;
}

static ssize_t hx_touch_misc_dev_read(struct file *filp, char __user *udata, size_t sz, loff_t *offp)
{
    struct hx_touch_data *hxt = miscdev_to_hxt(filp->private_data);
    unsigned long ret;

    guard(mutex)(&hxt->mutex);
    if(hxt->detached)
        return -ENODEV;
    if(hxt->ready)
        return -EINVAL;

    if(sz > hxt->rx_size - hxt->rx_rdptr)
        sz = hxt->rx_size - hxt->rx_rdptr;
    if(!sz)
        return 0;

    ret = copy_to_user(udata, hxt->rx_data + hxt->rx_rdptr, sz);
    if(ret)
        return -EFAULT;

    hxt->rx_rdptr += sz;
    if(hxt->rx_rdptr >= hxt->rx_size)
        hxt->rx_size = hxt->rx_rdptr = 0;
    return sz;
}

static long hx_touch_misc_dev_ioctl(struct file *filp, unsigned int cmd, unsigned long arg)
{
    struct hx_touch_data *hxt = miscdev_to_hxt(filp->private_data);
    unsigned long timeout;

    guard(mutex)(&hxt->mutex);
    if(hxt->detached)
        return -ENODEV;

    switch(cmd) {
    case HXT_IOC_SET_CS:
        if(hxt->ready)
            return -EINVAL;
        gpiod_direction_output(hxt->gpiod_cs, !arg);
        return 0;
    case HXT_IOC_SET_DL:
        /* 1 asserts enable_download, like SET_CS; the line's polarity
         * is the DT's (active-low on J1). */
        if(hxt->ready)
            return -EINVAL;
        if(!hxt->gpiod_dl)
            return -ENODEV;
        gpiod_direction_output(hxt->gpiod_dl, !!arg);
        return 0;
    case HXT_IOC_RESET:
        hx_touch_reset(hxt);
        return 0;
    case HXT_IOC_READY:
        if(hxt->ready)
            return -EINVAL;
        gpiod_direction_output(hxt->gpiod_cs, 1);
        if(hxt->gpiod_dl)
            gpiod_direction_output(hxt->gpiod_dl, 0);

        hxt_trace(hxt, "READY after %u ATTN, %u other transfers (%u bytes); metrics x %d..%d y %d..%d\n",
                  hxt->nirq, hxt->nxfer, hxt->nbytes, hxt->metrics.left, hxt->metrics.right,
                  hxt->metrics.top, hxt->metrics.bottom);
        hxt->ready = 1;
        hx_touch_read_all_reports(hxt);
        return 0;
    case HXT_IOC_SETUP_IRQ:
        if(hxt->ready)
            return -EINVAL;
        reinit_completion(&hxt->irq_done);
        return 0;
    case HXT_IOC_WAIT_IRQ:
        if(hxt->ready)
            return -EINVAL;
        timeout = msecs_to_jiffies(arg);
        mutex_unlock(&hxt->mutex);
        timeout = wait_for_completion_timeout(&hxt->irq_done, timeout);
        mutex_lock(&hxt->mutex);
        if(hxt->detached)
            return -ENODEV;
        return timeout ? 0 : -EAGAIN;
    case HXT_IOC_METRICS:
        if(hxt->ready)
            return -EINVAL;
        if(copy_from_user(&hxt->metrics, (void __user *)arg, sizeof(hxt->metrics)))
            return -EFAULT;
        if(hxt->metrics.left == hxt->metrics.right) {
            hxt->metrics.left = 0;
            hxt->metrics.right = 10000;
        }
        if(hxt->metrics.top == hxt->metrics.bottom) {
            hxt->metrics.top = 0;
            hxt->metrics.bottom = 10000;
        }
        return 0;
    }
    return -ENOTTY;
}

static const struct file_operations hx_touch_misc_dev_fops = {
    .owner = THIS_MODULE,
    .open = hx_touch_misc_dev_open,
    .release = hx_touch_misc_dev_release,
    .read = hx_touch_misc_dev_read,
    .write = hx_touch_misc_dev_write,
    .unlocked_ioctl = hx_touch_misc_dev_ioctl,
};

/* ---- In-kernel N1 bootload ---------------------------------------------
 *
 * What userspace z2-boot (Project Cascadia, tools/z2-boot.c) does through
 * /dev/hx-touch on the iPad mini, done here for boards whose DT names the
 * firmware, so the panel comes up with no daemon.  It is iOS 8.4.1's
 * AppleMultitouchN1SPI (MTSPIBootloader_Z2::bootloadDevice, then
 * MTSPIBootloader_N1::performCalibSeq):
 *
 *   reset, HBPP check
 *   firmware      the mtprops' "Constructed Firmware", one HBPP DATA packet
 *                 loading at 0, sent as it is -> ATN_ACK 4bc1
 *   prox cal      ADT prox-calibration to 0x10009600     } DATA packets of
 *   calibration   ADT multi-touch-calibration (syscfg     } <= 0x3f0 bytes,
 *                 MtCl) to 0x10009000                    } each acked 4bc1
 *   calib seq     read 0x10008ffc (version); write fll-mval to 0x10003060,
 *                 ref-clk-div-val to 0x1000305c, 6 to 0x10003058, const-cal
 *                 (3; 2 for version 0x434d11a0) to 0x10003000, clk32-clock-
 *                 enable-val to 0x10003518, each acked 4ad1; read 0x10003800
 *                 (SPI_APU_EN); 1f 01 (request calibration), 65 ms, ATN_ACK
 *   execute       1d 53 at fw-execute-addr 0x10003400, 40 ms
 *
 * The values are the personality's, as iOS 10.3.4's performCalibSeq writes
 * them (raw; ref-clk-div defaults to 0x20 when the personality has none).
 * Then what iOS does once the firmware runs: wake (ee), device info (e2),
 * GET d1 d3 d0 a1 d9 -- d9 is the surface the coordinates come in -- and
 * SET bf, af twice, which starts the scan.
 *
 * HBPP: a 32-bit field is two big-endian halves, low half first; the
 * checksums are byte sums, big-endian. */

#define Z2_N1_FW_EXEC           0x10003400
#define Z2_N1_CAL_ADDR          0x10009000
#define Z2_N1_PROX_ADDR         0x10009600
#define Z2_DATA_MAX             0x3f0

static void z2_put32(u8 *p, u32 v)
{
    p[0] = v >> 8;
    p[1] = v;
    p[2] = v >> 24;
    p[3] = v >> 16;
}

static void z2_arm(struct hx_touch_data *hxt)
{
    reinit_completion(&hxt->irq_done);
}

static bool z2_wait(struct hx_touch_data *hxt, unsigned ms)
{
    return wait_for_completion_timeout(&hxt->irq_done, msecs_to_jiffies(ms));
}

/* Any length, in one chip-select window, through the driver's own buffer. */
static int z2_xfer_long(struct hx_touch_data *hxt, const u8 *buf, size_t n)
{
    size_t off, c;
    int ret = 0;

    gpiod_direction_output(hxt->gpiod_cs, 0);
    usleep_range(1000, 1200);
    for(off = 0; off < n && !ret; off += c) {
        struct spi_transfer xfer = { .tx_buf = hxt->tx_data, .rx_buf = hxt->rx_data };

        c = min_t(size_t, n - off, MAX_DATA_CHUNK);
        memcpy(hxt->tx_data, buf + off, c);
        xfer.len = c;
        ret = spi_sync_transfer(hxt->spi, &xfer, 1);
    }
    gpiod_direction_output(hxt->gpiod_cs, 1);
    usleep_range(1000, 1200);
    return ret;
}

static int z2_atn_ack(struct hx_touch_data *hxt, u16 *st)
{
    u8 *q = hxt->tx_data, *r = hxt->rx_data;
    int ret;

    q[0] = 0x1a;
    q[1] = 0xa1;
    ret = hx_touch_xfer(hxt, q, r, 2);
    *st = r[0] << 8 | r[1];
    return ret;
}

static int z2_long_atn_ack(struct hx_touch_data *hxt, u32 *v)
{
    static const u8 cmd[8] = { 0x1a, 0xa1, 0x18, 0xe1, 0x18, 0xe1, 0x18, 0xe1 };
    u8 *r = hxt->rx_data;
    int ret;

    memcpy(hxt->tx_data, cmd, 8);
    ret = hx_touch_xfer(hxt, hxt->tx_data, r, 8);
    *v = (u32)r[4] << 24 | (u32)r[5] << 16 | (u32)r[2] << 8 | r[3];
    return ret;
}

static bool z2_is_status(u16 w)
{
    return w == 0x18e1 || w == 0x1aa1 || w == 0x1f01 || w == 0x4879 ||
           w == 0x4969 || w == 0x4ad1 || w == 0x4bc1;
}

static bool z2_hbpp_check(struct hx_touch_data *hxt)
{
    u8 *q = hxt->tx_data, *r = hxt->rx_data;
    int i;

    q[0] = 0x1a;
    q[1] = 0xa1;
    for(i = 2; i < 16; i += 2) {
        q[i] = 0x18;
        q[i + 1] = 0xe1;
    }
    if(hx_touch_xfer(hxt, q, r, 16))
        return false;
    dev_info(&hxt->spi->dev, "boot: HBPP check %16ph\n", r);
    return z2_is_status(r[0] << 8 | r[1]) && z2_is_status(r[2] << 8 | r[3]);
}

static int z2_reg_read(struct hx_touch_data *hxt, u32 addr, u32 *v)
{
    u8 *p = hxt->tx_data;
    u16 c;
    int ret;

    p[0] = 0x1c;
    p[1] = 0x73;
    z2_put32(p + 2, addr);
    c = hx_touch_sum16(p + 2, 4);
    p[6] = c >> 8;
    p[7] = c;
    z2_arm(hxt);
    ret = hx_touch_xfer(hxt, p, hxt->rx_data, 8);
    if(ret)
        return ret;
    z2_wait(hxt, 20);
    return z2_long_atn_ack(hxt, v);
}

static int z2_reg_write(struct hx_touch_data *hxt, u32 addr, u32 val)
{
    u8 *p = hxt->tx_data;
    u16 c, st;
    int ret;

    p[0] = 0x1e;
    p[1] = 0x33;
    z2_put32(p + 2, addr);
    z2_put32(p + 6, 0xffffffff);
    z2_put32(p + 10, val);
    c = hx_touch_sum16(p + 2, 12);
    p[14] = c >> 8;
    p[15] = c;
    z2_arm(hxt);
    ret = hx_touch_xfer(hxt, p, hxt->rx_data, 16);
    if(ret)
        return ret;
    z2_wait(hxt, 20);
    ret = z2_atn_ack(hxt, &st);
    if(ret)
        return ret;
    if(st != 0x4ad1) {
        dev_err(&hxt->spi->dev, "boot: write %08x <- %08x: ack %04x, not 4ad1\n", addr, val, st);
        return -EIO;
    }
    return 0;
}

/* A blob into the chip's memory as DATA packets of at most 0x3f0 bytes, each
 * acked 4bc1, five tries each (MTSPIBootloader_Z2's calibration download). */
static int z2_download(struct hx_touch_data *hxt, const char *what, u32 addr,
                       const u8 *src, size_t len)
{
    size_t alen = round_up(len, 4), off, chunk, i, n;
    u8 *pkt, *o, w[4];
    u32 dsum;
    u16 s, st = 0;
    int tries, ret = 0;

    pkt = kmalloc(Z2_DATA_MAX + 16, GFP_KERNEL);
    if(!pkt)
        return -ENOMEM;
    for(off = 0; off < alen && !ret; off += chunk) {
        chunk = min_t(size_t, alen - off, Z2_DATA_MAX);
        pkt[0] = 0x18;
        pkt[1] = 0xe1;
        o = pkt + 2;
        o[0] = 0x30;
        o[1] = 0x01;
        o[2] = chunk >> 10;
        o[3] = chunk >> 2;
        z2_put32(o + 4, addr + off);
        s = hx_touch_sum16(o + 2, 6);
        o[8] = s >> 8;
        o[9] = s;
        dsum = 0;
        for(i = 0; i < chunk; i += 4) {
            memset(w, 0, 4);
            n = off + i < len ? min_t(size_t, len - off - i, 4) : 0;
            memcpy(w, src + off + i, n);
            z2_put32(o + 10 + i, get_unaligned_le32(w));
            dsum += o[10 + i] + o[11 + i] + o[12 + i] + o[13 + i];
        }
        z2_put32(o + 10 + chunk, dsum);
        for(tries = 0; tries < 5; tries++) {
            z2_arm(hxt);
            ret = z2_xfer_long(hxt, pkt, chunk + 16);
            if(ret)
                break;
            z2_wait(hxt, 200);
            ret = z2_atn_ack(hxt, &st);
            if(ret || st == 0x4bc1)
                break;
            dev_warn(&hxt->spi->dev, "boot: %s @ %08zx: ack %04x, retrying\n", what, addr + off, st);
        }
        if(!ret && st != 0x4bc1)
            ret = -EIO;
    }
    kfree(pkt);
    if(ret)
        dev_err(&hxt->spi->dev, "boot: %s to %08x failed: %d\n", what, addr, ret);
    else
        dev_info(&hxt->spi->dev, "boot: %s, %zu bytes to %08x, every packet 4bc1\n", what, len, addr);
    return ret;
}

/* 16 bytes, sum16 of the first 14 in the last two (little-endian); what
 * comes back is the answer to the previous command. */
static int z2_cmd16(struct hx_touch_data *hxt, const u8 *in, u8 *res)
{
    u8 *q = hxt->tx_data, *r = hxt->rx_data;
    u16 s;
    int ret;

    memcpy(q, in, 16);
    s = hx_touch_sum16(q, 14);
    q[14] = s;
    q[15] = s >> 8;
    ret = hx_touch_xfer(hxt, q, r, 16);
    if(res)
        memcpy(res, r, 16);
    return ret;
}

/* GET report as AppleMultitouchZ2SPI's control read: a stage-0 command, then
 * stage 1 with the answer -- 16 bytes (e6), or len + 5 (e7).  out >= 32. */
static int z2_get(struct hx_touch_data *hxt, u8 id, unsigned len, bool lng, u8 *out)
{
    u8 *q = hxt->tx_data, *r = hxt->rx_data;
    u16 s = (lng ? 0xe7 : 0xe6) + id + len;
    unsigned n = lng ? len + 5 : 16;
    int ret;

    memset(q, 0, 16);
    q[0] = lng ? 0xe7 : 0xe6;
    q[1] = id;
    q[3] = len;
    q[14] = s;
    q[15] = s >> 8;
    ret = hx_touch_xfer(hxt, q, r, 16);
    if(ret)
        return ret;
    memset(q, 0, n);
    q[0] = lng ? 0xe7 : 0xe6;
    q[1] = id;
    q[2] = 1;
    q[3] = len;
    q[n - 2] = s;
    q[n - 1] = s >> 8;
    ret = hx_touch_xfer(hxt, q, r, n);
    if(ret)
        return ret;
    memcpy(out, r, n);
    dev_info(&hxt->spi->dev, "boot: GET %02x -> %*ph\n", id, (int)n, out);
    return 0;
}

static void z2_set(struct hx_touch_data *hxt, u8 id, const u8 *data, u8 len)
{
    u8 c[16] = { 0xe4, id, len }, r[16];

    memcpy(c + 3, data, len);
    z2_cmd16(hxt, c, r);
    memset(c, 0, 16);           /* then a clean e1 00, as iOS sends it */
    c[0] = 0xe1;
    z2_cmd16(hxt, c, r);
    dev_info(&hxt->spi->dev, "boot: SET %02x %*ph -> %16ph\n", id, len, data, r);
}

static int hx_touch_n1_boot(struct hx_touch_data *hxt, const u8 *fw, size_t fwlen,
                            const u8 *cal, size_t callen, const u8 *prox, size_t proxlen)
{
    struct device *dev = &hxt->spi->dev;
    u8 c[16], res[16], d9[32], bf[4];
    u32 ver, v;
    u16 st;
    int ret;

    /* hx-touchd's order, which the chip has answered: a reset, a transfer
     * with chip select off so the clock idles at its level, then the reset
     * that counts and the boot ATTN. */
    hx_touch_reset(hxt);
    memset(hxt->tx_data, 0, 4);
    {
        struct spi_transfer idle = { .tx_buf = hxt->tx_data, .rx_buf = hxt->rx_data, .len = 4 };

        spi_sync_transfer(hxt->spi, &idle, 1);
    }
    usleep_range(1000, 1200);
    z2_arm(hxt);
    hx_touch_reset(hxt);
    dev_info(dev, "boot: reset, boot ATTN %s\n", z2_wait(hxt, 500) ? "seen" : "NOT seen in 500 ms");
    if(!z2_hbpp_check(hxt))
        dev_warn(dev, "boot: not in HBPP, carrying on\n");

    z2_arm(hxt);
    ret = z2_xfer_long(hxt, fw, fwlen);
    if(ret)
        return ret;
    z2_wait(hxt, 200);
    ret = z2_atn_ack(hxt, &st);
    if(ret)
        return ret;
    if(st != 0x4bc1) {
        dev_err(dev, "boot: firmware (%zu bytes) not accepted: ack %04x\n", fwlen, st);
        return -EIO;
    }
    dev_info(dev, "boot: firmware, %zu bytes, ack 4bc1\n", fwlen);

    if(prox) {
        ret = z2_download(hxt, "prox calibration", Z2_N1_PROX_ADDR, prox, proxlen);
        if(ret)
            return ret;
    }
    if(cal) {
        ret = z2_download(hxt, "calibration", Z2_N1_CAL_ADDR, cal, callen);
        if(ret)
            return ret;
    }

    ret = z2_reg_read(hxt, 0x10008ffc, &ver);
    if(ret)
        return ret;
    ret = z2_reg_write(hxt, 0x10003060, hxt->fll_mval);
    if(!ret)
        ret = z2_reg_write(hxt, 0x1000305c, hxt->ref_clk_div);
    if(!ret)
        ret = z2_reg_write(hxt, 0x10003058, 6);
    if(!ret)
        ret = z2_reg_write(hxt, 0x10003000, ver == 0x434d11a0 ? 2 : 3);
    if(!ret)
        ret = z2_reg_write(hxt, 0x10003518, hxt->clk32_val);
    if(ret)
        return ret;
    ret = z2_reg_read(hxt, 0x10003800, &v);
    if(ret)
        return ret;
    hxt->tx_data[0] = 0x1f;
    hxt->tx_data[1] = 0x01;
    z2_arm(hxt);
    ret = hx_touch_xfer(hxt, hxt->tx_data, hxt->rx_data, 2);
    if(ret)
        return ret;
    msleep(65);
    ret = z2_atn_ack(hxt, &st);
    if(ret)
        return ret;
    dev_info(dev, "boot: calib seq, version %08x, fll-mval %#x, ref-clk-div %#x, SPI_APU_EN %08x, calibration ack %04x\n",
             ver, hxt->fll_mval, hxt->ref_clk_div, v, st);

    memset(c, 0, 16);
    c[0] = 0x1d;
    c[1] = 0x53;
    z2_put32(c + 2, Z2_N1_FW_EXEC);
    z2_put32(c + 6, 1);
    st = hx_touch_sum16(c + 2, 8);
    c[10] = st >> 8;
    c[11] = st;
    z2_arm(hxt);
    memcpy(hxt->tx_data, c, 12);
    ret = hx_touch_xfer(hxt, hxt->tx_data, hxt->rx_data, 12);
    if(ret)
        return ret;
    msleep(40);
    dev_info(dev, "boot: EXECUTE %08x\n", Z2_N1_FW_EXEC);

    /* What iOS does once the firmware runs. */
    memset(c, 0, 16);
    c[0] = 0xee;                        /* MT_SPI_Z2_WAKE_CMD */
    z2_cmd16(hxt, c, res);
    usleep_range(2000, 2500);
    memset(c, 0, 16);
    c[0] = 0xe2;                        /* device info, answered on the next */
    z2_cmd16(hxt, c, res);
    z2_cmd16(hxt, c, res);
    dev_info(dev, "boot: device info %16ph (family %#x, max packet %u)\n", res, res[1],
             res[3] | res[4] << 8);
    z2_get(hxt, 0xd1, 1, false, d9);
    z2_get(hxt, 0xd3, 12, true, d9);
    z2_get(hxt, 0xd0, 8, false, d9);
    z2_get(hxt, 0xa1, 6, false, d9);
    memset(d9, 0, sizeof(d9));
    z2_get(hxt, 0xd9, 16, true, d9);

    /* d9: width, height (32-bit), then x0 y0 x1 y1 (signed 16-bit), the
     * range the touches' coordinates come in. */
    if(d9[0] == 0xe7 && d9[1] == 0xd9 && d9[2] == 0) {
        int w = d9[3] | d9[4] << 8, h = d9[7] | d9[8] << 8;
        struct hxt_metrics m = {
            .left = (s16)(d9[11] | d9[12] << 8),
            .top = (s16)(d9[13] | d9[14] << 8),
            .right = (s16)(d9[15] | d9[16] << 8),
            .bottom = (s16)(d9[17] | d9[18] << 8),
        };

        if(w > 0 && h > 0 && !(m.right > m.left && m.bottom > m.top &&
                               m.left > -w / 4 && m.right < w + w / 4 &&
                               m.top > -h / 4 && m.bottom < h + h / 4)) {
            m.left = 0;
            m.right = w;
            m.top = 0;
            m.bottom = h;
        }
        if(w > 0 && h > 0)
            hxt->metrics = m;
        dev_info(dev, "boot: surface %d x %d, x %d..%d, y %d..%d\n", w, h,
                 hxt->metrics.left, hxt->metrics.right, hxt->metrics.top, hxt->metrics.bottom);
    } else
        dev_warn(dev, "boot: no surface from d9, x/y 0..10000\n");

    put_unaligned_be32(z2_bf, bf);
    c[0] = 0;
    z2_set(hxt, 0xbf, bf, 4);
    z2_set(hxt, 0xaf, c, 1);
    z2_set(hxt, 0xbf, bf, 4);
    z2_set(hxt, 0xaf, c, 1);

    mutex_lock(&hxt->mutex);
    gpiod_direction_output(hxt->gpiod_cs, 1);
    hxt->ready = 1;
    hx_touch_read_all_reports(hxt);
    mutex_unlock(&hxt->mutex);
    dev_info(dev, "boot: scanning (bf %08x), %u ATTN so far\n", z2_bf, hxt->nirq);
    return 0;
}

/* A calibration blob: the DT property m1n1 copies from the ADT, or a file
 * when the DT has none (or only zeros). */
static const u8 *z2_cal_blob(struct hx_touch_data *hxt, const char *what, const char *prop,
                             const char *file, const struct firmware **fw, size_t *len)
{
    struct device *dev = &hxt->spi->dev;
    const u8 *p;
    int plen;

    p = of_get_property(dev->of_node, prop, &plen);
    if(p && plen > 0 && memchr_inv(p, 0, plen)) {
        *len = plen;
        dev_info(dev, "boot: %s from DT %s, %d bytes, %4ph\n", what, prop, plen, p);
        return p;
    }
    if(!firmware_request_nowarn(fw, file, dev)) {
        if((*fw)->size && memchr_inv((*fw)->data, 0, (*fw)->size)) {
            *len = (*fw)->size;
            dev_info(dev, "boot: %s from %s, %zu bytes, %4ph\n", what, file, *len, (*fw)->data);
            return (*fw)->data;
        }
        release_firmware(*fw);
        *fw = NULL;
    }
    dev_warn(dev, "boot: no %s (DT %s %s, no %s)\n", what, prop, p ? "all zero" : "missing", file);
    *len = 0;
    return NULL;
}

static void hx_touch_boot_work(struct work_struct *work)
{
    struct hx_touch_data *hxt = container_of(work, struct hx_touch_data, boot_work);
    struct device *dev = &hxt->spi->dev;
    const struct firmware *fw = NULL, *calfw = NULL, *proxfw = NULL;
    const u8 *cal, *prox;
    size_t callen, proxlen;
    int ret;

    ret = request_firmware(&fw, hxt->fw_name, dev);
    if(ret) {
        dev_err(dev, "boot: no firmware %s: %d\n", hxt->fw_name, ret);
        goto out;
    }
    if(fw->size < 20 || memcmp(fw->data, "\x18\xe1\x30\x01", 4)) {
        dev_err(dev, "boot: %s is not an HBPP DATA packet\n", hxt->fw_name);
        ret = -EINVAL;
        goto out;
    }
    prox = z2_cal_blob(hxt, "prox calibration", "apple,z2-prox-cal-blob", "apple/z2-prox-cal.bin",
                       &proxfw, &proxlen);
    cal = z2_cal_blob(hxt, "calibration", "apple,z2-cal-blob", "apple/z2-cal.bin", &calfw, &callen);

    scoped_guard(mutex, &hxt->mutex)
        ret = hx_touch_power_on(hxt);
    if(ret) {
        dev_err(dev, "boot: power on failed: %d\n", ret);
        goto out;
    }
    ret = hx_touch_n1_boot(hxt, fw->data, fw->size, cal, callen, prox, proxlen);
    if(ret) {
        dev_err(dev, "boot: failed (%d); powered off, /dev/hx-touch free for z2-boot\n", ret);
        guard(mutex)(&hxt->mutex);
        hx_touch_power_off(hxt);
    }
out:
    release_firmware(proxfw);
    release_firmware(calfw);
    release_firmware(fw);
    if(ret) {
        guard(mutex)(&hxt->mutex);
        hxt->misc_dev_inuse = 0;
    }
}

static int hx_touch_spi_create_touch_input(struct hx_touch_data *hxt)
{
    struct input_dev *input;
    int ret;

    input = devm_input_allocate_device(&hxt->spi->dev);
    if(!input)
        return -ENOMEM;

    hxt->input_dev = input;

    input_set_abs_params(input, ABS_MT_POSITION_X, 0, 4096, 0, 0);
    input_abs_set_res(input, ABS_MT_POSITION_X, 1);
    input_set_abs_params(input, ABS_MT_POSITION_Y, 0, 4096, 0, 0);
    input_abs_set_res(input, ABS_MT_POSITION_Y, 1);
    input_set_abs_params(input, ABS_MT_WIDTH_MAJOR, 0, 65535, 0, 0);
    input_set_abs_params(input, ABS_MT_WIDTH_MINOR, 0, 65535, 0, 0);
    input_set_abs_params(input, ABS_MT_ORIENTATION, -32768, 32767, 0, 0);
    touchscreen_parse_properties(input, true, &hxt->prop);
    input_mt_init_slots(input, 10, INPUT_MT_DIRECT);

    input->name = "S5L8940X Capacitive TouchScreen";
    input->phys = "input/ts";
    input->id.bustype = BUS_SPI;
    input->id.vendor = 0x05ac;
    input->id.product = 0x0001;
    input->id.version = 0x0000;

    ret = input_register_device(input);
    if(ret) {
        dev_err(&hxt->spi->dev, "failed to register input device: %d.", ret);
        return ret;
    }

    return 0;
}

static int hx_touch_spi_probe(struct spi_device *spi)
{
    struct hx_touch_data *hxt;
    struct miscdevice *misc_dev;
    int ret;

    spi->bits_per_word = 8;
    spi->mode = SPI_MODE_0;
    ret = spi_setup(spi);
    if(ret)
        return ret;

    hxt = kzalloc(sizeof(*hxt), GFP_KERNEL);
    if(!hxt)
        return -ENOMEM;

    /* An open hx-touch file may outlive its SPI binding. */
    kref_init(&hxt->ref);
    ret = devm_add_action_or_reset(&spi->dev, hx_touch_put, hxt);
    if(ret)
        return ret;

    mutex_init(&hxt->mutex);
    init_completion(&hxt->irq_done);

    hxt->spi = spi;
    spi_set_drvdata(spi, hxt);

    hxt->regu_hv = devm_regulator_get(&spi->dev, "hv");
    if(IS_ERR(hxt->regu_hv)) {
        if(PTR_ERR(hxt->regu_hv) == -EPROBE_DEFER)
            return PTR_ERR(hxt->regu_hv);
        dev_warn(&spi->dev, "touch panel may not function, missing 'hv-supply': %ld.", PTR_ERR(hxt->regu_hv));
        hxt->regu_hv = NULL;
    }

    hxt->regu_core = devm_regulator_get(&spi->dev, "core");
    if(IS_ERR(hxt->regu_core)) {
        if(PTR_ERR(hxt->regu_core) == -EPROBE_DEFER)
            return PTR_ERR(hxt->regu_core);
        dev_warn(&spi->dev, "touch panel may not function, missing 'core-supply': %ld.", PTR_ERR(hxt->regu_core));
        hxt->regu_core = NULL;
    }

    hxt->regu_pmuclk = devm_regulator_get(&spi->dev, "pmuclk");
    if(IS_ERR(hxt->regu_pmuclk)) {
        if(PTR_ERR(hxt->regu_pmuclk) == -EPROBE_DEFER)
            return PTR_ERR(hxt->regu_pmuclk);
        dev_warn(&spi->dev, "no 'pmuclk-supply' (ADT clock_enable-pmu): %ld.", PTR_ERR(hxt->regu_pmuclk));
        hxt->regu_pmuclk = NULL;
    }

    hxt->gpiod_reset = devm_gpiod_get_index(&spi->dev, "reset", 0, 0);
    if(IS_ERR(hxt->gpiod_reset)) {
        if(PTR_ERR(hxt->gpiod_reset) != -EPROBE_DEFER)
            dev_err(&spi->dev, "failed to get 'reset-gpios': %ld\n", PTR_ERR(hxt->gpiod_reset));
        return PTR_ERR(hxt->gpiod_reset);
    }

    hxt->gpiod_cs = devm_gpiod_get_index(&spi->dev, "cs", 0, 0);
    if(IS_ERR(hxt->gpiod_cs)) {
        if(PTR_ERR(hxt->gpiod_cs) != -EPROBE_DEFER)
            dev_err(&spi->dev, "failed to get 'cs-gpios': %ld\n", PTR_ERR(hxt->gpiod_cs));
        return PTR_ERR(hxt->gpiod_cs);
    }

    hxt->gpiod_irq = devm_gpiod_get_index(&spi->dev, "irq", 0, 0);
    if(IS_ERR(hxt->gpiod_irq)) {
        if(PTR_ERR(hxt->gpiod_irq) != -EPROBE_DEFER)
            dev_err(&spi->dev, "failed to get 'irq-gpios': %ld\n", PTR_ERR(hxt->gpiod_irq));
        return PTR_ERR(hxt->gpiod_irq);
    }

    hxt->gpiod_dl = devm_gpiod_get_optional(&spi->dev, "download", GPIOD_OUT_LOW);
    if(IS_ERR(hxt->gpiod_dl)) {
        if(PTR_ERR(hxt->gpiod_dl) != -EPROBE_DEFER)
            dev_err(&spi->dev, "failed to get 'download-gpios': %ld\n", PTR_ERR(hxt->gpiod_dl));
        return PTR_ERR(hxt->gpiod_dl);
    }

    hxt->clk = devm_clk_get(&spi->dev, NULL);
    if(IS_ERR(hxt->clk))
        return PTR_ERR(hxt->clk);

    hxt->virq = gpiod_to_irq(hxt->gpiod_irq);
    if(hxt->virq < 0) {
        dev_err(&spi->dev, "IRQ GPIO is not usable as an IRQ: %d.\n", hxt->virq);
        return hxt->virq;
    }

    if(of_property_read_u32_index(spi->dev.of_node, "generation", 0, &hxt->generation))
        hxt->generation = 2;

    hxt->metrics.left = 0;
    hxt->metrics.right = 10000;
    hxt->metrics.top = 0;
    hxt->metrics.bottom = 10000;

    gpiod_direction_output(hxt->gpiod_reset, 0);
    gpiod_direction_output(hxt->gpiod_cs, 0);

    ret = hx_touch_spi_create_touch_input(hxt);
    if(ret)
        return ret;

    ret = devm_request_threaded_irq(&spi->dev, hxt->virq, NULL, hx_touch_irq_handler, IRQF_TRIGGER_FALLING | IRQF_ONESHOT, "apple-z2", hxt);
    if(ret)
        return ret;
    disable_irq(hxt->virq);

    misc_dev = &hxt->misc_dev;
    misc_dev->minor = MISC_DYNAMIC_MINOR;
    misc_dev->name = "hx-touch";
    misc_dev->fops = &hx_touch_misc_dev_fops;
    /* A board whose DT names the firmware is booted here, as iOS's
     * AppleMultitouchN1SPI does it; the others keep /dev/hx-touch for
     * userspace (z2-boot).  The values are the board's kext personality. */
    if(!of_property_read_string(spi->dev.of_node, "firmware-name", &hxt->fw_name)) {
        hxt->kboot = true;
        hxt->fll_mval = 0x17d3;
        hxt->ref_clk_div = 0x20;        /* MTSPIBootloader_N1's default */
        hxt->clk32_val = 1;
        of_property_read_u32(spi->dev.of_node, "apple,fll-mval", &hxt->fll_mval);
        of_property_read_u32(spi->dev.of_node, "apple,ref-clk-div-val", &hxt->ref_clk_div);
        of_property_read_u32(spi->dev.of_node, "apple,clk32-clock-enable-val", &hxt->clk32_val);
        INIT_WORK(&hxt->boot_work, hx_touch_boot_work);
        hxt->misc_dev_inuse = 1;
    }

    ret = misc_register(misc_dev);
    if(ret) {
        dev_err(&spi->dev, "failed to register control device: %d.\n", ret);
        return ret;
    }

    if(hxt->kboot)
        schedule_work(&hxt->boot_work);
    return 0;
}

static void hx_touch_spi_remove(struct spi_device *spi)
{
    struct hx_touch_data *hxt = spi_get_drvdata(spi);

    misc_deregister(&hxt->misc_dev);
    if(hxt->kboot)
        cancel_work_sync(&hxt->boot_work);

    guard(mutex)(&hxt->mutex);
    hxt->detached = true;
    complete_all(&hxt->irq_done);
    if(hxt->powered)
        hx_touch_power_off(hxt);
}

static const struct of_device_id hx_touch_of_match[] = {
    { .compatible = "apple,z2-multitouch" },
    { },
};
MODULE_DEVICE_TABLE(of, hx_touch_of_match);

static const struct spi_device_id hx_touch_spi_id[] = {
    { "z2-multitouch" },
    { },
};
MODULE_DEVICE_TABLE(spi, hx_touch_spi_id);

static struct spi_driver hx_touch_spi_driver = {
    .driver = {
        .name = "apple-z2",
        .of_match_table = of_match_ptr(hx_touch_of_match),
    },
    .id_table = hx_touch_spi_id,
    .probe = hx_touch_spi_probe,
    .remove = hx_touch_spi_remove,
};

module_spi_driver(hx_touch_spi_driver);

MODULE_DESCRIPTION("S5L8940X multi-touch driver");
MODULE_AUTHOR("Corellium LLC");
MODULE_LICENSE("GPL v2");
