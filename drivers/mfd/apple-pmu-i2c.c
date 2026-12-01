/*
 * Driver for I2C-based PMUs found on mobile devices with S5L8940X (Apple A5) SoCs.
 *
 * Copyright (C) 2020 Corellium LLC
 */

#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/err.h>
#include <linux/slab.h>
#include <linux/i2c.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/of_device.h>
#include <linux/regmap.h>
#include <linux/reboot.h>
#include <linux/delay.h>
#include <linux/gpio/driver.h>
#include <linux/apple-pmu-i2c.h>
#include <linux/debugfs.h>
#include <linux/gfp.h>
#include <linux/moduleparam.h>
#include <linux/mutex.h>
#include <linux/sizes.h>
#include <linux/smp.h>
#include <linux/soc/apple/s5l-sleep.h>
#include <linux/uaccess.h>
#ifdef CONFIG_ARM
#include <asm/barrier.h>
#include <asm/cacheflush.h>
#include <asm/outercache.h>
#endif

struct apple_pmu_off_info {
    u8 pre_zero_reg;        /* written 0 first (WLED/boost disable) */
    u8 events_reg;          /* read nevents bytes to clear pending events */
    u8 masks_reg;           /* write nevents off_masks bytes */
    u8 nevents;
    const u8 *off_masks;
    u8 alarm_ctrl_reg;      /* written 0x01 (no RTC wake alarm) */
    u8 zero_reg1;           /* written 0 */
    u8 zero_reg2;           /* optional second register written 0 */
    u8 boot_flags_reg;      /* cleared with mask 0xd0 for iBoot */
    u8 standby_reg;         /* ORed with 0x01 in atomic power-off */
};

struct apple_pmu_i2c_info {
    unsigned reg_bits, val_bits;
    unsigned gpio_cfg;      /* GPIO n's configuration register: gpio_cfg + n */
    unsigned ngpio;
    const struct apple_pmu_off_info *off;
    bool kdfu;              /* D1972 system sleep ("pmu go hib") for kDFU */
};

#define APPLE_PMU_GPIO_WAKE     0x02

static const u8 d1946_off_masks[9] = {
    0x88, 0xff, 0xff, 0xff, 0xff, 0xff, 0xae, 0xff, 0xff,
};

static const struct apple_pmu_off_info d1946_off_info = {
    .pre_zero_reg   = 0xd2,
    .events_reg     = 0x01,
    .masks_reg      = 0x12,
    .nevents        = ARRAY_SIZE(d1946_off_masks),
    .off_masks      = d1946_off_masks,
    .alarm_ctrl_reg = 0x5b,
    .zero_reg1      = 0xa1,
    .boot_flags_reg = 0xaf,
    .standby_reg    = 0x1b,
};

/*
 * D1972 (iPhone 5, S5L8950X, ADT "pmu,d1972"): 8-bit register addressing,
 * 12 GPIOs at 0x68 + n (AppleD1972PMU vtable +0x3c4, 14G61 0x810e7678), and
 * the same shutdown sequence as D1946 with shifted registers
 * (AppleD1972PMU::_shutdownGated, 14G61 0x810e7a80):
 *
 *   0x7d = 0                  pre-shutdown disable
 *   read 0x01..0x09           clear pending events
 *   0x12..0x1a = mask table   wake masks (0xae is at byte 5, not byte 6)
 *   0x62 = 0x01               no RTC wake alarm (RTC counter is 0x64..0x67)
 *   0xa2 = 0, 0xa4 = 0
 *   0xb0 &= ~0xd0             boot flags for iBoot
 *   0x68..0x73: bit 1 off     clear wake bit on all 12 input GPIOs (>= 0x60)
 *   0x1b |= 1                 PMU standby
 */
static const u8 d1972_off_masks[9] = {
    0x88, 0xff, 0xff, 0xff, 0xff, 0xae, 0xff, 0xff, 0xff,
};

static const struct apple_pmu_off_info d1972_off_info = {
    .pre_zero_reg   = 0x7d,
    .events_reg     = 0x01,
    .masks_reg      = 0x12,
    .nevents        = ARRAY_SIZE(d1972_off_masks),
    .off_masks      = d1972_off_masks,
    .alarm_ctrl_reg = 0x62,
    .zero_reg1      = 0xa2,
    .zero_reg2      = 0xa4,
    .boot_flags_reg = 0xb0,
    .standby_reg    = 0x1b,
};

static const struct apple_pmu_i2c_info apple_pmu_i2c_d2333_info = { .reg_bits = 16, .val_bits = 8 };
static const struct apple_pmu_i2c_info apple_pmu_i2c_chestnut_info = { .reg_bits = 8, .val_bits = 8 };
/*
 * The PMU on this board is a D1946 -- the ADT node is "pmu,d1946" and the only
 * PMU driver in the 12H321 cache is AppleD1946PMU -- and it takes an 8-bit
 * register address, not 16.  iBoot settles it: its PMU register write (iBEC
 * 2261.30.37, 0xbe6c) builds a two-byte buffer of [reg, value] and calls
 * i2c_write with txlen 2 to address 0x78, and the read beside it uses txlen 1.
 *
 * We had this node on the d2333 profile, so every access sent two address
 * bytes.  Asking for "register 0x020c" put 0x02 on the bus as the register
 * number and 0x0c as data -- which is why every register in 0x00..0xff read
 * back the same byte and why none of the rail writes ever stuck.
 *
 * It also explains the kernelcache offsets, which are all single-byte:
 * _setGPIOFunction uses gpio + 0x61, _setLDO uses ldo + 0x2f with a shared
 * enable at 0x7c.  And it means the ADT's 0x020c and 0x0213 are not addresses
 * at all but flags 0x02 plus an index -- LDO 12 and LDO 19, both inside
 * _setLDO's bounds check of 0x16.
 */
static const struct apple_pmu_i2c_info apple_pmu_i2c_d1946_info = {
    .reg_bits = 8, .val_bits = 8, .gpio_cfg = 0x61, .ngpio = 18,
    .off = &d1946_off_info,
};
static const struct apple_pmu_i2c_info apple_pmu_i2c_d1972_info = {
    .reg_bits = 8, .val_bits = 8, .gpio_cfg = 0x68, .ngpio = 12,
    .off = &d1972_off_info,
    .kdfu = true,
};
/*
 * The iPad 3's D1974 (ADT "pmu,d1974") takes the same 8-bit addressing and
 * the same GPIO configuration bits, but its GPIO n is at 0x64 + n: the
 * Wi-Fi's REG_ON (GPIO 3) is 0x67, the Bluetooth reset (GPIO 2) 0x66, the
 * touch clock (GPIO 0) 0x64.  Only the GPIOs are taken from here; the
 * D1946's power-off is not checked against this chip.
 */
static const struct apple_pmu_i2c_info apple_pmu_i2c_d1974_info = {
    .reg_bits = 8, .val_bits = 8, .gpio_cfg = 0x64, .ngpio = 18,
};

/*
 * Power-off, the way AppleD1946PMU::_shutdownGated (12H321, 0x80ecec80) and
 * AppleD1972PMU::_shutdownGated (14G61, 0x810e7a80) do it.  All of it but the
 * last write runs in the power-off prepare stage, where regmap may still sleep;
 * the last one runs with interrupts off, straight through the I2C adapter's
 * atomic transfer.
 */
static int apple_pmu_power_off_prepare(struct sys_off_data *data)
{
    struct apple_pmu_i2c *pmu = data->cb_data;
    const struct apple_pmu_i2c_info *info = pmu->info;
    const struct apple_pmu_off_info *off = info->off;
    struct regmap *map = pmu->regmap;
    unsigned int i, v;

    if (pmu->event_irq > 0)
        disable_irq(pmu->event_irq);
    if (off->pre_zero_reg)
        regmap_write(map, off->pre_zero_reg, 0);
    for (i = 0; i < off->nevents; i++)
        regmap_read(map, off->events_reg + i, &v);
    for (i = 0; i < off->nevents; i++)
        regmap_write(map, off->masks_reg + i, off->off_masks[i]);
    regmap_write(map, off->alarm_ctrl_reg, 0x01);
    if (off->zero_reg1)
        regmap_write(map, off->zero_reg1, 0);
    if (off->zero_reg2)
        regmap_write(map, off->zero_reg2, 0);
    regmap_update_bits(map, off->boot_flags_reg, 0xd0, 0);
    for (i = 0; i < info->ngpio; i++)
        if (!regmap_read(map, info->gpio_cfg + i, &v) && v >= 0x60 && (v & APPLE_PMU_GPIO_WAKE))
            regmap_write(map, info->gpio_cfg + i, v & ~APPLE_PMU_GPIO_WAKE);
    return NOTIFY_DONE;
}

static int apple_pmu_power_off(struct sys_off_data *data)
{
    struct apple_pmu_i2c *pmu = data->cb_data;
    const struct apple_pmu_off_info *off = pmu->info->off;
    struct i2c_client *client = to_i2c_client(pmu->dev);
    int v = i2c_smbus_read_byte_data(client, off->standby_reg);

    if (v >= 0)
        i2c_smbus_write_byte_data(client, off->standby_reg, v | 0x01);
    mdelay(1000);
    pr_emerg("apple-pmu-i2c: the PMU did not power off (standby %d)\n", v);
    return NOTIFY_DONE;
}

#if IS_ENABLED(CONFIG_ARCH_APPLE_S5L)
/*
 * kDFU through a real system sleep, the way iOS's kloader gets there: an
 * image (the pwned iBSS) in RAM, the reset trampoline pointed at it, and the
 * SoC put to sleep by the PMU.  The RTC wakes it a few seconds later, LLB
 * sees a sleep wake and jumps back through the reset page, and the iBSS runs
 * from a real reset (MMU, caches and SCTLR.V off) instead of from a jump out
 * of Linux.
 *
 * Userspace writes the image to debugfs apple-pmu/kdfu, then reboots with
 * the command "kdfu" (systemctl reboot kdfu): the normal restart path runs
 * (reboot notifiers, device shutdown, CPU1 stopped), and this restart
 * handler, ahead of the watchdog's, does the sleep.  Any other restart is
 * left alone.
 *
 * The PMU writes are AppleD1972PMU's Quiesce action (iOS 8.4.1 N42,
 * 0x80d10ee8), in its order:
 *
 *   0x5e..0x61 = RTC counter + n, 0x62 = 0x41    RTC wake (0x80d11a3c)
 *   [quiesce GPIO profile on 0x68..0x73]          not done here, see below
 *   read 0x01..0x09                               consume pending events
 *   0x43 |= 0x80
 *   0x12..0x1a = 88 ff ff ff ff ae ff ff ff       sleep event masks
 *   "pmu go hib"
 *   0xb0 = (0xb0 & 0x2f) | 0x80                   LLB's resume flag
 *   0x1b |= 0x02                                  hibernate (bit 0 = standby)
 *
 * iOS skips the 0x1b write only for root-domain sleep type 7 (deep idle).
 * The RTC counter and compare count seconds (0x80d15e24 arms "now + 2").
 * The GPIO profile only changes PMU pin configuration: kDFU wants any wake,
 * so it is left out.  The 0x62 = 0x01 before the compare is ours: the
 * compare goes byte by byte here, so the alarm is off while it is torn.
 *
 * XNU then ends in _ml_arm_sleep: caches cleaned, "XSOMPSUS" at reset page
 * +0x80, DSB, WFE (apple_s5l_prepare_sleep_reset()).  Here that all happens
 * before the hibernate write, so the PMU's request is the last thing done.
 *
 * The watchdog stays armed (30 s from the sleep request): if the SoC never
 * goes down, the bite resets it, LLB finds no PMU wake, clears 0xb0's flag
 * and boots iOS.
 */
#define D1972_EVENTS            0x01    /* 9 bytes, read to clear */
#define D1972_SLEEP_MASKS       0x12    /* 9 bytes */
#define D1972_STANDBY           0x1b    /* bit 1 hibernate, bit 0 standby */
#define D1972_HIB_CTRL          0x43    /* bit 7: set for sleep, cleared on wake */
#define D1972_RTC_ALARM         0x5e    /* LE32 compare, counter seconds */
#define D1972_RTC_ALARM_CTRL    0x62    /* 0x41 armed, 0x01 off */
#define D1972_RTC_COUNT         0x64    /* LE32 seconds */
#define D1972_BOOT_FLAGS        0xb0    /* LLB: (v & 0xd0) == 0x80 is a resume */

#define KDFU_MAX_IMAGE          SZ_1M
#define KDFU_WDT_SECS           30

static unsigned int kdfu_wake = 3;
module_param(kdfu_wake, uint, 0644);
MODULE_PARM_DESC(kdfu_wake, "kDFU sleep: seconds until the RTC wakes the SoC");

static DEFINE_MUTEX(kdfu_lock);
static void *kdfu_image;
static size_t kdfu_len, kdfu_alloc;

/* With interrupts off: the I2C core takes the adapter's atomic transfer. */
static int kdfu_rd(struct i2c_client *c, u8 reg)
{
    return i2c_smbus_read_byte_data(c, reg);
}

static int kdfu_wr(struct i2c_client *c, u8 reg, u8 v)
{
    return i2c_smbus_write_byte_data(c, reg, v);
}

static int kdfu_update(struct i2c_client *c, u8 reg, u8 keep, u8 set)
{
    int v = kdfu_rd(c, reg);

    return v < 0 ? v : kdfu_wr(c, reg, (v & keep) | set);
}

static int kdfu_rd32(struct i2c_client *c, u8 reg, u32 *val)
{
    int i, v;

    *val = 0;
    for (i = 0; i < 4; i++) {
        v = kdfu_rd(c, reg + i);
        if (v < 0)
            return v;
        *val |= (u32)v << (8 * i);
    }
    return 0;
}

/* D1972_readStableRTCSecondsAsQ15 (0x80d11fc8): read twice until equal. */
static int kdfu_rtc_now(struct i2c_client *c, u32 *now)
{
    u32 a, b;
    int i, ret;

    for (i = 0; i < 8; i++) {
        ret = kdfu_rd32(c, D1972_RTC_COUNT, &a);
        if (!ret)
            ret = kdfu_rd32(c, D1972_RTC_COUNT, &b);
        if (ret)
            return ret;
        if (a == b) {
            *now = a;
            return 0;
        }
    }
    return -EIO;
}

static int apple_pmu_go_hib(struct i2c_client *c, unsigned int secs)
{
    u32 now, at;
    int i, v, ret;

    ret = kdfu_rtc_now(c, &now);
    if (ret)
        return ret;
    at = now + max(secs, 1u);
    ret = kdfu_wr(c, D1972_RTC_ALARM_CTRL, 0x01);
    for (i = 0; !ret && i < 4; i++)
        ret = kdfu_wr(c, D1972_RTC_ALARM + i, at >> (8 * i));
    if (!ret)
        ret = kdfu_wr(c, D1972_RTC_ALARM_CTRL, 0x41);
    for (i = 0; !ret && i < ARRAY_SIZE(d1972_off_masks); i++) {
        v = kdfu_rd(c, D1972_EVENTS + i);
        if (v < 0)
            ret = v;
    }
    if (!ret)
        ret = kdfu_update(c, D1972_HIB_CTRL, 0xff, 0x80);
    for (i = 0; !ret && i < ARRAY_SIZE(d1972_off_masks); i++)
        ret = kdfu_wr(c, D1972_SLEEP_MASKS + i, d1972_off_masks[i]);
    if (ret)
        return ret;
    pr_emerg("apple-pmu-i2c: pmu go hib (RTC %#x, wake at %#x)\n", now, at);
    ret = kdfu_update(c, D1972_BOOT_FLAGS, 0x2f, 0x80);
    if (!ret)
        ret = kdfu_update(c, D1972_STANDBY, 0xff, 0x02);
    return ret;
}

static int apple_pmu_kdfu_restart(struct sys_off_data *data)
{
    struct apple_pmu_i2c *pmu = data->cb_data;
    void *image = READ_ONCE(kdfu_image);
    u8 valid[APPLE_S5L_SLEEP_VALID_LEN];
    phys_addr_t pa;
    int ret;

    if (!data->cmd || strcmp(data->cmd, "kdfu") || !image)
        return NOTIFY_DONE;
    if (apple_s5l_sleep_valid(valid) || !memchr_inv(valid, 0, sizeof(valid))) {
        pr_emerg("apple-pmu-i2c: kdfu: no iBoot sleep value at reset page +0x90, plain restart\n");
        return NOTIFY_DONE;
    }
    pa = virt_to_phys(image);
    pr_emerg("apple-pmu-i2c: kdfu: %zu-byte image at %pa, RTC wake in %u s\n",
             kdfu_len, &pa, kdfu_wake);

    apple_wdt_rearm(KDFU_WDT_SECS);
    flush_cache_all();
    ret = apple_s5l_prepare_sleep_reset(pa);
    if (!ret)
        ret = apple_pmu_go_hib(to_i2c_client(pmu->dev), kdfu_wake);
    if (ret) {
        pr_emerg("apple-pmu-i2c: kdfu: sleep request failed (%d), restarting\n", ret);
        return NOTIFY_DONE;
    }
    /* _ml_arm_sleep's end: the PMU takes the SoC down under us. */
    dsb(sy);
    for (;;)
        wfe();
    return NOTIFY_DONE;
}

/* Write: the image, whole, in one write(2).  Read: what is armed. */
static ssize_t kdfu_write(struct file *f, const char __user *ubuf, size_t len, loff_t *ppos)
{
    u8 valid[APPLE_S5L_SLEEP_VALID_LEN];
    void *img, *old;
    size_t alloc, old_alloc;
    phys_addr_t pa;

    if (*ppos)
        return -ESPIPE;
    if (len < SZ_4K || len > KDFU_MAX_IMAGE)
        return -EINVAL;
    if (apple_s5l_sleep_valid(valid))
        return -ENODEV;
    if (!memchr_inv(valid, 0, sizeof(valid)))
        return -ENOKEY;     /* LLB would not resume: nothing to sleep for */

    alloc = PAGE_ALIGN(len);
    img = alloc_pages_exact(alloc, GFP_KERNEL | __GFP_ZERO | __GFP_NOWARN);
    if (!img)
        return -ENOMEM;
    if (copy_from_user(img, ubuf, len)) {
        free_pages_exact(img, alloc);
        return -EFAULT;
    }
    if (((u8 *)img)[3] != 0xea) {    /* an ARM "b", as an iBoot image starts */
        free_pages_exact(img, alloc);
        return -ENOEXEC;
    }
    pa = virt_to_phys(img);
    __cpuc_flush_dcache_area(img, alloc);
    outer_flush_range(pa, pa + alloc);

    mutex_lock(&kdfu_lock);
    old = kdfu_image;
    old_alloc = kdfu_alloc;
    kdfu_len = len;
    kdfu_alloc = alloc;
    WRITE_ONCE(kdfu_image, img);
    mutex_unlock(&kdfu_lock);
    if (old)
        free_pages_exact(old, old_alloc);

    pr_info("apple-pmu-i2c: kdfu: %zu-byte image at %pa; reboot kdfu sleeps into it\n", len, &pa);
    *ppos = len;
    return len;
}

static ssize_t kdfu_read(struct file *f, char __user *ubuf, size_t len, loff_t *ppos)
{
    u8 valid[APPLE_S5L_SLEEP_VALID_LEN];
    char buf[192];
    phys_addr_t pa;
    int n;

    mutex_lock(&kdfu_lock);
    if (kdfu_image) {
        pa = virt_to_phys(kdfu_image);
        n = scnprintf(buf, sizeof(buf), "armed %zu bytes at %pa", kdfu_len, &pa);
    } else {
        n = scnprintf(buf, sizeof(buf), "disarmed");
    }
    mutex_unlock(&kdfu_lock);
    n += scnprintf(buf + n, sizeof(buf) - n, " wake %us", kdfu_wake);
    if (apple_s5l_sleep_valid(valid))
        n += scnprintf(buf + n, sizeof(buf) - n, " sleep-valid none\n");
    else
        n += scnprintf(buf + n, sizeof(buf) - n, " sleep-valid %*phN\n",
                       (int)sizeof(valid), valid);
    return simple_read_from_buffer(ubuf, len, ppos, buf, n);
}

static const struct file_operations kdfu_fops = {
    .owner  = THIS_MODULE,
    .open   = simple_open,
    .read   = kdfu_read,
    .write  = kdfu_write,
};

static void apple_pmu_kdfu_init(struct apple_pmu_i2c *pmu)
{
    struct dentry *dir = debugfs_create_dir("apple-pmu", NULL);
    int ret;

    debugfs_create_file("kdfu", 0600, dir, pmu, &kdfu_fops);
    ret = devm_register_sys_off_handler(pmu->dev, SYS_OFF_MODE_RESTART, SYS_OFF_PRIO_HIGH,
                                        apple_pmu_kdfu_restart, pmu);
    if (ret)
        dev_warn(pmu->dev, "no kdfu restart: %d\n", ret);
}
#else
static void apple_pmu_kdfu_init(struct apple_pmu_i2c *pmu) { }
#endif

/*
 * The PMU's GPIOs, as far as Linux needs them: outputs, their level in bit 1
 * of each pin's configuration register, 0x61 + n.  The ADT names them by
 * that n -- the Wi-Fi chip's REG_ON is GPIO 3 (0x64), the Bluetooth chip's
 * GPIO 2 (0x63) -- and iBoot leaves both configured as outputs, low (0x09).
 * A pin configured as an input (0x60 and up) stays one, unless the device
 * tree lists it in apple,gpio-output-config (pairs of pin and output
 * configuration with the level bit clear): iOS 8.4.1 leaves the iPad 2
 * codec's reset, GPIO 13, as an input (0xc8) and drives it as 0x0a.
 */
#define D1946_GPIO_IS_INPUT(cfg)    ((cfg) >= 0x60)
#define D1946_GPIO_LEVEL            0x02

struct apple_pmu_gpio {
    struct gpio_chip gc;
    struct apple_pmu_i2c *pmu;
    unsigned int cfg_base;
};

static int apple_pmu_gpio_cfg(struct gpio_chip *gc, unsigned int n, unsigned int *cfg)
{
    struct apple_pmu_gpio *g = gpiochip_get_data(gc);

    return regmap_read(g->pmu->regmap, g->cfg_base + n, cfg);
}

static int apple_pmu_gpio_get_direction(struct gpio_chip *gc, unsigned int n)
{
    unsigned int cfg;
    int ret = apple_pmu_gpio_cfg(gc, n, &cfg);

    if (ret)
        return ret;
    return D1946_GPIO_IS_INPUT(cfg) ? GPIO_LINE_DIRECTION_IN : GPIO_LINE_DIRECTION_OUT;
}

static int apple_pmu_gpio_get(struct gpio_chip *gc, unsigned int n)
{
    unsigned int cfg;
    int ret = apple_pmu_gpio_cfg(gc, n, &cfg);

    return ret ? ret : !!(cfg & D1946_GPIO_LEVEL);
}

static void apple_pmu_gpio_set(struct gpio_chip *gc, unsigned int n, int val)
{
    struct apple_pmu_gpio *g = gpiochip_get_data(gc);

    regmap_update_bits(g->pmu->regmap, g->cfg_base + n, D1946_GPIO_LEVEL,
                       val ? D1946_GPIO_LEVEL : 0);
}

/* The output configuration the device tree gives pin n, or 0 for none. */
static unsigned int apple_pmu_gpio_output_cfg(struct gpio_chip *gc, unsigned int n)
{
    struct apple_pmu_gpio *g = gpiochip_get_data(gc);
    struct device_node *np = g->pmu->dev->of_node;
    int i, cnt = of_property_count_u32_elems(np, "apple,gpio-output-config");
    u32 pin, cfg;

    for (i = 0; i + 1 < cnt; i += 2) {
        if (of_property_read_u32_index(np, "apple,gpio-output-config", i, &pin) ||
            of_property_read_u32_index(np, "apple,gpio-output-config", i + 1, &cfg))
            break;
        if (pin == n && !D1946_GPIO_IS_INPUT(cfg))
            return cfg & ~D1946_GPIO_LEVEL;
    }
    return 0;
}

static int apple_pmu_gpio_direction_output(struct gpio_chip *gc, unsigned int n, int val)
{
    struct apple_pmu_gpio *g = gpiochip_get_data(gc);
    unsigned int cfg, out;
    int ret = apple_pmu_gpio_cfg(gc, n, &cfg);

    if (ret)
        return ret;
    if (D1946_GPIO_IS_INPUT(cfg)) {
        out = apple_pmu_gpio_output_cfg(gc, n);
        if (!out)
            return -EPERM;
        return regmap_write(g->pmu->regmap, g->cfg_base + n,
                            out | (val ? D1946_GPIO_LEVEL : 0));
    }
    apple_pmu_gpio_set(gc, n, val);
    return 0;
}

static int apple_pmu_gpio_direction_input(struct gpio_chip *gc, unsigned int n)
{
    return apple_pmu_gpio_get_direction(gc, n) == GPIO_LINE_DIRECTION_IN ? 0 : -EPERM;
}

static int apple_pmu_gpio_register(struct apple_pmu_i2c *pmu, unsigned int cfg_base,
                                   unsigned int ngpio)
{
    struct apple_pmu_gpio *g = devm_kzalloc(pmu->dev, sizeof(*g), GFP_KERNEL);
    struct gpio_chip *gc;

    if (!g)
        return -ENOMEM;
    g->pmu = pmu;
    g->cfg_base = cfg_base;
    gc = &g->gc;
    gc->label = "apple-pmu-gpio";
    gc->parent = pmu->dev;
    gc->owner = THIS_MODULE;
    gc->base = -1;
    gc->ngpio = ngpio;
    gc->can_sleep = true;
    gc->get_direction = apple_pmu_gpio_get_direction;
    gc->direction_input = apple_pmu_gpio_direction_input;
    gc->direction_output = apple_pmu_gpio_direction_output;
    gc->get = apple_pmu_gpio_get;
    gc->set = apple_pmu_gpio_set;
    return devm_gpiochip_add_data(pmu->dev, gc, g);
}

/* The N42 PMU reports nine read-to-clear bytes. A single threaded
 * regmap IRQ handler snapshots them before dispatching nested consumers.
 * 12H321 0x80d0ff72 registers the ADC callback with specifier 0x120.
 */
static const struct regmap_irq d1972_irqs[] = {
    REGMAP_IRQ_REG_LINE(13, 8),
};

static const struct regmap_irq_chip d1972_irq_chip = {
    .name = "d1972",
    .status_base = 0x01,
    .mask_base = 0x12,
    .num_regs = 9,
    .irqs = d1972_irqs,
    .num_irqs = ARRAY_SIZE(d1972_irqs),
    .init_ack_masked = true,
};

static bool d1972_precious_register(struct device *dev, unsigned int reg)
{
    return reg >= 0x01 && reg <= 0x09;
}

static const struct of_device_id apple_pmu_i2c_of_match[] = {
    { .compatible = "apple,pmu-d1974", .data = &apple_pmu_i2c_d1974_info },
    { .compatible = "apple,pmu-d1972", .data = &apple_pmu_i2c_d1972_info },
    { .compatible = "apple,pmu-d1946", .data = &apple_pmu_i2c_d1946_info },
    { .compatible = "apple,pmu-d2333", .data = &apple_pmu_i2c_d2333_info },
    { .compatible = "apple,pmu-chestnut", .data = &apple_pmu_i2c_chestnut_info },
    { },
};

static int apple_pmu_i2c_probe(struct i2c_client *i2c)
{
    struct device_node *node = i2c->dev.of_node, *child;
    const struct of_device_id *of_id;
    const struct apple_pmu_i2c_info *info;
    struct apple_pmu_i2c *pmu;
    int ret;

    pmu = devm_kzalloc(&i2c->dev, sizeof(*pmu), GFP_KERNEL);
    if(!pmu)
        return -ENOMEM;

    of_id = of_match_device(apple_pmu_i2c_of_match, &i2c->dev);
    if(!of_id) {
        dev_err(&i2c->dev, "failed to match device.\n");
        return -ENODEV;
    }
    info = of_id->data;

    pmu->dev = &i2c->dev;
    pmu->info = info;
    i2c_set_clientdata(i2c, pmu);

    if (info == &apple_pmu_i2c_d1972_info)
        pmu->config.precious_reg = d1972_precious_register;

    pmu->config.reg_bits = info->reg_bits;
    pmu->config.val_bits = info->val_bits;
    pmu->config.max_register = (1u << pmu->config.reg_bits) - 1u;

    pmu->regmap = devm_regmap_init_i2c(i2c, &pmu->config);
    if(IS_ERR(pmu->regmap)) {
        ret = PTR_ERR(pmu->regmap);
        dev_err(&i2c->dev, "failed to create regmap: %d.\n", ret);
        return ret;
    }

    /* Bring-up: with the bus finally working, dump the chip once.  This is
     * cheap now -- it only cost eighteen seconds of boot back when every
     * transfer ran into the 100 ms timeout.
     *
     * What we are looking for: the ADT calls power_ana and power_ldo with
     * 0x020c and 0x0213, which this tree reads as register addresses.  Both
     * read 0x00 and stay 0x00 after a write, which is how a register that
     * does not exist behaves.  AppleD1946PMU::_setLDO takes an LDO *index*
     * (bounds-checked at 0x16) whose voltage register is index + 0x2f, with
     * a shared enable bit at 0x7c for a few of them; read as index + flags,
     * 0x20c and 0x213 are LDO 12 and LDO 19, both in range -- so the real
     * registers would be 0x3b and 0x42.  The dump settles it. */
    {
        static const struct { unsigned first, last; } banks[] = {
            { 0x00, 0xff },
        };
        unsigned b, r, c;
        char line[80];

        /* Debug reads must not acknowledge pending PMU events. */
        for (b = 0; info != &apple_pmu_i2c_d1972_info && b < ARRAY_SIZE(banks); b++)
            for (r = banks[b].first; r <= banks[b].last; r += 16) {
                int n = 0;
                for (c = 0; c < 16 && r + c <= banks[b].last; c++) {
                    unsigned int v = 0;
                    n += scnprintf(line + n, sizeof(line) - n, "%s%02x",
                                   c ? " " : "",
                                   regmap_read(pmu->regmap, r + c, &v) ? 0xff : (v & 0xff));
                }
                dev_info(&i2c->dev, "PMU %03x: %s\n", r, line);
            }
    }

    if (info == &apple_pmu_i2c_d1972_info && i2c->irq > 0) {
        struct regmap_irq_chip_data *irq_data;

        ret = devm_regmap_add_irq_chip(&i2c->dev, pmu->regmap, i2c->irq,
                                       IRQF_ONESHOT, 0, &d1972_irq_chip, &irq_data);
        if (ret)
            dev_warn(&i2c->dev, "PMU event IRQ unavailable: %d\n", ret);
        else
            pmu->event_irq = i2c->irq;
    }

    if (info->off && of_device_is_system_power_controller(node)) {
        ret = devm_register_sys_off_handler(&i2c->dev, SYS_OFF_MODE_POWER_OFF_PREPARE,
                                            SYS_OFF_PRIO_DEFAULT,
                                            apple_pmu_power_off_prepare, pmu);
        if (!ret)
            ret = devm_register_sys_off_handler(&i2c->dev, SYS_OFF_MODE_POWER_OFF,
                                                SYS_OFF_PRIO_DEFAULT,
                                                apple_pmu_power_off, pmu);
        if (ret)
            dev_warn(&i2c->dev, "no power-off: %d\n", ret);
        if (info->kdfu)
            apple_pmu_kdfu_init(pmu);
    }

    if (info->gpio_cfg && info->ngpio && of_property_read_bool(node, "gpio-controller")) {
        ret = apple_pmu_gpio_register(pmu, info->gpio_cfg, info->ngpio);
        if (ret)
            dev_warn(&i2c->dev, "no GPIOs: %d\n", ret);
    }

    /* Unregister D1972 children before releasing their interrupt domain. */
    if (info == &apple_pmu_i2c_d1972_info)
        return devm_of_platform_populate(&i2c->dev);

    for_each_child_of_node(node, child)
        of_platform_device_create(child, NULL, &i2c->dev);

    return 0;
}

static struct i2c_driver apple_pmu_i2c_driver = {
    .driver = {
        .name = "apple-pmu-i2c",
        .of_match_table = of_match_ptr(apple_pmu_i2c_of_match),
    },
    .probe = apple_pmu_i2c_probe,
};

static int __init apple_pmu_i2c_init(void)
{
    return i2c_add_driver(&apple_pmu_i2c_driver);
}

subsys_initcall(apple_pmu_i2c_init);
