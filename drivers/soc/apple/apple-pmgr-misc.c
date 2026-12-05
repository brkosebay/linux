// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Apple SoC PMGR device power state driver
 *
 * Copyright The Asahi Linux Contributors
 */

#include <linux/bitfield.h>
#include <linux/bitops.h>
#include <linux/err.h>
#include <linux/io.h>
#include <linux/cleanup.h>
#include <linux/iopoll.h>
#include <linux/math64.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/panic.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/soc/apple/pmgr-pixel-clock.h>

#define APPLE_CLKGEN_PSTATE 0
#define APPLE_CLKGEN_PSTATE_DESIRED GENMASK(3, 0)
#define APPLE_CLKGEN_PSTATE_PENDING BIT(31)

#define DCS_DEV_PSTATE_MIN_T600X 7
#define SYS_DEV_PSTATE_SUSPEND 1

/*
 * A9 and A10 (S8000, S8003, T8010) SoC/memory states (iOS's PMGR driver: a
 * table indexed by the SoC and the memory state, each low or high): both
 * low, as the system boots, and both high. iOS waits up to 8 ms for a
 * change to complete; one takes about 0.5-0.7 ms on the S8003.
 */
#define S8000_SOC_PSTATE_LOW 0xd
#define S8000_SOC_PSTATE_HIGH 0xc
#define S8000_SOC_PSTATE_TIMEOUT_US 8000

enum sys_device {
	DEV_FABRIC,
	DEV_DCS,
	DEV_SOC,
	DEV_MAX,
};

static const char *const sys_device_names[DEV_MAX] = {
	[DEV_FABRIC] = "fabric",
	[DEV_DCS] = "dcs",
	[DEV_SOC] = "soc",
};

struct apple_pmgr_sys_device {
	void __iomem *base;
	u32 active_state;
	u32 suspend_state;
};

struct apple_pmgr_misc_hw {
	unsigned long devices;		/* BIT(enum sys_device) */
	u32 dev_min_ps[DEV_MAX];
	u32 dev_active_ps[DEV_MAX];	/* 0: keep the state the system booted with */
	bool wait_pending;		/* wait for a state change to complete */
	const char *pmgr_compatible;	/* PMGR syscon with the pixel clock */
};

struct apple_pmgr_misc {
	struct device *dev;
	const struct apple_pmgr_misc_hw *hw;
	struct apple_pmgr_sys_device devices[DEV_MAX];
	struct regmap *pmgr;
};

static void apple_pmgr_sys_dev_set_pstate(struct apple_pmgr_misc *misc,
					  enum sys_device dev, bool active)
{
	u32 pstate;
	u32 val;

	if (!misc->devices[dev].base)
		return;

	if (active)
		pstate = misc->devices[dev].active_state;
	else
		pstate = misc->devices[dev].suspend_state;

	dev_dbg(misc->dev, "set %d ps to pstate %d\n", dev, pstate);

	val = readl_relaxed(misc->devices[dev].base + APPLE_CLKGEN_PSTATE);
	FIELD_MODIFY(APPLE_CLKGEN_PSTATE_DESIRED, &val, pstate);
	writel_relaxed(val, misc->devices[dev].base + APPLE_CLKGEN_PSTATE);

	if (misc->hw->wait_pending &&
	    readl_relaxed_poll_timeout_atomic(misc->devices[dev].base + APPLE_CLKGEN_PSTATE, val,
					      !(val & APPLE_CLKGEN_PSTATE_PENDING), 1,
					      S8000_SOC_PSTATE_TIMEOUT_US))
		dev_warn(misc->dev, "%s state change to %u did not complete\n",
			 sys_device_names[dev], pstate);
}

static int __maybe_unused apple_pmgr_misc_suspend_noirq(struct device *dev)
{
	struct apple_pmgr_misc *misc = dev_get_drvdata(dev);
	int i;

	for (i = 0; i < DEV_MAX; i++)
		apple_pmgr_sys_dev_set_pstate(misc, i, false);

	return 0;
}

static int __maybe_unused apple_pmgr_misc_resume_noirq(struct device *dev)
{
	struct apple_pmgr_misc *misc = dev_get_drvdata(dev);
	int i;

	for (i = 0; i < DEV_MAX; i++)
		apple_pmgr_sys_dev_set_pstate(misc, i, true);

	return 0;
}

#ifdef CONFIG_APPLE_PMGR_PIXEL_CLOCK_TUNING
/*
 * A9 display pixel clock (clock 31). Its mux does not keep a direct write:
 * the SoC state sequencer loads the select from the record of the state it
 * enters, word 1 bits [23:20] (iBoot's clock_set_frequency writes that field
 * into the records of states 2..13 and then the mux). The select is therefore
 * changed the way the first-stage loader gives the high state its values:
 * enter the low state, edit the high state's record while it is not current,
 * enter the high state again. The low state's record is never written, so
 * the clock is the stock one whenever the SoC is in its low state, where the
 * rail voltage is lower.
 *
 * Sources: select 9 = PLL0/8 (stock, 200 MHz), 8 = PLL1/6, 7 = PLL0/6,
 * 6 = PLL1/5, 2 = spare generator 53, which only a patched first-stage
 * loader starts. Nothing here writes a PLL, a generator or a mux.
 */
#define S8000_PLL(n)			((n) * 0x4000)
#define S8000_PLL_ENABLE		BIT(31)
#define S8000_PLL_BYPASS		BIT(27)
#define S8000_PLL_MUL			GENMASK(20, 12)
#define S8000_PLL_POST			GENMASK(8, 4)
#define S8000_PLL_PRE			GENMASK(3, 0)
#define S8000_OSC_HZ			24000000UL
#define S8000_CLK_MUX(n)		(0x40000 + 4 * ((n) - 9))
#define S8000_CLK_MUX_FIRST		9
#define S8000_CLK_MUX_LAST		51
#define S8000_CLK_MUX_SEL		GENMASK(27, 24)
#define S8000_CLK_PIXEL			31
#define S8000_CLK_SPARE53		0x40204
#define S8000_SPARE_ENABLE		BIT(31)
#define S8000_SPARE_SRC			GENMASK(27, 24)
#define S8000_SPARE_DIV			GENMASK(5, 0)
#define S8000_SOC_RECORD_W1(s)		(0x68014 + 0x10 * (s))
#define S8000_SOC_RECORD_PIXEL		GENMASK(23, 20)
#define S8000_SOC_PS_CURRENT		GENMASK(11, 8)
#define S8000_PIXEL_SEL_STOCK		9
#define S8000_PIXEL_SEL_SPARE		2
/* PLL2 clocks the memory; a boot loader that retunes it moves it off this. */
#define S8000_PLL2_STOCK_HZ		1200000000UL

static DEFINE_MUTEX(apple_pmgr_pixel_lock);
static struct apple_pmgr_misc *apple_pmgr_pixel_misc;

static unsigned long s8000_pll_hz(struct regmap *pmgr, unsigned int n)
{
	u32 v, post;

	if (regmap_read(pmgr, S8000_PLL(n), &v) || !(v & S8000_PLL_ENABLE))
		return 0;
	if (v & S8000_PLL_BYPASS)
		return S8000_OSC_HZ;
	post = FIELD_GET(S8000_PLL_POST, v);
	if (!post)
		return 0;
	return div_u64((u64)S8000_OSC_HZ * FIELD_GET(S8000_PLL_MUL, v),
		       (FIELD_GET(S8000_PLL_PRE, v) + 1) * post);
}

/* Rate of a pixel-clock select as the registers describe it; 0: not usable. */
static unsigned long s8000_pixel_sel_hz(struct regmap *pmgr, unsigned int sel)
{
	static const u8 src_pll[] = { 0, 1, 2 }, src_div[] = { 2, 2, 1 };
	u32 word, mux, src, div;
	unsigned int clk;

	switch (sel) {
	case 9:
		return s8000_pll_hz(pmgr, 0) / 8;
	case 8:
		return s8000_pll_hz(pmgr, 1) / 6;
	case 7:
		return s8000_pll_hz(pmgr, 0) / 6;
	case 6:
		return s8000_pll_hz(pmgr, 1) / 5;
	case S8000_PIXEL_SEL_SPARE:
		break;
	default:
		return 0;
	}

	if (regmap_read(pmgr, S8000_CLK_SPARE53, &word) ||
	    !(word & S8000_SPARE_ENABLE))
		return 0;
	src = FIELD_GET(S8000_SPARE_SRC, word);
	div = FIELD_GET(S8000_SPARE_DIV, word);
	if (src >= ARRAY_SIZE(src_pll) || !div)
		return 0;
	/* Not from a memory PLL that was retuned: only its stock rate was run. */
	if (src_pll[src] == 2 && s8000_pll_hz(pmgr, 2) != S8000_PLL2_STOCK_HZ)
		return 0;
	/*
	 * No other clock may run from the generator. Clocks 27 and 28 have a
	 * different option table: their select 2 is another generator.
	 */
	for (clk = S8000_CLK_MUX_FIRST; clk <= S8000_CLK_MUX_LAST; clk++) {
		if (clk == 27 || clk == 28 || clk == S8000_CLK_PIXEL)
			continue;
		if (regmap_read(pmgr, S8000_CLK_MUX(clk), &mux) ||
		    FIELD_GET(S8000_CLK_MUX_SEL, mux) == S8000_PIXEL_SEL_SPARE)
			return 0;
	}
	return s8000_pll_hz(pmgr, src_pll[src]) / src_div[src] / div;
}

static const u8 s8000_pixel_sels[] = { 8, 7, 6, S8000_PIXEL_SEL_SPARE };

/* Caller holds apple_pmgr_pixel_lock. The low state's record must be stock. */
static int s8000_pixel_usable(struct apple_pmgr_misc *misc)
{
	struct apple_pmgr_sys_device *soc = &misc->devices[DEV_SOC];
	u32 rec;

	if (regmap_read(misc->pmgr, S8000_SOC_RECORD_W1(soc->suspend_state), &rec))
		return -EIO;
	if (FIELD_GET(S8000_SOC_RECORD_PIXEL, rec) != S8000_PIXEL_SEL_STOCK)
		return -EPERM;
	return 0;
}

/**
 * apple_pmgr_pixel_clock_rates - pixel clock sources that are running
 * @stock_hz: rate of the stock source
 * @hz: rates of the other sources, at most @max
 * @max: size of @hz
 *
 * Returns the number of rates stored in @hz, or a negative error if this SoC
 * has no supported pixel clock control or its state is not the stock one.
 */
int apple_pmgr_pixel_clock_rates(unsigned long *stock_hz, unsigned long *hz,
				 unsigned int max)
{
	struct apple_pmgr_misc *misc;
	unsigned int i, n = 0;
	unsigned long rate;
	int ret;

	guard(mutex)(&apple_pmgr_pixel_lock);
	misc = apple_pmgr_pixel_misc;
	if (!misc)
		return -ENODEV;
	ret = s8000_pixel_usable(misc);
	if (ret)
		return ret;
	*stock_hz = s8000_pixel_sel_hz(misc->pmgr, S8000_PIXEL_SEL_STOCK);
	if (!*stock_hz)
		return -EIO;
	for (i = 0; i < ARRAY_SIZE(s8000_pixel_sels) && n < max; i++) {
		rate = s8000_pixel_sel_hz(misc->pmgr, s8000_pixel_sels[i]);
		if (rate && rate != *stock_hz)
			hz[n++] = rate;
	}
	return n;
}
EXPORT_SYMBOL_GPL(apple_pmgr_pixel_clock_rates);

/* Enter a SoC state and see it become the current one. */
static int s8000_soc_enter(struct apple_pmgr_misc *misc, bool active)
{
	struct apple_pmgr_sys_device *soc = &misc->devices[DEV_SOC];
	u32 want = active ? soc->active_state : soc->suspend_state, val;

	apple_pmgr_sys_dev_set_pstate(misc, DEV_SOC, active);
	return readl_relaxed_poll_timeout(soc->base + APPLE_CLKGEN_PSTATE, val,
			!(val & APPLE_CLKGEN_PSTATE_PENDING) &&
			FIELD_GET(S8000_SOC_PS_CURRENT, val) == want,
			50, S8000_SOC_PSTATE_TIMEOUT_US);
}

/**
 * apple_pmgr_pixel_clock_set - run the display pixel clock from another source
 * @hz: a rate apple_pmgr_pixel_clock_rates() reported, or the stock rate
 *
 * Sleeps. The SoC passes through its low state, so the clock steps to the
 * stock rate first. On an error the caller should ask for the stock rate.
 */
int apple_pmgr_pixel_clock_set(unsigned long hz)
{
	struct apple_pmgr_sys_device *soc;
	struct apple_pmgr_misc *misc;
	unsigned int i, sel = 0;
	u32 val, rec, mux;
	int ret;

	guard(mutex)(&apple_pmgr_pixel_lock);
	misc = apple_pmgr_pixel_misc;
	if (!misc)
		return -ENODEV;
	soc = &misc->devices[DEV_SOC];
	ret = s8000_pixel_usable(misc);
	if (ret)
		return ret;

	if (hz == s8000_pixel_sel_hz(misc->pmgr, S8000_PIXEL_SEL_STOCK))
		sel = S8000_PIXEL_SEL_STOCK;
	for (i = 0; !sel && i < ARRAY_SIZE(s8000_pixel_sels); i++)
		if (hz && hz == s8000_pixel_sel_hz(misc->pmgr, s8000_pixel_sels[i]))
			sel = s8000_pixel_sels[i];
	if (!sel)
		return -EINVAL;

	val = readl_relaxed(soc->base + APPLE_CLKGEN_PSTATE);
	if ((val & APPLE_CLKGEN_PSTATE_PENDING) ||
	    FIELD_GET(APPLE_CLKGEN_PSTATE_DESIRED, val) != soc->active_state ||
	    FIELD_GET(S8000_SOC_PS_CURRENT, val) != soc->active_state)
		return -EBUSY;
	if (regmap_read(misc->pmgr, S8000_SOC_RECORD_W1(soc->active_state), &rec) ||
	    regmap_read(misc->pmgr, S8000_CLK_MUX(S8000_CLK_PIXEL), &mux))
		return -EIO;
	if (FIELD_GET(S8000_SOC_RECORD_PIXEL, rec) == sel &&
	    FIELD_GET(S8000_CLK_MUX_SEL, mux) == sel)
		return 0;

	if (sel != S8000_PIXEL_SEL_STOCK) {
		pr_warn_once("apple-pmgr: pixel clock %lu Hz: unsupported display tuning, use at your own risk\n",
			     hz);
		add_taint(TAINT_USER, LOCKDEP_STILL_OK);
	}

	ret = s8000_soc_enter(misc, false);
	if (ret) {
		dev_err(misc->dev, "low SoC state not taken, pixel clock unchanged\n");
		s8000_soc_enter(misc, true);
		return ret;
	}
	FIELD_MODIFY(S8000_SOC_RECORD_PIXEL, &rec, sel);
	ret = regmap_write(misc->pmgr, S8000_SOC_RECORD_W1(soc->active_state), rec);
	if (!ret)
		ret = regmap_read(misc->pmgr, S8000_SOC_RECORD_W1(soc->active_state),
				  &val);
	if (!ret && val != rec)
		ret = -EIO;
	if (s8000_soc_enter(misc, true)) {
		dev_err(misc->dev, "high SoC state not taken again\n");
		return -EIO;
	}
	if (ret) {
		dev_err(misc->dev, "state record did not take pixel select %u\n", sel);
		return ret;
	}
	if (regmap_read(misc->pmgr, S8000_CLK_MUX(S8000_CLK_PIXEL), &mux) ||
	    FIELD_GET(S8000_CLK_MUX_SEL, mux) != sel) {
		dev_err(misc->dev, "pixel clock mux %#x did not follow select %u\n",
			mux, sel);
		return -EIO;
	}
	return 0;
}
EXPORT_SYMBOL_GPL(apple_pmgr_pixel_clock_set);

/**
 * apple_pmgr_pixel_clock_stock - is the pixel clock the stock one, to stay?
 *
 * Returns 0 if both the mux and the high state's record select the stock
 * source, so that no later state change leaves it; -EBUSY if not.
 */
int apple_pmgr_pixel_clock_stock(void)
{
	struct apple_pmgr_misc *misc;
	u32 rec, mux;

	guard(mutex)(&apple_pmgr_pixel_lock);
	misc = apple_pmgr_pixel_misc;
	if (!misc)
		return -ENODEV;
	if (regmap_read(misc->pmgr,
			S8000_SOC_RECORD_W1(misc->devices[DEV_SOC].active_state),
			&rec) ||
	    regmap_read(misc->pmgr, S8000_CLK_MUX(S8000_CLK_PIXEL), &mux))
		return -EIO;
	if (FIELD_GET(S8000_SOC_RECORD_PIXEL, rec) != S8000_PIXEL_SEL_STOCK ||
	    FIELD_GET(S8000_CLK_MUX_SEL, mux) != S8000_PIXEL_SEL_STOCK)
		return -EBUSY;
	return 0;
}
EXPORT_SYMBOL_GPL(apple_pmgr_pixel_clock_stock);

static void apple_pmgr_pixel_clock_remove(void *data)
{
	guard(mutex)(&apple_pmgr_pixel_lock);
	apple_pmgr_pixel_misc = NULL;
}

static int apple_pmgr_pixel_clock_init(struct apple_pmgr_misc *misc)
{
	if (!misc->hw->pmgr_compatible || !misc->devices[DEV_SOC].base)
		return 0;
	misc->pmgr = syscon_regmap_lookup_by_compatible(misc->hw->pmgr_compatible);
	if (IS_ERR(misc->pmgr)) {
		dev_info(misc->dev, "no PMGR regmap (%pe): no pixel clock tuning\n",
			 misc->pmgr);
		return 0;
	}
	scoped_guard(mutex, &apple_pmgr_pixel_lock)
		apple_pmgr_pixel_misc = misc;
	return devm_add_action_or_reset(misc->dev, apple_pmgr_pixel_clock_remove,
					misc);
}
#else
static int apple_pmgr_pixel_clock_init(struct apple_pmgr_misc *misc)
{
	return 0;
}
#endif

static int apple_pmgr_init_device(struct apple_pmgr_misc *misc,
				  const struct apple_pmgr_misc_hw *hw,
				  enum sys_device dev)
{
	const char *device_name = sys_device_names[dev];
	void __iomem *base;
	char name[32];
	u32 val;

	snprintf(name, sizeof(name), "%s-ps", device_name);

	base = devm_platform_ioremap_resource_byname(
		to_platform_device(misc->dev), name);
	if (IS_ERR(base))
		return PTR_ERR(base);

	val = readl_relaxed(base + APPLE_CLKGEN_PSTATE);

	misc->devices[dev].base = base;
	misc->devices[dev].active_state =
		FIELD_GET(APPLE_CLKGEN_PSTATE_DESIRED, val);
	misc->devices[dev].suspend_state = hw->dev_min_ps[dev];

	if (hw->dev_active_ps[dev]) {
		misc->devices[dev].active_state = hw->dev_active_ps[dev];
		apple_pmgr_sys_dev_set_pstate(misc, dev, true);
	}

	return 0;
}

static int apple_pmgr_misc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	const struct apple_pmgr_misc_hw *hw;
	struct apple_pmgr_misc *misc;
	unsigned int i;
	int ret;

	misc = devm_kzalloc(dev, sizeof(*misc), GFP_KERNEL);
	if (!misc)
		return -ENOMEM;

	misc->dev = dev;
	hw = of_device_get_match_data(dev);
	if (!hw)
		return -EINVAL;
	misc->hw = hw;

	for_each_set_bit(i, &hw->devices, DEV_MAX) {
		ret = apple_pmgr_init_device(misc, hw, i);
		if (ret)
			return ret;
	}

	platform_set_drvdata(pdev, misc);

	return apple_pmgr_pixel_clock_init(misc);
}

static const struct apple_pmgr_misc_hw apple_pmgr_misc_hw_t600x = {
	.devices = BIT(DEV_FABRIC) | BIT(DEV_DCS),
	.dev_min_ps = {
		[DEV_FABRIC] = SYS_DEV_PSTATE_SUSPEND,
		[DEV_DCS] = DCS_DEV_PSTATE_MIN_T600X,
	},
};

static const struct apple_pmgr_misc_hw apple_pmgr_misc_hw_t602x = {
	.devices = BIT(DEV_FABRIC) | BIT(DEV_DCS),
	.dev_min_ps = {
		[DEV_FABRIC] = SYS_DEV_PSTATE_SUSPEND,
		[DEV_DCS] = SYS_DEV_PSTATE_SUSPEND,
	},
};

/*
 * The A9 and A10 boot with SoC and memory in their low states (memory at
 * 800 of 1200 MHz on the S8000/S8003, 396 of 792 MHz on the T8010): run
 * both high while active
 */
static const struct apple_pmgr_misc_hw apple_pmgr_misc_hw_s8000 = {
	.devices = BIT(DEV_SOC),
	.dev_min_ps = { [DEV_SOC] = S8000_SOC_PSTATE_LOW },
	.dev_active_ps = { [DEV_SOC] = S8000_SOC_PSTATE_HIGH },
	.wait_pending = true,
	.pmgr_compatible = "apple,s8000-pmgr",
};

/* The A10 has the same SoC states; its pixel clock was not looked at. */
static const struct apple_pmgr_misc_hw apple_pmgr_misc_hw_t8010 = {
	.devices = BIT(DEV_SOC),
	.dev_min_ps = { [DEV_SOC] = S8000_SOC_PSTATE_LOW },
	.dev_active_ps = { [DEV_SOC] = S8000_SOC_PSTATE_HIGH },
	.wait_pending = true,
};

static const struct of_device_id apple_pmgr_misc_of_match[] = {
	{ .compatible = "apple,s8000-pmgr-misc", .data = &apple_pmgr_misc_hw_s8000 },
	{ .compatible = "apple,t6000-pmgr-misc", .data = &apple_pmgr_misc_hw_t600x },
	{ .compatible = "apple,t6020-pmgr-misc", .data = &apple_pmgr_misc_hw_t602x },
	{ .compatible = "apple,t8010-pmgr-misc", .data = &apple_pmgr_misc_hw_t8010 },
	{}
};

MODULE_DEVICE_TABLE(of, apple_pmgr_misc_of_match);

static const struct dev_pm_ops apple_pmgr_misc_pm_ops = {
	SET_NOIRQ_SYSTEM_SLEEP_PM_OPS(apple_pmgr_misc_suspend_noirq,
				      apple_pmgr_misc_resume_noirq)
};

static struct platform_driver apple_pmgr_misc_driver = {
	.probe = apple_pmgr_misc_probe,
	.driver = {
		.name = "apple-pmgr-misc",
		.of_match_table = apple_pmgr_misc_of_match,
		.pm = pm_ptr(&apple_pmgr_misc_pm_ops),
	},
};

MODULE_AUTHOR("Hector Martin <marcan@marcan.st>");
MODULE_DESCRIPTION("PMGR misc driver for Apple SoCs");
MODULE_LICENSE("GPL");

module_platform_driver(apple_pmgr_misc_driver);
