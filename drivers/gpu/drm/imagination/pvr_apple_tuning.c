// SPDX-License-Identifier: GPL-2.0-only OR MIT
/* Board-specific GPU performance records, latched while the core is off. */
#include "pvr_apple_chip.h"

#include <linux/bitfield.h>
#include <linux/mfd/syscon.h>
#include <linux/of_platform.h>
#include <linux/pm_opp.h>
#include <linux/regmap.h>
#include <linux/soc/apple/a9-undervolt.h>

#define GPU_ROW(n)	(0x70000 + 0x10 * (n))
#define GPU_CORE	GENMASK(31, 24)
#define GPU_SRAM	GENMASK(7, 0)
#define GPU_MULT	GENMASK(20, 12)
#define GPU_PREDIV	GENMASK(8, 4)
#define GPU_POSTDIV	GENMASK(3, 0)
#define GPU_PLL		(GPU_MULT | GPU_PREDIV | GPU_POSTDIV)

static int gpu_uv_offset_uv;
module_param_cb(gpu_uv_offset_uv, &a9_uv_offset_ops, &gpu_uv_offset_uv, 0600);
MODULE_PARM_DESC(gpu_uv_offset_uv, "Top GPU state core and SRAM offset in uV (-250000..0), latched at firmware start");

static unsigned int gpu_oc_mhz;
module_param_cb(gpu_oc_mhz, &a9_oc_mhz_ops, &gpu_oc_mhz, 0400);
MODULE_PARM_DESC(gpu_oc_mhz, "GPU boost MHz, j71t 726..948/3 or 850, d101 1032..1200/24 (default off)");

const struct pvr_apple_gpu_tuning pvr_apple_j71t_tuning = {
	.stock_slot = 4,
	.tuning_slot = 5,
	.oc_slot = 5,
	.prediv = 4,
	.postdiv = 1,
	.stock_mhz = 723,
	.oc_min_mhz = 726,
	.oc_max_mhz = 948,
	.oc_step_mhz = 3,
	.pll = { { 804, 67, 1 }, { 850, 425, 6 }, { 900, 75, 1 } },
	.stock_word = 0x8a2f1041,
	.buck8_code = 124,
	.core_uv = 881250,
	.buck8_uv = 987500,
	.thermal = &j71t_tuning_thermal,
};

static u32 gpu_oc_pll(const struct pvr_apple_gpu_tuning *t, u32 mhz)
{
	u32 mult, prediv;
	unsigned int i;

	if (!mhz)
		return 0;
	for (i = 0; i < ARRAY_SIZE(t->pll); i++) {
		if (mhz == t->pll[i].mhz)
			return FIELD_PREP(GPU_MULT, t->pll[i].mult) |
			       FIELD_PREP(GPU_PREDIV, t->pll[i].prediv) | t->postdiv;
	}
	if (mhz < t->oc_min_mhz || mhz > t->oc_max_mhz || mhz % t->oc_step_mhz)
		return 0;
	mult = mhz / t->oc_step_mhz;
	prediv = t->prediv;
	return FIELD_PREP(GPU_MULT, mult) | FIELD_PREP(GPU_PREDIV, prediv) | t->postdiv;
}

static int gpu_oc_hottest(struct pvr_apple_oc *oc)
{
	struct platform_device *sensor = oc->sensor;
	const struct a9_tuning_thermal *thermal = oc->tuning->thermal;
	int i, temp, hottest = INT_MIN;

	/* The sensor owns the zones. Keep it bound through the three reads. */
	if (!device_trylock(&sensor->dev))
		return INT_MIN;
	if (sensor->dev.driver) {
		for (i = 0; i < ARRAY_SIZE(thermal->zones); i++) {
			struct thermal_zone_device *tz = thermal_zone_get_zone_by_name(thermal->zones[i] ?: oc->zones[i]);

			if (IS_ERR(tz) || thermal_zone_get_temp(tz, &temp) ||
			    temp < -40000 || temp > 150000) {
				hottest = INT_MIN;
				break;
			}
			hottest = max(hottest, temp);
		}
	}
	device_unlock(&sensor->dev);
	return hottest;
}

static void gpu_oc_work(struct work_struct *work)
{
	struct pvr_apple_oc *oc = container_of(to_delayed_work(work), struct pvr_apple_oc, work);
	const struct a9_tuning_thermal *thermal = oc->tuning->thermal;
	int hottest = gpu_oc_hottest(oc);
	bool allowed = hottest != INT_MIN && hottest < (oc->allowed ? thermal->cap_mc : thermal->resume_mc);

	if (allowed != oc->allowed) {
		dev_pm_qos_update_request(&oc->cap, allowed ?
					  PM_QOS_MAX_FREQUENCY_DEFAULT_VALUE : oc->tuning->stock_mhz * 1000);
		oc->allowed = allowed;
	}
	/*
	 * An unreadable sensor (still probing, or its lock briefly held) keeps
	 * the stock cap and retries, as the CPU boost does. Only the hard
	 * limit ends boost for the rest of the device lifetime.
	 */
	if (hottest < thermal->stop_mc)
		queue_delayed_work(system_freezable_wq, &oc->work, msecs_to_jiffies(500));
	else
		dev_warn(oc->cap.dev, "GPU boost disabled after die temperature check (%d)\n",
			 hottest);
}

static void gpu_oc_remove(void *data)
{
	struct pvr_apple *apple = data;
	struct pvr_apple_oc *oc = &apple->oc;

	dev_pm_opp_remove(apple_dev(apple), apple->gpu_oc_mhz * 1000000UL);
	dev_pm_qos_remove_request(&oc->cap);
	put_device(&oc->sensor->dev);
	apple->gpu_oc_mhz = 0;
}

void pvr_apple_oc_init(struct pvr_apple *apple, struct dev_pm_opp *stock)
{
	struct pvr_apple_oc *oc = &apple->oc;
	struct device *dev = apple_dev(apple);
	const struct pvr_apple_gpu_tuning *t = apple->pvr_dev->device_data->tuning;
	struct dev_pm_opp_data opp = {
		.level = t->oc_slot,
		.freq = gpu_oc_mhz * 1000000UL,
		.u_volt = t->core_uv ?: dev_pm_opp_get_voltage(stock),
	};
	struct device_node *np;
	int err;

	if (!gpu_oc_mhz)
		return;
	if (!gpu_oc_pll(t, gpu_oc_mhz) || dev_pm_opp_get_freq(stock) != t->stock_mhz * 1000000UL ||
	    dev_pm_opp_get_level(stock) != t->stock_slot) {
		dev_warn(dev, "GPU boost %u MHz unavailable for this OPP table\n", gpu_oc_mhz);
		return;
	}
	oc->tuning = t;
	np = of_find_compatible_node(NULL, NULL, t->thermal->sensor);
	oc->sensor = np ? of_find_device_by_node(np) : NULL;
	of_node_put(np);
	if (!oc->sensor) {
		dev_warn(dev, "GPU boost unavailable without die sensors\n");
		return;
	}
	if (t == &pvr_apple_d101_tuning) {
		err = d101_boost_zones(oc->sensor, oc->zones);
		if (err)
			goto put_sensor;
	}
	err = dev_pm_qos_add_request(dev, &oc->cap, DEV_PM_QOS_MAX_FREQUENCY, t->stock_mhz * 1000);
	if (err < 0)
		goto put_sensor;
	/* At stock voltage, the optional DT dynamic power estimate scales with f. */
	opp.u_watt = mult_frac(dev_pm_opp_get_power(stock), gpu_oc_mhz, t->stock_mhz);
	err = dev_pm_opp_add_dynamic(dev, &opp);
	if (err) {
		dev_pm_qos_remove_request(&oc->cap);
		goto put_sensor;
	}
	apple->gpu_oc_mhz = gpu_oc_mhz;
	if (!devm_add_action_or_reset(dev, gpu_oc_remove, apple))
		dev_info(dev, "GPU boost OPP %u MHz at stock voltage\n", gpu_oc_mhz);
	return;

put_sensor:
	dev_warn(dev, "GPU boost OPP unavailable: %d\n", err);
	put_device(&oc->sensor->dev);
}

static void gpu_oc_cancel(void *data)
{
	cancel_delayed_work_sync(data);
}

void pvr_apple_oc_monitor(struct pvr_apple *apple)
{
	struct pvr_apple_oc *oc = &apple->oc;

	/* Only release the stock cap once devfreq and its cooler are registered. */
	INIT_DELAYED_WORK(&oc->work, gpu_oc_work);
	if (!devm_add_action(apple_dev(apple), gpu_oc_cancel, &oc->work))
		queue_delayed_work(system_freezable_wq, &oc->work, 0);
}

static struct regmap *gpu_pmgr(struct device *dev)
{
	struct device_node *domain __free(device_node) =
		of_parse_phandle(dev->of_node, "power-domains", 0);
	struct device_node *pmgr __free(device_node) = of_get_parent(domain);

	return pmgr ? syscon_node_to_regmap(pmgr) : ERR_PTR(-ENODEV);
}

static int gpu_dump_rows(struct pvr_apple *apple, struct regmap *map)
{
	const struct pvr_apple_gpu_tuning *t = apple->pvr_dev->device_data->tuning;
	u32 row[4], slot;
	int err;

	for (slot = 0; slot <= t->stock_slot; slot++) {
		err = regmap_bulk_read(map, GPU_ROW(slot), row, ARRAY_SIZE(row));
		if (err)
			return err;
		dev_info(apple_dev(apple), "GPU row %u: %08x %08x %08x %08x\n",
			 slot, row[0], row[1], row[2], row[3]);
	}
	apple->rows_logged = true;
	return 0;
}

struct gpu_slot_update {
	u32 slot;
	u32 prev[4], want[4];
};

/* A previous kernel may have left a validated UV or boost in this slot. */
static bool gpu_slot_owned(const struct pvr_apple_gpu_tuning *t, u32 slot,
			   const u32 *stock, const u32 *prev)
{
	int delta = (int)FIELD_GET(GPU_CORE, stock[0]) - (int)FIELD_GET(GPU_CORE, prev[0]);
	u32 prediv = FIELD_GET(GPU_PREDIV, prev[0]);
	u32 postdiv = FIELD_GET(GPU_POSTDIV, prev[0]) + 1;
	u32 pll = prev[0] & GPU_PLL;
	u32 mhz;

	if (delta < 0 || delta > A9_UV_LIMIT / A9_DAC_STEP_UV ||
	    (int)FIELD_GET(GPU_SRAM, stock[1]) - (int)FIELD_GET(GPU_SRAM, prev[1]) != delta ||
	    ((prev[0] ^ stock[0]) & ~(GPU_CORE | GPU_PLL)) ||
	    ((prev[1] ^ stock[1]) & ~GPU_SRAM) || prev[2] != stock[2] || prev[3] != stock[3])
		return false;
	if (pll == (stock[0] & GPU_PLL))
		return delta && slot == t->tuning_slot;
	if (slot != t->oc_slot || !prediv || (delta && t->oc_slot == t->tuning_slot))
		return false;
	mhz = 24 * FIELD_GET(GPU_MULT, prev[0]) / (prediv * postdiv);
	return gpu_oc_pll(t, mhz) == pll;
}

static int gpu_prepare_slot(struct regmap *map, const struct pvr_apple_gpu_tuning *t,
			    const u32 *stock, const u32 *empty, struct gpu_slot_update *update,
			    int steps, u32 pll)
{
	int core = FIELD_GET(GPU_CORE, stock[0]), sram = FIELD_GET(GPU_SRAM, stock[1]);
	int err;

	if (steps > min(core, sram))
		return -ERANGE;
	err = regmap_bulk_read(map, GPU_ROW(update->slot), update->prev, ARRAY_SIZE(update->prev));
	if (err)
		return err;
	if (memcmp(update->prev, empty, sizeof(update->prev)) &&
	    !gpu_slot_owned(t, update->slot, stock, update->prev))
		return -EBUSY;

	memcpy(update->want, stock, sizeof(update->want));
	if (pll)
		update->want[0] = (stock[0] & ~GPU_PLL) | pll;
	FIELD_MODIFY(GPU_CORE, &update->want[0], core - steps);
	FIELD_MODIFY(GPU_SRAM, &update->want[1], sram - steps);
	return 0;
}

static int gpu_write_row(struct regmap *map, u32 slot, const u32 words[4])
{
	u32 rb[4];
	int i, err;

	/* Publish the PLL and core voltage last. */
	for (i = ARRAY_SIZE(rb) - 1; i >= 0; i--) {
		err = regmap_write(map, GPU_ROW(slot) + i * 4, words[i]);
		if (err)
			return err;
	}
	err = regmap_bulk_read(map, GPU_ROW(slot), rb, ARRAY_SIZE(rb));
	return err ?: (memcmp(words, rb, sizeof(rb)) ? -EIO : 0);
}

static int gpu_latch_records(struct pvr_apple *apple, struct regmap *map, int offset)
{
	const struct pvr_apple_gpu_tuning *t = apple->pvr_dev->device_data->tuning;
	u32 stock[4], empty[4] = {}, pll = gpu_oc_pll(t, apple->gpu_oc_mhz);
	struct gpu_slot_update updates[2];
	int steps = -offset / A9_DAC_STEP_UV;
	int err, count = 0, i;

	if (readl(apple->fender + FENDER_POWER_STATE) & FENDER_POWER_STATE_MASK)
		return -EBUSY;
	err = regmap_bulk_read(map, GPU_ROW(t->stock_slot), stock, ARRAY_SIZE(stock));
	if (err)
		return err;
	if (t->stock_word) {
		if (stock[0] != t->stock_word || FIELD_GET(GPU_SRAM, stock[1]) != t->buck8_code)
			return -EINVAL;
	} else {
		u32 stock_pll = FIELD_PREP(GPU_MULT, t->stock_mhz / 24) | FIELD_PREP(GPU_PREDIV, 1);

		if ((stock[0] & GPU_PLL) != stock_pll)
			return -EINVAL;
		err = regmap_bulk_read(map, GPU_ROW(0), empty, ARRAY_SIZE(empty));
		if (err)
			return err;
	}

	if (offset)
		updates[count++].slot = t->tuning_slot;
	if (pll)
		updates[count++].slot = t->oc_slot;
	for (i = 0; i < count; i++) {
		err = gpu_prepare_slot(map, t, stock, empty, &updates[i], steps,
				       updates[i].slot == t->oc_slot ? pll : 0);
		if (err)
			return err;
	}
	for (i = 0; i < count; i++) {
		struct gpu_slot_update *u = &updates[i];

		if (!memcmp(u->prev, u->want, sizeof(u->prev)))
			continue;
		err = gpu_write_row(map, u->slot, u->want);
		if (err) {
			do {
				u = &updates[i];
				if (gpu_write_row(map, u->slot, u->prev))
					dev_err(apple_dev(apple), "failed to restore GPU slot %u\n", u->slot);
			} while (i--);
			return err;
		}
	}
	if (t == &pvr_apple_d101_tuning) {
		for (i = 0; i < count; i++) {
			struct gpu_slot_update *u = &updates[i];

			dev_info(apple_dev(apple), "GPU state %u slot %u: core %u -> %u SRAM %u -> %u, %u MHz\n",
				 t->stock_slot, u->slot, (u32)FIELD_GET(GPU_CORE, stock[0]),
				 (u32)FIELD_GET(GPU_CORE, u->want[0]), (u32)FIELD_GET(GPU_SRAM, stock[1]),
				 (u32)FIELD_GET(GPU_SRAM, u->want[1]),
				 u->slot == t->oc_slot ? apple->gpu_oc_mhz : t->stock_mhz);
		}
		if (!count && apple->gpu_uv_offset)
			dev_info(apple_dev(apple), "GPU state %u: stock core %u SRAM %u, %u MHz\n",
				 t->stock_slot, (u32)FIELD_GET(GPU_CORE, stock[0]),
				 (u32)FIELD_GET(GPU_SRAM, stock[1]), t->stock_mhz);
	} else if (apple->gpu_uv_offset != offset) {
		dev_info(apple_dev(apple), "GPU core state %u: %d -> %d uV\n", t->stock_slot,
			 t->core_uv + apple->gpu_uv_offset, t->core_uv + offset);
		dev_info(apple_dev(apple), "GPU buck8 state %u: %d -> %d uV\n", t->stock_slot,
			 t->buck8_uv + apple->gpu_uv_offset, t->buck8_uv + offset);
	}
	apple->gpu_uv_offset = offset;
	return 0;
}

int pvr_apple_latch_tuning(struct pvr_apple *apple)
{
	const struct pvr_apple_gpu_tuning *t = apple->pvr_dev->device_data->tuning;
	bool dump = t == &pvr_apple_d101_tuning && !apple->rows_logged;
	int offset = READ_ONCE(gpu_uv_offset_uv);
	bool tune = offset || apple->gpu_oc_mhz || apple->gpu_uv_offset;
	struct regmap *map;
	int err;

	lockdep_assert_held(&apple->perf_lock);
	if (!tune && !dump)
		return 0;
	map = gpu_pmgr(apple_dev(apple));
	if (dump) {
		err = IS_ERR(map) ? PTR_ERR(map) : gpu_dump_rows(apple, map);
		if (err)
			dev_warn(apple_dev(apple), "GPU record dump failed: %d\n", err);
	}
	if (!tune)
		return 0;
	if (IS_ERR(map))
		return PTR_ERR(map);
	if (apple->gpu_oc_mhz && offset && t->oc_slot == t->tuning_slot) {
		dev_warn_once(apple_dev(apple), "GPU boost owns slot %u, ignoring undervolt\n",
			      t->oc_slot);
		offset = 0;
	}
	err = gpu_latch_records(apple, map, offset);
	if (err && apple->gpu_oc_mhz && !apple->fw_ready && !apple->devfreq) {
		dev_warn(apple_dev(apple), "GPU boost record refused: %d\n", err);
		devm_release_action(apple_dev(apple), gpu_oc_remove, apple);
		offset = READ_ONCE(gpu_uv_offset_uv);
		err = offset ? gpu_latch_records(apple, map, offset) : 0;
	}
	return err;
}
