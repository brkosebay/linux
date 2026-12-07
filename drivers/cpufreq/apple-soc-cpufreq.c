// SPDX-License-Identifier: GPL-2.0-only
/*
 * Apple SoC CPU cluster performance state driver
 *
 * Copyright The Asahi Linux Contributors
 *
 * Based on scpi-cpufreq.c
 */

#include <linux/bitfield.h>
#include <linux/bitops.h>
#include <linux/cpu.h>
#include <linux/cpufreq.h>
#include <linux/cpumask.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_opp.h>
#include <linux/slab.h>
#include <linux/thermal.h>
#include <linux/workqueue.h>

#ifdef CONFIG_ARM_APPLE_SOC_CPUFREQ_EXPERIMENTAL_TUNING
#include <linux/soc/apple/a9-undervolt.h>
#endif

#define APPLE_DVFS_CMD				0x20
#define APPLE_DVFS_CMD_BUSY			BIT(31)
#define APPLE_DVFS_CMD_SET			BIT(25)
#define APPLE_DVFS_CMD_PS1_S5L8960X		GENMASK(24, 22)
#define APPLE_DVFS_CMD_PS1_S5L8960X_SHIFT	22
#define APPLE_DVFS_CMD_PS2			GENMASK(15, 12)
#define APPLE_DVFS_CMD_PS1			GENMASK(4, 0)
#define APPLE_DVFS_CMD_PS1_SHIFT		0

/* Same timebase as CPU counter (24MHz) */
#define APPLE_DVFS_LAST_CHG_TIME	0x38

/*
 * Apple ran out of bits and had to shift this in T8112...
 */
#define APPLE_DVFS_STATUS			0x50
#define APPLE_DVFS_STATUS_CUR_PS_S5L8960X	GENMASK(5, 3)
#define APPLE_DVFS_STATUS_CUR_PS_SHIFT_S5L8960X	3
#define APPLE_DVFS_STATUS_TGT_PS_S5L8960X	GENMASK(2, 0)
#define APPLE_DVFS_STATUS_CUR_PS_T8103		GENMASK(7, 4)
#define APPLE_DVFS_STATUS_CUR_PS_SHIFT_T8103	4
#define APPLE_DVFS_STATUS_TGT_PS_T8103		GENMASK(3, 0)
#define APPLE_DVFS_STATUS_CUR_PS_T8112		GENMASK(9, 5)
#define APPLE_DVFS_STATUS_CUR_PS_SHIFT_T8112	5
#define APPLE_DVFS_STATUS_TGT_PS_T8112		GENMASK(4, 0)

/*
 * Div is +1, base clock is 12MHz on existing SoCs.
 * For documentation purposes. We use the OPP table to
 * get the frequency.
 */
#define APPLE_DVFS_PLL_STATUS		0xc0
#define APPLE_DVFS_PLL_FACTOR		0xc8
#define APPLE_DVFS_PLL_FACTOR_MULT	GENMASK(31, 16)
#define APPLE_DVFS_PLL_FACTOR_DIV	GENMASK(15, 0)

#define APPLE_DVFS_TRANSITION_TIMEOUT 400

/*
 * T8020: m1n1 hands the CPU rails to software, so the voltage follows only
 * what is written to the cluster's rail register, in the same 3.125 mV steps
 * as the top byte of each pstate's row in the cluster's pstate table. Bit 31
 * is set while the PMU catches up.
 */
#define APPLE_DVFS_ROWS			0x50000
#define APPLE_DVFS_ROW_STRIDE		0x20
#define APPLE_DVFS_ROW_VOLTAGE		GENMASK_ULL(63, 56)
#define APPLE_RAIL_CODE			GENMASK(7, 0)
#define APPLE_RAIL_BUSY			BIT(31)
#define APPLE_RAIL_TIMEOUT_US		2000

#ifdef CONFIG_ARM_APPLE_SOC_CPUFREQ_EXPERIMENTAL_TUNING
/* j71t splits word 0 into two banks. d101 maps a separate row resource. */
static u32 j71t_row0(u32 n)
{
	return n < 8 ? 0x68 + 8 * n : 0x368 + 8 * (n - 8);
}

static u32 j71t_row1(u32 n)
{
	return 0x868 + 8 * n;
}

static u32 d101_row0(u32 n)
{
	return 0x20 * n;
}

static u32 d101_row1(u32 n)
{
	return d101_row0(n) + 8;
}

struct a9_cpu_tuning {
	unsigned int uv_first, stock_slot, floor_slot, uv_slot_delta, oc_slot;
	unsigned int stock_mhz, oc_min_mhz, oc_max_mhz, oc_step_mhz, ref_mhz;
	u32 (*row0)(u32 n);
	u32 (*row1)(u32 n);
	u64 voltage, mult;
	u32 oc_source;
	int core_base_uv;
	phys_addr_t voltage_reg;
	u32 voltage_status;
	const struct a9_tuning_thermal *thermal;
};

static const struct a9_cpu_tuning j71t_cpu_tuning = {
	.row0 = j71t_row0,
	.row1 = j71t_row1,
	.voltage = APPLE_DVFS_ROW_VOLTAGE,
	.mult = GENMASK_ULL(12, 4),
	.oc_source = 7,
	.uv_first = 3,
	.stock_slot = 7,
	.floor_slot = 2,
	.uv_slot_delta = 6,	/* states 3..7 use dormant slots 9..13 */
	.oc_slot = 15,
	.stock_mhz = 1800,
	.oc_min_mhz = 1848,
	.oc_max_mhz = 2088,
	.oc_step_mhz = 48,
	.ref_mhz = 24,
	.core_base_uv = 450000,
	.voltage_reg = 0x20e0a0000,
	.voltage_status = 0x1782,
	.thermal = &j71t_tuning_thermal,
};

static const struct a9_cpu_tuning d101_cpu_tuning = {
	.row0 = d101_row0,
	.row1 = d101_row1,
	.voltage = APPLE_DVFS_ROW_VOLTAGE,
	.mult = GENMASK_ULL(11, 4),
	.uv_first = 8,
	.stock_slot = 10,
	.floor_slot = 2,
	.uv_slot_delta = 4,
	.oc_source = 11,
	.oc_slot = 15,
	.stock_mhz = 2244,
	.oc_min_mhz = 2400,
	.oc_max_mhz = 2592,
	.oc_step_mhz = 12,
	.ref_mhz = 12,
	.voltage_reg = 0x20e0a0000,
	.voltage_status = 0x1782,
	.thermal = &d101_tuning_thermal,
};

static int cpu_uv_offset_uv;
module_param_cb(cpu_uv_offset_uv, &a9_uv_offset_ops, &cpu_uv_offset_uv, 0600);
MODULE_PARM_DESC(cpu_uv_offset_uv, "CPU core offset in uV (-250000..0), on next target");

static bool cpu_oc_bands;
module_param(cpu_oc_bands, bool, 0400);
MODULE_PARM_DESC(cpu_oc_bands, "Use the d101 2400 MHz row bands for boost (default off)");

static unsigned int cpu_oc_mhz;
module_param_cb(cpu_oc_mhz, &a9_oc_mhz_ops, &cpu_oc_mhz, 0400);
MODULE_PARM_DESC(cpu_oc_mhz, "All-core boost MHz, j71t 1848..2088/48, d101 2340 or 2400..2592/12 (default off)");

struct a9_cpu_oc {
	const struct a9_cpu_tuning *tuning;
	struct freq_qos_request max_freq;
	struct delayed_work thermal_work;
	struct platform_device *sensor;
	void __iomem *voltage;
	char zones[3][THERMAL_NAME_LENGTH];
	bool allowed;
};
#endif

struct apple_soc_cpufreq_info {
	bool has_ps2;
	bool no_fast_switch;
	u64 max_pstate;
	u64 cur_pstate_mask;
	u64 cur_pstate_shift;
	u64 ps1_mask;
	u64 ps1_shift;
	bool has_rail;
#ifdef CONFIG_ARM_APPLE_SOC_CPUFREQ_EXPERIMENTAL_TUNING
	const struct a9_cpu_tuning *tuning;
#endif
};

struct apple_cpu_priv {
	struct device *cpu_dev;
	void __iomem *reg_base;
	void __iomem *rail;
#ifdef CONFIG_ARM_APPLE_SOC_CPUFREQ_EXPERIMENTAL_TUNING
	struct a9_cpu_oc *oc;
	void __iomem *rows;
	u8 uv_steps[APPLE_DVFS_CMD_PS1 + 1];
#endif
	const struct apple_soc_cpufreq_info *info;
};

static struct cpufreq_driver apple_soc_cpufreq_driver;

static const struct apple_soc_cpufreq_info soc_s5l8960x_info = {
	.has_ps2 = false,
	.max_pstate = 7,
	.cur_pstate_mask = APPLE_DVFS_STATUS_CUR_PS_S5L8960X,
	.cur_pstate_shift = APPLE_DVFS_STATUS_CUR_PS_SHIFT_S5L8960X,
	.ps1_mask = APPLE_DVFS_CMD_PS1_S5L8960X,
	.ps1_shift = APPLE_DVFS_CMD_PS1_S5L8960X_SHIFT,
};

static const struct apple_soc_cpufreq_info soc_t8103_info = {
	.has_ps2 = true,
	.max_pstate = 15,
	.cur_pstate_mask = APPLE_DVFS_STATUS_CUR_PS_T8103,
	.cur_pstate_shift = APPLE_DVFS_STATUS_CUR_PS_SHIFT_T8103,
	.ps1_mask = APPLE_DVFS_CMD_PS1,
	.ps1_shift = APPLE_DVFS_CMD_PS1_SHIFT,
};

#ifdef CONFIG_ARM_APPLE_SOC_CPUFREQ_EXPERIMENTAL_TUNING
static const struct apple_soc_cpufreq_info j71t_info = {
	.has_ps2 = true,
	.max_pstate = 15,
	.cur_pstate_mask = APPLE_DVFS_STATUS_CUR_PS_T8103,
	.cur_pstate_shift = APPLE_DVFS_STATUS_CUR_PS_SHIFT_T8103,
	.ps1_mask = APPLE_DVFS_CMD_PS1,
	.ps1_shift = APPLE_DVFS_CMD_PS1_SHIFT,
	.tuning = &j71t_cpu_tuning,
};

static const struct apple_soc_cpufreq_info d101_info = {
	.has_ps2 = true,
	.max_pstate = 15,
	.cur_pstate_mask = APPLE_DVFS_STATUS_CUR_PS_T8103,
	.cur_pstate_shift = APPLE_DVFS_STATUS_CUR_PS_SHIFT_T8103,
	.ps1_mask = APPLE_DVFS_CMD_PS1,
	.ps1_shift = APPLE_DVFS_CMD_PS1_SHIFT,
	.tuning = &d101_cpu_tuning,
};
#endif

static const struct apple_soc_cpufreq_info soc_t8020_info = {
	.has_ps2 = true,
	.max_pstate = 15,
	.cur_pstate_mask = APPLE_DVFS_STATUS_CUR_PS_T8103,
	.cur_pstate_shift = APPLE_DVFS_STATUS_CUR_PS_SHIFT_T8103,
	.ps1_mask = APPLE_DVFS_CMD_PS1,
	.ps1_shift = APPLE_DVFS_CMD_PS1_SHIFT,
	.has_rail = true,
};

static const struct apple_soc_cpufreq_info soc_t8030_info = {
	.has_ps2 = true,
	.no_fast_switch = true,
	.max_pstate = 6,
	.cur_pstate_mask = APPLE_DVFS_STATUS_CUR_PS_T8103,
	.cur_pstate_shift = APPLE_DVFS_STATUS_CUR_PS_SHIFT_T8103,
	.ps1_mask = APPLE_DVFS_CMD_PS1,
	.ps1_shift = APPLE_DVFS_CMD_PS1_SHIFT,
};

static const struct apple_soc_cpufreq_info soc_t8112_info = {
	.has_ps2 = false,
	.max_pstate = 31,
	.cur_pstate_mask = APPLE_DVFS_STATUS_CUR_PS_T8112,
	.cur_pstate_shift = APPLE_DVFS_STATUS_CUR_PS_SHIFT_T8112,
	.ps1_mask = APPLE_DVFS_CMD_PS1,
	.ps1_shift = APPLE_DVFS_CMD_PS1_SHIFT,
};

static const struct apple_soc_cpufreq_info soc_default_info = {
	.has_ps2 = false,
	.max_pstate = 15,
	.cur_pstate_mask = 0, /* fallback */
	.ps1_mask = APPLE_DVFS_CMD_PS1,
	.ps1_shift = APPLE_DVFS_CMD_PS1_SHIFT,
};

static const struct of_device_id apple_soc_cpufreq_of_match[] __maybe_unused = {
#ifdef CONFIG_ARM_APPLE_SOC_CPUFREQ_EXPERIMENTAL_TUNING
	{
		.compatible = "apple,j71t-cluster-cpufreq",
		.data = &j71t_info,
	}, {
		.compatible = "apple,d101-cluster-cpufreq",
		.data = &d101_info,
	},
#endif
	{
		.compatible = "apple,s5l8960x-cluster-cpufreq",
		.data = &soc_s5l8960x_info,
	},
	{
		.compatible = "apple,t8030-cluster-cpufreq",
		.data = &soc_t8030_info,
	},
	{
		.compatible = "apple,t8020-cluster-cpufreq",
		.data = &soc_t8020_info,
	},
	{
		.compatible = "apple,t8103-cluster-cpufreq",
		.data = &soc_t8103_info,
	},
	{
		.compatible = "apple,t8112-cluster-cpufreq",
		.data = &soc_t8112_info,
	},
	{
		.compatible = "apple,cluster-cpufreq",
		.data = &soc_default_info,
	},
	{}
};

static unsigned int apple_soc_cpufreq_get_rate(unsigned int cpu)
{
	struct cpufreq_policy *policy;
	struct apple_cpu_priv *priv;
	struct cpufreq_frequency_table *p;
	unsigned int pstate;
#ifdef CONFIG_ARM_APPLE_SOC_CPUFREQ_EXPERIMENTAL_TUNING
	const struct a9_cpu_tuning *t;
#endif

	policy = cpufreq_cpu_get_raw(cpu);
	if (unlikely(!policy))
		return 0;

	priv = policy->driver_data;

	if (priv->info->cur_pstate_mask) {
		u32 reg = readl_relaxed(priv->reg_base + APPLE_DVFS_STATUS);

		pstate = (reg & priv->info->cur_pstate_mask) >>  priv->info->cur_pstate_shift;
	} else {
		/*
		 * For the fallback case we might not know the layout of DVFS_STATUS,
		 * so just use the command register value (which ignores boost limitations).
		 */
		u64 reg = readq_relaxed(priv->reg_base + APPLE_DVFS_CMD);

		pstate = FIELD_GET(APPLE_DVFS_CMD_PS1, reg);
	}

#ifdef CONFIG_ARM_APPLE_SOC_CPUFREQ_EXPERIMENTAL_TUNING
	t = priv->info->tuning;
	if (t && pstate >= t->uv_first + t->uv_slot_delta &&
	    pstate <= t->stock_slot + t->uv_slot_delta &&
	    READ_ONCE(priv->uv_steps[pstate - t->uv_slot_delta]))
		pstate -= t->uv_slot_delta;
#endif

	cpufreq_for_each_valid_entry(p, policy->freq_table)
		if (p->driver_data == pstate)
			return p->frequency;

	dev_err(priv->cpu_dev, "could not find frequency for pstate %d\n",
		pstate);
	return 0;
}

static int apple_soc_cpufreq_set_rail(struct apple_cpu_priv *priv, u32 code)
{
	u32 reg;
	int ret;

	writel_relaxed(code, priv->rail);
	ret = readl_poll_timeout_atomic(priv->rail, reg, !(reg & APPLE_RAIL_BUSY), 2,
					APPLE_RAIL_TIMEOUT_US);
	if (ret)
		dev_warn_ratelimited(priv->cpu_dev, "rail stuck at %08x\n", reg);

	return ret;
}

/* T8020: set the voltage around the switch and wait for the switch to finish. */
static int apple_soc_cpufreq_set_target_rail(struct apple_cpu_priv *priv,
					     unsigned int pstate, u64 cmd)
{
	u32 want, have;
	u64 reg;
	int ret;

	want = FIELD_GET(APPLE_DVFS_ROW_VOLTAGE,
			 readq_relaxed(priv->reg_base + APPLE_DVFS_ROWS +
				       pstate * APPLE_DVFS_ROW_STRIDE));

	/* Raise the voltage before the clock, and lower it after. */
	have = FIELD_GET(APPLE_RAIL_CODE, readl_relaxed(priv->rail));
	if (want > have) {
		ret = apple_soc_cpufreq_set_rail(priv, want);
		if (ret)
			return ret;
	}

	writeq_relaxed(cmd, priv->reg_base + APPLE_DVFS_CMD);

	ret = readq_poll_timeout_atomic(priv->reg_base + APPLE_DVFS_STATUS, reg,
					((reg & priv->info->cur_pstate_mask) >>
					 priv->info->cur_pstate_shift) == pstate &&
					!(readq_relaxed(priv->reg_base + APPLE_DVFS_CMD) &
					  APPLE_DVFS_CMD_BUSY),
					2, APPLE_RAIL_TIMEOUT_US);
	if (ret) {
		dev_warn_ratelimited(priv->cpu_dev, "pstate %u did not finish, CMD %016llx\n",
				     pstate, readq_relaxed(priv->reg_base + APPLE_DVFS_CMD));
		return ret;
	}

	if (want < have)
		return apple_soc_cpufreq_set_rail(priv, want);

	return 0;
}

#ifdef CONFIG_ARM_APPLE_SOC_CPUFREQ_EXPERIMENTAL_TUNING
static int a9_write_row(struct apple_cpu_priv *priv, u32 slot, u64 word, u64 word2,
			u64 prev, u64 prev2)
{
	const struct a9_cpu_tuning *t = priv->info->tuning;
	void __iomem *r0 = priv->rows + t->row0(slot);
	void __iomem *r1 = priv->rows + t->row1(slot);

	writeq(word2, r1);
	writeq(word, r0);
	if (readq(r0) == word && readq(r1) == word2)
		return 0;
	writeq(prev2, r1);
	writeq(prev, r0);
	if (readq(r0) != prev || readq(r1) != prev2)
		dev_err(priv->cpu_dev, "failed to restore CPU slot %u\n", slot);
	return -EIO;
}

/* Called on the policy's serialized target path, after CMD is idle. Leave
 * native slots intact so disabling the offset selects the original row.
 */
static int a9_uv_target(struct apple_cpu_priv *priv, unsigned int *target, u64 cmd,
			int offset)
{
	const struct a9_cpu_tuning *t = priv->info->tuning;
	unsigned int state = *target, slot = state + t->uv_slot_delta;
	void __iomem *base = priv->reg_base;
	u64 stock = readq(priv->rows + t->row0(state));
	u64 floor = readq(priv->rows + t->row0(t->floor_slot));
	int code = field_get(t->voltage, stock);
	int floor_code = field_get(t->voltage, floor);
	int steps = min(-offset / A9_DAC_STEP_UV, max(code - floor_code, 0));
	int old = priv->uv_steps[state];
	u64 stock2, word, prev, prev2;
	u32 status;

	if (steps) {
		stock2 = readq(priv->rows + t->row1(state));
		word = (stock & ~t->voltage) | field_prep(t->voltage, code - steps);
		prev = readq(priv->rows + t->row0(slot));
		prev2 = readq(priv->rows + t->row1(slot));
		if (prev != word || prev2 != stock2) {
			int prev_code = field_get(t->voltage, prev);

			/* Accept the boot placeholder or a previous undervolt clone. */
			if (!(prev == floor && prev2 == readq(priv->rows + t->row1(t->floor_slot))) &&
			    ((prev ^ stock) & ~t->voltage || prev2 != stock2 ||
			     prev_code < floor_code || prev_code > code ||
			     code - prev_code > A9_UV_LIMIT / A9_DAC_STEP_UV))
				return -EBUSY;
			status = readl(base + APPLE_DVFS_STATUS);
			if (FIELD_GET(APPLE_DVFS_STATUS_CUR_PS_T8103, status) == slot ||
			    FIELD_GET(APPLE_DVFS_STATUS_TGT_PS_T8103, status) == slot ||
			    FIELD_GET(APPLE_DVFS_CMD_PS1, cmd) == slot ||
			    FIELD_GET(APPLE_DVFS_CMD_PS2, cmd) == slot)
				return -EBUSY;
			if (a9_write_row(priv, slot, word, stock2, prev, prev2))
				return -EIO;
		}
		*target = slot;
	}
	if (old != steps) {
		WRITE_ONCE(priv->uv_steps[state], steps);
		if (t == &d101_cpu_tuning)
			dev_info(priv->cpu_dev, "CPU state %u slot %u: code %d -> %d, %llu MHz\n",
				 state, *target, code - old, code - steps,
				 t->ref_mhz * field_get(t->mult, stock) / ((stock & 0xf) + 1));
		else
			dev_info(priv->cpu_dev, "CPU core state %u: %d -> %d uV\n", state,
				 t->core_base_uv + (code - old) * A9_DAC_STEP_UV,
				 t->core_base_uv + (code - steps) * A9_DAC_STEP_UV);
	}
	return 0;
}

static bool a9_oc_valid_mhz(const struct a9_cpu_tuning *t, unsigned int mhz)
{
	if (t == &d101_cpu_tuning && mhz == 2340)
		return true;
	return mhz >= t->oc_min_mhz && mhz <= t->oc_max_mhz &&
	       (mhz - t->oc_min_mhz) % t->oc_step_mhz == 0;
}

/* Slot 15 is shared across boots, but has exactly one frequency per policy. */
static int a9_oc_target(struct apple_cpu_priv *priv, u64 cmd)
{
	const struct a9_cpu_tuning *t = priv->info->tuning;
	void __iomem *base = priv->reg_base;
	u64 stock = readq(priv->rows + t->row0(t->oc_source));
	u64 stock2 = readq(priv->rows + t->row1(t->oc_source));
	u64 word, word2 = stock2, prev, prev2;
	u64 bands = (stock2 & ~(GENMASK_ULL(62, 60) | GENMASK_ULL(58, 56))) |
		    FIELD_PREP(GENMASK_ULL(62, 60), 6) | BIT_ULL(56);
	u32 source_mhz = field_get(t->mult, stock) * t->ref_mhz;
	u32 status;

	if (!READ_ONCE(priv->oc->allowed) ||
	    readl(priv->oc->voltage) || readl(priv->oc->voltage + 4) != t->voltage_status)
		return -EAGAIN;

	if (t == &d101_cpu_tuning) {
		if ((stock & 0xf) || (source_mhz != 2340 && source_mhz != 2400) ||
		    (cpu_oc_mhz == 2340 && source_mhz != 2340))
			return -EINVAL;
		if (cpu_oc_bands && cpu_oc_mhz >= 2400)
			word2 = bands;
	} else if ((stock & GENMASK_ULL(17, 0)) !=
		   (BIT(13) | field_prep(t->mult, t->stock_mhz / t->ref_mhz))) {
		return -EINVAL;
	}
	word = (stock & ~t->mult) | field_prep(t->mult, cpu_oc_mhz / t->ref_mhz);
	prev = readq(priv->rows + t->row0(t->oc_slot));
	prev2 = readq(priv->rows + t->row1(t->oc_slot));
	if (prev == word && prev2 == word2)
		return 0;

	/* Accept the boot placeholder or another proven rung after kexec. */
	if (!(prev == readq(priv->rows + t->row0(t->floor_slot)) &&
	      prev2 == readq(priv->rows + t->row1(t->floor_slot))) &&
	    (((prev ^ stock) & ~t->mult) ||
	     (prev2 != stock2 && !(t == &d101_cpu_tuning && prev2 == bands &&
				   field_get(t->mult, prev) * t->ref_mhz >= 2400)) ||
	     !a9_oc_valid_mhz(t, field_get(t->mult, prev) * t->ref_mhz)))
		return -EBUSY;

	status = readl(base + APPLE_DVFS_STATUS);
	if (FIELD_GET(APPLE_DVFS_STATUS_CUR_PS_T8103, status) == t->oc_slot ||
	    FIELD_GET(APPLE_DVFS_STATUS_TGT_PS_T8103, status) == t->oc_slot ||
	    FIELD_GET(APPLE_DVFS_CMD_PS1, cmd) == t->oc_slot ||
	    FIELD_GET(APPLE_DVFS_CMD_PS2, cmd) == t->oc_slot)
		return -EBUSY;

	if (a9_write_row(priv, t->oc_slot, word, word2, prev, prev2))
		return -EIO;
	if (t == &d101_cpu_tuning)
		dev_info(priv->cpu_dev, "CPU state %u slot %u: code %llu -> %llu, %u MHz\n",
			 t->oc_source, t->oc_slot, field_get(t->voltage, stock),
			 field_get(t->voltage, word), cpu_oc_mhz);

	return 0;
}
#endif

static int apple_soc_cpufreq_set_target(struct cpufreq_policy *policy,
					unsigned int index)
{
	struct apple_cpu_priv *priv = policy->driver_data;
	unsigned int pstate = policy->freq_table[index].driver_data;
#ifdef CONFIG_ARM_APPLE_SOC_CPUFREQ_EXPERIMENTAL_TUNING
	const struct a9_cpu_tuning *t = priv->info->tuning;
#endif
	u64 reg;

	/* Fallback for newer SoCs */
	if (pstate > priv->info->max_pstate)
		pstate = priv->info->max_pstate;

	if (readq_poll_timeout_atomic(priv->reg_base + APPLE_DVFS_CMD, reg,
				      !(reg & APPLE_DVFS_CMD_BUSY), 2,
				      APPLE_DVFS_TRANSITION_TIMEOUT)) {
		return -EIO;
	}

#ifdef CONFIG_ARM_APPLE_SOC_CPUFREQ_EXPERIMENTAL_TUNING
	if (priv->oc && pstate == t->oc_slot) {
		int ret = a9_oc_target(priv, reg);

		if (ret)
			return ret;
	}

	if (t && pstate >= t->uv_first && pstate <= t->stock_slot) {
		int offset = READ_ONCE(cpu_uv_offset_uv);

		if (offset || priv->uv_steps[pstate]) {
			int ret = a9_uv_target(priv, &pstate, reg, offset);

			if (ret)
				return ret;
		}
	}
#endif

	reg &= ~priv->info->ps1_mask;
	reg |= pstate << priv->info->ps1_shift;
	if (priv->info->has_ps2)
		FIELD_MODIFY(APPLE_DVFS_CMD_PS2, &reg, pstate);
	reg |= APPLE_DVFS_CMD_SET;

	if (priv->rail)
		return apple_soc_cpufreq_set_target_rail(priv, pstate, reg);

	writeq_relaxed(reg, priv->reg_base + APPLE_DVFS_CMD);

	return 0;
}

static unsigned int apple_soc_cpufreq_fast_switch(struct cpufreq_policy *policy,
						  unsigned int target_freq)
{
	if (apple_soc_cpufreq_set_target(policy, policy->cached_resolved_idx) < 0)
		return 0;

	return policy->freq_table[policy->cached_resolved_idx].frequency;
}

static int apple_soc_cpufreq_find_cluster(struct cpufreq_policy *policy,
					  struct apple_cpu_priv *priv, void __iomem **reg_base, void __iomem **rail,
					  const struct apple_soc_cpufreq_info **info)
{
	struct of_phandle_args args;
	const struct of_device_id *match;
	int ret = 0;

	ret = of_perf_domain_get_sharing_cpumask(policy->cpu, "performance-domains",
						 "#performance-domain-cells",
						 policy->cpus, &args);
	if (ret < 0)
		return ret;

	match = of_match_node(apple_soc_cpufreq_of_match, args.np);
	if (!match) {
		of_node_put(args.np);
		return -ENODEV;
	}

	*info = match->data;

	*reg_base = of_iomap(args.np, 0);
	*rail = (*info)->has_rail ? of_iomap(args.np, 1) : NULL;
#ifdef CONFIG_ARM_APPLE_SOC_CPUFREQ_EXPERIMENTAL_TUNING
	priv->rows = *reg_base;
	if ((*info)->tuning == &d101_cpu_tuning && *reg_base) {
		priv->rows = of_iomap(args.np, 1);
		if (!priv->rows) {
			iounmap(*reg_base);
			of_node_put(args.np);
			return -ENOMEM;
		}
	}
#endif
	of_node_put(args.np);
	if (!*reg_base || ((*info)->has_rail && !*rail)) {
		if (*reg_base)
			iounmap(*reg_base);
		return -ENOMEM;
	}

	return 0;
}

#ifdef CONFIG_ARM_APPLE_SOC_CPUFREQ_EXPERIMENTAL_TUNING
/* Keep the sensor driver bound while using its device-managed zones. */
static int a9_oc_hottest(struct a9_cpu_oc *oc)
{
	struct platform_device *sensor = oc->sensor;
	const struct a9_tuning_thermal *thermal = oc->tuning->thermal;
	int i, temp, hottest = INT_MIN;

	if (!device_trylock(&sensor->dev))
		return INT_MIN;
	if (!sensor->dev.driver)
		goto unlock;

	for (i = 0; i < ARRAY_SIZE(thermal->zones); i++) {
		struct thermal_zone_device *tz = thermal_zone_get_zone_by_name(thermal->zones[i] ?: oc->zones[i]);

		if (IS_ERR(tz) || thermal_zone_get_temp(tz, &temp) ||
		    temp < -40000 || temp > 150000) {
			hottest = INT_MIN;
			break;
		}
		hottest = max(hottest, temp);
		if (hottest >= thermal->stop_mc)
			break;
	}
unlock:
	device_unlock(&sensor->dev);
	return hottest;
}

static void a9_oc_thermal_work(struct work_struct *work)
{
	struct a9_cpu_oc *oc = container_of(to_delayed_work(work), struct a9_cpu_oc,
					    thermal_work);
	const struct a9_cpu_tuning *t = oc->tuning;
	const struct a9_tuning_thermal *thermal = t->thermal;
	int hottest = a9_oc_hottest(oc);
	bool allowed = hottest != INT_MIN && hottest < (oc->allowed ? thermal->cap_mc : thermal->resume_mc);

	if (allowed != oc->allowed) {
		WRITE_ONCE(oc->allowed, allowed);
		freq_qos_update_request(&oc->max_freq, allowed ? cpu_oc_mhz * 1000 : t->stock_mhz * 1000);
	}
	/* At the hard limit leave boost capped for the rest of the policy lifetime. */
	if (hottest < thermal->stop_mc)
		queue_delayed_work(system_freezable_wq, &oc->thermal_work, msecs_to_jiffies(100));
}

static int a9_oc_init(struct cpufreq_policy *policy, struct apple_cpu_priv *priv)
{
	const struct a9_cpu_tuning *t = priv->info->tuning;
	struct dev_pm_opp_data opp = {
		.freq = cpu_oc_mhz * 1000000UL,
		.level = t->oc_slot,
		.turbo = true,
	};
	unsigned long max_rate = ULONG_MAX;
	struct dev_pm_opp *stock;
	struct device_node *np;
	struct a9_cpu_oc *oc;
	int ret;

	if (!a9_oc_valid_mhz(t, cpu_oc_mhz))
		return -EINVAL;
	/* Only append to the expected stock table. */
	stock = dev_pm_opp_find_freq_floor(priv->cpu_dev, &max_rate);
	if (IS_ERR(stock))
		return PTR_ERR(stock);
	if (max_rate != t->stock_mhz * 1000000UL || dev_pm_opp_get_level(stock) != t->stock_slot) {
		dev_pm_opp_put(stock);
		return -EINVAL;
	}
	/* The optional j71t power budget scales linearly at fixed voltage. */
	opp.u_watt = mult_frac(dev_pm_opp_get_power(stock), cpu_oc_mhz, t->stock_mhz);
	if (t == &d101_cpu_tuning) {
		int code = field_get(t->voltage, readq(priv->rows + t->row0(t->oc_source)));
		int top = field_get(t->voltage, readq(priv->rows + t->row0(t->stock_slot)));

		opp.u_volt = dev_pm_opp_get_voltage(stock);
		if (opp.u_volt)
			opp.u_volt += (code - top) * A9_DAC_STEP_UV;
	} else {
		opp.u_volt = t->core_base_uv + A9_DAC_STEP_UV *
			     field_get(t->voltage, readq(priv->rows + t->row0(t->oc_source)));
	}
	dev_pm_opp_put(stock);

	oc = kzalloc_obj(*oc);
	if (!oc)
		return -ENOMEM;
	oc->tuning = t;
	np = of_find_compatible_node(NULL, NULL, t->thermal->sensor);
	oc->sensor = np ? of_find_device_by_node(np) : NULL;
	of_node_put(np);
	if (!oc->sensor) {
		ret = -ENODEV;
		goto free;
	}
	if (t == &d101_cpu_tuning) {
		ret = d101_boost_zones(oc->sensor, oc->zones);
		if (ret)
			goto put_sensor;
	}
	oc->voltage = ioremap(t->voltage_reg, 8);
	if (!oc->voltage || readl(oc->voltage) || readl(oc->voltage + 4) != t->voltage_status) {
		ret = -ENODEV;
		goto put_sensor;
	}
	ret = freq_qos_add_request(&policy->constraints, &oc->max_freq, FREQ_QOS_MAX, t->stock_mhz * 1000);
	if (ret < 0)
		goto put_sensor;
	ret = dev_pm_opp_add_dynamic(priv->cpu_dev, &opp);
	if (ret) {
		freq_qos_remove_request(&oc->max_freq);
		goto put_sensor;
	}

	INIT_DELAYED_WORK(&oc->thermal_work, a9_oc_thermal_work);
	priv->oc = oc;
	queue_delayed_work(system_freezable_wq, &oc->thermal_work, msecs_to_jiffies(100));
	return 0;

put_sensor:
	if (oc->voltage)
		iounmap(oc->voltage);
	put_device(&oc->sensor->dev);
free:
	kfree(oc);
	return ret;
}

static void a9_oc_exit(struct apple_cpu_priv *priv)
{
	struct a9_cpu_oc *oc = priv->oc;

	if (!oc)
		return;
	cancel_delayed_work_sync(&oc->thermal_work);
	freq_qos_remove_request(&oc->max_freq);
	dev_pm_opp_remove(priv->cpu_dev, cpu_oc_mhz * 1000000UL);
	iounmap(oc->voltage);
	put_device(&oc->sensor->dev);
	kfree(oc);
}

#else
static inline void a9_oc_exit(struct apple_cpu_priv *priv) {}
#endif

static int apple_soc_cpufreq_init(struct cpufreq_policy *policy)
{
	int ret, i;
	unsigned int transition_latency;
	void __iomem *reg_base, *rail;
	struct device *cpu_dev;
	struct apple_cpu_priv *priv;
	const struct apple_soc_cpufreq_info *info;
	struct cpufreq_frequency_table *freq_table;

	cpu_dev = get_cpu_device(policy->cpu);
	if (!cpu_dev) {
		pr_err("failed to get cpu%d device\n", policy->cpu);
		return -ENODEV;
	}

	priv = kzalloc_obj(*priv);
	if (!priv)
		return -ENOMEM;

	ret = apple_soc_cpufreq_find_cluster(policy, priv, &reg_base, &rail, &info);
	if (ret) {
		dev_err(cpu_dev, "%s: failed to get cluster info: %d\n", __func__, ret);
		goto out_free_priv;
	}

	ret = dev_pm_opp_of_cpumask_add_table(policy->cpus);
	if (ret < 0) {
		dev_err(cpu_dev, "%s: failed to add OPP table: %d\n", __func__, ret);
		goto out_iounmap;
	}

	ret = dev_pm_opp_get_opp_count(cpu_dev);
	if (ret <= 0) {
		dev_dbg(cpu_dev, "OPP table is not ready, deferring probe\n");
		ret = -EPROBE_DEFER;
		goto out_free_table;
	}

	priv->cpu_dev = cpu_dev;
	priv->reg_base = reg_base;
	priv->info = info;
#ifdef CONFIG_ARM_APPLE_SOC_CPUFREQ_EXPERIMENTAL_TUNING
	if (info->tuning == &d101_cpu_tuning) {
		for (i = 0; i < 16; i++) {
			u64 r0 = readq(priv->rows + d101_row0(i));
			u64 r1 = readq(priv->rows + d101_row1(i));

			dev_info(cpu_dev, "CPU row %d: %016llx %016llx code %llu M %llu S %llu SRAM %llu\n",
				 i, r0, r1, FIELD_GET(APPLE_DVFS_ROW_VOLTAGE, r0),
				 FIELD_GET(GENMASK_ULL(11, 4), r0), r0 & 0xf,
				 FIELD_GET(GENMASK_ULL(39, 32), r1));
		}
	}
	if (info->tuning && cpu_oc_mhz) {
		ret = a9_oc_init(policy, priv);
		if (ret)
			dev_warn(cpu_dev, "CPU overclock %u MHz unavailable: %d\n", cpu_oc_mhz, ret);
	}
#endif

	ret = dev_pm_opp_init_cpufreq_table(cpu_dev, &freq_table);
	if (ret) {
		dev_err(cpu_dev, "failed to init cpufreq table: %d\n", ret);
		goto out_free_table;
	}

	/* Get OPP levels (p-state indexes) and stash them in driver_data */
	for (i = 0; freq_table[i].frequency != CPUFREQ_TABLE_END; i++) {
		unsigned long rate = freq_table[i].frequency * 1000UL + 999;
		struct dev_pm_opp *opp = dev_pm_opp_find_freq_floor(cpu_dev, &rate);

		if (IS_ERR(opp)) {
			ret = PTR_ERR(opp);
			goto out_free_cpufreq_table;
		}
		freq_table[i].driver_data = dev_pm_opp_get_level(opp);
		dev_pm_opp_put(opp);
	}

	priv->rail = rail;
	policy->driver_data = priv;
	policy->freq_table = freq_table;

	transition_latency = dev_pm_opp_get_max_transition_latency(cpu_dev);
	if (!transition_latency)
		transition_latency = APPLE_DVFS_TRANSITION_TIMEOUT * NSEC_PER_USEC;

	policy->cpuinfo.transition_latency = transition_latency;
	policy->transition_delay_us = max(transition_latency / NSEC_PER_USEC, 4000U);
	policy->dvfs_possible_from_any_cpu = true;
	policy->fast_switch_possible = !info->no_fast_switch;
	policy->suspend_freq = freq_table[0].frequency;

	return 0;

out_free_cpufreq_table:
	dev_pm_opp_free_cpufreq_table(cpu_dev, &freq_table);
out_free_table:
	a9_oc_exit(priv);
	dev_pm_opp_of_cpumask_remove_table(policy->cpus);
out_iounmap:
#ifdef CONFIG_ARM_APPLE_SOC_CPUFREQ_EXPERIMENTAL_TUNING
	if (priv->rows != reg_base)
		iounmap(priv->rows);
#endif
	if (rail)
		iounmap(rail);
	iounmap(reg_base);
out_free_priv:
	kfree(priv);
	return ret;
}

static void apple_soc_cpufreq_exit(struct cpufreq_policy *policy)
{
	struct apple_cpu_priv *priv = policy->driver_data;

	a9_oc_exit(priv);
	dev_pm_opp_free_cpufreq_table(priv->cpu_dev, &policy->freq_table);
	dev_pm_opp_of_cpumask_remove_table(policy->cpus);
	if (priv->rail)
		iounmap(priv->rail);
#ifdef CONFIG_ARM_APPLE_SOC_CPUFREQ_EXPERIMENTAL_TUNING
	if (priv->rows != priv->reg_base)
		iounmap(priv->rows);
#endif
	iounmap(priv->reg_base);
	kfree(priv);
}

static struct cpufreq_driver apple_soc_cpufreq_driver = {
	.name		= "apple-cpufreq",
	.flags		= CPUFREQ_HAVE_GOVERNOR_PER_POLICY |
			  CPUFREQ_NEED_INITIAL_FREQ_CHECK | CPUFREQ_IS_COOLING_DEV,
	.verify		= cpufreq_generic_frequency_table_verify,
	.get		= apple_soc_cpufreq_get_rate,
	.init		= apple_soc_cpufreq_init,
	.exit		= apple_soc_cpufreq_exit,
	.target_index	= apple_soc_cpufreq_set_target,
	.fast_switch	= apple_soc_cpufreq_fast_switch,
	.register_em	= cpufreq_register_em_with_opp,
	.set_boost	= cpufreq_boost_set_sw,
	.suspend	= cpufreq_generic_suspend,
};

static int __init apple_soc_cpufreq_module_init(void)
{
	struct device_node *np;

	np = of_find_matching_node(NULL, apple_soc_cpufreq_of_match);
	if (!np)
		return -ENODEV;

	of_node_put(np);
	return cpufreq_register_driver(&apple_soc_cpufreq_driver);
}
module_init(apple_soc_cpufreq_module_init);

static void __exit apple_soc_cpufreq_module_exit(void)
{
	cpufreq_unregister_driver(&apple_soc_cpufreq_driver);
}
module_exit(apple_soc_cpufreq_module_exit);

MODULE_DEVICE_TABLE(of, apple_soc_cpufreq_of_match);
MODULE_AUTHOR("Hector Martin <marcan@marcan.st>");
MODULE_DESCRIPTION("Apple SoC CPU cluster DVFS driver");
MODULE_LICENSE("GPL");
