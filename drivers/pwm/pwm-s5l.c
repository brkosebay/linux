// SPDX-License-Identifier: GPL-2.0-only
/* Three-channel PWM controller in Apple's S5L8950X. */

#include <linux/clk.h>
#include <linux/io.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pwm.h>

#define S5L_PWM_CHANNELS	3
#define S5L_PWM_HIGH(ch)	(8 * (ch))
#define S5L_PWM_LOW(ch)		(8 * (ch) + 4)
#define S5L_PWM_CTRL(ch)	(0x18 + 4 * (ch))
#define S5L_PWM_RUN		0x4003

struct s5l_pwm {
	void __iomem *base;
	struct clk *clk;
	unsigned long rate;
	/* Serialize the channel registers and first/last shared clock use. */
	struct mutex lock;
	unsigned long running;
};

static int s5l_pwm_apply(struct pwm_chip *chip, struct pwm_device *pwm,
			 const struct pwm_state *state)
{
	struct s5l_pwm *priv = pwmchip_get_drvdata(chip);
	unsigned int ch = pwm->hwpwm;
	u32 period, high;
	int ret;

	guard(mutex)(&priv->lock);
	if (!state->enabled) {
		if (priv->running & BIT(ch)) {
			writel(0, priv->base + S5L_PWM_CTRL(ch));
			priv->running &= ~BIT(ch);
			if (!priv->running)
				clk_disable(priv->clk);
		}
		return 0;
	}

	if (state->polarity != PWM_POLARITY_NORMAL ||
	    state->period > div_u64((u64)U32_MAX * NSEC_PER_SEC, priv->rate))
		return -EINVAL;

	period = DIV_ROUND_CLOSEST_ULL(state->period * priv->rate, NSEC_PER_SEC);
	if (!period)
		return -EINVAL;

	high = DIV_ROUND_CLOSEST_ULL(state->duty_cycle * priv->rate, NSEC_PER_SEC);

	if (!priv->running) {
		ret = clk_enable(priv->clk);
		if (ret)
			return ret;
	}

	writel(0, priv->base + S5L_PWM_CTRL(ch));
	writel(high, priv->base + S5L_PWM_HIGH(ch));
	writel(period - high, priv->base + S5L_PWM_LOW(ch));
	writel(S5L_PWM_RUN, priv->base + S5L_PWM_CTRL(ch));
	priv->running |= BIT(ch);

	return 0;
}

static const struct pwm_ops s5l_pwm_ops = {
	.apply = s5l_pwm_apply,
};

static void s5l_pwm_stop(void *data)
{
	struct s5l_pwm *priv = data;
	unsigned int ch;

	if (!priv->running)
		return;

	for_each_set_bit(ch, &priv->running, S5L_PWM_CHANNELS)
		writel(0, priv->base + S5L_PWM_CTRL(ch));
	clk_disable(priv->clk);
}

static int s5l_pwm_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct pwm_chip *chip;
	struct s5l_pwm *priv;
	unsigned int ch;
	int ret;

	chip = devm_pwmchip_alloc(dev, S5L_PWM_CHANNELS, sizeof(*priv));
	if (IS_ERR(chip))
		return PTR_ERR(chip);
	priv = pwmchip_get_drvdata(chip);
	priv->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(priv->base))
		return PTR_ERR(priv->base);

	/* The touch clock calls apply under the clock core's prepare lock. */
	priv->clk = devm_clk_get_prepared(dev, NULL);
	if (IS_ERR(priv->clk))
		return dev_err_probe(dev, PTR_ERR(priv->clk), "getting PWM clock\n");
	priv->rate = clk_get_rate(priv->clk);
	if (!priv->rate || priv->rate > U32_MAX)
		return -EINVAL;

	/* Establish a known disabled state before either consumer takes over. */
	ret = clk_enable(priv->clk);
	if (ret)
		return ret;
	for (ch = 0; ch < chip->npwm; ch++)
		writel(0, priv->base + S5L_PWM_CTRL(ch));
	clk_disable(priv->clk);

	mutex_init(&priv->lock);
	ret = devm_add_action_or_reset(dev, s5l_pwm_stop, priv);
	if (ret)
		return ret;

	chip->ops = &s5l_pwm_ops;
	return devm_pwmchip_add(dev, chip);
}

static const struct of_device_id s5l_pwm_of_match[] = {
	{ .compatible = "apple,s5l8950x-pwm" },
	{ }
};
MODULE_DEVICE_TABLE(of, s5l_pwm_of_match);

static struct platform_driver s5l_pwm_driver = {
	.probe = s5l_pwm_probe,
	.driver = {
		.name = "s5l-pwm",
		.of_match_table = s5l_pwm_of_match,
	},
};
module_platform_driver(s5l_pwm_driver);

MODULE_DESCRIPTION("Apple S5L8950X PWM controller");
MODULE_LICENSE("GPL");
