// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Apple AOP "SPUApp" service (iPhone 7)
 *
 * The Always-On Processor of the iPhone 7 owns the Home button's click: its
 * button code takes the force samples, decides the click and tells the
 * haptics FPGA ("Maggie") over a UART which waveform to play. The AP only
 * prepares things, and it does that through this service:
 *
 *   property 0xd0  u32 on/off      master clock for Maggie (iOS "mckE")
 *   property 0xd1  u32 on/off      Maggie enable (iOS "magE")
 *   property 0xd3  name[16], u8 length, description
 *                                  an amplifier ("arc" is the Taptic Engine's)
 *   command  0x26  u8 1            Maggie is loaded and configured
 *   command  0x2a  (nothing) or u32 delay in s, u32 duration in ms
 *                                  Apple's test hook: a simulated press,
 *                                  which runs the firmware's own click path
 *
 * All of these are read from iOS 15.8.8 (AppleSPUAppDriver and
 * AppleSPUButtonDriver in the kernel, Button.cpp in the AOP firmware); see
 * docs/iphone7/haptic-click-re.md in the linux-a9 workspace. None of it has
 * run on a phone yet. That the firmware announces this code as "SPUApp" is
 * inferred from its tables: list the services first.
 *
 * The amplifier descriptions are Apple's board data. They are not in the
 * kernel tree: the bootloader is expected to copy them from the Apple device
 * tree ("spkamp-config_arc" of the SPUApp node) into "apple,spkamp-config-arc"
 * and "apple,spkamp-config-btmspk". Without them nothing is sent.
 */

#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/kstrtox.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/soc/apple/aop.h>
#include <linux/soc/apple/spuapp.h>
#include <linux/string.h>
#include <linux/uaccess.h>
#include <linux/unaligned.h>

#define SPUAPP_PROP_MCLK		0xd0
#define SPUAPP_PROP_MAGGIE_ENABLE	0xd1
#define SPUAPP_PROP_AMP_CONFIG		0xd3
#define SPUAPP_CMD_MAGGIE_READY		0x26
#define SPUAPP_CMD_SIMULATE_PRESS	0x2a

#define SPUAPP_AMP_NAME_LEN		16
#define SPUAPP_AMP_CONFIG_MAX		0x2f	/* fits a 64 byte property */
/* The firmware takes fewer than 0x11 bytes of description as an error. */
#define SPUAPP_AMP_CONFIG_MIN		0x11

#define SPUAPP_CALL_MAX			0xe8	/* largest command the firmware copies */

struct spuapp {
	struct device *dev;
	struct apple_aop_service service;
	struct dentry *debugfs;

	struct mutex lock;	/* the state below */
	bool ready_sent;
	u32 last_retcode;
	int last_ret;
	u8 last_reply[64];
};

/* Commands carry four zero bytes before their payload, as properties do. */
static int spuapp_command(struct spuapp *sp, u16 subtype, const void *data, size_t len,
			  u32 *retcode)
{
	u8 buf[4 + SPUAPP_CALL_MAX] = {};

	if (len > SPUAPP_CALL_MAX)
		return -EINVAL;
	if (len)
		memcpy(buf + 4, data, len);
	return apple_aop_call_ret(&sp->service, subtype, buf, 4 + len, NULL, 0, retcode);
}

static int spuapp_set_u32(struct spuapp *sp, u32 key, u32 value)
{
	__le32 v = cpu_to_le32(value);
	int ret;

	ret = apple_aop_set_property(&sp->service, key, &v, sizeof(v));
	if (ret)
		dev_err(sp->dev, "property %#x = %u: %d\n", key, value, ret);
	return ret;
}

struct device *apple_spuapp_get(struct device_node *np)
{
	struct platform_device *pdev;
	struct device_node *node;

	node = of_parse_phandle(np, "apple,spuapp", 0);
	if (!node)
		return ERR_PTR(-ENODEV);
	pdev = of_find_device_by_node(node);
	of_node_put(node);
	if (!pdev)
		return ERR_PTR(-EPROBE_DEFER);
	if (!platform_get_drvdata(pdev)) {
		put_device(&pdev->dev);
		return ERR_PTR(-EPROBE_DEFER);
	}
	return &pdev->dev;
}
EXPORT_SYMBOL_GPL(apple_spuapp_get);

int apple_spuapp_mclk(struct device *dev, bool on)
{
	return spuapp_set_u32(dev_get_drvdata(dev), SPUAPP_PROP_MCLK, on);
}
EXPORT_SYMBOL_GPL(apple_spuapp_mclk);

int apple_spuapp_maggie_enable(struct device *dev, bool on)
{
	return spuapp_set_u32(dev_get_drvdata(dev), SPUAPP_PROP_MAGGIE_ENABLE, on);
}
EXPORT_SYMBOL_GPL(apple_spuapp_maggie_enable);

int apple_spuapp_maggie_ready(struct device *dev)
{
	struct spuapp *sp = dev_get_drvdata(dev);
	u8 one = 1;
	u32 retcode;
	int ret;

	ret = spuapp_command(sp, SPUAPP_CMD_MAGGIE_READY, &one, sizeof(one), &retcode);
	if (!ret && retcode) {
		dev_err(sp->dev, "Maggie ready: firmware returned %#x\n", retcode);
		ret = -EIO;
	}
	if (ret)
		return ret;

	mutex_lock(&sp->lock);
	sp->ready_sent = true;
	mutex_unlock(&sp->lock);
	dev_info(sp->dev, "told the AOP that Maggie is ready\n");
	return 0;
}
EXPORT_SYMBOL_GPL(apple_spuapp_maggie_ready);

/* name[16], length, description: what AppleSPUAppDriver sends at start */
static void spuapp_amp_config(struct spuapp *sp, const char *name, const char *prop)
{
	u8 buf[SPUAPP_AMP_NAME_LEN + 1 + SPUAPP_AMP_CONFIG_MAX] = {};
	const void *cfg;
	int len, ret;

	cfg = of_get_property(sp->dev->of_node, prop, &len);
	if (!cfg) {
		dev_info(sp->dev, "no %s: amplifier \"%s\" not described to the AOP\n",
			 prop, name);
		return;
	}
	if (len < SPUAPP_AMP_CONFIG_MIN || len > SPUAPP_AMP_CONFIG_MAX) {
		dev_warn(sp->dev, "%s: unexpected size %d\n", prop, len);
		return;
	}
	strscpy((char *)buf, name, SPUAPP_AMP_NAME_LEN);
	buf[SPUAPP_AMP_NAME_LEN] = len;
	memcpy(buf + SPUAPP_AMP_NAME_LEN + 1, cfg, len);

	ret = apple_aop_set_property(&sp->service, SPUAPP_PROP_AMP_CONFIG, buf,
				     SPUAPP_AMP_NAME_LEN + 1 + len);
	if (ret)
		dev_err(sp->dev, "amplifier \"%s\": %d\n", name, ret);
	else
		dev_info(sp->dev, "amplifier \"%s\" described to the AOP\n", name);
}

/*
 * debugfs
 *
 * call:            write "<subtype> [byte ...]" (hex) to send a command with
 *                  that payload; read the result. "4 <key as 4 bytes, low
 *                  first> <value bytes>" sets a property.
 * maggie_ready:    write 1 to send "Maggie is ready" by hand.
 * simulate_press:  write "[delay_s [duration_ms]]"; refused until "Maggie is
 *                  ready" was sent.
 */
static ssize_t spuapp_call_write(struct file *file, const char __user *ubuf, size_t count,
				 loff_t *ppos)
{
	struct spuapp *sp = file_inode(file)->i_private;
	u8 data[SPUAPP_CALL_MAX];
	char *buf, *p, *tok;
	unsigned int subtype, len = 0;
	u32 retcode = 0;
	int ret;

	buf = memdup_user_nul(ubuf, count);
	if (IS_ERR(buf))
		return PTR_ERR(buf);
	p = strim(buf);

	tok = strsep(&p, " \t");
	ret = tok ? kstrtouint(tok, 16, &subtype) : -EINVAL;
	if (ret || subtype > 0xffff) {
		ret = -EINVAL;
		goto out;
	}
	while ((tok = strsep(&p, " \t"))) {
		if (!*tok)
			continue;
		if (len == sizeof(data) || kstrtou8(tok, 16, &data[len])) {
			ret = -EINVAL;
			goto out;
		}
		len++;
	}

	ret = spuapp_command(sp, subtype, data, len, &retcode);
	mutex_lock(&sp->lock);
	sp->last_ret = ret;
	sp->last_retcode = retcode;
	mutex_unlock(&sp->lock);
	dev_info(sp->dev, "call %#x, %u bytes: %d, firmware %#x\n", subtype, len, ret, retcode);
	if (!ret)
		ret = count;
out:
	kfree(buf);
	return ret;
}

static int spuapp_call_show(struct seq_file *s, void *unused)
{
	struct spuapp *sp = s->private;

	mutex_lock(&sp->lock);
	seq_printf(s, "ret %d firmware %#x ready_sent %d\n", sp->last_ret, sp->last_retcode,
		   sp->ready_sent);
	mutex_unlock(&sp->lock);
	return 0;
}

static int spuapp_call_open(struct inode *inode, struct file *file)
{
	return single_open(file, spuapp_call_show, inode->i_private);
}

static const struct file_operations spuapp_call_fops = {
	.owner = THIS_MODULE,
	.open = spuapp_call_open,
	.read = seq_read,
	.write = spuapp_call_write,
	.llseek = seq_lseek,
	.release = single_release,
};

static ssize_t spuapp_ready_write(struct file *file, const char __user *ubuf, size_t count,
				  loff_t *ppos)
{
	struct spuapp *sp = file_inode(file)->i_private;
	bool on;
	int ret;

	ret = kstrtobool_from_user(ubuf, count, &on);
	if (ret)
		return ret;
	if (!on)
		return -EINVAL;
	ret = apple_spuapp_maggie_ready(sp->dev);
	return ret ? ret : count;
}

static const struct file_operations spuapp_ready_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.write = spuapp_ready_write,
	.llseek = noop_llseek,
};

static ssize_t spuapp_press_write(struct file *file, const char __user *ubuf, size_t count,
				  loff_t *ppos)
{
	struct spuapp *sp = file_inode(file)->i_private;
	unsigned int delay_s = 0, duration_ms = 0;
	__le32 args[2];
	char buf[32] = {};
	u32 retcode;
	bool ready;
	int n, ret;

	if (count >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, count))
		return -EFAULT;
	n = sscanf(buf, "%u %u", &delay_s, &duration_ms);
	/* The firmware itself raises a duration below 30 ms to 30 ms. */
	if (delay_s > 60 || duration_ms > 2000)
		return -EINVAL;

	mutex_lock(&sp->lock);
	ready = sp->ready_sent;
	mutex_unlock(&sp->lock);
	if (!ready) {
		dev_warn(sp->dev, "simulated press refused: Maggie was not reported ready\n");
		return -EPERM;
	}

	args[0] = cpu_to_le32(delay_s);
	args[1] = cpu_to_le32(duration_ms);
	ret = spuapp_command(sp, SPUAPP_CMD_SIMULATE_PRESS, args, n > 0 ? sizeof(args) : 0,
			     &retcode);
	dev_info(sp->dev, "simulated press (delay %u s, %u ms): %d, firmware %#x\n", delay_s,
		 duration_ms, ret, retcode);
	if (ret)
		return ret;
	return retcode ? -EIO : count;
}

static const struct file_operations spuapp_press_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.write = spuapp_press_write,
	.llseek = noop_llseek,
};

static void spuapp_debugfs_remove(void *data)
{
	debugfs_remove_recursive(data);
}

static int spuapp_probe(struct platform_device *pdev)
{
	const struct apple_aop_service *service = dev_get_platdata(&pdev->dev);
	struct device *dev = &pdev->dev;
	struct spuapp *sp;
	int ret;

	if (!service)
		return -ENODEV;

	sp = devm_kzalloc(dev, sizeof(*sp), GFP_KERNEL);
	if (!sp)
		return -ENOMEM;
	sp->dev = dev;
	sp->service = *service;
	mutex_init(&sp->lock);

	dev_info(dev, "SPUApp service on endpoint %#x channel %u\n", service->endpoint,
		 service->channel);

	spuapp_amp_config(sp, "arc", "apple,spkamp-config-arc");
	spuapp_amp_config(sp, "btmspk", "apple,spkamp-config-btmspk");

	sp->debugfs = debugfs_create_dir("apple-spuapp", NULL);
	debugfs_create_file("call", 0600, sp->debugfs, sp, &spuapp_call_fops);
	debugfs_create_file("maggie_ready", 0200, sp->debugfs, sp, &spuapp_ready_fops);
	debugfs_create_file("simulate_press", 0200, sp->debugfs, sp, &spuapp_press_fops);
	ret = devm_add_action_or_reset(dev, spuapp_debugfs_remove, sp->debugfs);
	if (ret)
		return ret;

	/* Last: apple_spuapp_get() takes this as "bound". */
	platform_set_drvdata(pdev, sp);
	return 0;
}

static const struct of_device_id spuapp_of_match[] = {
	{ .compatible = "apple,d10-aop-spuapp" },
	{}
};
MODULE_DEVICE_TABLE(of, spuapp_of_match);

static struct platform_driver spuapp_driver = {
	.driver = {
		.name = "apple-aop-spuapp",
		.of_match_table = spuapp_of_match,
	},
	.probe = spuapp_probe,
};
module_platform_driver(spuapp_driver);

MODULE_DESCRIPTION("Apple AOP SPUApp service (iPhone 7 Home button haptics)");
MODULE_LICENSE("Dual MIT/GPL");
