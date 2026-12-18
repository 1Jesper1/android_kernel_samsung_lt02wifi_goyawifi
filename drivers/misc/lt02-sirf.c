// SPDX-License-Identifier: GPL-2.0
/*
 * Power/reset control for the CSR SiRF GPS on the Samsung SM-T210.
 *
 * Samsung's gps.default.so drives the chip through /proc/driver/sirf, so
 * the same text interface is provided here: "on", "off", "reset 0|1" and
 * "sirfon 0|1". Sequencing follows board-lt02.c in the vendor kernel.
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>
#include <linux/proc_fs.h>
#include <linux/regulator/consumer.h>
#include <linux/seq_file.h>
#include <linux/uaccess.h>

#define SIRF_STATUS_LEN 16

struct lt02_sirf {
	struct device *dev;
	struct gpio_desc *reset;	/* raw level, high = running */
	struct gpio_desc *onoff;
	struct regulator *vgps;
	struct pinctrl *pinctrl;	/* optional: GPS clock out (SM-T110) */
	struct pinctrl_state *eclk_on, *eclk_off;
	struct mutex lock;
	bool powered;
	char status[SIRF_STATUS_LEN];
};

static int lt02_sirf_power(struct lt02_sirf *s, bool on)
{
	int ret = 0;

	gpiod_set_value_cansleep(s->reset, 0);
	gpiod_set_value_cansleep(s->onoff, 0);
	/* SM-T110: the chip needs the reference clock out on GPIO89 while it runs; the T210 blob never asks for "eclk" */
	if (s->eclk_on && s->eclk_off)
		pinctrl_select_state(s->pinctrl, on ? s->eclk_on : s->eclk_off);

	if (!on) {
		if (s->powered)
			ret = regulator_disable(s->vgps);
		s->powered = false;
		return ret;
	}

	if (!s->powered) {
		ret = regulator_enable(s->vgps);
		if (ret)
			return ret;
		s->powered = true;
	}
	msleep(10);
	gpiod_set_value_cansleep(s->reset, 1);
	msleep(10);
	gpiod_set_value_cansleep(s->onoff, 1);
	return 0;
}

static ssize_t lt02_sirf_write(struct file *file, const char __user *buf,
			       size_t len, loff_t *off)
{
	struct lt02_sirf *s = PDE_DATA(file_inode(file));
	char msg[SIRF_STATUS_LEN];
	int val, ret = 0;

	if (!len || len >= sizeof(msg))
		return -EINVAL;
	if (copy_from_user(msg, buf, len))
		return -EFAULT;
	msg[len] = '\0';
	strim(msg);

	mutex_lock(&s->lock);
	if (!strcmp(msg, "on")) {
		ret = lt02_sirf_power(s, true);
	} else if (!strcmp(msg, "off")) {
		ret = lt02_sirf_power(s, false);
	} else if (sscanf(msg, "reset %d", &val) == 1) {
		gpiod_set_value_cansleep(s->reset, !!val);
	} else if (sscanf(msg, "sirfon %d", &val) == 1) {
		gpiod_set_value_cansleep(s->onoff, !!val);
	} else if (sscanf(msg, "eclk %d", &val) == 1) {
		/* only boards with a GPS clock pin define the "eclk" state */
		if (s->eclk_on && s->eclk_off)
			ret = pinctrl_select_state(s->pinctrl, val ? s->eclk_on : s->eclk_off);
	} else {
		ret = -EINVAL;
	}
	if (!ret)
		strlcpy(s->status, msg, sizeof(s->status));
	mutex_unlock(&s->lock);

	return ret ? ret : len;
}

static int lt02_sirf_show(struct seq_file *m, void *v)
{
	struct lt02_sirf *s = m->private;

	seq_printf(m, "%s\n", s->status);
	return 0;
}

static int lt02_sirf_open(struct inode *inode, struct file *file)
{
	return single_open(file, lt02_sirf_show, PDE_DATA(inode));
}

static const struct file_operations lt02_sirf_fops = {
	.owner = THIS_MODULE,
	.open = lt02_sirf_open,
	.read = seq_read,
	.write = lt02_sirf_write,
	.llseek = seq_lseek,
	.release = single_release,
};

static int lt02_sirf_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct lt02_sirf *s;

	s = devm_kzalloc(dev, sizeof(*s), GFP_KERNEL);
	if (!s)
		return -ENOMEM;
	s->dev = dev;
	mutex_init(&s->lock);
	strlcpy(s->status, "off", sizeof(s->status));

	s->vgps = devm_regulator_get(dev, "vgps");
	if (IS_ERR(s->vgps))
		return PTR_ERR(s->vgps);
	s->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(s->reset))
		return PTR_ERR(s->reset);
	s->onoff = devm_gpiod_get(dev, "onoff", GPIOD_OUT_LOW);
	if (IS_ERR(s->onoff))
		return PTR_ERR(s->onoff);

	s->pinctrl = devm_pinctrl_get(dev);
	if (!IS_ERR(s->pinctrl)) {
		s->eclk_on = pinctrl_lookup_state(s->pinctrl, "eclk");
		s->eclk_off = pinctrl_lookup_state(s->pinctrl, PINCTRL_STATE_DEFAULT);
		if (IS_ERR(s->eclk_on) || IS_ERR(s->eclk_off))
			s->eclk_on = s->eclk_off = NULL;
	}

	platform_set_drvdata(pdev, s);
	if (!proc_create_data("driver/sirf", 0660, NULL, &lt02_sirf_fops, s))
		return -ENOMEM;
	return 0;
}

static int lt02_sirf_remove(struct platform_device *pdev)
{
	remove_proc_entry("driver/sirf", NULL);
	lt02_sirf_power(platform_get_drvdata(pdev), false);
	return 0;
}

static void lt02_sirf_shutdown(struct platform_device *pdev)
{
	lt02_sirf_power(platform_get_drvdata(pdev), false);
}

static const struct of_device_id lt02_sirf_of_match[] = {
	{ .compatible = "samsung,lt02wifi-sirf" },
	{ }
};
MODULE_DEVICE_TABLE(of, lt02_sirf_of_match);

static struct platform_driver lt02_sirf_driver = {
	.probe = lt02_sirf_probe,
	.remove = lt02_sirf_remove,
	.shutdown = lt02_sirf_shutdown,
	.driver = {
		.name = "lt02-sirf",
		.of_match_table = lt02_sirf_of_match,
	},
};
module_platform_driver(lt02_sirf_driver);

MODULE_DESCRIPTION("SM-T210 SiRF GPS power control");
MODULE_LICENSE("GPL");
