// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Siliconfile SR130PC10 1.3MP YUV camera sensor driver (8-bit parallel).
 *
 * Power sequence, rails and register tables follow the Samsung SM-T210
 * GPL kernel (arch/arm/mach-mmp/samsung_camera_lt02.c, sr130pc10_power(),
 * and drivers/media/video/sr130pc10{.c,_regs2.h}).
 */
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/regulator/consumer.h>
#include <media/v4l2-async.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-subdev.h>

#include "sr130pc10-regs.h"

#define SR130PC10_CHIP_ID	0x94
#define SR130PC10_REG_PAGE	0x03
#define SR130PC10_REG_DELAY	0xff

struct sr130pc10_mode {
	unsigned int width;
	unsigned int height;
	const u16 *regs;
	size_t n;
};

static const struct sr130pc10_mode sr130pc10_modes[] = {
	{ 640, 480, sr130pc10_preview_mode, ARRAY_SIZE(sr130pc10_preview_mode) },
	{ 1280, 960, sr130pc10_capture_1280x960,
	  ARRAY_SIZE(sr130pc10_capture_1280x960) },
};

static const char * const sr130pc10_supply_names[] = {
	"vddio",	/* LDO11 V_CAM_IO 1.8 V */
	"avdd",		/* GPIO103 VT 2.8 V */
	"dvdd",		/* GPIO104 VT 1.8 V */
	"main-dvdd",	/* BUCK5 V_CAM_C 1.25 V, vendor enables it too */
};

#define SR130PC10_NUM_SUPPLIES ARRAY_SIZE(sr130pc10_supply_names)

struct sr130pc10 {
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct v4l2_ctrl_handler ctrls;
	struct mutex lock;
	struct clk *clk;
	struct regulator_bulk_data supplies[SR130PC10_NUM_SUPPLIES];
	struct gpio_desc *standby;
	struct gpio_desc *reset;
	const struct sr130pc10_mode *mode;
	bool powered;
	bool initialized;
	bool streaming;
};

static inline struct sr130pc10 *to_sr130pc10(struct v4l2_subdev *sd)
{
	return container_of(sd, struct sr130pc10, sd);
}

static int sr130pc10_write(struct sr130pc10 *s, u8 reg, u8 val)
{
	struct i2c_client *client = v4l2_get_subdevdata(&s->sd);
	int ret, retry;

	for (retry = 0; retry < 3; retry++) {
		ret = i2c_smbus_write_byte_data(client, reg, val);
		if (ret >= 0)
			return 0;
	}
	dev_err(&client->dev, "write %02x=%02x failed: %d\n", reg, val, ret);
	return ret;
}

/*
 * (reg << 8) | val entries; 0xffNN is a delay. The vendor writer sleeps NN
 * ms here (the SR352 one NN * 10 ms); use the longer one, it is harmless.
 */
static int sr130pc10_write_table(struct sr130pc10 *s, const u16 *regs,
				 size_t n)
{
	size_t i;
	int ret;

	for (i = 0; i < n; i++) {
		u8 reg = regs[i] >> 8, val = regs[i] & 0xff;

		if (reg == SR130PC10_REG_DELAY) {
			msleep(val * 10);
			continue;
		}
		ret = sr130pc10_write(s, reg, val);
		if (ret)
			return ret;
	}
	return 0;
}

static void sr130pc10_power_off(struct sr130pc10 *s)
{
	if (!s->powered)
		return;

	gpiod_set_value_cansleep(s->reset, 1);
	msleep(2);
	clk_disable_unprepare(s->clk);
	gpiod_set_value_cansleep(s->standby, 0);
	/* reverse order: main core, core, analog, I/O */
	regulator_bulk_disable(SR130PC10_NUM_SUPPLIES, s->supplies);
	s->powered = false;
	s->initialized = false;
	s->streaming = false;
}

static int sr130pc10_power_on(struct sr130pc10 *s)
{
	int ret, i;

	if (s->powered)
		return 0;

	gpiod_set_value_cansleep(s->standby, 0);
	gpiod_set_value_cansleep(s->reset, 1);

	for (i = 0; i < SR130PC10_NUM_SUPPLIES; i++) {
		ret = regulator_enable(s->supplies[i].consumer);
		if (ret)
			goto err_supplies;
		if (i < 2)
			usleep_range(500, 1000);
	}
	msleep(2);

	ret = clk_prepare_enable(s->clk);
	if (ret)
		goto err_supplies;

	gpiod_set_value_cansleep(s->standby, 1);
	msleep(10);
	gpiod_set_value_cansleep(s->reset, 1);
	msleep(20);
	gpiod_set_value_cansleep(s->reset, 0);
	msleep(5);

	s->powered = true;
	return 0;

err_supplies:
	while (--i >= 0)
		regulator_disable(s->supplies[i].consumer);
	return ret;
}

static int sr130pc10_s_power(struct v4l2_subdev *sd, int on)
{
	struct sr130pc10 *s = to_sr130pc10(sd);
	int ret = 0;

	mutex_lock(&s->lock);
	if (on)
		ret = sr130pc10_power_on(s);
	else
		sr130pc10_power_off(s);
	mutex_unlock(&s->lock);
	return ret;
}

static int sr130pc10_init(struct v4l2_subdev *sd, u32 val)
{
	struct sr130pc10 *s = to_sr130pc10(sd);
	int ret = 0;

	mutex_lock(&s->lock);
	if (!s->powered) {
		ret = -EPIPE;
	} else if (!s->initialized) {
		ret = sr130pc10_write_table(s, sr130pc10_init_reg,
					    ARRAY_SIZE(sr130pc10_init_reg));
		s->initialized = !ret;
	}
	mutex_unlock(&s->lock);
	return ret;
}

static const struct sr130pc10_mode *sr130pc10_find_mode(unsigned int w)
{
	return w > 640 ? &sr130pc10_modes[1] : &sr130pc10_modes[0];
}

static void sr130pc10_fill_fmt(struct v4l2_mbus_framefmt *fmt,
			       const struct sr130pc10_mode *m)
{
	*fmt = (struct v4l2_mbus_framefmt) {
		.width = m->width,
		.height = m->height,
		.code = MEDIA_BUS_FMT_UYVY8_2X8,
		.field = V4L2_FIELD_NONE,
		.colorspace = V4L2_COLORSPACE_JPEG,
		.ycbcr_enc = V4L2_YCBCR_ENC_601,
		.quantization = V4L2_QUANTIZATION_FULL_RANGE,
	};
}

static int sr130pc10_set_fmt(struct v4l2_subdev *sd,
			     struct v4l2_subdev_pad_config *cfg,
			     struct v4l2_subdev_format *format)
{
	struct sr130pc10 *s = to_sr130pc10(sd);
	const struct sr130pc10_mode *m = sr130pc10_find_mode(format->format.width);

	sr130pc10_fill_fmt(&format->format, m);
	if (format->which == V4L2_SUBDEV_FORMAT_ACTIVE) {
		mutex_lock(&s->lock);
		if (s->streaming) {
			mutex_unlock(&s->lock);
			return -EBUSY;
		}
		s->mode = m;
		mutex_unlock(&s->lock);
	}
	return 0;
}

static int sr130pc10_get_fmt(struct v4l2_subdev *sd,
			     struct v4l2_subdev_pad_config *cfg,
			     struct v4l2_subdev_format *format)
{
	sr130pc10_fill_fmt(&format->format, to_sr130pc10(sd)->mode);
	return 0;
}

static int sr130pc10_enum_mbus_code(struct v4l2_subdev *sd,
				    struct v4l2_subdev_pad_config *cfg,
				    struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;
	code->code = MEDIA_BUS_FMT_UYVY8_2X8;
	return 0;
}

static int sr130pc10_enum_frame_size(struct v4l2_subdev *sd,
				     struct v4l2_subdev_pad_config *cfg,
				     struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index >= ARRAY_SIZE(sr130pc10_modes) ||
	    fse->code != MEDIA_BUS_FMT_UYVY8_2X8)
		return -EINVAL;
	fse->min_width = fse->max_width = sr130pc10_modes[fse->index].width;
	fse->min_height = fse->max_height = sr130pc10_modes[fse->index].height;
	return 0;
}

static int sr130pc10_enum_frame_interval(struct v4l2_subdev *sd,
				struct v4l2_subdev_pad_config *cfg,
				struct v4l2_subdev_frame_interval_enum *fie)
{
	const struct sr130pc10_mode *m = sr130pc10_find_mode(fie->width);

	if (fie->index || m->width != fie->width || m->height != fie->height)
		return -EINVAL;
	fie->interval = (struct v4l2_fract) { 1, 15 };
	return 0;
}

static int sr130pc10_s_stream(struct v4l2_subdev *sd, int enable)
{
	struct sr130pc10 *s = to_sr130pc10(sd);
	int ret = 0;

	mutex_lock(&s->lock);
	if (!s->powered || !s->initialized) {
		ret = enable ? -EPIPE : 0;
	} else if (enable) {
		/* each mode table starts in sleep and ends with sleep off */
		ret = sr130pc10_write_table(s, s->mode->regs, s->mode->n);
		s->streaming = !ret;
	} else {
		ret = sr130pc10_write(s, SR130PC10_REG_PAGE, 0x00);
		if (!ret)
			ret = sr130pc10_write(s, 0x01, 0xf1);	/* sleep */
		s->streaming = false;
	}
	mutex_unlock(&s->lock);
	return ret;
}

static int sr130pc10_s_ctrl(struct v4l2_ctrl *ctrl)
{
	return 0;
}

static const struct v4l2_ctrl_ops sr130pc10_ctrl_ops = {
	.s_ctrl = sr130pc10_s_ctrl,
};

static const struct v4l2_subdev_core_ops sr130pc10_core_ops = {
	.s_power = sr130pc10_s_power,
	.init = sr130pc10_init,
};

static const struct v4l2_subdev_video_ops sr130pc10_video_ops = {
	.s_stream = sr130pc10_s_stream,
};

static const struct v4l2_subdev_pad_ops sr130pc10_pad_ops = {
	.get_fmt = sr130pc10_get_fmt,
	.set_fmt = sr130pc10_set_fmt,
	.enum_mbus_code = sr130pc10_enum_mbus_code,
	.enum_frame_size = sr130pc10_enum_frame_size,
	.enum_frame_interval = sr130pc10_enum_frame_interval,
};

static const struct v4l2_subdev_ops sr130pc10_ops = {
	.core = &sr130pc10_core_ops,
	.video = &sr130pc10_video_ops,
	.pad = &sr130pc10_pad_ops,
};

static int sr130pc10_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct sr130pc10 *s;
	int ret, id, i;

	s = devm_kzalloc(dev, sizeof(*s), GFP_KERNEL);
	if (!s)
		return -ENOMEM;

	mutex_init(&s->lock);
	s->mode = &sr130pc10_modes[0];
	v4l2_i2c_subdev_init(&s->sd, client, &sr130pc10_ops);

	s->clk = devm_clk_get(dev, NULL);
	if (IS_ERR(s->clk)) {
		ret = PTR_ERR(s->clk);
		if (ret != -EPROBE_DEFER)
			dev_err(dev, "failed to get MCLK: %d\n", ret);
		return ret;
	}

	for (i = 0; i < SR130PC10_NUM_SUPPLIES; i++)
		s->supplies[i].supply = sr130pc10_supply_names[i];
	ret = devm_regulator_bulk_get(dev, SR130PC10_NUM_SUPPLIES, s->supplies);
	if (ret) {
		if (ret != -EPROBE_DEFER)
			dev_err(dev, "failed to get supplies: %d\n", ret);
		return ret;
	}

	s->standby = devm_gpiod_get(dev, "standby", GPIOD_OUT_LOW);
	if (IS_ERR(s->standby))
		return PTR_ERR(s->standby);
	s->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(s->reset))
		return PTR_ERR(s->reset);

	ret = sr130pc10_power_on(s);
	if (ret)
		return ret;
	ret = sr130pc10_write(s, SR130PC10_REG_PAGE, 0x00);
	id = ret ? ret : i2c_smbus_read_byte_data(client, 0x04);
	sr130pc10_power_off(s);

	if (id != SR130PC10_CHIP_ID) {
		dev_err(dev, "unexpected sensor ID %#x (expected %#x)\n",
			id, SR130PC10_CHIP_ID);
		return id < 0 ? id : -ENODEV;
	}

	v4l2_ctrl_handler_init(&s->ctrls, 1);
	v4l2_ctrl_new_std(&s->ctrls, &sr130pc10_ctrl_ops,
			  V4L2_CID_VFLIP, 0, 1, 1, 0);
	s->sd.ctrl_handler = &s->ctrls;
	if (s->ctrls.error) {
		ret = s->ctrls.error;
		goto err_ctrls;
	}

	s->pad.flags = MEDIA_PAD_FL_SOURCE;
	s->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	ret = media_entity_pads_init(&s->sd.entity, 1, &s->pad);
	if (ret)
		goto err_ctrls;

	ret = v4l2_async_register_subdev(&s->sd);
	if (ret) {
		media_entity_cleanup(&s->sd.entity);
		goto err_ctrls;
	}

	dev_info(dev, "SR130PC10 sensor (ID %#x) registered\n", id);
	return 0;

err_ctrls:
	v4l2_ctrl_handler_free(&s->ctrls);
	return ret;
}

static int sr130pc10_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct sr130pc10 *s = to_sr130pc10(sd);

	v4l2_async_unregister_subdev(sd);
	sr130pc10_power_off(s);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&s->ctrls);
	return 0;
}

static const struct of_device_id sr130pc10_of_match[] = {
	{ .compatible = "siliconfile,sr130pc10" },
	{ }
};
MODULE_DEVICE_TABLE(of, sr130pc10_of_match);

static struct i2c_driver sr130pc10_driver = {
	.probe_new = sr130pc10_probe,
	.remove = sr130pc10_remove,
	.driver = {
		.name = "sr130pc10",
		.of_match_table = sr130pc10_of_match,
	},
};
module_i2c_driver(sr130pc10_driver);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Siliconfile SR130PC10 1.3MP camera sensor driver");
