// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Siliconfile SR352 3MP YUV camera sensor driver (MIPI CSI-2, 1 lane).
 *
 * Power sequence, rails and register tables follow the Samsung SM-T210
 * GPL kernel (arch/arm/mach-mmp/samsung_camera_lt02.c, sr352_power(), and
 * drivers/media/video/sr352{.c,_regs_50hz.h}).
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

#include "sr352-regs.h"

#define SR352_CHIP_ID		0xc2
#define SR352_REG_PAGE		0x03
#define SR352_REG_BURST		0x0e
#define SR352_REG_DELAY		0xff
#define SR352_BURST_MAX		255

enum sr352_kind {
	SR352_PREVIEW,		/* Enterpreview table from the init state */
	SR352_HD,		/* own full init (recording table) */
	SR352_CAPTURE,		/* 1024x768 preview, then the capture table */
};

struct sr352_mode {
	unsigned int width;
	unsigned int height;
	enum sr352_kind kind;
	const u16 *regs;
	size_t n;
};

#define SR352_MODE(w, h, k, t) { w, h, k, t, ARRAY_SIZE(t) }

static const struct sr352_mode sr352_modes[] = {
	SR352_MODE(640, 480, SR352_PREVIEW, sr352_enterpreview_640x480),
	SR352_MODE(800, 480, SR352_PREVIEW, sr352_enterpreview_800x480),
	SR352_MODE(1024, 768, SR352_PREVIEW, sr352_enterpreview_1024x768),
	SR352_MODE(1280, 720, SR352_HD, sr352_hd_setting),
	SR352_MODE(1600, 1200, SR352_CAPTURE, sr352_capture_1600_1200),
	SR352_MODE(2048, 1536, SR352_CAPTURE, sr352_capture_2048_1536),
};

static const char * const sr352_supply_names[] = {
	"vddio",	/* LDO11 V_CAM_IO 1.8 V */
	"avdd",		/* LDO8 V_3M_A2.8V */
	"sub-avdd",	/* GPIO103 VT 2.8 V (front sensor) */
	"sub-dvdd",	/* GPIO104 VT 1.8 V (front sensor) */
	"dvdd",		/* BUCK5 V_CAM_C 1.25 V */
};

#define SR352_NUM_SUPPLIES ARRAY_SIZE(sr352_supply_names)

struct sr352 {
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct v4l2_ctrl_handler ctrls;
	struct mutex lock;
	struct clk *clk;
	struct regulator_bulk_data supplies[SR352_NUM_SUPPLIES];
	struct gpio_desc *standby;
	struct gpio_desc *reset;
	const struct sr352_mode *mode;
	const struct sr352_mode *applied;
	bool powered;
	bool initialized;
	bool streaming;
};

/*
 * Time the preview mode runs before a full-size capture mode is written. The
 * capture exposure follows the preview auto-exposure, which starts from
 * nothing after a power-up.
 */
static unsigned int capture_ae_ms = 1000;
module_param(capture_ae_ms, uint, 0644);
MODULE_PARM_DESC(capture_ae_ms, "auto-exposure settle time before capture (ms)");

static inline struct sr352 *to_sr352(struct v4l2_subdev *sd)
{
	return container_of(sd, struct sr352, sd);
}

static int sr352_write(struct sr352 *s, u8 reg, u8 val)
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

static int sr352_read(struct sr352 *s, u8 page, u8 reg)
{
	struct i2c_client *client = v4l2_get_subdevdata(&s->sd);
	int ret;

	ret = sr352_write(s, SR352_REG_PAGE, page);
	if (ret)
		return ret;
	return i2c_smbus_read_byte_data(client, reg);
}

/*
 * Vendor table writer: (reg << 8) | val entries, 0xffNN sleeps NN * 10 ms,
 * 0x0eNN (NN != 0) starts a burst in which the first entry's register is
 * sent once followed by the values of all entries up to 0x0e00.
 */
static int sr352_write_table(struct sr352 *s, const u16 *regs, size_t n)
{
	struct i2c_client *client = v4l2_get_subdevdata(&s->sd);
	u8 buf[SR352_BURST_MAX];
	struct i2c_msg msg = { .addr = client->addr, .buf = buf };
	bool burst = false;
	size_t i, len = 0;
	int ret;

	for (i = 0; i < n; i++) {
		u8 reg = regs[i] >> 8, val = regs[i] & 0xff;

		if (burst) {
			if (reg == SR352_REG_BURST && !val) {
				msg.len = len;
				ret = i2c_transfer(client->adapter, &msg, 1);
				if (ret != 1)
					return ret < 0 ? ret : -EIO;
				burst = false;
				len = 0;
				continue;
			}
			if (len >= sizeof(buf) - 1)
				return -EOVERFLOW;
			if (!len)
				buf[len++] = reg;
			buf[len++] = val;
			continue;
		}

		if (reg == SR352_REG_BURST) {
			burst = val != 0;
			continue;
		}
		if (reg == SR352_REG_DELAY) {
			msleep(val * 10);
			continue;
		}
		ret = sr352_write(s, reg, val);
		if (ret)
			return ret;
	}

	return burst ? -EINVAL : 0;
}

static void sr352_power_off(struct sr352 *s)
{
	if (!s->powered)
		return;

	gpiod_set_value_cansleep(s->reset, 1);
	msleep(2);
	clk_disable_unprepare(s->clk);
	gpiod_set_value_cansleep(s->standby, 0);
	/* vendor order: core, sub core, sub analog, analog, I/O */
	regulator_bulk_disable(SR352_NUM_SUPPLIES, s->supplies);
	s->powered = false;
	s->initialized = false;
	s->applied = NULL;
	s->streaming = false;
}

static int sr352_power_on(struct sr352 *s)
{
	int ret, i;

	if (s->powered)
		return 0;

	gpiod_set_value_cansleep(s->standby, 0);
	gpiod_set_value_cansleep(s->reset, 1);

	/* I/O, analog, sub analog, sub core, core (sr352_power()) */
	for (i = 0; i < SR352_NUM_SUPPLIES; i++) {
		ret = regulator_enable(s->supplies[i].consumer);
		if (ret)
			goto err_supplies;
	}
	msleep(2);

	ret = clk_prepare_enable(s->clk);
	if (ret)
		goto err_supplies;

	gpiod_set_value_cansleep(s->standby, 1);
	msleep(2);
	gpiod_set_value_cansleep(s->reset, 1);
	msleep(10);
	gpiod_set_value_cansleep(s->reset, 0);
	msleep(5);

	s->powered = true;
	return 0;

err_supplies:
	while (--i >= 0)
		regulator_disable(s->supplies[i].consumer);
	gpiod_set_value_cansleep(s->standby, 0);
	return ret;
}

static int sr352_do_init(struct sr352 *s)
{
	int ret;

	ret = sr352_write_table(s, sr352_init_reg, ARRAY_SIZE(sr352_init_reg));
	if (!ret)
		ret = sr352_write_table(s, sr352_setting,
					ARRAY_SIZE(sr352_setting));
	s->initialized = !ret;
	s->applied = NULL;
	return ret;
}

static int sr352_s_power(struct v4l2_subdev *sd, int on)
{
	struct sr352 *s = to_sr352(sd);
	int ret = 0;

	mutex_lock(&s->lock);
	if (on)
		ret = sr352_power_on(s);
	else
		sr352_power_off(s);
	mutex_unlock(&s->lock);

	return ret;
}

static int sr352_init(struct v4l2_subdev *sd, u32 val)
{
	struct sr352 *s = to_sr352(sd);
	int ret = 0;

	mutex_lock(&s->lock);
	if (!s->powered)
		ret = -EPIPE;
	else if (!s->initialized)
		ret = sr352_do_init(s);
	mutex_unlock(&s->lock);

	return ret;
}

static int sr352_apply_mode(struct sr352 *s)
{
	const struct sr352_mode *m = s->mode;
	int ret;

	/* The HD table is a full re-init; leaving it needs the normal one. */
	if (s->applied && s->applied->kind == SR352_HD && m->kind != SR352_HD) {
		ret = sr352_do_init(s);
		if (ret)
			return ret;
	}

	switch (m->kind) {
	case SR352_HD:
		ret = sr352_write_table(s, sr352_recording_50hz_hd,
					ARRAY_SIZE(sr352_recording_50hz_hd));
		if (!ret)
			ret = sr352_write_table(s, m->regs, m->n);
		break;
	case SR352_CAPTURE:
		ret = sr352_write_table(s, sr352_enterpreview_1024x768,
				ARRAY_SIZE(sr352_enterpreview_1024x768));
		if (!ret) {
			msleep(min(capture_ae_ms, 5000U));
			ret = sr352_write_table(s, m->regs, m->n);
		}
		break;
	default:
		ret = sr352_write_table(s, m->regs, m->n);
		break;
	}
	s->applied = ret ? NULL : m;
	return ret;
}

static const struct sr352_mode *sr352_find_mode(unsigned int w, unsigned int h)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(sr352_modes); i++)
		if (sr352_modes[i].width == w && sr352_modes[i].height == h)
			return &sr352_modes[i];
	/* nearest larger-or-equal width, else the largest */
	for (i = 0; i < ARRAY_SIZE(sr352_modes); i++)
		if (sr352_modes[i].width >= w)
			return &sr352_modes[i];
	return &sr352_modes[ARRAY_SIZE(sr352_modes) - 1];
}

static void sr352_fill_fmt(struct v4l2_mbus_framefmt *fmt,
			   const struct sr352_mode *m)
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

static int sr352_set_fmt(struct v4l2_subdev *sd,
			 struct v4l2_subdev_pad_config *cfg,
			 struct v4l2_subdev_format *format)
{
	struct sr352 *s = to_sr352(sd);
	const struct sr352_mode *m;

	m = sr352_find_mode(format->format.width, format->format.height);
	sr352_fill_fmt(&format->format, m);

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

static int sr352_get_fmt(struct v4l2_subdev *sd,
			 struct v4l2_subdev_pad_config *cfg,
			 struct v4l2_subdev_format *format)
{
	struct sr352 *s = to_sr352(sd);

	sr352_fill_fmt(&format->format, s->mode);
	return 0;
}

static int sr352_enum_mbus_code(struct v4l2_subdev *sd,
				struct v4l2_subdev_pad_config *cfg,
				struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;
	code->code = MEDIA_BUS_FMT_UYVY8_2X8;
	return 0;
}

static int sr352_enum_frame_size(struct v4l2_subdev *sd,
				 struct v4l2_subdev_pad_config *cfg,
				 struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index >= ARRAY_SIZE(sr352_modes) ||
	    fse->code != MEDIA_BUS_FMT_UYVY8_2X8)
		return -EINVAL;

	fse->min_width = fse->max_width = sr352_modes[fse->index].width;
	fse->min_height = fse->max_height = sr352_modes[fse->index].height;
	return 0;
}

static int sr352_enum_frame_interval(struct v4l2_subdev *sd,
				     struct v4l2_subdev_pad_config *cfg,
				     struct v4l2_subdev_frame_interval_enum *fie)
{
	const struct sr352_mode *m;

	if (fie->index)
		return -EINVAL;
	m = sr352_find_mode(fie->width, fie->height);
	if (m->width != fie->width || m->height != fie->height)
		return -EINVAL;
	/* vendor: 30 fps preview/HD, capture PLL halved */
	fie->interval = (struct v4l2_fract) {
		1, m->kind == SR352_CAPTURE ? 15 : 30 };
	return 0;
}

static int sr352_s_stream(struct v4l2_subdev *sd, int enable)
{
	struct sr352 *s = to_sr352(sd);
	int ret = 0;

	mutex_lock(&s->lock);
	if (!s->powered || !s->initialized) {
		ret = enable ? -EPIPE : 0;
	} else if (enable) {
		ret = sr352_apply_mode(s);
		s->streaming = !ret;
	} else {
		ret = sr352_write_table(s, sr352_stream_stop,
					ARRAY_SIZE(sr352_stream_stop));
		s->streaming = false;
		/* the next start re-applies the mode from the sleep state */
	}
	mutex_unlock(&s->lock);

	return ret;
}

static int sr352_s_ctrl(struct v4l2_ctrl *ctrl)
{
	/* Flip/mirror are not part of the vendor tables; accept and ignore. */
	return 0;
}

static const struct v4l2_ctrl_ops sr352_ctrl_ops = {
	.s_ctrl = sr352_s_ctrl,
};

static const struct v4l2_subdev_core_ops sr352_core_ops = {
	.s_power = sr352_s_power,
	.init = sr352_init,
};

static const struct v4l2_subdev_video_ops sr352_video_ops = {
	.s_stream = sr352_s_stream,
};

static const struct v4l2_subdev_pad_ops sr352_pad_ops = {
	.get_fmt = sr352_get_fmt,
	.set_fmt = sr352_set_fmt,
	.enum_mbus_code = sr352_enum_mbus_code,
	.enum_frame_size = sr352_enum_frame_size,
	.enum_frame_interval = sr352_enum_frame_interval,
};

static const struct v4l2_subdev_ops sr352_ops = {
	.core = &sr352_core_ops,
	.video = &sr352_video_ops,
	.pad = &sr352_pad_ops,
};

static int sr352_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct sr352 *s;
	int ret, id, i;

	s = devm_kzalloc(dev, sizeof(*s), GFP_KERNEL);
	if (!s)
		return -ENOMEM;

	mutex_init(&s->lock);
	s->mode = &sr352_modes[0];
	v4l2_i2c_subdev_init(&s->sd, client, &sr352_ops);

	s->clk = devm_clk_get(dev, NULL);
	if (IS_ERR(s->clk)) {
		ret = PTR_ERR(s->clk);
		if (ret != -EPROBE_DEFER)
			dev_err(dev, "failed to get MCLK: %d\n", ret);
		return ret;
	}

	for (i = 0; i < SR352_NUM_SUPPLIES; i++)
		s->supplies[i].supply = sr352_supply_names[i];
	ret = devm_regulator_bulk_get(dev, SR352_NUM_SUPPLIES, s->supplies);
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

	ret = sr352_power_on(s);
	if (ret)
		return ret;
	id = sr352_read(s, 0x00, 0x04);
	sr352_power_off(s);

	if (id != SR352_CHIP_ID) {
		dev_err(dev, "unexpected sensor ID %#x (expected %#x)\n",
			id, SR352_CHIP_ID);
		return id < 0 ? id : -ENODEV;
	}

	v4l2_ctrl_handler_init(&s->ctrls, 1);
	v4l2_ctrl_new_std(&s->ctrls, &sr352_ctrl_ops,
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

	dev_info(dev, "SR352 sensor (ID %#x) registered\n", id);
	return 0;

err_ctrls:
	v4l2_ctrl_handler_free(&s->ctrls);
	return ret;
}

static int sr352_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct sr352 *s = to_sr352(sd);

	v4l2_async_unregister_subdev(sd);
	sr352_power_off(s);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&s->ctrls);
	return 0;
}

static const struct of_device_id sr352_of_match[] = {
	{ .compatible = "siliconfile,sr352" },
	{ }
};
MODULE_DEVICE_TABLE(of, sr352_of_match);

static struct i2c_driver sr352_driver = {
	.probe_new = sr352_probe,
	.remove = sr352_remove,
	.driver = {
		.name = "sr352",
		.of_match_table = sr352_of_match,
	},
};
module_i2c_driver(sr352_driver);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Siliconfile SR352 3MP camera sensor driver");
