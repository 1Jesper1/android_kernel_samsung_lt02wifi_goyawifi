// SPDX-License-Identifier: GPL-2.0-only
/*
 * Marvell 88PM822 / 88PM800 GPADC IIO driver
 *
 * Exposes VBAT (instantaneous and averaged) and GPADC2/GPADC3 channels
 * from the 88PM822 GPADC I2C page, and GPADC0..GPADC3 from the 88PM800
 * GPADC page, via the standard IIO subsystem.
 */

#include <linux/iio/iio.h>
#include <linux/mfd/88pm80x.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_device.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>

#define PM822_VBAT_MEAS1	0x42
#define PM822_VBAT_AVG1		0xa0
#define PM822_GPADC2_MEAS1	0x58
#define PM822_GPADC3_MEAS1	0x5a

/* 88PM800 GPADC page; values as in the Samsung 3.4 kernel for lt02 */
#define PM800_GPADC_BIAS2	0x0c	/* GPADC1 bias current */
#define PM800_GPADC1_BIAS_31UA	0x06	/* "31uA" in 88pm800.c device_gpadc_init */
#define PM800_GP_BIAS_OUT1_EN	BIT(5)	/* PM800_GPADC_GP_BIAS_OUT1 in reg 0x14 */

struct pm822_gpadc {
	struct regmap *map;
};

struct pm80x_gpadc_variant {
	const struct iio_chan_spec *channels;
	int num_channels;
	int (*setup)(struct device *dev, struct regmap *map);
};

#define PM822_GPADC_CHAN(_idx, _addr, _name) {			\
	.type = IIO_VOLTAGE,					\
	.indexed = 1,						\
	.channel = _idx,					\
	.address = _addr,					\
	.datasheet_name = _name,				\
	.extend_name = _name,					\
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW) |		\
			      BIT(IIO_CHAN_INFO_SCALE),		\
}

static const struct iio_chan_spec pm822_gpadc_channels[] = {
	PM822_GPADC_CHAN(0, PM822_VBAT_MEAS1, "vbat"),
	PM822_GPADC_CHAN(1, PM822_VBAT_AVG1, "vbat_avg"),
	PM822_GPADC_CHAN(2, PM822_GPADC2_MEAS1, "gpadc2"),
	PM822_GPADC_CHAN(3, PM822_GPADC3_MEAS1, "gpadc3"),
};

/* Index n is GPADCn; consumers use the index (io-channels = <&gpadc 1>) */
static const struct iio_chan_spec pm800_gpadc_channels[] = {
	PM822_GPADC_CHAN(0, PM800_GPADC0_MEAS1, "gpadc0"),
	PM822_GPADC_CHAN(1, PM800_GPADC1_MEAS1, "gpadc1"),
	PM822_GPADC_CHAN(2, PM800_GPADC2_MEAS1, "gpadc2"),
	PM822_GPADC_CHAN(3, PM800_GPADC3_MEAS1, "gpadc3"),
};

static int pm822_gpadc_read_raw(struct iio_dev *indio_dev,
				struct iio_chan_spec const *chan,
				int *val, int *val2, long mask)
{
	struct pm822_gpadc *adc = iio_priv(indio_dev);
	u8 buf[2];
	int ret;

	switch (mask) {
	case IIO_CHAN_INFO_RAW:
		ret = regmap_bulk_read(adc->map, chan->address, buf, 2);
		if (ret)
			return ret;
		*val = (buf[0] << 4) | (buf[1] & 0x0f);
		return IIO_VAL_INT;

	case IIO_CHAN_INFO_SCALE:
		/* VBAT full-scale is 5.6V (12-bit); GPADCx full-scale is 1.4V */
		if (chan->address == PM822_VBAT_MEAS1 ||
		    chan->address == PM822_VBAT_AVG1)
			*val = 5600;
		else
			*val = 1400;
		*val2 = 12;
		return IIO_VAL_FRACTIONAL_LOG2;

	default:
		return -EINVAL;
	}
}

static const struct iio_info pm822_gpadc_info = {
	.read_raw = pm822_gpadc_read_raw,
};

/*
 * GPADC1 is the battery NTC on lt02. Enable its measurement and its bias
 * current source the way the Samsung kernel does (88pm800.c
 * device_gpadc_init, batt_det == 0, no CONFIG_GPADC0_CURRENT_SINK_MODE):
 * MEAS_EN2 GP1, GP_BIAS_ENA1 EN1 and OUT1, BIAS2 = 0x06. The mainline
 * MFD init leaves GPADC1 unmeasured and unbiased on a DT board.
 */
static int pm800_gpadc_setup(struct device *dev, struct regmap *map)
{
	int ret;

	/* Only touch the bias on a board that describes the GPADC in DT. */
	if (!dev->of_node)
		return -ENODEV;

	ret = regmap_update_bits(map, PM800_GPADC_MEAS_EN2, PM800_MEAS_GP1_EN,
				 PM800_MEAS_GP1_EN);
	if (ret)
		return ret;

	ret = regmap_update_bits(map, PM800_GP_BIAS_ENA1,
				 PM800_GPADC_GP_BIAS_EN1 | PM800_GP_BIAS_OUT1_EN,
				 PM800_GPADC_GP_BIAS_EN1 | PM800_GP_BIAS_OUT1_EN);
	if (ret)
		return ret;

	return regmap_write(map, PM800_GPADC_BIAS2, PM800_GPADC1_BIAS_31UA);
}

static const struct pm80x_gpadc_variant pm822_variant = {
	.channels = pm822_gpadc_channels,
	.num_channels = ARRAY_SIZE(pm822_gpadc_channels),
};

static const struct pm80x_gpadc_variant pm800_variant = {
	.channels = pm800_gpadc_channels,
	.num_channels = ARRAY_SIZE(pm800_gpadc_channels),
	.setup = pm800_gpadc_setup,
};

static int pm822_gpadc_probe(struct platform_device *pdev)
{
	struct pm80x_chip *chip = dev_get_drvdata(pdev->dev.parent);
	const struct pm80x_gpadc_variant *variant;
	struct pm822_gpadc *adc;
	struct iio_dev *indio_dev;
	int ret;

	if (!chip || !chip->subchip || !chip->subchip->regmap_gpadc)
		return -ENODEV;

	/* Bound by name (no DT node) only as "88pm822-gpadc" */
	variant = of_device_get_match_data(&pdev->dev);
	if (!variant)
		variant = &pm822_variant;

	if (variant->setup) {
		ret = variant->setup(&pdev->dev, chip->subchip->regmap_gpadc);
		if (ret)
			return ret;
	}

	indio_dev = devm_iio_device_alloc(&pdev->dev, sizeof(*adc));
	if (!indio_dev)
		return -ENOMEM;

	adc = iio_priv(indio_dev);
	adc->map = chip->subchip->regmap_gpadc;

	indio_dev->dev.parent = &pdev->dev;
	indio_dev->dev.of_node = pdev->dev.of_node;
	indio_dev->name = dev_name(&pdev->dev);
	indio_dev->modes = INDIO_DIRECT_MODE;
	indio_dev->info = &pm822_gpadc_info;
	indio_dev->channels = variant->channels;
	indio_dev->num_channels = variant->num_channels;

	return devm_iio_device_register(&pdev->dev, indio_dev);
}

static const struct of_device_id pm822_gpadc_of_match[] = {
	{ .compatible = "marvell,88pm822-gpadc", .data = &pm822_variant },
	{ .compatible = "marvell,88pm800-gpadc", .data = &pm800_variant },
	{ }
};
MODULE_DEVICE_TABLE(of, pm822_gpadc_of_match);

static struct platform_driver pm822_gpadc_driver = {
	.driver = {
		.name = "88pm822-gpadc",
		.of_match_table = pm822_gpadc_of_match,
	},
	.probe = pm822_gpadc_probe,
};
module_platform_driver(pm822_gpadc_driver);

MODULE_DESCRIPTION("Marvell 88PM822/88PM800 GPADC IIO driver");
MODULE_LICENSE("GPL");
