// SPDX-License-Identifier: GPL-2.0-only
/*
 * isl29125.c - Support for Intersil ISL29125 RGB light sensor
 *
 * Copyright (c) 2014 Peter Meerwald <pmeerw@pmeerw.net>
 *
 * RGB light sensor with 16-bit channels for red, green, blue);
 * 7-bit I2C slave address 0x44
 *
 * TODO: interrupt support, IR compensation, thresholds, 12bit
 */

#include <linux/module.h>
#include <linux/i2c.h>
#include <linux/delay.h>
#include <linux/m86-panel-info.h>
#include <linux/math64.h>
#include <linux/mutex.h>
#include <linux/pm.h>
#include <linux/mod_devicetable.h>
#include <linux/regulator/consumer.h>

#include <linux/iio/iio.h>
#include <linux/iio/sysfs.h>
#include <linux/iio/trigger_consumer.h>
#include <linux/iio/buffer.h>
#include <linux/iio/triggered_buffer.h>

#define ISL29125_DRV_NAME "isl29125"

#define ISL29125_DEVICE_ID 0x00
#define ISL29125_CONF1 0x01
#define ISL29125_CONF2 0x02
#define ISL29125_CONF3 0x03
#define ISL29125_STATUS 0x08
#define ISL29125_GREEN_DATA 0x09
#define ISL29125_GREEN_DATA_REG ISL29125_GREEN_DATA
#define ISL29125_RED_DATA 0x0b
#define ISL29125_BLUE_DATA 0x0d

#define ISL29125_ID 0x7d

#define ISL29125_MODE_MASK GENMASK(2, 0)
#define ISL29125_MODE_PD 0x0
#define ISL29125_MODE_G 0x1
#define ISL29125_MODE_R 0x2
#define ISL29125_MODE_B 0x3
#define ISL29125_MODE_RGB 0x5

#define ISL29125_SENSING_RANGE_0 5722   /* 375 lux full range */
#define ISL29125_SENSING_RANGE_1 152590 /* 10k lux full range */

#define ISL29125_MODE_RANGE BIT(3)

/*
 * Auto-range thresholds accounting for the 26.67x (10000 / 375 lux) range ratio:
 * - Low -> High at 0xCCCC (52428 = 80% of 375 lux = 300.0 bare-die lux, 0x07AE in High).
 * - High -> Low at 0x0500 (1280 = 195.3 bare-die lux = 52% of 375 lux), avoiding
 *   ping-pong across the 52%..80% hysteresis band and staying in High across 10k+ lux HBM.
 */
#define ISL29125_AUTORANGE_HIGH_THRESH 0xCCCC
#define ISL29125_AUTORANGE_LOW_THRESH 0x0500
#define ISL29125_AUTORANGE_REREAD_THRESH 64

#define ISL29125_STATUS_CONV BIT(1)

struct isl29125_data {
	struct i2c_client *client;
	struct mutex lock;
	u8 conf1;
	u32 lux_coef;
	u32 white_lux_coef;
	/* Ensure timestamp is naturally aligned */
	struct {
		u16 chans[3];
		s64 timestamp __aligned(8);
	} scan;
};

#define ISL29125_CHANNEL(_color, _si) { \
	.type = IIO_INTENSITY, \
	.modified = 1, \
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW), \
	.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE), \
	.channel2 = IIO_MOD_LIGHT_##_color, \
	.scan_index = _si, \
	.scan_type = { \
		.sign = 'u', \
		.realbits = 16, \
		.storagebits = 16, \
		.endianness = IIO_CPU, \
	}, \
}

static const struct iio_chan_spec isl29125_channels[] = {
	ISL29125_CHANNEL(GREEN, 0),
	ISL29125_CHANNEL(RED, 1),
	ISL29125_CHANNEL(BLUE, 2),
	{
		.type = IIO_LIGHT,
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW) |
				      BIT(IIO_CHAN_INFO_PROCESSED) |
				      BIT(IIO_CHAN_INFO_SCALE),
		.scan_index = -1,
	},
	IIO_CHAN_SOFT_TIMESTAMP(3),
};

static const struct {
	u8 mode, data;
} isl29125_regs[] = {
	{ISL29125_MODE_G, ISL29125_GREEN_DATA},
	{ISL29125_MODE_R, ISL29125_RED_DATA},
	{ISL29125_MODE_B, ISL29125_BLUE_DATA},
};

static int isl29125_read_data(struct isl29125_data *data, int si)
{
	int tries = 5;
	int ret;

	ret = i2c_smbus_write_byte_data(data->client, ISL29125_CONF1,
		data->conf1 | isl29125_regs[si].mode);
	if (ret < 0)
		return ret;

	msleep(101);

	while (tries--) {
		ret = i2c_smbus_read_byte_data(data->client, ISL29125_STATUS);
		if (ret < 0)
			goto fail;
		if (ret & ISL29125_STATUS_CONV)
			break;
		msleep(20);
	}

	if (tries < 0) {
		dev_err(&data->client->dev, "data not ready\n");
		ret = -EIO;
		goto fail;
	}

	ret = i2c_smbus_read_word_data(data->client, isl29125_regs[si].data);

fail:
	i2c_smbus_write_byte_data(data->client, ISL29125_CONF1, data->conf1);
	return ret;
}

static u32 isl29125_effective_lux_coef(const struct isl29125_data *data)
{
	if (data->white_lux_coef && m86_panel_is_white_glass() == 1)
		return data->white_lux_coef;
	return data->lux_coef;
}

static u32 isl29125_lux_coef_for_range(const struct isl29125_data *data,
				       bool high_range)
{
	u32 base_coef = isl29125_effective_lux_coef(data);

	if (high_range)
		return base_coef;
	return div_u64((u64)base_coef * 615, 16399);
}

static int isl29125_read_raw(struct iio_dev *indio_dev,
			   struct iio_chan_spec const *chan,
			   int *val, int *val2, long mask)
{
	struct isl29125_data *data = iio_priv(indio_dev);
	int ret;

	switch (mask) {
	case IIO_CHAN_INFO_RAW:
	case IIO_CHAN_INFO_PROCESSED: {
		bool high_range;
		int si;

		ret = iio_device_claim_direct_mode(indio_dev);
		if (ret)
			return ret;
		mutex_lock(&data->lock);
		si = (chan->type == IIO_LIGHT) ? 0 : chan->scan_index;
		high_range = !!(data->conf1 & ISL29125_MODE_RANGE);
		ret = isl29125_read_data(data, si);
		if (ret >= 0 && chan->type == IIO_LIGHT) {
			if (!high_range && ret > ISL29125_AUTORANGE_HIGH_THRESH) {
				data->conf1 |= ISL29125_MODE_RANGE;
				ret = isl29125_read_data(data, 0);
				if (ret >= 0)
					high_range = true;
			} else if (high_range &&
				   ret < ISL29125_AUTORANGE_LOW_THRESH) {
				data->conf1 &= ~ISL29125_MODE_RANGE;
				if (ret < ISL29125_AUTORANGE_REREAD_THRESH ||
				    mask == IIO_CHAN_INFO_RAW) {
					ret = isl29125_read_data(data, 0);
					if (ret >= 0)
						high_range = false;
				} else {
					i2c_smbus_write_byte_data(data->client,
								  ISL29125_CONF1,
								  data->conf1);
				}
			}
		}
		mutex_unlock(&data->lock);
		iio_device_release_direct_mode(indio_dev);
		if (ret < 0)
			return ret;
		if (mask == IIO_CHAN_INFO_PROCESSED) {
			u32 coef = isl29125_lux_coef_for_range(data, high_range);

			*val = div_u64((u64)ret * coef, 2560);
		} else {
			*val = ret;
		}
		return IIO_VAL_INT;
	}
	case IIO_CHAN_INFO_SCALE: {
		bool high_range;

		mutex_lock(&data->lock);
		high_range = !!(data->conf1 & ISL29125_MODE_RANGE);
		mutex_unlock(&data->lock);

		if (chan->type == IIO_LIGHT) {
			u32 coef = isl29125_lux_coef_for_range(data, high_range);

			*val = coef / 2560;
			*val2 = div_u64((u64)(coef % 2560) * 1000000, 2560);
			return IIO_VAL_INT_PLUS_MICRO;
		}
		*val = 0;
		if (high_range)
			*val2 = ISL29125_SENSING_RANGE_1; /*10k lux full range*/
		else
			*val2 = ISL29125_SENSING_RANGE_0; /*375 lux full range*/
		return IIO_VAL_INT_PLUS_MICRO;
	}
	}
	return -EINVAL;
}

static int isl29125_write_raw(struct iio_dev *indio_dev,
			       struct iio_chan_spec const *chan,
			       int val, int val2, long mask)
{
	struct isl29125_data *data = iio_priv(indio_dev);
	u8 conf1;
	int ret;

	switch (mask) {
	case IIO_CHAN_INFO_SCALE:
		if (val != 0)
			return -EINVAL;
		if (val2 != ISL29125_SENSING_RANGE_1 &&
		    val2 != ISL29125_SENSING_RANGE_0)
			return -EINVAL;
		ret = iio_device_claim_direct_mode(indio_dev);
		if (ret)
			return ret;
		mutex_lock(&data->lock);
		conf1 = data->conf1;
		if (val2 == ISL29125_SENSING_RANGE_1)
			conf1 |= ISL29125_MODE_RANGE;
		else
			conf1 &= ~ISL29125_MODE_RANGE;
		ret = i2c_smbus_write_byte_data(data->client, ISL29125_CONF1,
						conf1);
		if (!ret)
			data->conf1 = conf1;
		mutex_unlock(&data->lock);
		iio_device_release_direct_mode(indio_dev);
		return ret;
	default:
		return -EINVAL;
	}
}

static irqreturn_t isl29125_trigger_handler(int irq, void *p)
{
	struct iio_poll_func *pf = p;
	struct iio_dev *indio_dev = pf->indio_dev;
	struct isl29125_data *data = iio_priv(indio_dev);
	int i, j = 0;

	for_each_set_bit(i, indio_dev->active_scan_mask,
		indio_dev->masklength) {
		int ret = i2c_smbus_read_word_data(data->client,
			isl29125_regs[i].data);
		if (ret < 0)
			goto done;

		data->scan.chans[j++] = ret;
	}

	iio_push_to_buffers_with_timestamp(indio_dev, &data->scan,
		iio_get_time_ns(indio_dev));

done:
	iio_trigger_notify_done(indio_dev->trig);

	return IRQ_HANDLED;
}

static IIO_CONST_ATTR(scale_available, "0.005722 0.152590");

static struct attribute *isl29125_attributes[] = {
	&iio_const_attr_scale_available.dev_attr.attr,
	NULL
};

static const struct attribute_group isl29125_attribute_group = {
	.attrs = isl29125_attributes,
};

static const struct iio_info isl29125_info = {
	.read_raw = isl29125_read_raw,
	.write_raw = isl29125_write_raw,
	.attrs = &isl29125_attribute_group,
};

static int isl29125_buffer_postenable(struct iio_dev *indio_dev)
{
	struct isl29125_data *data = iio_priv(indio_dev);
	u8 conf1;
	int ret;

	mutex_lock(&data->lock);
	conf1 = (data->conf1 & ~ISL29125_MODE_MASK) | ISL29125_MODE_RGB;
	ret = i2c_smbus_write_byte_data(data->client, ISL29125_CONF1, conf1);
	if (!ret)
		data->conf1 = conf1;
	mutex_unlock(&data->lock);
	return ret;
}

static int isl29125_buffer_predisable(struct iio_dev *indio_dev)
{
	struct isl29125_data *data = iio_priv(indio_dev);
	u8 conf1;
	int ret;

	mutex_lock(&data->lock);
	conf1 = (data->conf1 & ~ISL29125_MODE_MASK) | ISL29125_MODE_PD;
	ret = i2c_smbus_write_byte_data(data->client, ISL29125_CONF1, conf1);
	if (!ret)
		data->conf1 = conf1;
	mutex_unlock(&data->lock);
	return ret;
}

static const struct iio_buffer_setup_ops isl29125_buffer_setup_ops = {
	.postenable = isl29125_buffer_postenable,
	.predisable = isl29125_buffer_predisable,
};

static int isl29125_probe(struct i2c_client *client)
{
	struct isl29125_data *data;
	struct iio_dev *indio_dev;
	int ret;

	indio_dev = devm_iio_device_alloc(&client->dev, sizeof(*data));
	if (indio_dev == NULL)
		return -ENOMEM;

	data = iio_priv(indio_dev);
	i2c_set_clientdata(client, indio_dev);
	data->client = client;
	mutex_init(&data->lock);

	indio_dev->info = &isl29125_info;
	indio_dev->name = ISL29125_DRV_NAME;
	indio_dev->channels = isl29125_channels;
	indio_dev->num_channels = ARRAY_SIZE(isl29125_channels);
	indio_dev->modes = INDIO_DIRECT_MODE;

	if (device_property_read_u32(&client->dev, "meizu,lux-coef", &data->lux_coef))
		data->lux_coef = 16399; /* PRO 5 default (BLACK_HIGH_LUX_COEF) */
	device_property_read_u32(&client->dev, "meizu,white-lux-coef",
				 &data->white_lux_coef);

	ret = devm_regulator_get_enable_optional(&client->dev, "vdd");
	if (ret && ret != -ENODEV)
		return ret;

	ret = i2c_smbus_read_byte_data(data->client, ISL29125_DEVICE_ID);
	if (ret < 0)
		return ret;
	if (ret != ISL29125_ID)
		return -ENODEV;

	/* Start in Low Range (375 lux bare-die) for 26.7x finer indoor precision. */
	data->conf1 = ISL29125_MODE_PD;
	ret = i2c_smbus_write_byte_data(data->client, ISL29125_CONF1,
		data->conf1);
	if (ret < 0)
		return ret;

	ret = i2c_smbus_write_byte_data(data->client, ISL29125_STATUS, 0);
	if (ret < 0)
		return ret;

	ret = iio_triggered_buffer_setup(indio_dev, NULL,
		isl29125_trigger_handler, &isl29125_buffer_setup_ops);
	if (ret < 0)
		return ret;

	ret = iio_device_register(indio_dev);
	if (ret < 0)
		goto buffer_cleanup;

	return 0;

buffer_cleanup:
	iio_triggered_buffer_cleanup(indio_dev);
	return ret;
}

static int isl29125_powerdown(struct isl29125_data *data)
{
	return i2c_smbus_write_byte_data(data->client, ISL29125_CONF1,
		(data->conf1 & ~ISL29125_MODE_MASK) | ISL29125_MODE_PD);
}

static void isl29125_remove(struct i2c_client *client)
{
	struct iio_dev *indio_dev = i2c_get_clientdata(client);

	iio_device_unregister(indio_dev);
	iio_triggered_buffer_cleanup(indio_dev);
	isl29125_powerdown(iio_priv(indio_dev));
}

static int isl29125_suspend(struct device *dev)
{
	struct isl29125_data *data = iio_priv(i2c_get_clientdata(
		to_i2c_client(dev)));
	int ret;

	mutex_lock(&data->lock);
	ret = isl29125_powerdown(data);
	mutex_unlock(&data->lock);
	return ret;
}

static int isl29125_resume(struct device *dev)
{
	struct isl29125_data *data = iio_priv(i2c_get_clientdata(
		to_i2c_client(dev)));
	int ret;

	mutex_lock(&data->lock);
	ret = i2c_smbus_write_byte_data(data->client, ISL29125_CONF1,
		data->conf1);
	mutex_unlock(&data->lock);
	return ret;
}

static DEFINE_SIMPLE_DEV_PM_OPS(isl29125_pm_ops, isl29125_suspend,
				isl29125_resume);

static const struct of_device_id isl29125_of_match[] = {
	{ .compatible = "intersil,isl29125" },
	{ }
};
MODULE_DEVICE_TABLE(of, isl29125_of_match);

static const struct i2c_device_id isl29125_id[] = {
	{ "isl29125", 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, isl29125_id);

static struct i2c_driver isl29125_driver = {
	.driver = {
		.name	= ISL29125_DRV_NAME,
		.of_match_table = isl29125_of_match,
		.pm	= pm_sleep_ptr(&isl29125_pm_ops),
	},
	.probe		= isl29125_probe,
	.remove		= isl29125_remove,
	.id_table	= isl29125_id,
};
module_i2c_driver(isl29125_driver);

MODULE_AUTHOR("Peter Meerwald <pmeerw@pmeerw.net>");
MODULE_DESCRIPTION("ISL29125 RGB light sensor driver");
MODULE_LICENSE("GPL");
