// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2015 Intel Corporation
 *
 * Driver for TXC PA12203001 Proximity and Ambient Light Sensor.
 *
 * To do: Interrupt support.
 */

#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/acpi.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/iio/events.h>
#include <linux/iio/iio.h>
#include <linux/iio/sysfs.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/mod_devicetable.h>
#include <linux/mutex.h>
#include <linux/pm.h>
#include <linux/pm_runtime.h>
#include <linux/pm_wakeup.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/time.h>

#define PA12203001_DRIVER_NAME	"pa12203001"

#define PA12203001_REG_CFG0		0x00
#define PA12203001_REG_CFG1		0x01
#define PA12203001_REG_CFG2		0x02
#define PA12203001_REG_CFG3		0x03

#define PA12203001_REG_PTL		0x08
#define PA12203001_REG_PTH		0x0a
#define PA12203001_REG_ADL		0x0b
#define PA12203001_REG_PDH		0x0e

#define PA12203001_REG_POFS		0x10
#define PA12203001_REG_PSET		0x11
#define PA224_REG_CFG4			0x12
#define PA224_REG_CHIP_ID		0x7f
#define PA224_CHIP_ID_VAL		0x11

#define PA12203001_ALS_EN_MASK		BIT(0)
#define PA12203001_PX_EN_MASK		BIT(1)
#define PA12203001_PX_NORMAL_MODE_MASK		GENMASK(7, 6)
#define PA12203001_AFSR_MASK		GENMASK(5, 4)
#define PA12203001_AFSR_SHIFT		4

#define PA224_CFG2_INT_SET_MASK		GENMASK(3, 2)
#define PA224_CFG2_INT_PS		BIT(2)
#define PA224_CFG2_PS_INTF		BIT(1)
#define PA224_CFG2_ALS_INTF		BIT(0)
#define PA224_CFG2_INTF_MASK		(PA224_CFG2_PS_INTF | PA224_CFG2_ALS_INTF)
#define PA224_CFG3_INT_TYPE_MASK	BIT(6)

#define PA224_PX_THRESH_HIGH_DEFAULT	60
#define PA224_PX_THRESH_LOW_DEFAULT	45
#define PA224_WAKE_EVENT_HOLD_MS	500

#define PA12203001_PSCAN			0x03

/* als range 31000, ps, als disabled */
#define PA12203001_REG_CFG0_DEFAULT		0x30

/* led current: 100 mA */
#define PA12203001_REG_CFG1_DEFAULT		0x20

/* ps mode: normal, interrupts not active */
#define PA12203001_REG_CFG2_DEFAULT		0xcc

#define PA12203001_REG_CFG3_DEFAULT		0x00

#define PA12203001_SLEEP_DELAY_MS		3000

#define PA12203001_CHIP_ENABLE		0xff
#define PA12203001_CHIP_DISABLE		0x00

/* available scales: corresponding to [500, 4000, 7000, 31000]  lux */
static const int pa12203001_scales[] = { 7629, 61036, 106813, 473029};

struct pa12203001_data {
	struct i2c_client *client;

	/* protect device states */
	struct mutex lock;
	/* serialize proximity IRQ event enable/disable */
	struct mutex event_lock;

	bool als_enabled;
	bool px_enabled;
	bool als_needs_enable;
	bool px_needs_enable;
	bool vdd_led_enabled;

	bool px_event_enabled;
	bool px_near;
	bool irq_wake_enabled;
	u8 px_thresh_high;
	u8 px_thresh_low;

	struct regulator *vdd_led;
	struct regmap *map;
};

static const struct {
	u8 reg;
	u8 val;
} regvals[] = {
	{PA12203001_REG_CFG0, PA12203001_REG_CFG0_DEFAULT},
	{PA12203001_REG_CFG1, PA12203001_REG_CFG1_DEFAULT},
	{PA12203001_REG_CFG2, PA12203001_REG_CFG2_DEFAULT},
	{PA12203001_REG_CFG3, PA12203001_REG_CFG3_DEFAULT},
	{PA12203001_REG_PSET, PA12203001_PSCAN},
};

static const struct {
	u8 reg;
	u8 val;
} pa224_regvals[] = {
	{PA12203001_REG_CFG1, 0x6c},
	{PA12203001_REG_CFG2, 0x04},
	{PA12203001_REG_CFG3, 0x08},
	{PA12203001_REG_POFS, 0x00},
	{PA12203001_REG_PSET, 0x82},
	{PA224_REG_CFG4,      0x0c},
	{PA12203001_REG_CFG0, 0x02},
};

static IIO_CONST_ATTR(in_illuminance_scale_available,
		      "0.007629 0.061036 0.106813 0.473029");

static struct attribute *pa12203001_attrs[] = {
	&iio_const_attr_in_illuminance_scale_available.dev_attr.attr,
	NULL
};

static const struct attribute_group pa12203001_attr_group = {
	.attrs = pa12203001_attrs,
};

static const struct iio_event_spec pa12203001_px_events[] = {
	{
		.type = IIO_EV_TYPE_THRESH,
		.dir = IIO_EV_DIR_RISING,
		.mask_separate = BIT(IIO_EV_INFO_VALUE),
	},
	{
		.type = IIO_EV_TYPE_THRESH,
		.dir = IIO_EV_DIR_FALLING,
		.mask_separate = BIT(IIO_EV_INFO_VALUE),
	},
	{
		.type = IIO_EV_TYPE_THRESH,
		.dir = IIO_EV_DIR_EITHER,
		.mask_separate = BIT(IIO_EV_INFO_ENABLE),
	},
};

static const struct iio_chan_spec pa12203001_channels[] = {
	{
		.type = IIO_LIGHT,
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW) |
				      BIT(IIO_CHAN_INFO_SCALE),
	},
	{
		.type = IIO_PROXIMITY,
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),
		.event_spec = pa12203001_px_events,
		.num_event_specs = ARRAY_SIZE(pa12203001_px_events),
	}
};

static const struct iio_chan_spec pa224_channels[] = {
	{
		.type = IIO_PROXIMITY,
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),
		.event_spec = pa12203001_px_events,
		.num_event_specs = ARRAY_SIZE(pa12203001_px_events),
	}
};

static const struct regmap_range pa12203001_volatile_regs_ranges[] = {
	regmap_reg_range(PA12203001_REG_CFG2, PA12203001_REG_CFG2),
	regmap_reg_range(PA12203001_REG_ADL, PA12203001_REG_ADL + 1),
	regmap_reg_range(PA12203001_REG_PDH, PA12203001_REG_PDH),
	regmap_reg_range(PA224_REG_CHIP_ID, PA224_REG_CHIP_ID),
};

static const struct regmap_access_table pa12203001_volatile_regs = {
	.yes_ranges = pa12203001_volatile_regs_ranges,
	.n_yes_ranges = ARRAY_SIZE(pa12203001_volatile_regs_ranges),
};

static const struct regmap_config pa12203001_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = PA224_REG_CHIP_ID,
	.cache_type = REGCACHE_RBTREE,
	.volatile_table = &pa12203001_volatile_regs,
};

static inline int pa12203001_als_enable(struct pa12203001_data *data, u8 enable)
{
	int ret;

	ret = regmap_update_bits(data->map, PA12203001_REG_CFG0,
				 PA12203001_ALS_EN_MASK, enable);
	if (ret < 0)
		return ret;

	data->als_enabled = !!enable;

	return 0;
}

static int pa12203001_set_vdd_led(struct pa12203001_data *data, bool enable)
{
	int ret;

	if (!data->vdd_led || data->vdd_led_enabled == enable)
		return 0;

	if (enable) {
		ret = regulator_enable(data->vdd_led);
		if (ret)
			return ret;
		usleep_range(1000, 2000);
		data->vdd_led_enabled = true;
	} else {
		ret = regulator_disable(data->vdd_led);
		if (ret)
			return ret;
		data->vdd_led_enabled = false;
	}

	return 0;
}

static inline int pa12203001_px_enable(struct pa12203001_data *data, u8 enable)
{
	bool was_enabled = data->px_enabled;
	int ret;

	if (enable) {
		ret = pa12203001_set_vdd_led(data, true);
		if (ret < 0)
			return ret;
	}

	ret = regmap_update_bits(data->map, PA12203001_REG_CFG0,
				 PA12203001_PX_EN_MASK, enable);
	if (ret < 0) {
		if (enable && !was_enabled)
			pa12203001_set_vdd_led(data, false);
		return ret;
	}

	data->px_enabled = !!enable;
	if (!enable)
		return pa12203001_set_vdd_led(data, false);

	if (!was_enabled && data->px_enabled &&
	    device_is_compatible(&data->client->dev, "txc,pa224"))
		msleep(50);

	return 0;
}

static int pa12203001_set_power_state(struct pa12203001_data *data, bool on,
				      u8 mask)
{
#ifdef CONFIG_PM
	int ret;

	if (on && (mask & PA12203001_ALS_EN_MASK)) {
		mutex_lock(&data->lock);
		if (!data->als_enabled) {
			if (data->px_enabled) {
				ret = pa12203001_als_enable(data,
							    PA12203001_ALS_EN_MASK);
				if (ret < 0)
					goto err;
			} else {
				data->als_needs_enable = true;
			}
		}
		mutex_unlock(&data->lock);
	}

	if (on && (mask & PA12203001_PX_EN_MASK)) {
		mutex_lock(&data->lock);
		if (!data->px_enabled) {
			if (data->als_enabled) {
				ret = pa12203001_px_enable(data,
							   PA12203001_PX_EN_MASK);
				if (ret < 0)
					goto err;
			} else {
				data->px_needs_enable = true;
			}
		}
		mutex_unlock(&data->lock);
	}

	if (on) {
		ret = pm_runtime_resume_and_get(&data->client->dev);

	} else {
		pm_runtime_mark_last_busy(&data->client->dev);
		ret = pm_runtime_put_autosuspend(&data->client->dev);
	}

	return ret;

err:
	mutex_unlock(&data->lock);
	return ret;

#endif
	return 0;
}

static int pa12203001_read_raw(struct iio_dev *indio_dev,
			       struct iio_chan_spec const *chan, int *val,
			       int *val2, long mask)
{
	struct pa12203001_data *data = iio_priv(indio_dev);
	int ret;
	u8 dev_mask;
	unsigned int reg_byte;
	__le16 reg_word;

	switch (mask) {
	case IIO_CHAN_INFO_RAW:
		switch (chan->type) {
		case IIO_LIGHT:
			dev_mask = PA12203001_ALS_EN_MASK;
			ret = pa12203001_set_power_state(data, true, dev_mask);
			if (ret < 0)
				return ret;
			/*
			 * ALS ADC value is stored in registers
			 * PA12203001_REG_ADL and in PA12203001_REG_ADL + 1.
			 */
			ret = regmap_bulk_read(data->map, PA12203001_REG_ADL,
					       &reg_word, 2);
			if (ret < 0)
				goto reg_err;

			*val = le16_to_cpu(reg_word);
			ret = pa12203001_set_power_state(data, false, dev_mask);
			if (ret < 0)
				return ret;
			break;
		case IIO_PROXIMITY:
			dev_mask = PA12203001_PX_EN_MASK;
			ret = pa12203001_set_power_state(data, true, dev_mask);
			if (ret < 0)
				return ret;
			ret = regmap_read(data->map, PA12203001_REG_PDH,
					  &reg_byte);
			if (ret < 0)
				goto reg_err;

			*val = reg_byte;
			ret = pa12203001_set_power_state(data, false, dev_mask);
			if (ret < 0)
				return ret;
			break;
		default:
			return -EINVAL;
		}
		return IIO_VAL_INT;
	case IIO_CHAN_INFO_SCALE:
		ret = regmap_read(data->map, PA12203001_REG_CFG0, &reg_byte);
		if (ret < 0)
			return ret;
		*val = 0;
		reg_byte = (reg_byte & PA12203001_AFSR_MASK);
		*val2 = pa12203001_scales[reg_byte >> 4];
		return IIO_VAL_INT_PLUS_MICRO;
	default:
		return -EINVAL;
	}

reg_err:
	pa12203001_set_power_state(data, false, dev_mask);
	return ret;
}

static int pa12203001_write_raw(struct iio_dev *indio_dev,
				struct iio_chan_spec const *chan, int val,
				int val2, long mask)
{
	struct pa12203001_data *data = iio_priv(indio_dev);
	int i, ret, new_val;
	unsigned int reg_byte;

	switch (mask) {
	case IIO_CHAN_INFO_SCALE:
		ret = regmap_read(data->map, PA12203001_REG_CFG0, &reg_byte);
		if (val != 0 || ret < 0)
			return -EINVAL;
		for (i = 0; i < ARRAY_SIZE(pa12203001_scales); i++) {
			if (val2 == pa12203001_scales[i]) {
				new_val = i << PA12203001_AFSR_SHIFT;
				return regmap_update_bits(data->map,
							  PA12203001_REG_CFG0,
							  PA12203001_AFSR_MASK,
							  new_val);
			}
		}
		break;
	default:
		break;
	}

	return -EINVAL;
}

static int pa12203001_px_clear_int_locked(struct pa12203001_data *data)
{
	return regmap_update_bits(data->map, PA12203001_REG_CFG2,
				  PA224_CFG2_INTF_MASK, 0);
}

/*
 * Program the PA224/PA12203001 window-mode thresholds so INT asserts on the
 * opposite state transition only:
 *   - When currently FAR:  [PTL=0x00, PTH=thresh_high] -> fires on PDH > high
 *   - When currently NEAR: [PTL=thresh_low, PTH=0xff]  -> fires on PDH < low
 */
static int pa12203001_px_update_thresholds_locked(struct pa12203001_data *data)
{
	u8 pth = data->px_near ? 0xff : data->px_thresh_high;
	u8 ptl = data->px_near ? data->px_thresh_low : 0x00;
	int ret;

	ret = regmap_write(data->map, PA12203001_REG_PTH, pth);
	if (ret < 0)
		return ret;

	return regmap_write(data->map, PA12203001_REG_PTL, ptl);
}

static irqreturn_t pa12203001_irq_thread(int irq, void *dev_id)
{
	struct iio_dev *indio_dev = dev_id;
	struct pa12203001_data *data = iio_priv(indio_dev);
	enum iio_event_direction dir = IIO_EV_DIR_NONE;
	unsigned int pdh = 0;
	bool changed = false;
	bool wake_hold = false;
	s64 ts = iio_get_time_ns(indio_dev);
	int ret;

	mutex_lock(&data->lock);
	if (!data->px_event_enabled) {
		if (data->px_enabled)
			pa12203001_px_clear_int_locked(data);
		mutex_unlock(&data->lock);
		return IRQ_HANDLED;
	}

	ret = regmap_read(data->map, PA12203001_REG_PDH, &pdh);
	if (ret == 0) {
		if (!data->px_near && pdh >= data->px_thresh_high) {
			data->px_near = true;
			dir = IIO_EV_DIR_RISING;
			changed = true;
		} else if (data->px_near && pdh <= data->px_thresh_low) {
			data->px_near = false;
			dir = IIO_EV_DIR_FALLING;
			changed = true;
		}
		pa12203001_px_update_thresholds_locked(data);
	}
	pa12203001_px_clear_int_locked(data);
	wake_hold = data->irq_wake_enabled;
	mutex_unlock(&data->lock);

	if (changed) {
		iio_push_event(indio_dev,
			       IIO_UNMOD_EVENT_CODE(IIO_PROXIMITY, 0,
						    IIO_EV_TYPE_THRESH, dir),
			       ts);
		if (wake_hold)
			pm_wakeup_event(&data->client->dev,
					PA224_WAKE_EVENT_HOLD_MS);
	}

	return IRQ_HANDLED;
}

static int pa12203001_set_px_event(struct pa12203001_data *data, bool enable)
{
	unsigned int pdh = 0;
	int ret;

	mutex_lock(&data->event_lock);

	if (enable) {
		if (data->client->irq <= 0) {
			ret = -ENODEV;
			goto out_unlock;
		}
		if (data->px_event_enabled) {
			ret = 0;
			goto out_unlock;
		}

		ret = pa12203001_set_power_state(data, true,
						 PA12203001_PX_EN_MASK);
		if (ret < 0)
			goto out_unlock;

		mutex_lock(&data->lock);
		ret = regmap_update_bits(data->map, PA12203001_REG_CFG3,
					 PA224_CFG3_INT_TYPE_MASK, 0);
		if (!ret)
			ret = regmap_update_bits(data->map, PA12203001_REG_CFG2,
						 PA224_CFG2_INT_SET_MASK |
						 PA224_CFG2_INTF_MASK,
						 PA224_CFG2_INT_PS);
		if (!ret)
			ret = regmap_read(data->map, PA12203001_REG_PDH, &pdh);
		if (!ret) {
			data->px_near = (pdh >= data->px_thresh_high);
			ret = pa12203001_px_update_thresholds_locked(data);
		}
		if (!ret)
			ret = pa12203001_px_clear_int_locked(data);
		if (!ret) {
			data->px_event_enabled = true;
			if (device_may_wakeup(&data->client->dev) &&
			    !enable_irq_wake(data->client->irq))
				data->irq_wake_enabled = true;
		}
		mutex_unlock(&data->lock);

		if (ret < 0) {
			pa12203001_set_power_state(data, false,
						   PA12203001_PX_EN_MASK);
			goto out_unlock;
		}

		enable_irq(data->client->irq);
		ret = 0;
	} else {
		mutex_lock(&data->lock);
		if (!data->px_event_enabled) {
			mutex_unlock(&data->lock);
			ret = 0;
			goto out_unlock;
		}
		data->px_event_enabled = false;
		if (data->irq_wake_enabled) {
			disable_irq_wake(data->client->irq);
			data->irq_wake_enabled = false;
		}
		mutex_unlock(&data->lock);

		disable_irq(data->client->irq);

		mutex_lock(&data->lock);
		regmap_write(data->map, PA12203001_REG_PTH, 0xff);
		regmap_write(data->map, PA12203001_REG_PTL, 0x00);
		pa12203001_px_clear_int_locked(data);
		mutex_unlock(&data->lock);

		ret = pa12203001_set_power_state(data, false,
						 PA12203001_PX_EN_MASK);
	}

out_unlock:
	mutex_unlock(&data->event_lock);
	return ret;
}

static int pa12203001_read_event_config(struct iio_dev *indio_dev,
					const struct iio_chan_spec *chan,
					enum iio_event_type type,
					enum iio_event_direction dir)
{
	struct pa12203001_data *data = iio_priv(indio_dev);
	int enabled;

	if (chan->type != IIO_PROXIMITY || type != IIO_EV_TYPE_THRESH)
		return -EINVAL;

	mutex_lock(&data->lock);
	enabled = data->px_event_enabled ? 1 : 0;
	mutex_unlock(&data->lock);

	return enabled;
}

static int pa12203001_write_event_config(struct iio_dev *indio_dev,
					 const struct iio_chan_spec *chan,
					 enum iio_event_type type,
					 enum iio_event_direction dir,
					 int state)
{
	struct pa12203001_data *data = iio_priv(indio_dev);

	if (chan->type != IIO_PROXIMITY || type != IIO_EV_TYPE_THRESH)
		return -EINVAL;

	return pa12203001_set_px_event(data, !!state);
}

static int pa12203001_read_event_value(struct iio_dev *indio_dev,
				       const struct iio_chan_spec *chan,
				       enum iio_event_type type,
				       enum iio_event_direction dir,
				       enum iio_event_info info,
				       int *val, int *val2)
{
	struct pa12203001_data *data = iio_priv(indio_dev);

	if (chan->type != IIO_PROXIMITY || type != IIO_EV_TYPE_THRESH ||
	    info != IIO_EV_INFO_VALUE)
		return -EINVAL;

	mutex_lock(&data->lock);
	switch (dir) {
	case IIO_EV_DIR_RISING:
		*val = data->px_thresh_high;
		break;
	case IIO_EV_DIR_FALLING:
		*val = data->px_thresh_low;
		break;
	default:
		mutex_unlock(&data->lock);
		return -EINVAL;
	}
	mutex_unlock(&data->lock);

	return IIO_VAL_INT;
}

static int pa12203001_write_event_value(struct iio_dev *indio_dev,
					const struct iio_chan_spec *chan,
					enum iio_event_type type,
					enum iio_event_direction dir,
					enum iio_event_info info,
					int val, int val2)
{
	struct pa12203001_data *data = iio_priv(indio_dev);
	int ret = 0;

	if (chan->type != IIO_PROXIMITY || type != IIO_EV_TYPE_THRESH ||
	    info != IIO_EV_INFO_VALUE || val < 0 || val > 255 || val2 != 0)
		return -EINVAL;

	mutex_lock(&data->lock);
	switch (dir) {
	case IIO_EV_DIR_RISING:
		data->px_thresh_high = val;
		break;
	case IIO_EV_DIR_FALLING:
		data->px_thresh_low = val;
		break;
	default:
		mutex_unlock(&data->lock);
		return -EINVAL;
	}
	if (data->px_event_enabled)
		ret = pa12203001_px_update_thresholds_locked(data);
	mutex_unlock(&data->lock);

	return ret;
}

static const struct iio_info pa12203001_info = {
	.read_raw = pa12203001_read_raw,
	.write_raw = pa12203001_write_raw,
	.read_event_config = pa12203001_read_event_config,
	.write_event_config = pa12203001_write_event_config,
	.read_event_value = pa12203001_read_event_value,
	.write_event_value = pa12203001_write_event_value,
	.attrs = &pa12203001_attr_group,
};

static const struct iio_info pa224_info = {
	.read_raw = pa12203001_read_raw,
	.write_raw = pa12203001_write_raw,
	.read_event_config = pa12203001_read_event_config,
	.write_event_config = pa12203001_write_event_config,
	.read_event_value = pa12203001_read_event_value,
	.write_event_value = pa12203001_write_event_value,
};

static int pa12203001_init(struct iio_dev *indio_dev)
{
	struct pa12203001_data *data = iio_priv(indio_dev);
	struct i2c_client *client = data->client;
	int i, ret;

	if (device_is_compatible(&client->dev, "txc,pa224")) {
		unsigned int chip_id = 0;

		ret = regmap_read(data->map, PA224_REG_CHIP_ID, &chip_id);
		if (ret < 0) {
			dev_err(&client->dev, "failed to read chip ID: %d\n", ret);
			return ret;
		}
		dev_info(&client->dev, "TXC PA224 chip ID: 0x%02x\n", chip_id);

		ret = pa12203001_set_vdd_led(data, true);
		if (ret < 0)
			return ret;

		for (i = 0; i < ARRAY_SIZE(pa224_regvals); i++) {
			ret = regmap_write(data->map, pa224_regvals[i].reg,
					   pa224_regvals[i].val);
			if (ret < 0) {
				pa12203001_set_vdd_led(data, false);
				return ret;
			}
		}
		msleep(50);
		{
			unsigned int xtalk = 0, pofs = 0x06;

			if (regmap_read(data->map, PA12203001_REG_PDH, &xtalk) == 0 &&
			    xtalk > 30)
				pofs = min_t(unsigned int, xtalk - 30, 0xf0);
			regmap_write(data->map, PA12203001_REG_POFS, pofs);
		}
		regmap_write(data->map, PA12203001_REG_PTH, 0xff);
		regmap_write(data->map, PA12203001_REG_PTL, 0x00);
		pa12203001_px_clear_int_locked(data);
		/* Turn off proximity sensor after crosstalk calibration */
		ret = regmap_write(data->map, PA12203001_REG_CFG0, 0x00);
		pa12203001_set_vdd_led(data, false);
		if (ret < 0)
			return ret;
		data->px_enabled = false;
		return 0;
	}

	for (i = 0; i < ARRAY_SIZE(regvals); i++) {
		ret = regmap_write(data->map, regvals[i].reg, regvals[i].val);
		if (ret < 0)
			return ret;
	}

	return 0;
}

static int pa12203001_power_chip(struct iio_dev *indio_dev, u8 state)
{
	struct pa12203001_data *data = iio_priv(indio_dev);
	int ret;

	mutex_lock(&data->lock);
	if (!device_is_compatible(&data->client->dev, "txc,pa224")) {
		ret = pa12203001_als_enable(data, state);
		if (ret < 0)
			goto out;
	}

	ret = pa12203001_px_enable(data, state & PA12203001_PX_EN_MASK);

out:
	mutex_unlock(&data->lock);
	return ret;
}

static int pa12203001_probe(struct i2c_client *client)
{
	struct pa12203001_data *data;
	struct iio_dev *indio_dev;
	int ret;

	indio_dev = devm_iio_device_alloc(&client->dev,
					  sizeof(struct pa12203001_data));
	if (!indio_dev)
		return -ENOMEM;

	data = iio_priv(indio_dev);
	i2c_set_clientdata(client, indio_dev);
	data->client = client;

	data->map = devm_regmap_init_i2c(client, &pa12203001_regmap_config);
	if (IS_ERR(data->map))
		return PTR_ERR(data->map);

	ret = devm_regulator_get_enable_optional(&client->dev, "vdd");
	if (ret && ret != -ENODEV)
		return ret;

	data->vdd_led = devm_regulator_get_optional(&client->dev, "vdd-led");
	if (IS_ERR(data->vdd_led)) {
		ret = PTR_ERR(data->vdd_led);
		if (ret != -ENODEV)
			return ret;
		data->vdd_led = NULL;
	}

	mutex_init(&data->lock);
	mutex_init(&data->event_lock);
	data->px_thresh_high = PA224_PX_THRESH_HIGH_DEFAULT;
	data->px_thresh_low = PA224_PX_THRESH_LOW_DEFAULT;

	if (device_is_compatible(&client->dev, "txc,pa224")) {
		indio_dev->info = &pa224_info;
		indio_dev->channels = pa224_channels;
		indio_dev->num_channels = ARRAY_SIZE(pa224_channels);
	} else {
		indio_dev->info = &pa12203001_info;
		indio_dev->channels = pa12203001_channels;
		indio_dev->num_channels = ARRAY_SIZE(pa12203001_channels);
	}
	indio_dev->name = PA12203001_DRIVER_NAME;
	indio_dev->modes = INDIO_DIRECT_MODE;

	ret = pa12203001_init(indio_dev);
	if (ret < 0)
		return ret;

	if (!device_is_compatible(&client->dev, "txc,pa224")) {
		ret = pa12203001_power_chip(indio_dev, PA12203001_CHIP_ENABLE);
		if (ret < 0)
			return ret;

		ret = pm_runtime_set_active(&client->dev);
		if (ret < 0)
			goto out_err;
	} else {
		pm_runtime_set_suspended(&client->dev);
	}

	pm_runtime_enable(&client->dev);
	pm_runtime_set_autosuspend_delay(&client->dev,
					 PA12203001_SLEEP_DELAY_MS);
	pm_runtime_use_autosuspend(&client->dev);

	ret = iio_device_set_clock(indio_dev, CLOCK_BOOTTIME);
	if (ret)
		dev_warn(&client->dev, "failed to set BOOTTIME clock: %d\n", ret);

	if (client->irq > 0) {
		unsigned long irqflags = irq_get_trigger_type(client->irq);

		if (!irqflags)
			irqflags = IRQF_TRIGGER_FALLING;
		ret = devm_request_threaded_irq(&client->dev, client->irq,
						NULL, pa12203001_irq_thread,
						irqflags | IRQF_ONESHOT |
						IRQF_NO_AUTOEN,
						PA12203001_DRIVER_NAME,
						indio_dev);
		if (ret < 0)
			goto out_err;
		device_init_wakeup(&client->dev, true);
	}

	ret = iio_device_register(indio_dev);
	if (ret < 0)
		goto out_err;

	return 0;

out_err:
	device_init_wakeup(&client->dev, false);
	pa12203001_power_chip(indio_dev, PA12203001_CHIP_DISABLE);
	return ret;
}

static void pa12203001_remove(struct i2c_client *client)
{
	struct iio_dev *indio_dev = i2c_get_clientdata(client);
	struct pa12203001_data *data = iio_priv(indio_dev);
	int ret;

	iio_device_unregister(indio_dev);

	pa12203001_set_px_event(data, false);
	device_init_wakeup(&client->dev, false);

	pm_runtime_disable(&client->dev);
	pm_runtime_set_suspended(&client->dev);

	ret = pa12203001_power_chip(indio_dev, PA12203001_CHIP_DISABLE);
	if (ret)
		dev_warn(&client->dev, "Failed to power down (%pe)\n",
			 ERR_PTR(ret));
}

#ifdef CONFIG_PM_SLEEP
static int pa12203001_suspend(struct device *dev)
{
	struct iio_dev *indio_dev = i2c_get_clientdata(to_i2c_client(dev));
	struct pa12203001_data *data = iio_priv(indio_dev);

	if (data->px_event_enabled)
		return 0;

	return pa12203001_power_chip(indio_dev, PA12203001_CHIP_DISABLE);
}

static int pa12203001_resume(struct device *dev)
{
	struct iio_dev *indio_dev = i2c_get_clientdata(to_i2c_client(dev));
	struct pa12203001_data *data = iio_priv(indio_dev);

	if (data->px_event_enabled || pm_runtime_status_suspended(dev))
		return 0;

	return pa12203001_power_chip(indio_dev, PA12203001_CHIP_ENABLE);
}
#endif

#ifdef CONFIG_PM
static int pa12203001_runtime_suspend(struct device *dev)
{
	struct iio_dev *indio_dev = i2c_get_clientdata(to_i2c_client(dev));

	return pa12203001_power_chip(indio_dev, PA12203001_CHIP_DISABLE);
}

static int pa12203001_runtime_resume(struct device *dev)
{
	struct pa12203001_data *data;
	int ret = 0;

	data = iio_priv(i2c_get_clientdata(to_i2c_client(dev)));

	mutex_lock(&data->lock);
	if (data->als_needs_enable) {
		ret = pa12203001_als_enable(data, PA12203001_ALS_EN_MASK);
		if (ret < 0)
			goto out;
		data->als_needs_enable = false;
	}
	if (data->px_needs_enable) {
		ret = pa12203001_px_enable(data, PA12203001_PX_EN_MASK);
		if (ret < 0)
			goto out;
		data->px_needs_enable = false;
	}
out:
	mutex_unlock(&data->lock);

	return ret;
}
#endif

static const struct dev_pm_ops pa12203001_pm_ops = {
	SET_SYSTEM_SLEEP_PM_OPS(pa12203001_suspend, pa12203001_resume)
	SET_RUNTIME_PM_OPS(pa12203001_runtime_suspend,
			   pa12203001_runtime_resume, NULL)
};

static const struct of_device_id pa12203001_of_match[] = {
	{ .compatible = "txc,pa12203001" },
	{ .compatible = "txc,pa224" },
	{ }
};
MODULE_DEVICE_TABLE(of, pa12203001_of_match);

static const struct acpi_device_id pa12203001_acpi_match[] = {
	{ "TXCPA122", 0 },
	{}
};

MODULE_DEVICE_TABLE(acpi, pa12203001_acpi_match);

static const struct i2c_device_id pa12203001_id[] = {
	{ "txcpa122", 0 },
	{ "pa224", 0 },
	{ }
};

MODULE_DEVICE_TABLE(i2c, pa12203001_id);

static struct i2c_driver pa12203001_driver = {
	.driver = {
		.name = PA12203001_DRIVER_NAME,
		.pm = &pa12203001_pm_ops,
		.of_match_table = pa12203001_of_match,
		.acpi_match_table = ACPI_PTR(pa12203001_acpi_match),
	},
	.probe = pa12203001_probe,
	.remove = pa12203001_remove,
	.id_table = pa12203001_id,
};
module_i2c_driver(pa12203001_driver);

MODULE_AUTHOR("Adriana Reus <adriana.reus@intel.com>");
MODULE_DESCRIPTION("Driver for TXC PA12203001 Proximity and Light Sensor");
MODULE_LICENSE("GPL v2");
