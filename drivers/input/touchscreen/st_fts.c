// SPDX-License-Identifier: GPL-2.0-only
/* Meizu PRO 5 ST FTS 0x3980 protocol, from pinned m576 vendor evidence.
 * Keep existing firmware and bootloader supply state; no firmware writes.
 */
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/input/mt.h>
#include <linux/input/touchscreen.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pm.h>
#include <linux/pm_wakeup.h>
#include <linux/regulator/consumer.h>
#include <linux/sysfs.h>
#include <drm/drm_panel.h>

#define FTS_FINGERS 10
#define FTS_EVENT_SIZE 8
#define FTS_FIFO_SIZE 32
#define FTS_WAKE_HOLD_MS 500

enum m86_fts_power_state {
	FTS_POWER_ACTIVE = 0,
	FTS_POWER_GESTURE,
	FTS_POWER_SLEEP,
};

struct m86_fts {
	struct i2c_client *client;
	struct input_dev *input;
	struct touchscreen_properties prop;
	struct mutex lock;
	struct drm_panel_follower panel_follower;
	enum m86_fts_power_state power_state;
	bool dpms_blanked;
	bool pm_suspended;
	bool dt2w_enable;
	bool in_gesture;
	bool irq_wake_enabled;
};

static int m86_fts_read(struct m86_fts *fts, const u8 *cmd, unsigned int ncmd,
			u8 *data, unsigned int size)
{
	struct i2c_msg messages[] = {
		{ .addr = fts->client->addr, .len = ncmd, .buf = (u8 *)cmd },
		{ .addr = fts->client->addr, .flags = I2C_M_RD,
		  .len = size, .buf = data },
	};
	int ret = i2c_transfer(fts->client->adapter, messages, 2);

	return ret < 0 ? ret : ret == 2 ? 0 : -EIO;
}

static int m86_fts_write(struct m86_fts *fts, const u8 *cmd, unsigned int size)
{
	int ret = i2c_master_send(fts->client, cmd, size);

	return ret < 0 ? ret : ret == size ? 0 : -EIO;
}

static int m86_fts_command(struct m86_fts *fts, u8 cmd)
{
	return m86_fts_write(fts, &cmd, 1);
}

static int m86_fts_wait_ready(struct m86_fts *fts, u8 expected)
{
	const u8 cmd = 0x85;
	u8 event[FTS_EVENT_SIZE];
	int ret, attempt;

	for (attempt = 0; attempt < 100; attempt++) {
		ret = m86_fts_read(fts, &cmd, 1, event, sizeof(event));
		if (ret)
			return ret;
		if (event[0] == expected)
			return 0;
		if (event[0] == 0x0f)
			return -EIO;
		usleep_range(10000, 11000);
	}
	return -ETIMEDOUT;
}

static void m86_fts_release_all(struct m86_fts *fts)
{
	int slot;

	for (slot = 0; slot < FTS_FINGERS; slot++) {
		input_mt_slot(fts->input, slot);
		input_mt_report_slot_state(fts->input, MT_TOOL_FINGER, false);
	}
}

static void m86_fts_event(struct m86_fts *fts, const u8 *event)
{
	unsigned int slot = event[1] & 0x0f;
	unsigned int x, y, pressure;

	switch (event[0]) {
	case 0x03:
	case 0x05:
		if (slot >= FTS_FINGERS)
			return;
		x = (event[2] << 4) | (event[4] >> 4);
		y = (event[3] << 4) | (event[4] & 0x0f);
		if (x > 1080 || y > 1920)
			return;
		/* Vendor treats the inclusive panel endpoint as its last pixel. */
		x = min(x, 1079U);
		y = min(y, 1919U);
		pressure = event[5] & 0x3f;
		input_mt_slot(fts->input, slot);
		input_mt_report_slot_state(fts->input, MT_TOOL_FINGER, true);
		touchscreen_report_pos(fts->input, &fts->prop, x, y, true);
		input_report_abs(fts->input, ABS_MT_TOUCH_MAJOR, pressure);
		input_report_abs(fts->input, ABS_MT_TOUCH_MINOR, pressure);
		break;
	case 0x04:
		if (slot >= FTS_FINGERS)
			return;
		input_mt_slot(fts->input, slot);
		input_mt_report_slot_state(fts->input, MT_TOOL_FINGER, false);
		break;
	case 0x20:
		/* Stock 3.10 stm/fts.c EVENTID_GESTURE (0x20), event[1]=0x01: DOUBLE_TAP */
		if (READ_ONCE(fts->in_gesture) && event[1] == 0x01) {
			input_report_key(fts->input, KEY_WAKEUP, 1);
			input_sync(fts->input);
			input_report_key(fts->input, KEY_WAKEUP, 0);
			input_sync(fts->input);
			pm_wakeup_event(&fts->client->dev, FTS_WAKE_HOLD_MS);
			dev_info(&fts->client->dev, "DT2W wakeup gesture detected\n");
		}
		break;
	case 0x10:
	case 0x0f:
		m86_fts_release_all(fts);
		dev_warn_ratelimited(&fts->client->dev,
			"controller event %#x; touch state released\n", event[0]);
		break;
	}
}

static irqreturn_t m86_fts_irq(int irq, void *data)
{
	struct m86_fts *fts = data;
	u8 events[FTS_EVENT_SIZE * FTS_FIFO_SIZE];
	u8 cmd = 0x85;
	unsigned int count, index;
	int ret;

	ret = m86_fts_read(fts, &cmd, 1, events, FTS_EVENT_SIZE);
	if (ret)
		goto error;
	count = events[7] & 0x1f;
	if (count) {
		cmd = 0x86;
		ret = m86_fts_read(fts, &cmd, 1, events + FTS_EVENT_SIZE,
				   count * FTS_EVENT_SIZE);
		if (ret)
			goto error;
	}
	for (index = 0; index <= count; index++)
		m86_fts_event(fts, events + index * FTS_EVENT_SIZE);
	input_mt_sync_frame(fts->input);
	input_sync(fts->input);
	return IRQ_HANDLED;
error:
	m86_fts_release_all(fts);
	input_mt_sync_frame(fts->input);
	input_sync(fts->input);
	dev_err_ratelimited(&fts->client->dev, "event FIFO read failed: %d\n", ret);
	return IRQ_HANDLED;
}

static void m86_fts_enter_gesture_hw(struct m86_fts *fts)
{
	/* Stock 3.10 stm/fts.c fts_set_gesture_reg(): clear all, enable DOUBLE_TAP (bit 1) */
	const u8 clr_gesture[] = { 0xc2, 0x06, 0xff, 0xff, 0xff, 0xff };
	const u8 set_dt2w[] = { 0xc1, 0x06, 0x02, 0x00, 0x00, 0x00 };

	m86_fts_command(fts, 0xa1);
	m86_fts_write(fts, clr_gesture, sizeof(clr_gesture));
	usleep_range(5000, 6000);
	m86_fts_write(fts, set_dt2w, sizeof(set_dt2w));
	usleep_range(5000, 6000);
	/* ENTER_GESTURE_MODE (0xAD) */
	m86_fts_command(fts, 0xad);
}

static void m86_fts_update_power_locked(struct m86_fts *fts)
{
	const u8 disable[] = { 0xb6, 0x00, 0x1c, 0x00 };
	const u8 enable[] = { 0xb6, 0x00, 0x1c, 0x41 };
	enum m86_fts_power_state want;

	if (!fts->dpms_blanked && !fts->pm_suspended)
		want = FTS_POWER_ACTIVE;
	else if (fts->dpms_blanked && fts->dt2w_enable)
		want = FTS_POWER_GESTURE;
	else
		want = FTS_POWER_SLEEP;

	if (want == fts->power_state)
		return;

	if (want == FTS_POWER_SLEEP) {
		if (fts->irq_wake_enabled) {
			disable_irq_wake(fts->client->irq);
			fts->irq_wake_enabled = false;
		}
		WRITE_ONCE(fts->in_gesture, false);
		disable_irq(fts->client->irq);
		m86_fts_write(fts, disable, sizeof(disable));
		/* 3.10 fts.c FB_BLANK_POWERDOWN: SLEEPIN (0x90) + FLUSHBUFFER (0xa1) */
		m86_fts_command(fts, 0x90);
		m86_fts_command(fts, 0xa1);
		m86_fts_release_all(fts);
		input_mt_sync_frame(fts->input);
		input_sync(fts->input);
		fts->power_state = FTS_POWER_SLEEP;
		dev_info(&fts->client->dev, "entered SLEEPIN (0x90) on display blank/suspend\n");
	} else if (want == FTS_POWER_GESTURE) {
		if (fts->power_state == FTS_POWER_SLEEP) {
			m86_fts_command(fts, 0x91);
			msleep(20);
			m86_fts_command(fts, 0x93);
			m86_fts_command(fts, 0xa1);
			m86_fts_write(fts, enable, sizeof(enable));
			enable_irq(fts->client->irq);
		}
		m86_fts_release_all(fts);
		input_mt_sync_frame(fts->input);
		input_sync(fts->input);
		WRITE_ONCE(fts->in_gesture, true);
		m86_fts_enter_gesture_hw(fts);
		if (device_may_wakeup(&fts->client->dev) &&
		    !fts->irq_wake_enabled &&
		    !enable_irq_wake(fts->client->irq))
			fts->irq_wake_enabled = true;
		fts->power_state = FTS_POWER_GESTURE;
		dev_info(&fts->client->dev, "entered DT2W gesture mode (0xad)\n");
	} else {
		/* Transition to FTS_POWER_ACTIVE */
		if (fts->power_state == FTS_POWER_GESTURE) {
			if (fts->irq_wake_enabled) {
				disable_irq_wake(fts->client->irq);
				fts->irq_wake_enabled = false;
			}
			WRITE_ONCE(fts->in_gesture, false);
			disable_irq(fts->client->irq);
			/* Stock 3.10 fts.c: exit gesture mode cleanly via SLEEPIN + 200ms */
			m86_fts_command(fts, 0x90);
			msleep(200);
		}
		/* 3.10 fts.c FB_BLANK_UNBLANK: SLEEPOUT (0x91) + SENSEON (0x93) + FLUSHBUFFER (0xa1) */
		m86_fts_command(fts, 0x91);
		msleep(20);
		m86_fts_command(fts, 0x93);
		m86_fts_command(fts, 0xa1);
		m86_fts_write(fts, enable, sizeof(enable));
		fts->power_state = FTS_POWER_ACTIVE;
		enable_irq(fts->client->irq);
		dev_info(&fts->client->dev, "resumed SENSEON (0x93) on display unblank/resume\n");
	}
}

static ssize_t dt2w_enable_show(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	struct m86_fts *fts = dev_get_drvdata(dev);
	bool enabled;

	mutex_lock(&fts->lock);
	enabled = fts->dt2w_enable;
	mutex_unlock(&fts->lock);

	return sysfs_emit(buf, "%d\n", enabled ? 1 : 0);
}

static ssize_t dt2w_enable_store(struct device *dev,
				 struct device_attribute *attr,
				 const char *buf, size_t count)
{
	struct m86_fts *fts = dev_get_drvdata(dev);
	bool enable;
	int ret;

	ret = kstrtobool(buf, &enable);
	if (ret)
		return ret;

	mutex_lock(&fts->lock);
	if (fts->dt2w_enable != enable) {
		fts->dt2w_enable = enable;
		if (!fts->pm_suspended)
			m86_fts_update_power_locked(fts);
	}
	mutex_unlock(&fts->lock);

	return count;
}
static DEVICE_ATTR(dt2w_enable, 0664, dt2w_enable_show, dt2w_enable_store);

static struct attribute *m86_fts_attrs[] = {
	&dev_attr_dt2w_enable.attr,
	NULL,
};

static const struct attribute_group m86_fts_attr_group = {
	.attrs = m86_fts_attrs,
};

static void m86_fts_set_dpms_blank(struct m86_fts *fts, bool blank)
{
	mutex_lock(&fts->lock);
	if (fts->dpms_blanked != blank) {
		fts->dpms_blanked = blank;
		m86_fts_update_power_locked(fts);
	}
	mutex_unlock(&fts->lock);
}

/* Sleep before the panel powers down, wake after it is up. */
static int m86_fts_panel_prepared(struct drm_panel_follower *follower)
{
	m86_fts_set_dpms_blank(container_of(follower, struct m86_fts,
					    panel_follower), false);
	return 0;
}

static int m86_fts_panel_unpreparing(struct drm_panel_follower *follower)
{
	m86_fts_set_dpms_blank(container_of(follower, struct m86_fts,
					    panel_follower), true);
	return 0;
}

static const struct drm_panel_follower_funcs m86_fts_panel_follower_funcs = {
	.panel_prepared = m86_fts_panel_prepared,
	.panel_unpreparing = m86_fts_panel_unpreparing,
};

static int m86_fts_pm_suspend(struct device *dev)
{
	struct m86_fts *fts = dev_get_drvdata(dev);

	if (!fts)
		return 0;

	mutex_lock(&fts->lock);
	fts->pm_suspended = true;
	m86_fts_update_power_locked(fts);
	mutex_unlock(&fts->lock);
	return 0;
}

static int m86_fts_pm_resume(struct device *dev)
{
	struct m86_fts *fts = dev_get_drvdata(dev);

	if (!fts)
		return 0;

	mutex_lock(&fts->lock);
	fts->pm_suspended = false;
	m86_fts_update_power_locked(fts);
	mutex_unlock(&fts->lock);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(m86_fts_pm_ops, m86_fts_pm_suspend, m86_fts_pm_resume);

static void m86_fts_disable(void *data)
{
	struct m86_fts *fts = data;
	const u8 disable[] = { 0xb6, 0x00, 0x1c, 0x00 };

	mutex_lock(&fts->lock);
	if (fts->irq_wake_enabled) {
		disable_irq_wake(fts->client->irq);
		fts->irq_wake_enabled = false;
	}
	WRITE_ONCE(fts->in_gesture, false);
	if (fts->power_state != FTS_POWER_SLEEP) {
		disable_irq(fts->client->irq);
		m86_fts_write(fts, disable, sizeof(disable));
		m86_fts_command(fts, 0x92);
		fts->power_state = FTS_POWER_SLEEP;
	}
	mutex_unlock(&fts->lock);
	device_init_wakeup(&fts->client->dev, false);
}

static void m86_fts_regulator_disable(void *data)
{
	regulator_disable(data);
}

static int m86_fts_probe(struct i2c_client *client)
{
	const u8 id_cmd[] = { 0xb6, 0x00, 0x07 };
	const u8 reset[] = { 0xb6, 0x00, 0x23, 0x01 };
	const u8 disable[] = { 0xb6, 0x00, 0x1c, 0x00 };
	const u8 enable[] = { 0xb6, 0x00, 0x1c, 0x41 };
	struct regulator *vdd, *vddio;
	struct m86_fts *fts;
	u8 id[8];
	int ret;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C))
		return -ENODEV;
	if (client->irq <= 0)
		return -EINVAL;
	vdd = devm_regulator_get(&client->dev, "vdd");
	if (IS_ERR(vdd))
		return dev_err_probe(&client->dev, PTR_ERR(vdd),
				     "failed to get vdd supply\n");
	vddio = devm_regulator_get(&client->dev, "vddio");
	if (IS_ERR(vddio))
		return dev_err_probe(&client->dev, PTR_ERR(vddio),
				     "failed to get vddio supply\n");
	ret = regulator_enable(vdd);
	if (ret)
		return dev_err_probe(&client->dev, ret,
				     "failed to enable vdd supply\n");
	ret = devm_add_action_or_reset(&client->dev, m86_fts_regulator_disable,
				       vdd);
	if (ret)
		return ret;
	ret = regulator_enable(vddio);
	if (ret)
		return dev_err_probe(&client->dev, ret,
				     "failed to enable vddio supply\n");
	ret = devm_add_action_or_reset(&client->dev, m86_fts_regulator_disable,
				       vddio);
	if (ret)
		return ret;
	/* Wait for touch controller power-on settle before first I2C access. */
	usleep_range(15000, 20000);
	fts = devm_kzalloc(&client->dev, sizeof(*fts), GFP_KERNEL);
	if (!fts)
		return -ENOMEM;
	fts->client = client;
	mutex_init(&fts->lock);
	ret = m86_fts_read(fts, id_cmd, sizeof(id_cmd), id, sizeof(id));
	if (ret || id[1] != 0x39 || id[2] != 0x80) {
		/* Controller may be active from previous session/TWRP; issue soft reset and retry */
		m86_fts_write(fts, reset, sizeof(reset));
		usleep_range(10000, 15000);
		ret = m86_fts_read(fts, id_cmd, sizeof(id_cmd), id, sizeof(id));
	}
	if (ret)
		return dev_err_probe(&client->dev, ret, "cannot read FTS ID\n");
	if (id[1] != 0x39 || id[2] != 0x80)
		return dev_err_probe(&client->dev, -ENODEV,
			"unexpected FTS ID %02x%02x\n", id[1], id[2]);
	dev_info(&client->dev, "FTS ID 3980, existing firmware %02x%02x\n",
		 id[5], id[4]);
	fts->input = devm_input_allocate_device(&client->dev);
	if (!fts->input)
		return -ENOMEM;
	fts->input->name = "Meizu PRO 5 ST FTS";
	fts->input->id.bustype = BUS_I2C;
	input_set_capability(fts->input, EV_KEY, KEY_WAKEUP);
	input_set_abs_params(fts->input, ABS_MT_POSITION_X, 0, 1079, 0, 0);
	input_set_abs_params(fts->input, ABS_MT_POSITION_Y, 0, 1919, 0, 0);
	input_set_abs_params(fts->input, ABS_MT_TOUCH_MAJOR, 0, 63, 0, 0);
	input_set_abs_params(fts->input, ABS_MT_TOUCH_MINOR, 0, 63, 0, 0);
	touchscreen_parse_properties(fts->input, true, &fts->prop);
	ret = input_mt_init_slots(fts->input, FTS_FINGERS, INPUT_MT_DIRECT);
	if (ret)
		return ret;
	ret = input_register_device(fts->input);
	if (ret)
		return ret;
	ret = devm_request_threaded_irq(&client->dev, client->irq, NULL,
		m86_fts_irq, IRQF_ONESHOT | IRQF_NO_AUTOEN, "fts-m86", fts);
	if (ret)
		return ret;
	ret = m86_fts_write(fts, disable, sizeof(disable));
	if (ret)
		return ret;
	ret = m86_fts_write(fts, reset, sizeof(reset));
	if (ret)
		return ret;
	usleep_range(5000, 6000);
	ret = m86_fts_wait_ready(fts, 0x10);
	if (ret)
		return dev_err_probe(&client->dev, ret, "reset-ready timeout\n");
	ret = m86_fts_command(fts, 0x91);
	if (ret)
		return ret;
	ret = m86_fts_wait_ready(fts, 0x11);
	if (ret)
		return dev_err_probe(&client->dev, ret, "sleep-out-ready timeout\n");
	ret = m86_fts_command(fts, 0x93);
	if (ret)
		return ret;
	ret = m86_fts_command(fts, 0xa1);
	if (ret)
		return ret;
	ret = m86_fts_write(fts, enable, sizeof(enable));
	if (ret)
		return ret;
	enable_irq(client->irq);
	i2c_set_clientdata(client, fts);
	device_init_wakeup(&client->dev, true);
	ret = devm_add_action_or_reset(&client->dev, m86_fts_disable, fts);
	if (ret)
		return ret;
	ret = devm_device_add_group(&client->dev, &m86_fts_attr_group);
	if (ret)
		return dev_err_probe(&client->dev, ret, "cannot add sysfs group\n");
	if (!drm_is_panel_follower(&client->dev))
		return 0;
	fts->panel_follower.funcs = &m86_fts_panel_follower_funcs;
	ret = devm_drm_panel_add_follower(&client->dev, &fts->panel_follower);
	if (ret)
		return dev_err_probe(&client->dev, ret, "cannot follow panel\n");
	return 0;
}

static const struct of_device_id m86_fts_match[] = {
	{ .compatible = "meizu,m86-fts" },
	{ }
};
MODULE_DEVICE_TABLE(of, m86_fts_match);

static struct i2c_driver m86_fts_driver = {
	.driver = {
		.name = "fts-m86",
		.of_match_table = m86_fts_match,
		.pm = pm_sleep_ptr(&m86_fts_pm_ops),
	},
	.probe = m86_fts_probe,
};
module_i2c_driver(m86_fts_driver);

MODULE_DESCRIPTION("Meizu PRO 5 ST FTS 3980 touchscreen");
MODULE_LICENSE("GPL");
