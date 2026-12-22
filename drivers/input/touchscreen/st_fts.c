// SPDX-License-Identifier: GPL-2.0-only
/* Meizu PRO 5 ST FTS 0x3980 protocol, from pinned m576 vendor evidence.
 * Keep existing firmware and bootloader supply state; no firmware writes.
 */
#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/input/mt.h>
#include <linux/input/touchscreen.h>
#include <linux/interrupt.h>
#include <linux/m86-panel-info.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pm.h>
#include <linux/pm_wakeup.h>
#include <linux/regulator/consumer.h>
#include <linux/sysfs.h>
#include <linux/workqueue.h>
#include <drm/drm_panel.h>

#define FTS_FINGERS 10
#define FTS_EVENT_SIZE 8
#define FTS_FIFO_SIZE 32
#define FTS_WAKE_HOLD_MS 500
#define FTS_POWER_CYCLE_MS 100
#define FTS_I2C_ESD_THRESHOLD 3

enum m86_fts_power_state {
	FTS_POWER_ACTIVE = 0,
	FTS_POWER_GESTURE,
	FTS_POWER_OFF,
};

struct m86_fts {
	struct i2c_client *client;
	struct input_dev *input;
	struct regulator *vdd;
	struct regulator *vddio;
	struct touchscreen_properties prop;
	struct mutex lock;
	struct work_struct esd_work;
	struct work_struct resume_work;
	struct drm_panel_follower panel_follower;
	struct notifier_block panel_nb;
	enum m86_fts_power_state power_state;
	unsigned int i2c_err_count;
	atomic_t irq_enabled;
	bool powered;
	bool dpms_blanked;
	bool pm_suspended;
	bool dt2w_enable;
	bool in_gesture;
	bool irq_wake_enabled;
	bool panel_nb_registered;
	bool removing;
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

	for (attempt = 0; attempt < 200; attempt++) {
		ret = m86_fts_read(fts, &cmd, 1, event, sizeof(event));
		if (ret)
			return ret;
		if (event[0] == expected)
			return 0;
		if (event[0] == 0x0f)
			return -EIO;
		usleep_range(5000, 6000);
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

static void m86_fts_flush_frame(struct m86_fts *fts, unsigned long *slot_dirty,
				bool *frame_dirty)
{
	if (!*frame_dirty)
		return;
	input_mt_sync_frame(fts->input);
	input_sync(fts->input);
	*slot_dirty = 0;
	*frame_dirty = false;
}

static void m86_fts_event(struct m86_fts *fts, const u8 *event,
			  unsigned long *slot_dirty, bool *frame_dirty,
			  bool *esd_fault)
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
		/*
		 * Flush before overwriting a slot already updated in this FIFO
		 * batch so fast ENTER+LEAVE taps or queued motions are never
		 * collapsed into a single EV_SYN frame.
		 */
		if (test_bit(slot, slot_dirty))
			m86_fts_flush_frame(fts, slot_dirty, frame_dirty);
		/* Vendor treats the inclusive panel endpoint as its last pixel. */
		x = min(x, 1079U);
		y = min(y, 1919U);
		pressure = event[5] & 0x3f;
		input_mt_slot(fts->input, slot);
		input_mt_report_slot_state(fts->input, MT_TOOL_FINGER, true);
		touchscreen_report_pos(fts->input, &fts->prop, x, y, true);
		input_report_abs(fts->input, ABS_MT_TOUCH_MAJOR, pressure);
		input_report_abs(fts->input, ABS_MT_TOUCH_MINOR, pressure);
		__set_bit(slot, slot_dirty);
		*frame_dirty = true;
		break;
	case 0x04:
		if (slot >= FTS_FINGERS)
			return;
		if (test_bit(slot, slot_dirty))
			m86_fts_flush_frame(fts, slot_dirty, frame_dirty);
		/*
		 * Stock stm/fts.c: event[1] high nibble reports remaining active
		 * touchcount. When 0, release all slots to clear any orphaned
		 * ghost pointer whose LEAVE event was missed.
		 */
		if (((event[1] & 0xf0) >> 4) == 0) {
			m86_fts_release_all(fts);
			*frame_dirty = true;
			m86_fts_flush_frame(fts, slot_dirty, frame_dirty);
		} else {
			input_mt_slot(fts->input, slot);
			input_mt_report_slot_state(fts->input, MT_TOOL_FINGER, false);
			__set_bit(slot, slot_dirty);
			*frame_dirty = true;
		}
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
	case 0x0f:
		m86_fts_release_all(fts);
		*frame_dirty = true;
		m86_fts_flush_frame(fts, slot_dirty, frame_dirty);
		dev_warn_ratelimited(&fts->client->dev,
			"controller error event %#x/%#x; touch state released\n",
			event[0], event[1]);
		/* Stock 3.10 stm/fts.c: error subcode 0x0a requires full power-cycle */
		if (event[1] == 0x0a)
			*esd_fault = true;
		break;
	case 0x10:
		m86_fts_release_all(fts);
		*frame_dirty = true;
		m86_fts_flush_frame(fts, slot_dirty, frame_dirty);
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
	unsigned long slot_dirty = 0;
	bool frame_dirty = false;
	bool esd_fault = false;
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
	fts->i2c_err_count = 0;
	for (index = 0; index <= count; index++)
		m86_fts_event(fts, events + index * FTS_EVENT_SIZE,
			      &slot_dirty, &frame_dirty, &esd_fault);
	m86_fts_flush_frame(fts, &slot_dirty, &frame_dirty);
	if (esd_fault)
		schedule_work(&fts->esd_work);
	return IRQ_HANDLED;
error:
	if (ret == -EACCES || ret == -ESHUTDOWN || READ_ONCE(fts->pm_suspended)) {
		/*
		 * I2C adapter is still suspended during early wakeup IRQ
		 * replay: hold a wakeup event and mask the level IRQ until
		 * m86_fts_pm_resume() re-enables and drains the FIFO cleanly.
		 */
		pm_wakeup_event(&fts->client->dev, FTS_WAKE_HOLD_MS);
		if (atomic_xchg(&fts->irq_enabled, 0))
			disable_irq_nosync(irq);
		return IRQ_HANDLED;
	}
	m86_fts_release_all(fts);
	input_mt_sync_frame(fts->input);
	input_sync(fts->input);
	dev_err_ratelimited(&fts->client->dev, "event FIFO read failed: %d\n", ret);
	if (++fts->i2c_err_count >= FTS_I2C_ESD_THRESHOLD) {
		fts->i2c_err_count = 0;
		schedule_work(&fts->esd_work);
	}
	return IRQ_HANDLED;
}

static void m86_fts_irq_enable_locked(struct m86_fts *fts)
{
	if (!atomic_xchg(&fts->irq_enabled, 1))
		enable_irq(fts->client->irq);
}

static void m86_fts_irq_disable_locked(struct m86_fts *fts)
{
	if (atomic_xchg(&fts->irq_enabled, 0))
		disable_irq(fts->client->irq);
	else
		synchronize_irq(fts->client->irq);
}

static int m86_fts_rails_enable_locked(struct m86_fts *fts)
{
	int ret;

	if (fts->powered)
		return 0;

	ret = regulator_enable(fts->vdd);
	if (ret)
		return ret;

	ret = regulator_enable(fts->vddio);
	if (ret) {
		regulator_disable(fts->vdd);
		return ret;
	}

	/* Wait for touch controller power-on settle before first I2C access. */
	usleep_range(15000, 20000);
	fts->powered = true;
	return 0;
}

static void m86_fts_rails_disable_locked(struct m86_fts *fts)
{
	if (!fts->powered)
		return;

	fts->powered = false;
	regulator_disable(fts->vddio);
	regulator_disable(fts->vdd);
}

static int m86_fts_sleep_out_locked(struct m86_fts *fts)
{
	const u8 enable[] = { 0xb6, 0x00, 0x1c, 0x41 };
	int ret;

	/*
	 * 3.10 fts.c FB_BLANK_UNBLANK: SLEEPOUT (0x91) -> wait 0x11 ->
	 * SENSEON (0x93) -> FLUSHBUFFER (0xa1) -> enable IRQ register.
	 * Waiting for 0x11 catches a hung controller that still ACKs I2C.
	 */
	ret = m86_fts_command(fts, 0x91);
	if (ret)
		return ret;
	ret = m86_fts_wait_ready(fts, 0x11);
	if (ret)
		return ret;
	ret = m86_fts_command(fts, 0x93);
	if (ret)
		return ret;
	ret = m86_fts_command(fts, 0xa1);
	if (ret)
		return ret;
	return m86_fts_write(fts, enable, sizeof(enable));
}

static int m86_fts_init_hw_locked(struct m86_fts *fts)
{
	const u8 disable[] = { 0xb6, 0x00, 0x1c, 0x00 };
	const u8 reset[] = { 0xb6, 0x00, 0x23, 0x01 };
	int ret;

	ret = m86_fts_write(fts, disable, sizeof(disable));
	if (ret)
		return ret;
	ret = m86_fts_write(fts, reset, sizeof(reset));
	if (ret)
		return ret;
	usleep_range(5000, 6000);
	ret = m86_fts_wait_ready(fts, 0x10);
	if (ret)
		return ret;
	return m86_fts_sleep_out_locked(fts);
}

/*
 * A hung/ESD-faulted FTS controller can continue to ACK I2C while raising no
 * interrupts or returning error 0x0f/0x0a. Cutting both supplies and waiting
 * 100 ms for the IC to discharge restores a clean start.
 */
static int m86_fts_power_cycle_locked(struct m86_fts *fts)
{
	int ret;

	m86_fts_rails_disable_locked(fts);
	msleep(FTS_POWER_CYCLE_MS);
	ret = m86_fts_rails_enable_locked(fts);
	if (ret)
		return ret;

	ret = m86_fts_init_hw_locked(fts);
	if (ret)
		m86_fts_rails_disable_locked(fts);
	return ret;
}

static int m86_fts_power_on_locked(struct m86_fts *fts)
{
	int ret;

	ret = m86_fts_rails_enable_locked(fts);
	if (ret)
		return ret;

	ret = m86_fts_init_hw_locked(fts);
	if (ret) {
		dev_warn(&fts->client->dev,
			 "controller init failed (%d), power cycling\n", ret);
		ret = m86_fts_power_cycle_locked(fts);
	}
	return ret;
}

static int m86_fts_enter_gesture_hw(struct m86_fts *fts)
{
	/* Stock 3.10 stm/fts.c fts_set_gesture_reg(): clear all, enable DOUBLE_TAP (bit 1) */
	const u8 clr_gesture[] = { 0xc2, 0x06, 0xff, 0xff, 0xff, 0xff };
	const u8 set_dt2w[] = { 0xc1, 0x06, 0x02, 0x00, 0x00, 0x00 };
	int ret;

	ret = m86_fts_command(fts, 0xa1);
	if (ret)
		return ret;
	ret = m86_fts_write(fts, clr_gesture, sizeof(clr_gesture));
	if (ret)
		return ret;
	usleep_range(5000, 6000);
	ret = m86_fts_write(fts, set_dt2w, sizeof(set_dt2w));
	if (ret)
		return ret;
	usleep_range(5000, 6000);
	/* ENTER_GESTURE_MODE (0xAD) */
	return m86_fts_command(fts, 0xad);
}

static void m86_fts_esd_work(struct work_struct *work)
{
	struct m86_fts *fts = container_of(work, struct m86_fts, esd_work);
	enum m86_fts_power_state target;
	int ret;

	mutex_lock(&fts->lock);
	if (fts->removing || fts->pm_suspended ||
	    fts->power_state == FTS_POWER_OFF) {
		mutex_unlock(&fts->lock);
		return;
	}

	target = fts->power_state;
	dev_warn(&fts->client->dev,
		 "ESD/controller fault detected, power cycling\n");
	if (fts->irq_wake_enabled) {
		disable_irq_wake(fts->client->irq);
		fts->irq_wake_enabled = false;
	}
	WRITE_ONCE(fts->in_gesture, false);
	m86_fts_irq_disable_locked(fts);
	m86_fts_release_all(fts);
	input_mt_sync_frame(fts->input);
	input_sync(fts->input);

	ret = m86_fts_power_cycle_locked(fts);
	if (ret) {
		fts->power_state = FTS_POWER_OFF;
		dev_err(&fts->client->dev,
			"ESD power-cycle recovery failed: %d\n", ret);
		mutex_unlock(&fts->lock);
		return;
	}

	fts->i2c_err_count = 0;
	if (target == FTS_POWER_GESTURE) {
		WRITE_ONCE(fts->in_gesture, true);
		ret = m86_fts_enter_gesture_hw(fts);
		if (ret) {
			WRITE_ONCE(fts->in_gesture, false);
			m86_fts_rails_disable_locked(fts);
			fts->power_state = FTS_POWER_OFF;
			dev_err(&fts->client->dev,
				"ESD recovery failed to re-enter DT2W: %d\n", ret);
			mutex_unlock(&fts->lock);
			return;
		}
		m86_fts_irq_enable_locked(fts);
		if (device_may_wakeup(&fts->client->dev) &&
		    !enable_irq_wake(fts->client->irq))
			fts->irq_wake_enabled = true;
		fts->power_state = FTS_POWER_GESTURE;
		dev_info(&fts->client->dev,
			 "ESD recovery complete (restored DT2W gesture mode)\n");
	} else {
		m86_fts_irq_enable_locked(fts);
		fts->power_state = FTS_POWER_ACTIVE;
		dev_info(&fts->client->dev,
			 "ESD recovery complete (restored SENSEON)\n");
	}
	mutex_unlock(&fts->lock);
}

static void m86_fts_update_power_locked(struct m86_fts *fts)
{
	const u8 disable[] = { 0xb6, 0x00, 0x1c, 0x00 };
	enum m86_fts_power_state want;
	int ret;

	/*
	 * Keep the controller powered off over system resume while the display
	 * is blanked and DT2W is disabled (avoids unnecessary wake cost on
	 * RTC/background wakes). When DT2W is enabled, keep supplies and wake
	 * IRQ active in gesture mode (0xad) across blank and suspend.
	 */
	if (!fts->dpms_blanked && !fts->pm_suspended)
		want = FTS_POWER_ACTIVE;
	else if (fts->dpms_blanked && fts->dt2w_enable)
		want = FTS_POWER_GESTURE;
	else
		want = FTS_POWER_OFF;

	if (want == fts->power_state)
		return;

	if (want == FTS_POWER_OFF) {
		if (fts->irq_wake_enabled) {
			disable_irq_wake(fts->client->irq);
			fts->irq_wake_enabled = false;
		}
		WRITE_ONCE(fts->in_gesture, false);
		m86_fts_irq_disable_locked(fts);
		if (fts->powered) {
			m86_fts_write(fts, disable, sizeof(disable));
			/* Best-effort SLEEPIN (0x90) + FLUSHBUFFER (0xa1) before cutting rails */
			m86_fts_command(fts, 0x90);
			m86_fts_command(fts, 0xa1);
		}
		m86_fts_release_all(fts);
		input_mt_sync_frame(fts->input);
		input_sync(fts->input);
		m86_fts_rails_disable_locked(fts);
		fts->power_state = FTS_POWER_OFF;
		dev_info(&fts->client->dev,
			 "powered off on display blank/suspend\n");
	} else if (want == FTS_POWER_GESTURE) {
		bool was_off = (fts->power_state == FTS_POWER_OFF);

		m86_fts_irq_disable_locked(fts);
		if (was_off) {
			ret = m86_fts_power_on_locked(fts);
			if (ret) {
				dev_err(&fts->client->dev,
					"failed to power on for DT2W: %d\n", ret);
				return;
			}
		}
		m86_fts_release_all(fts);
		input_mt_sync_frame(fts->input);
		input_sync(fts->input);
		WRITE_ONCE(fts->in_gesture, true);
		ret = m86_fts_enter_gesture_hw(fts);
		if (ret) {
			dev_warn(&fts->client->dev,
				 "DT2W entry failed (%d), power cycling\n", ret);
			WRITE_ONCE(fts->in_gesture, false);
			ret = m86_fts_power_cycle_locked(fts);
			if (!ret) {
				WRITE_ONCE(fts->in_gesture, true);
				ret = m86_fts_enter_gesture_hw(fts);
			}
			if (ret) {
				WRITE_ONCE(fts->in_gesture, false);
				m86_fts_rails_disable_locked(fts);
				fts->power_state = FTS_POWER_OFF;
				dev_err(&fts->client->dev,
					"failed to enter DT2W gesture mode: %d\n", ret);
				return;
			}
		}
		fts->i2c_err_count = 0;
		m86_fts_irq_enable_locked(fts);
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
			m86_fts_irq_disable_locked(fts);
			/*
			 * Fast exit from DT2W gesture mode via soft system
			 * reset + hardware ready handshake (~25 ms instead of
			 * blind 200 ms SLEEPIN delay), falling back to SLEEPIN
			 * or full power-cycle only if needed.
			 */
			ret = m86_fts_init_hw_locked(fts);
			if (ret) {
				m86_fts_command(fts, 0x90);
				msleep(100);
				m86_fts_command(fts, 0xa1);
				ret = m86_fts_sleep_out_locked(fts);
			}
			if (ret) {
				dev_warn(&fts->client->dev,
					 "controller did not answer gesture exit (%d), power cycling\n",
					 ret);
				ret = m86_fts_power_cycle_locked(fts);
			}
		} else {
			ret = m86_fts_power_on_locked(fts);
		}
		if (ret) {
			m86_fts_rails_disable_locked(fts);
			fts->power_state = FTS_POWER_OFF;
			dev_err(&fts->client->dev,
				"failed to resume controller: %d\n", ret);
			return;
		}
		fts->i2c_err_count = 0;
		fts->power_state = FTS_POWER_ACTIVE;
		m86_fts_irq_enable_locked(fts);
		dev_info(&fts->client->dev,
			 "resumed SENSEON (0x93) on display unblank/resume\n");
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

static void m86_fts_resume_work(struct work_struct *work)
{
	struct m86_fts *fts = container_of(work, struct m86_fts, resume_work);

	mutex_lock(&fts->lock);
	if (!fts->removing && !fts->pm_suspended)
		m86_fts_update_power_locked(fts);
	mutex_unlock(&fts->lock);
}

/*
 * Offload display unblank resume onto system_highpri_wq so DT2W exit
 * (SLEEPIN + 200 ms + SLEEPOUT) runs in parallel with panel enable and first
 * frame scanout instead of stalling drm_panel_prepare / SurfaceFlinger.
 * Blanking remains synchronous so touch enters DT2W/OFF before panel shutdown
 * or system suspend.
 */
static int m86_fts_panel_early_notify(struct notifier_block *nb,
				      unsigned long action, void *data)
{
	struct m86_fts *fts = container_of(nb, struct m86_fts, panel_nb);

	if (action == M86_PANEL_EVENT_EARLY_PREPARE) {
		mutex_lock(&fts->lock);
		fts->dpms_blanked = false;
		if (!fts->removing && !fts->pm_suspended)
			queue_work(system_highpri_wq, &fts->resume_work);
		mutex_unlock(&fts->lock);
	} else if (action == M86_PANEL_EVENT_PREPARE_ABORT) {
		mutex_lock(&fts->lock);
		fts->dpms_blanked = true;
		mutex_unlock(&fts->lock);
		cancel_work_sync(&fts->resume_work);
		mutex_lock(&fts->lock);
		if (!fts->removing && !fts->pm_suspended)
			m86_fts_update_power_locked(fts);
		mutex_unlock(&fts->lock);
	}
	return NOTIFY_OK;
}

static int m86_fts_panel_prepared(struct drm_panel_follower *follower)
{
	struct m86_fts *fts = container_of(follower, struct m86_fts,
					   panel_follower);

	mutex_lock(&fts->lock);
	fts->dpms_blanked = false;
	if (!fts->removing && !fts->pm_suspended)
		queue_work(system_highpri_wq, &fts->resume_work);
	mutex_unlock(&fts->lock);
	return 0;
}

static int m86_fts_panel_unpreparing(struct drm_panel_follower *follower)
{
	struct m86_fts *fts = container_of(follower, struct m86_fts,
					   panel_follower);

	mutex_lock(&fts->lock);
	fts->dpms_blanked = true;
	mutex_unlock(&fts->lock);

	cancel_work_sync(&fts->resume_work);

	mutex_lock(&fts->lock);
	if (!fts->removing)
		m86_fts_update_power_locked(fts);
	mutex_unlock(&fts->lock);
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
	mutex_unlock(&fts->lock);

	cancel_work_sync(&fts->resume_work);
	cancel_work_sync(&fts->esd_work);

	mutex_lock(&fts->lock);
	m86_fts_update_power_locked(fts);
	/*
	 * Always mask the level-triggered handler across system suspend while
	 * enable_irq_wake() keeps EINT wakeup armed, so a DT2W IRQ during s2ram
	 * wakes the SoC without firing m86_fts_irq() before parent hsi2c_18
	 * resumes.
	 */
	m86_fts_irq_disable_locked(fts);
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
	if (!fts->removing) {
		if (!fts->dpms_blanked) {
			queue_work(system_highpri_wq, &fts->resume_work);
		} else {
			m86_fts_update_power_locked(fts);
			if (fts->power_state == FTS_POWER_GESTURE)
				m86_fts_irq_enable_locked(fts);
		}
	}
	mutex_unlock(&fts->lock);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(m86_fts_pm_ops, m86_fts_pm_suspend, m86_fts_pm_resume);

static void m86_fts_disable(void *data)
{
	struct m86_fts *fts = data;
	const u8 disable[] = { 0xb6, 0x00, 0x1c, 0x00 };

	if (fts->panel_nb_registered) {
		m86_panel_unregister_notifier(&fts->panel_nb);
		fts->panel_nb_registered = false;
	}

	mutex_lock(&fts->lock);
	fts->removing = true;
	if (fts->irq_wake_enabled) {
		disable_irq_wake(fts->client->irq);
		fts->irq_wake_enabled = false;
	}
	WRITE_ONCE(fts->in_gesture, false);
	m86_fts_irq_disable_locked(fts);
	mutex_unlock(&fts->lock);

	cancel_work_sync(&fts->resume_work);
	cancel_work_sync(&fts->esd_work);

	mutex_lock(&fts->lock);
	if (fts->powered) {
		m86_fts_write(fts, disable, sizeof(disable));
		m86_fts_command(fts, 0x92);
		m86_fts_rails_disable_locked(fts);
	}
	fts->power_state = FTS_POWER_OFF;
	mutex_unlock(&fts->lock);
	device_init_wakeup(&fts->client->dev, false);
}

static int m86_fts_probe(struct i2c_client *client)
{
	const u8 id_cmd[] = { 0xb6, 0x00, 0x07 };
	const u8 reset[] = { 0xb6, 0x00, 0x23, 0x01 };
	struct m86_fts *fts;
	u8 id[8];
	int ret;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C))
		return -ENODEV;
	if (client->irq <= 0)
		return -EINVAL;
	fts = devm_kzalloc(&client->dev, sizeof(*fts), GFP_KERNEL);
	if (!fts)
		return -ENOMEM;
	fts->client = client;
	mutex_init(&fts->lock);
	INIT_WORK(&fts->esd_work, m86_fts_esd_work);
	INIT_WORK(&fts->resume_work, m86_fts_resume_work);

	fts->vdd = devm_regulator_get(&client->dev, "vdd");
	if (IS_ERR(fts->vdd))
		return dev_err_probe(&client->dev, PTR_ERR(fts->vdd),
				     "failed to get vdd supply\n");
	fts->vddio = devm_regulator_get(&client->dev, "vddio");
	if (IS_ERR(fts->vddio))
		return dev_err_probe(&client->dev, PTR_ERR(fts->vddio),
				     "failed to get vddio supply\n");

	ret = m86_fts_rails_enable_locked(fts);
	if (ret)
		return dev_err_probe(&client->dev, ret,
				     "failed to enable touch supplies\n");

	ret = m86_fts_read(fts, id_cmd, sizeof(id_cmd), id, sizeof(id));
	if (ret || id[1] != 0x39 || id[2] != 0x80) {
		/* Controller may be active from previous session/TWRP; issue soft reset and retry */
		m86_fts_write(fts, reset, sizeof(reset));
		usleep_range(10000, 15000);
		ret = m86_fts_read(fts, id_cmd, sizeof(id_cmd), id, sizeof(id));
	}
	if (ret || id[1] != 0x39 || id[2] != 0x80) {
		/*
		 * A warm reboot can leave a hung controller powered via boot-on
		 * rails. Power-cycle both supplies once for a clean start.
		 */
		dev_warn(&client->dev,
			 "FTS ID probe failed (%d), power cycling\n", ret);
		m86_fts_rails_disable_locked(fts);
		msleep(FTS_POWER_CYCLE_MS);
		ret = m86_fts_rails_enable_locked(fts);
		if (ret)
			return dev_err_probe(&client->dev, ret,
					     "failed to re-enable touch supplies\n");
		ret = m86_fts_read(fts, id_cmd, sizeof(id_cmd), id, sizeof(id));
	}
	if (ret) {
		ret = dev_err_probe(&client->dev, ret, "cannot read FTS ID\n");
		goto err_power_off;
	}
	if (id[1] != 0x39 || id[2] != 0x80) {
		ret = dev_err_probe(&client->dev, -ENODEV,
				    "unexpected FTS ID %02x%02x\n", id[1], id[2]);
		goto err_power_off;
	}
	dev_info(&client->dev, "FTS ID 3980, existing firmware %02x%02x\n",
		 id[5], id[4]);
	fts->input = devm_input_allocate_device(&client->dev);
	if (!fts->input) {
		ret = -ENOMEM;
		goto err_power_off;
	}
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
		goto err_power_off;
	ret = input_register_device(fts->input);
	if (ret)
		goto err_power_off;
	ret = devm_request_threaded_irq(&client->dev, client->irq, NULL,
		m86_fts_irq, IRQF_ONESHOT | IRQF_NO_AUTOEN, "fts-m86", fts);
	if (ret)
		goto err_power_off;

	ret = m86_fts_init_hw_locked(fts);
	if (ret) {
		dev_warn(&client->dev,
			 "controller init failed (%d), power cycling\n", ret);
		ret = m86_fts_power_cycle_locked(fts);
		if (ret) {
			ret = dev_err_probe(&client->dev, ret,
					    "controller initialization failed\n");
			goto err_power_off;
		}
	}

	fts->power_state = FTS_POWER_ACTIVE;
	m86_fts_irq_enable_locked(fts);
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
	fts->panel_nb.notifier_call = m86_fts_panel_early_notify;
	if (!m86_panel_register_notifier(&fts->panel_nb))
		fts->panel_nb_registered = true;
	fts->panel_follower.funcs = &m86_fts_panel_follower_funcs;
	ret = devm_drm_panel_add_follower(&client->dev, &fts->panel_follower);
	if (ret)
		return dev_err_probe(&client->dev, ret, "cannot follow panel\n");
	return 0;

err_power_off:
	m86_fts_rails_disable_locked(fts);
	return ret;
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
