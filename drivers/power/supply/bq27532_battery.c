// SPDX-License-Identifier: GPL-2.0-only
/* BQ27532 telemetry + OEM CHEM_ID query; no unseal/reset/data-flash writes. */
#include <linux/i2c.h>
#include <linux/delay.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/pm.h>
#include <linux/power_supply.h>
#include <linux/sysfs.h>
#include <linux/timekeeping.h>
#include <linux/workqueue.h>

struct m86_gauge {
	struct i2c_client *client;
	struct power_supply *psy;
	struct delayed_work poll;
	const char *manufacturer;
	time64_t last_report_sec;
	int last_cap;
	int last_status;
	int last_health;
	bool has_snapshot;
	bool suspended;
};

static enum power_supply_property m86_props[] = {
	POWER_SUPPLY_PROP_MANUFACTURER,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_CHARGE_NOW,
	POWER_SUPPLY_PROP_CHARGE_COUNTER,
	POWER_SUPPLY_PROP_CHARGE_FULL,
	POWER_SUPPLY_PROP_CYCLE_COUNT,
};

/*
 * TI BQ27532 intermittently NACKs (-ENXIO) when waking from low-power SLEEP or
 * during internal impedance/measurement updates. Retry transient bus errors
 * briefly (stock 3.10 bq27532_battery.c retries up to 5 times), while never
 * retrying -ESHUTDOWN or during system suspend.
 */
static int m86_read(struct m86_gauge *g, u8 reg)
{
	int attempt, ret;

	for (attempt = 0; attempt < 3; attempt++) {
		ret = i2c_smbus_read_word_data(g->client, reg);
		if (ret >= 0)
			return ret;
		if ((ret != -ENXIO && ret != -EAGAIN && ret != -ETIMEDOUT) ||
		    READ_ONCE(g->suspended))
			return ret;
		if (attempt < 2)
			usleep_range(10000, 15000);
	}
	return ret;
}

static int m86_get(struct power_supply *psy, enum power_supply_property prop,
		   union power_supply_propval *val)
{
	struct m86_gauge *g = power_supply_get_drvdata(psy);
	int reg, v, battery_current, supplied;

	switch (prop) {
	case POWER_SUPPLY_PROP_MANUFACTURER:
		val->strval = g->manufacturer;
		return 0;
	case POWER_SUPPLY_PROP_TECHNOLOGY:
		val->intval = POWER_SUPPLY_TECHNOLOGY_LION;
		return 0;
	case POWER_SUPPLY_PROP_PRESENT:
	case POWER_SUPPLY_PROP_STATUS:
		reg = 0x0a;
		break;
	case POWER_SUPPLY_PROP_HEALTH:
		reg = 0x06;
		break;
	case POWER_SUPPLY_PROP_CAPACITY:
		reg = 0x20;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		reg = 0x08;
		break;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		reg = 0x14;
		break;
	case POWER_SUPPLY_PROP_TEMP:
		reg = 0x06;
		break;
	case POWER_SUPPLY_PROP_CHARGE_NOW:
	case POWER_SUPPLY_PROP_CHARGE_COUNTER:
		reg = 0x10;
		break;
	case POWER_SUPPLY_PROP_CHARGE_FULL:
		reg = 0x12;
		break;
	case POWER_SUPPLY_PROP_CYCLE_COUNT:
		reg = 0x1e;
		break;
	default:
		return -EINVAL;
	}

	if (READ_ONCE(g->suspended))
		return -EAGAIN;

	v = m86_read(g, reg);
	if (v < 0)
		return v == -ESHUTDOWN ? -EAGAIN : v;

	switch (prop) {
	case POWER_SUPPLY_PROP_PRESENT:
		val->intval = !!(v & BIT(3));
		break;
	case POWER_SUPPLY_PROP_CAPACITY:
		if (v > 100)
			return -ERANGE;
		if (v == 0) {
			int volt = m86_read(g, 0x08);
			int nac = m86_read(g, 0x0c);
			int fac = m86_read(g, 0x0e);
			int curr = m86_read(g, 0x14);
			int chg_ma = (curr >= 0 && (s16)curr > 0) ? (s16)curr : 0;
			int ocv_est = volt - (chg_ma * 150) / 1000;

			/*
			 * Aged high-resistance cells can make BQ27532 collapse
			 * RC/FCC to 0% while OCV is still well above empty.
			 */
			if (volt >= 3600 && ocv_est >= 3550 &&
			    nac > 0 && fac > 0 && nac <= fac) {
				v = clamp(nac * 100 / fac, 1, 99);
				dev_warn_ratelimited(&g->client->dev,
						     "BQ27532 SOC=0 lockup detected (vbat=%dmV ocv_est=%dmV nac=%d fac=%d); reporting %d%%\n",
						     volt, ocv_est, nac, fac, v);
			}
		}
		val->intval = v;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
	case POWER_SUPPLY_PROP_CHARGE_NOW:
	case POWER_SUPPLY_PROP_CHARGE_COUNTER:
	case POWER_SUPPLY_PROP_CHARGE_FULL:
		val->intval = v * 1000;
		break;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		val->intval = (s16)v * 1000;
		break;
	case POWER_SUPPLY_PROP_TEMP:
		val->intval = v - 2731;
		break;
	case POWER_SUPPLY_PROP_CYCLE_COUNT:
		val->intval = v;
		break;
	case POWER_SUPPLY_PROP_HEALTH:
		val->intval = v - 2731 < 0 ? POWER_SUPPLY_HEALTH_COLD :
			      (v - 2731 > 450 ? POWER_SUPPLY_HEALTH_OVERHEAT :
						POWER_SUPPLY_HEALTH_GOOD);
		break;
	case POWER_SUPPLY_PROP_STATUS:
		if (!(v & BIT(3))) {
			val->intval = POWER_SUPPLY_STATUS_UNKNOWN;
			break;
		}
		battery_current = m86_read(g, 0x14);
		if (battery_current < 0)
			return battery_current == -ESHUTDOWN ?
			       -EAGAIN : battery_current;
		battery_current = (s16)battery_current;
		supplied = power_supply_am_i_supplied(psy);
		if (supplied < 0)
			supplied = 0;
		/* Net battery current matters, except do not flap to
		 * Discharging while externally supplied with low-SOC flags
		 * (SOCF/SOC1) during early boot peak draw. */
		if (supplied && (v & BIT(9)))
			val->intval = POWER_SUPPLY_STATUS_FULL;
		else if (battery_current > 20 || (supplied && (v & (BIT(1) | BIT(2)))))
			val->intval = POWER_SUPPLY_STATUS_CHARGING;
		else if (battery_current < -20)
			val->intval = POWER_SUPPLY_STATUS_DISCHARGING;
		else
			val->intval = supplied ? POWER_SUPPLY_STATUS_NOT_CHARGING :
						 POWER_SUPPLY_STATUS_DISCHARGING;
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static void gauge_poll(struct work_struct *work)
{
	struct m86_gauge *g = container_of(to_delayed_work(work), struct m86_gauge, poll);
	union power_supply_propval cap = {}, status = {}, health = {};
	time64_t now;
	bool changed = false;
	int ret;

	if (READ_ONCE(g->suspended))
		return;

	ret = m86_get(g->psy, POWER_SUPPLY_PROP_CAPACITY, &cap);
	if (!ret)
		ret = m86_get(g->psy, POWER_SUPPLY_PROP_STATUS, &status);
	if (!ret)
		ret = m86_get(g->psy, POWER_SUPPLY_PROP_HEALTH, &health);

	if (READ_ONCE(g->suspended))
		return;

	now = ktime_get_boottime_seconds();
	if (ret || !READ_ONCE(g->has_snapshot) ||
	    cap.intval != g->last_cap ||
	    status.intval != g->last_status ||
	    health.intval != g->last_health ||
	    (now - g->last_report_sec) >= 60)
		changed = true;

	if (changed) {
		if (!ret) {
			g->last_cap = cap.intval;
			g->last_status = status.intval;
			g->last_health = health.intval;
			g->last_report_sec = now;
			WRITE_ONCE(g->has_snapshot, true);
		}
		power_supply_changed(g->psy);
	}
	queue_delayed_work(system_power_efficient_wq, &g->poll, 5 * HZ);
}

static void gauge_changed(struct power_supply *psy)
{
	struct m86_gauge *g = power_supply_get_drvdata(psy);

	WRITE_ONCE(g->has_snapshot, false);
	if (!READ_ONCE(g->suspended))
		mod_delayed_work(system_power_efficient_wq, &g->poll, 0);
}

static void gauge_stop(void *data)
{
	struct m86_gauge *g = data;

	cancel_delayed_work_sync(&g->poll);
}

static ssize_t state_of_health_show(struct device *dev,
				    struct device_attribute *attr, char *buf)
{
	struct power_supply *psy = dev_get_drvdata(dev);
	struct m86_gauge *g = power_supply_get_drvdata(psy);
	int v;

	if (READ_ONCE(g->suspended))
		return -EAGAIN;

	/* Standard read-only StateOfHealth() command (0x1c/0x1d, 2-byte LE). */
	v = m86_read(g, 0x1c);
	if (v < 0)
		return v == -ESHUTDOWN ? -EAGAIN : v;

	if (((v >> 8) & 0xff) == 0)
		return -ENODATA;

	return sysfs_emit(buf, "%u\n", min_t(unsigned int, v & 0xff, 100));
}
static DEVICE_ATTR_RO(state_of_health);

static struct attribute *m86_gauge_attrs[] = {
	&dev_attr_state_of_health.attr,
	NULL,
};
ATTRIBUTE_GROUPS(m86_gauge);

static const struct power_supply_desc m86_desc = {
	.name = "m86-bq27532",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = m86_props,
	.num_properties = ARRAY_SIZE(m86_props),
	.get_property = m86_get,
	.external_power_changed = gauge_changed,
};

static int m86_probe(struct i2c_client *client)
{
	struct power_supply_config cfg = {};
	struct m86_gauge *g;
	int attempt, ret;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_SMBUS_WORD_DATA))
		return -EOPNOTSUPP;
	g = devm_kzalloc(&client->dev, sizeof(*g), GFP_KERNEL);
	if (!g)
		return -ENOMEM;
	g->client = client;
	g->manufacturer = "Unknown";
	i2c_set_clientdata(client, g);
	for (attempt = 0; attempt < 3; attempt++) {
		ret = i2c_smbus_write_word_data(client, 0x00, 0x0008);
		if (!ret || (ret != -ENXIO && ret != -EAGAIN && ret != -ETIMEDOUT))
			break;
		if (attempt < 2)
			usleep_range(10000, 15000);
	}
	if (!ret) {
		msleep(10);
		ret = m86_read(g, 0x00);
		switch (ret) {
		case 0x3481:
		case 0x3602:
		case 0x3419:
			g->manufacturer = "Sony";
			break;
		case 0x3460:
		case 0x3575:
			g->manufacturer = "ATL";
			break;
		}
	}
	dev_info(&client->dev, "OEM cell CHEM_ID=%#x manufacturer=%s\n", ret, g->manufacturer);
	INIT_DELAYED_WORK(&g->poll, gauge_poll);
	cfg.drv_data = g;
	cfg.of_node = client->dev.of_node;
	cfg.attr_grp = m86_gauge_groups;
	g->psy = devm_power_supply_register(&client->dev, &m86_desc, &cfg);
	if (IS_ERR(g->psy))
		return PTR_ERR(g->psy);
	ret = devm_add_action_or_reset(&client->dev, gauge_stop, g);
	if (ret)
		return ret;
	queue_delayed_work(system_power_efficient_wq, &g->poll, 0);
	return 0;
}

static int m86_gauge_suspend(struct device *dev)
{
	struct m86_gauge *g = dev_get_drvdata(dev);

	WRITE_ONCE(g->suspended, true);
	cancel_delayed_work_sync(&g->poll);
	return 0;
}

static int m86_gauge_resume(struct device *dev)
{
	struct m86_gauge *g = dev_get_drvdata(dev);
	bool stale = !READ_ONCE(g->has_snapshot) ||
		     (ktime_get_boottime_seconds() - g->last_report_sec) >= 60;

	WRITE_ONCE(g->suspended, false);
	mod_delayed_work(system_power_efficient_wq, &g->poll, stale ? 0 : 5 * HZ);
	return 0;
}

static SIMPLE_DEV_PM_OPS(m86_gauge_pm_ops, m86_gauge_suspend, m86_gauge_resume);

static const struct of_device_id m86_of[] = {
	{ .compatible = "meizu,m86-bq27532-readonly" },
	{}
};
MODULE_DEVICE_TABLE(of, m86_of);

static struct i2c_driver m86_driver = {
	.driver = {
		.name = "m86-bq27532-readonly",
		.of_match_table = m86_of,
		.pm = &m86_gauge_pm_ops,
		/*
		 * bq25890 holds this power supply through its phandle and keeps
		 * polling it; unbinding would leave it calling a freed client.
		 */
		.suppress_bind_attrs = true,
	},
	.probe = m86_probe,
};
module_i2c_driver(m86_driver);
MODULE_LICENSE("GPL");
