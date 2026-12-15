// SPDX-License-Identifier: GPL-2.0-only
/*
 * Meizu PRO 5 (m86 / Exynos 7420) Broadcom BCM47531 GNSS power & wake driver.
 *
 * Exposes /sys/class/misc/gps/device/pwr (canonical path:
 * /sys/devices/platform/bcm47531-gps/pwr) matching Flyme 8 gpsd
 * (GpioNStdbyPath in gps.xml):
 *   - Read:  returns "0\n" or "1\n" reflecting GPS_PWR_EN (gpj1-2).
 *   - Write: non-zero enables GPS_PWR_EN (+ optional vdd regulator & HOST_REQ
 *            wake IRQ); "0" powers down GPS_PWR_EN, disables HOST_REQ IRQ,
 *            and unconditionally releases any active wakeup source so deep
 *            SYS_SLEEP (S2R) is never blocked while GPS is idle.
 */

#include <linux/device.h>
#include <linux/err.h>
#include <linux/fs.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/kstrtox.h>
#include <linux/lockdep.h>
#include <linux/miscdevice.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/pm_wakeup.h>
#include <linux/regulator/consumer.h>
#include <linux/spinlock.h>
#include <linux/sysfs.h>

#define M86_GPS_HOST_WAKE_TIMEOUT_MS	200

struct m86_gps_dev {
	struct device *dev;
	struct miscdevice miscdev;
	struct pinctrl *pinctrl;
	struct pinctrl_state *pins_active;
	struct pinctrl_state *pins_sleep_off;
	struct gpio_desc *en_gpio;
	struct gpio_desc *host_wake_gpio;
	struct regulator *vdd;

	struct mutex lock;		/* serializes power & PM transitions */
	spinlock_t wake_lock;		/* serializes HOST_REQ wakeup state */

	int host_wake_irq;
	bool powered;
	bool irq_active;
	bool irq_wake_enabled;
	bool host_wake_asserted;
};

static irqreturn_t m86_gps_host_wake_thread(int irq, void *data)
{
	struct m86_gps_dev *gps = data;
	unsigned long flags;
	int asserted;

	asserted = gpiod_get_value_cansleep(gps->host_wake_gpio);
	if (asserted < 0)
		return IRQ_HANDLED;

	spin_lock_irqsave(&gps->wake_lock, flags);
	if (!gps->irq_active) {
		spin_unlock_irqrestore(&gps->wake_lock, flags);
		return IRQ_HANDLED;
	}

	gps->host_wake_asserted = !!asserted;
	pm_wakeup_event(gps->dev, M86_GPS_HOST_WAKE_TIMEOUT_MS);
	spin_unlock_irqrestore(&gps->wake_lock, flags);

	return IRQ_HANDLED;
}

static int m86_gps_set_power_locked(struct m86_gps_dev *gps, bool enable)
{
	unsigned long flags;
	int ret;

	lockdep_assert_held(&gps->lock);

	if (gps->powered == enable) {
		gpiod_set_value_cansleep(gps->en_gpio, enable ? 1 : 0);
		return 0;
	}

	if (enable) {
		if (gps->pinctrl && gps->pins_active) {
			ret = pinctrl_select_state(gps->pinctrl,
						   gps->pins_active);
			if (ret)
				dev_warn(gps->dev,
					 "failed to select active pinctrl: %d\n",
					 ret);
		}

		if (gps->vdd) {
			ret = regulator_enable(gps->vdd);
			if (ret) {
				dev_err(gps->dev, "failed to enable vdd: %d\n", ret);
				if (gps->pinctrl && gps->pins_sleep_off)
					pinctrl_select_state(gps->pinctrl,
							     gps->pins_sleep_off);
				return ret;
			}
		}

		gpiod_set_value_cansleep(gps->en_gpio, 1);
		gps->powered = true;

		if (gps->host_wake_irq > 0) {
			spin_lock_irqsave(&gps->wake_lock, flags);
			gps->irq_active = true;
			gps->host_wake_asserted = false;
			spin_unlock_irqrestore(&gps->wake_lock, flags);

			enable_irq(gps->host_wake_irq);
		}
	} else {
		if (gps->host_wake_irq > 0) {
			if (gps->irq_wake_enabled) {
				disable_irq_wake(gps->host_wake_irq);
				gps->irq_wake_enabled = false;
			}

			disable_irq(gps->host_wake_irq);

			spin_lock_irqsave(&gps->wake_lock, flags);
			gps->irq_active = false;
			gps->host_wake_asserted = false;
			pm_relax(gps->dev);
			spin_unlock_irqrestore(&gps->wake_lock, flags);
		}

		gpiod_set_value_cansleep(gps->en_gpio, 0);

		if (gps->vdd) {
			ret = regulator_disable(gps->vdd);
			if (ret)
				dev_warn(gps->dev, "failed to disable vdd: %d\n", ret);
		}

		if (gps->pinctrl && gps->pins_sleep_off) {
			ret = pinctrl_select_state(gps->pinctrl,
						   gps->pins_sleep_off);
			if (ret)
				dev_warn(gps->dev,
					 "failed to select sleep_off pinctrl: %d\n",
					 ret);
		}

		gps->powered = false;
	}

	dev_info(gps->dev, "power %u\n", enable ? 1 : 0);
	return 0;
}

static ssize_t pwr_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct m86_gps_dev *gps = dev_get_drvdata(dev);
	int val;

	mutex_lock(&gps->lock);
	val = gpiod_get_value_cansleep(gps->en_gpio);
	if (val < 0)
		val = gps->powered ? 1 : 0;
	mutex_unlock(&gps->lock);

	return sysfs_emit(buf, "%d\n", val ? 1 : 0);
}

static ssize_t pwr_store(struct device *dev, struct device_attribute *attr,
			 const char *buf, size_t count)
{
	struct m86_gps_dev *gps = dev_get_drvdata(dev);
	long val;
	int ret;

	ret = kstrtol(buf, 10, &val);
	if (ret)
		return ret;

	mutex_lock(&gps->lock);
	ret = m86_gps_set_power_locked(gps, val != 0);
	mutex_unlock(&gps->lock);

	return ret ? ret : count;
}
static DEVICE_ATTR(pwr, 0660, pwr_show, pwr_store);

static struct attribute *m86_gps_attrs[] = {
	&dev_attr_pwr.attr,
	NULL,
};

static const struct attribute_group m86_gps_attr_group = {
	.attrs = m86_gps_attrs,
};

static const struct file_operations m86_gps_fops = {
	.owner	= THIS_MODULE,
	.llseek	= noop_llseek,
};

static int m86_gps_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct m86_gps_dev *gps;
	bool wakeup_capable;
	int irq;
	int ret;

	gps = devm_kzalloc(dev, sizeof(*gps), GFP_KERNEL);
	if (!gps)
		return -ENOMEM;

	gps->dev = dev;
	mutex_init(&gps->lock);
	spin_lock_init(&gps->wake_lock);

	gps->en_gpio = devm_gpiod_get(dev, "enable", GPIOD_OUT_LOW);
	if (IS_ERR(gps->en_gpio))
		return dev_err_probe(dev, PTR_ERR(gps->en_gpio),
				     "failed to get enable GPIO\n");

	gps->pinctrl = devm_pinctrl_get(dev);
	if (IS_ERR(gps->pinctrl))
		return dev_err_probe(dev, PTR_ERR(gps->pinctrl),
				     "failed to get pinctrl\n");

	gps->pins_sleep_off = pinctrl_lookup_state(gps->pinctrl,
						   PINCTRL_STATE_DEFAULT);
	if (IS_ERR(gps->pins_sleep_off))
		return dev_err_probe(dev, PTR_ERR(gps->pins_sleep_off),
				     "failed to lookup default pinctrl state\n");

	gps->pins_active = pinctrl_lookup_state(gps->pinctrl, "active");
	if (IS_ERR(gps->pins_active))
		return dev_err_probe(dev, PTR_ERR(gps->pins_active),
				     "failed to lookup active pinctrl state\n");

	ret = pinctrl_select_state(gps->pinctrl, gps->pins_sleep_off);
	if (ret)
		dev_warn(dev, "failed to select initial default (sleep_off) pinctrl: %d\n",
			 ret);

	gps->host_wake_gpio = devm_gpiod_get_optional(dev, "host-wake", GPIOD_IN);
	if (IS_ERR(gps->host_wake_gpio))
		return dev_err_probe(dev, PTR_ERR(gps->host_wake_gpio),
				     "failed to get host-wake GPIO\n");

	gps->vdd = devm_regulator_get_optional(dev, "vdd");
	if (IS_ERR(gps->vdd)) {
		ret = PTR_ERR(gps->vdd);
		if (ret != -ENODEV)
			return dev_err_probe(dev, ret, "failed to get vdd regulator\n");
		gps->vdd = NULL;
	}

	wakeup_capable = gps->host_wake_gpio &&
			 of_property_read_bool(dev->of_node, "wakeup-source");
	if (wakeup_capable)
		device_init_wakeup(dev, true);

	if (gps->host_wake_gpio) {
		irq = gpiod_to_irq(gps->host_wake_gpio);
		if (irq < 0) {
			ret = dev_err_probe(dev, irq,
					    "failed to map host-wake GPIO to IRQ\n");
			goto err_wakeup;
		}

		ret = devm_request_threaded_irq(dev, irq, NULL,
						m86_gps_host_wake_thread,
						IRQF_TRIGGER_RISING |
						IRQF_TRIGGER_FALLING |
						IRQF_ONESHOT |
						IRQF_NO_AUTOEN,
						"bcm47531-gps-host-wake", gps);
		if (ret) {
			dev_err(dev, "failed to request host-wake IRQ %d: %d\n",
				irq, ret);
			goto err_wakeup;
		}
		gps->host_wake_irq = irq;
	}

	platform_set_drvdata(pdev, gps);

	/* Create pwr attribute before misc_register so /sys/class/misc/gps/device/pwr is race-free. */
	ret = sysfs_create_group(&dev->kobj, &m86_gps_attr_group);
	if (ret) {
		dev_err(dev, "failed to create sysfs group: %d\n", ret);
		goto err_irq;
	}

	gps->miscdev.minor = MISC_DYNAMIC_MINOR;
	gps->miscdev.name = "gps";
	gps->miscdev.fops = &m86_gps_fops;
	gps->miscdev.parent = dev;

	ret = misc_register(&gps->miscdev);
	if (ret) {
		dev_err(dev, "failed to register /dev/gps misc device: %d\n", ret);
		goto err_sysfs;
	}

	dev_info(dev, "BCM47531 GPS ready (pwr=0, host_wake_irq=%d)\n",
		 gps->host_wake_irq);
	return 0;

err_sysfs:
	sysfs_remove_group(&dev->kobj, &m86_gps_attr_group);
err_irq:
	if (gps->host_wake_irq > 0)
		devm_free_irq(dev, gps->host_wake_irq, gps);
err_wakeup:
	if (wakeup_capable)
		device_init_wakeup(dev, false);
	return ret;
}

static void m86_gps_remove(struct platform_device *pdev)
{
	struct m86_gps_dev *gps = platform_get_drvdata(pdev);

	sysfs_remove_group(&pdev->dev.kobj, &m86_gps_attr_group);
	misc_deregister(&gps->miscdev);

	mutex_lock(&gps->lock);
	m86_gps_set_power_locked(gps, false);
	mutex_unlock(&gps->lock);

	if (gps->host_wake_irq > 0)
		devm_free_irq(&pdev->dev, gps->host_wake_irq, gps);

	device_init_wakeup(&pdev->dev, false);
}

static void m86_gps_shutdown(struct platform_device *pdev)
{
	struct m86_gps_dev *gps = platform_get_drvdata(pdev);

	if (!gps)
		return;

	mutex_lock(&gps->lock);
	m86_gps_set_power_locked(gps, false);
	mutex_unlock(&gps->lock);
}

static int m86_gps_suspend(struct device *dev)
{
	struct m86_gps_dev *gps = dev_get_drvdata(dev);
	int ret;

	mutex_lock(&gps->lock);
	if (gps->powered && gps->host_wake_irq > 0 && device_may_wakeup(dev)) {
		ret = enable_irq_wake(gps->host_wake_irq);
		if (ret)
			dev_warn(dev, "enable_irq_wake(%d) failed: %d\n",
				 gps->host_wake_irq, ret);
		else
			gps->irq_wake_enabled = true;
	}
	mutex_unlock(&gps->lock);

	return 0;
}

static int m86_gps_resume(struct device *dev)
{
	struct m86_gps_dev *gps = dev_get_drvdata(dev);

	mutex_lock(&gps->lock);
	if (gps->irq_wake_enabled) {
		disable_irq_wake(gps->host_wake_irq);
		gps->irq_wake_enabled = false;
	}
	mutex_unlock(&gps->lock);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(m86_gps_pm_ops, m86_gps_suspend, m86_gps_resume);

static const struct of_device_id m86_gps_of_match[] = {
	{ .compatible = "meizu,m86-bcm47531-gps" },
	{ .compatible = "broadcom,bcm47531-gps" },
	{ .compatible = "broadcom,bcm47531_gps" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, m86_gps_of_match);

static struct platform_driver m86_gps_driver = {
	.probe		= m86_gps_probe,
	.remove_new	= m86_gps_remove,
	.shutdown	= m86_gps_shutdown,
	.driver		= {
		.name			= "m86-bcm47531-gps",
		.of_match_table		= m86_gps_of_match,
		.pm			= pm_sleep_ptr(&m86_gps_pm_ops),
		.suppress_bind_attrs	= true,
	},
};
module_platform_driver(m86_gps_driver);

MODULE_AUTHOR("Meizu PRO 5 Android 17 Project");
MODULE_DESCRIPTION("Meizu PRO 5 Broadcom BCM47531 GNSS power and host-wake driver");
MODULE_LICENSE("GPL");
