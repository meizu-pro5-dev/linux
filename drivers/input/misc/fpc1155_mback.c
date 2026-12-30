// SPDX-License-Identifier: GPL-2.0-only
/*
 * Meizu PRO 5 (m86) FPC1155 mBack capacitive touch and TEE IRQ bridge driver.
 *
 * Provides Linux input events for mBack touch (KEY_BACK + BTN_TOUCH) while
 * preserving sysfs compatibility with Android TEE fingerprint hal (libfpc_tac.so).
 *
 * The fingerprint sensor SPI bus (SPI4 @ 0x14d70000) is declared secure-mode in
 * the vendor DT and owned by the TEE fpc_tee driver. Non-secure register access
 * (0x1c READ_INTERRUPT_WITH_CLEAR / 0x24 WAIT_FOR_FINGER_PRESENT) would require
 * touching TrustZone-exclusive SFRs, so this driver only bridges the gpa2-2 IRQ.
 * Finger-detect state remains pending TEE-mediated access (Phase 7).
 */

#include <linux/amba/bus.h>
#include <linux/clk.h>
#include <linux/cpufreq.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/init.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/soc/samsung/exynos7420-bus-qos.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pm_qos.h>
#include <linux/pm_runtime.h>
#include <linux/pm_wakeup.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/spi/spi.h>
#include <linux/workqueue.h>

/*
 * Match official Flyme 8 SPI4 source clock rate: 10.0 MHz (800 MHz bus0_pll /
 * 80 -> 5.0 MHz SPI clock after the SPI4 internal /2 prescaler).
 */
#define FPC_SPI_SRC_CLK_HZ	10000000UL

/*
 * Match official Flyme 8 fpc_irq 4-way 500 ms PM QoS boost on lock_freq:
 * Trustonic MobiCore (mc_fastcall / 0401.tlbin) is pinned to CPU 0 (Apollo
 * cluster0, policy0), so boosting policy0 to 1.5 GHz directly accelerates
 * TrustZone capture qualification and template matching alongside MIF/INT.
 */
#define FPC_BOOST_CPU0_KHZ	1500000
#define FPC_BOOST_CPU4_KHZ	1500000
#define FPC_BOOST_MIF_KHZ	1552000
#define FPC_BOOST_INT_KHZ	560000
#define FPC_BOOST_HOLD_MS	500

struct fpc1155_data {
	struct device *dev;
	struct device *pdma_dev;
	struct input_dev *input;
	struct gpio_desc *irq_gpio;
	struct gpio_desc *reset_gpio;
	struct regulator *vdd;
	struct clk *pclk;
	struct clk *sclk;
	int irq;

	struct mutex lock;
	bool clocks_enabled;
	bool wakeup_enabled;
	bool irq_wake_enabled;
	bool mback_input_enable;
	bool mback_nav_enable;

	/* 4-way CPU + MIF + INT PM QoS boost (500 ms hold) */
	struct device *bus_mif_dev;
	struct device *bus_int_dev;
	struct dev_pm_qos_request mif_qos_req;
	struct dev_pm_qos_request int_qos_req;
	struct freq_qos_request cpu0_qos_req;
	struct freq_qos_request cpu4_qos_req;
	bool mif_qos_active;
	bool int_qos_active;
	bool cpu0_qos_active;
	bool cpu4_qos_active;
	bool lock_freq_state;
	struct delayed_work boost_work;
};

static ssize_t irq_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct fpc1155_data *fpc = dev_get_drvdata(dev);
	int val = gpiod_get_value_cansleep(fpc->irq_gpio);

	return sysfs_emit(buf, "%d\n", val < 0 ? 0 : val);
}

static ssize_t irq_store(struct device *dev, struct device_attribute *attr,
			 const char *buf, size_t count)
{
	/* TEE TAC writes an IRQ ack; consume cleanly */
	return count;
}
static DEVICE_ATTR_RW(irq);

static ssize_t hw_reset_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "reset\n");
}

static ssize_t hw_reset_store(struct device *dev, struct device_attribute *attr,
			      const char *buf, size_t count)
{
	struct fpc1155_data *fpc = dev_get_drvdata(dev);

	if (fpc->reset_gpio) {
		gpiod_set_value_cansleep(fpc->reset_gpio, 0);
		msleep(5);
		gpiod_set_value_cansleep(fpc->reset_gpio, 1);
		msleep(10);
	}
	return count;
}
static DEVICE_ATTR_RW(hw_reset);

static ssize_t wakeup_enable_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct fpc1155_data *fpc = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", fpc->wakeup_enabled ? 1 : 0);
}

static ssize_t wakeup_enable_store(struct device *dev, struct device_attribute *attr,
				   const char *buf, size_t count)
{
	struct fpc1155_data *fpc = dev_get_drvdata(dev);
	bool enable;

	if (sysfs_streq(buf, "enable") || sysfs_streq(buf, "1"))
		enable = true;
	else if (sysfs_streq(buf, "disable") || sysfs_streq(buf, "0"))
		enable = false;
	else
		return -EINVAL;

	mutex_lock(&fpc->lock);
	/* Only record the request. enable_irq_wake() is paired with
	 * disable_irq_wake() in fpc1155_suspend()/resume(), so the wake depth
	 * cannot be incremented twice.
	 */
	fpc->wakeup_enabled = enable;
	mutex_unlock(&fpc->lock);

	return count;
}
static DEVICE_ATTR_RW(wakeup_enable);

static ssize_t clk_enable_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct fpc1155_data *fpc = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", fpc->clocks_enabled ? 1 : 0);
}

static ssize_t clk_enable_store(struct device *dev, struct device_attribute *attr,
				const char *buf, size_t count)
{
	struct fpc1155_data *fpc = dev_get_drvdata(dev);
	bool enable;
	int ret = 0;

	/*
	 * Flyme 8 lib_fpc_tac_shared.so writes 2-byte "11" to enable and "01"
	 * to disable; inspect buf[0] to support both 2-byte and 1-byte forms.
	 */
	if (!count)
		return -EINVAL;
	if (buf[0] == '1')
		enable = true;
	else if (buf[0] == '0')
		enable = false;
	else
		return -EINVAL;

	mutex_lock(&fpc->lock);
	if (enable && !fpc->clocks_enabled) {
		if (fpc->pdma_dev) {
			ret = pm_runtime_get_sync(fpc->pdma_dev);
			if (ret < 0) {
				pm_runtime_put_noidle(fpc->pdma_dev);
				dev_err(dev, "pdma1 pm_runtime_get_sync failed: %d\n", ret);
				goto out;
			}
			ret = 0;
		}
		if (fpc->sclk) {
			ret = clk_set_rate(fpc->sclk, FPC_SPI_SRC_CLK_HZ);
			if (ret)
				dev_warn(dev, "clk_set_rate(sclk, %lu) failed: %d\n",
					 FPC_SPI_SRC_CLK_HZ, ret);
		}
		if (fpc->pclk) {
			ret = clk_prepare_enable(fpc->pclk);
			if (ret) {
				if (fpc->pdma_dev)
					pm_runtime_put_sync(fpc->pdma_dev);
				goto out;
			}
		}
		if (fpc->sclk) {
			ret = clk_prepare_enable(fpc->sclk);
			if (ret) {
				if (fpc->pclk)
					clk_disable_unprepare(fpc->pclk);
				if (fpc->pdma_dev)
					pm_runtime_put_sync(fpc->pdma_dev);
				goto out;
			}
		}
		fpc->clocks_enabled = true;
	} else if (!enable && fpc->clocks_enabled) {
		if (fpc->sclk)
			clk_disable_unprepare(fpc->sclk);
		if (fpc->pclk)
			clk_disable_unprepare(fpc->pclk);
		if (fpc->pdma_dev)
			pm_runtime_put_sync(fpc->pdma_dev);
		fpc->clocks_enabled = false;
	}

out:
	mutex_unlock(&fpc->lock);
	return ret ? ret : count;
}
static DEVICE_ATTR_RW(clk_enable);

static void fpc1155_boost_release_locked(struct fpc1155_data *fpc)
{
	if (fpc->cpu0_qos_active) {
		freq_qos_remove_request(&fpc->cpu0_qos_req);
		fpc->cpu0_qos_active = false;
	}
	if (fpc->cpu4_qos_active) {
		freq_qos_remove_request(&fpc->cpu4_qos_req);
		fpc->cpu4_qos_active = false;
	}
	if (fpc->mif_qos_active) {
		exynos_bus_qos_remove_request(&fpc->mif_qos_req);
		fpc->mif_qos_active = false;
	}
	if (fpc->int_qos_active) {
		exynos_bus_qos_remove_request(&fpc->int_qos_req);
		fpc->int_qos_active = false;
	}
}

static void fpc1155_boost_work_fn(struct work_struct *work)
{
	struct fpc1155_data *fpc = container_of(work, struct fpc1155_data,
						boost_work.work);

	mutex_lock(&fpc->lock);
	fpc1155_boost_release_locked(fpc);
	mutex_unlock(&fpc->lock);
}

static void fpc1155_boost_acquire_locked(struct fpc1155_data *fpc)
{
	struct cpufreq_policy *policy;
	int ret;

	if (!fpc->cpu0_qos_active) {
		policy = cpufreq_cpu_get(0);
		if (policy) {
			ret = freq_qos_add_request(&policy->constraints,
						   &fpc->cpu0_qos_req,
						   FREQ_QOS_MIN,
						   FPC_BOOST_CPU0_KHZ);
			cpufreq_cpu_put(policy);
			if (ret >= 0)
				fpc->cpu0_qos_active = true;
		}
	}
	if (!fpc->cpu4_qos_active) {
		policy = cpufreq_cpu_get(4);
		if (policy) {
			ret = freq_qos_add_request(&policy->constraints,
						   &fpc->cpu4_qos_req,
						   FREQ_QOS_MIN,
						   FPC_BOOST_CPU4_KHZ);
			cpufreq_cpu_put(policy);
			if (ret >= 0)
				fpc->cpu4_qos_active = true;
		}
	}
	if (!fpc->mif_qos_active) {
		if (!fpc->bus_mif_dev)
			fpc->bus_mif_dev = exynos_bus_get_dev("bus-mif");
		if (fpc->bus_mif_dev) {
			ret = exynos_bus_qos_add_request(fpc->bus_mif_dev,
							 &fpc->mif_qos_req,
							 FPC_BOOST_MIF_KHZ);
			if (ret >= 0)
				fpc->mif_qos_active = true;
		}
	}
	if (!fpc->int_qos_active) {
		if (!fpc->bus_int_dev)
			fpc->bus_int_dev = exynos_bus_get_dev("bus-int");
		if (fpc->bus_int_dev) {
			ret = exynos_bus_qos_add_request(fpc->bus_int_dev,
							 &fpc->int_qos_req,
							 FPC_BOOST_INT_KHZ);
			if (ret >= 0)
				fpc->int_qos_active = true;
		}
	}

	mod_delayed_work(system_wq, &fpc->boost_work,
			 msecs_to_jiffies(FPC_BOOST_HOLD_MS));
}

static ssize_t lock_freq_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct fpc1155_data *fpc = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", fpc->lock_freq_state ? 1 : 0);
}

static ssize_t lock_freq_store(struct device *dev, struct device_attribute *attr,
			       const char *buf, size_t count)
{
	struct fpc1155_data *fpc = dev_get_drvdata(dev);
	bool lock;

	if (sysfs_streq(buf, "lock") || sysfs_streq(buf, "1"))
		lock = true;
	else if (sysfs_streq(buf, "unlock") || sysfs_streq(buf, "0"))
		lock = false;
	else
		return -EINVAL;

	mutex_lock(&fpc->lock);
	fpc->lock_freq_state = lock;
	if (lock)
		fpc1155_boost_acquire_locked(fpc);
	/*
	 * Match official Flyme 8 fpc_irq: "unlock" only clears lock_freq_state
	 * and lets the 500 ms hold expire naturally so boost spans capture ->
	 * identify -> update_template -> display unblank without dipping.
	 */
	mutex_unlock(&fpc->lock);

	return count;
}
static DEVICE_ATTR_RW(lock_freq);

static ssize_t mback_input_enable_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct fpc1155_data *fpc = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", fpc->mback_input_enable ? 1 : 0);
}

static ssize_t mback_input_enable_store(struct device *dev, struct device_attribute *attr,
					const char *buf, size_t count)
{
	struct fpc1155_data *fpc = dev_get_drvdata(dev);
	bool enable;
	int ret = kstrtobool(buf, &enable);

	if (ret)
		return ret;

	fpc->mback_input_enable = enable;
	return count;
}
static DEVICE_ATTR_RW(mback_input_enable);

static ssize_t mback_nav_enable_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct fpc1155_data *fpc = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", fpc->mback_nav_enable ? 1 : 0);
}

static ssize_t mback_nav_enable_store(struct device *dev, struct device_attribute *attr,
				      const char *buf, size_t count)
{
	struct fpc1155_data *fpc = dev_get_drvdata(dev);
	bool enable;
	int ret = kstrtobool(buf, &enable);

	if (ret)
		return ret;

	fpc->mback_nav_enable = enable;
	return count;
}
static DEVICE_ATTR_RW(mback_nav_enable);

static struct attribute *fpc1155_attrs[] = {
	&dev_attr_irq.attr,
	&dev_attr_hw_reset.attr,
	&dev_attr_wakeup_enable.attr,
	&dev_attr_clk_enable.attr,
	&dev_attr_lock_freq.attr,
	&dev_attr_mback_input_enable.attr,
	&dev_attr_mback_nav_enable.attr,
	NULL,
};
ATTRIBUTE_GROUPS(fpc1155);

static irqreturn_t fpc1155_irq_thread(int irq, void *data)
{
	struct fpc1155_data *fpc = data;
	int val = gpiod_get_value_cansleep(fpc->irq_gpio);

	if (fpc->wakeup_enabled)
		pm_wakeup_event(fpc->dev, 1500);

	sysfs_notify(&fpc->dev->kobj, NULL, "irq");

	if (fpc->mback_input_enable && fpc->input) {
		input_report_key(fpc->input, KEY_BACK, val);
		input_report_key(fpc->input, BTN_TOUCH, val);
		input_sync(fpc->input);
	}

	return IRQ_HANDLED;
}

static void fpc1155_put_pdma_dev(void *data)
{
	put_device(data);
}

static void fpc1155_disable_vdd(void *data)
{
	regulator_disable(data);
}

static int fpc1155_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct device_node *pdma_np;
	struct fpc1155_data *fpc;
	int ret;

	fpc = devm_kzalloc(dev, sizeof(*fpc), GFP_KERNEL);
	if (!fpc)
		return -ENOMEM;

	fpc->dev = dev;
	mutex_init(&fpc->lock);
	INIT_DELAYED_WORK(&fpc->boost_work, fpc1155_boost_work_fn);
	/*
	 * Keep raw kernel IRQ-to-KEY_BACK disabled by default once TEE Fingerprint
	 * HAL owns /dev/uinput mBack navigation so enrollment/auth touches do not
	 * spam KEY_BACK. Userspace IKeyDisabler controls mback_nav_enable instead.
	 */
	fpc->mback_input_enable = false;
	fpc->mback_nav_enable = true;

	spi_set_drvdata(spi, fpc);

	/* Resolve AMBA PDMA1 (10eb0000.dma-controller) for Secure SPI4 DMA PM */
	pdma_np = of_parse_phandle(dev->of_node, "pdma", 0);
	if (pdma_np) {
		fpc->pdma_dev = bus_find_device_by_of_node(&amba_bustype, pdma_np);
		of_node_put(pdma_np);
	}
	if (!fpc->pdma_dev)
		fpc->pdma_dev = bus_find_device_by_name(&amba_bustype, NULL,
							"10eb0000.dma-controller");
	if (fpc->pdma_dev) {
		ret = devm_add_action_or_reset(dev, fpc1155_put_pdma_dev, fpc->pdma_dev);
		if (ret)
			return ret;
	} else {
		dev_warn(dev, "pdma1 AMBA device not found; secure SPI4 DMA PM inactive\n");
	}

	/* Clocks (pclk, sclk) */
	fpc->pclk = devm_clk_get_optional(dev, "pclk");
	if (IS_ERR(fpc->pclk))
		return PTR_ERR(fpc->pclk);

	fpc->sclk = devm_clk_get_optional(dev, "sclk");
	if (IS_ERR(fpc->sclk))
		return PTR_ERR(fpc->sclk);

	/* VDD regulator (1.8V) */
	fpc->vdd = devm_regulator_get_optional(dev, "vdd");
	if (!IS_ERR(fpc->vdd)) {
		ret = regulator_enable(fpc->vdd);
		if (ret) {
			dev_warn(dev, "failed to enable vdd regulator: %d\n", ret);
			fpc->vdd = NULL;
		} else {
			ret = devm_add_action_or_reset(dev, fpc1155_disable_vdd, fpc->vdd);
			if (ret)
				return ret;
		}
	} else {
		fpc->vdd = NULL;
	}

	/* Reset GPIO */
	fpc->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(fpc->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(fpc->reset_gpio), "failed to get reset-gpio\n");

	/* Hardware reset sequence: low for 5ms, high for 10ms */
	if (fpc->reset_gpio) {
		gpiod_set_value_cansleep(fpc->reset_gpio, 0);
		msleep(5);
		gpiod_set_value_cansleep(fpc->reset_gpio, 1);
		msleep(10);
	}

	/* IRQ GPIO */
	fpc->irq_gpio = devm_gpiod_get(dev, "irq", GPIOD_IN);
	if (IS_ERR(fpc->irq_gpio))
		return dev_err_probe(dev, PTR_ERR(fpc->irq_gpio), "failed to get irq-gpio\n");

	fpc->irq = gpiod_to_irq(fpc->irq_gpio);
	if (fpc->irq < 0)
		return dev_err_probe(dev, fpc->irq, "failed to get irq from gpio\n");

	/* Input device */
	fpc->input = devm_input_allocate_device(dev);
	if (!fpc->input)
		return -ENOMEM;

	fpc->input->name = "fpc1155-mback";
	input_set_capability(fpc->input, EV_KEY, KEY_BACK);
	input_set_capability(fpc->input, EV_KEY, BTN_TOUCH);

	ret = input_register_device(fpc->input);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register input device\n");

	device_init_wakeup(dev, true);
	/* Arm mBack wake by default; userspace may opt out via wakeup_enable. */
	fpc->wakeup_enabled = true;

	ret = devm_request_threaded_irq(dev, fpc->irq, NULL, fpc1155_irq_thread,
					IRQF_TRIGGER_RISING | IRQF_ONESHOT,
					"fpc1155-mback", fpc);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request irq\n");

	dev_info(dev, "FPC1155 TEE SPI4 IRQ bridge probed (pdma1=%s)\n",
		 fpc->pdma_dev ? dev_name(fpc->pdma_dev) : "none");
	return 0;
}

static int fpc1155_suspend(struct device *dev)
{
	struct fpc1155_data *fpc = dev_get_drvdata(dev);

	cancel_delayed_work_sync(&fpc->boost_work);

	mutex_lock(&fpc->lock);
	fpc1155_boost_release_locked(fpc);
	if (fpc->wakeup_enabled && device_may_wakeup(dev) &&
	    !fpc->irq_wake_enabled) {
		if (!enable_irq_wake(fpc->irq))
			fpc->irq_wake_enabled = true;
	}
	mutex_unlock(&fpc->lock);
	return 0;
}

static int fpc1155_resume(struct device *dev)
{
	struct fpc1155_data *fpc = dev_get_drvdata(dev);

	mutex_lock(&fpc->lock);
	if (fpc->irq_wake_enabled) {
		disable_irq_wake(fpc->irq);
		fpc->irq_wake_enabled = false;
	}
	mutex_unlock(&fpc->lock);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(fpc1155_pm_ops, fpc1155_suspend,
				fpc1155_resume);

static void fpc1155_remove(struct spi_device *spi)
{
	struct fpc1155_data *fpc = spi_get_drvdata(spi);

	cancel_delayed_work_sync(&fpc->boost_work);

	mutex_lock(&fpc->lock);
	fpc1155_boost_release_locked(fpc);
	mutex_unlock(&fpc->lock);

	if (fpc->irq_wake_enabled) {
		disable_irq_wake(fpc->irq);
		fpc->irq_wake_enabled = false;
	}

	if (fpc->clocks_enabled) {
		if (fpc->sclk)
			clk_disable_unprepare(fpc->sclk);
		if (fpc->pclk)
			clk_disable_unprepare(fpc->pclk);
		if (fpc->pdma_dev)
			pm_runtime_put_sync(fpc->pdma_dev);
		fpc->clocks_enabled = false;
	}
}

static const struct spi_device_id fpc1155_spi_ids[] = {
	{ "fpc_irq", 0 },
	{ "m86-fpc1155", 0 },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(spi, fpc1155_spi_ids);

static const struct of_device_id fpc1155_of_match[] = {
	{ .compatible = "fpc,fpc_irq" },
	{ .compatible = "meizu,m86-fpc1155" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, fpc1155_of_match);

static struct spi_driver fpc1155_driver = {
	.probe = fpc1155_probe,
	.remove = fpc1155_remove,
	.id_table = fpc1155_spi_ids,
	.driver = {
		.name = "fpc_irq",
		.of_match_table = fpc1155_of_match,
		.dev_groups = fpc1155_groups,
		.pm = pm_sleep_ptr(&fpc1155_pm_ops),
	},
};
module_spi_driver(fpc1155_driver);

MODULE_AUTHOR("Antigravity Meizu Mainline Team");
MODULE_DESCRIPTION("Meizu PRO 5 FPC1155 mBack touch and TEE IRQ bridge driver");
MODULE_LICENSE("GPL");
