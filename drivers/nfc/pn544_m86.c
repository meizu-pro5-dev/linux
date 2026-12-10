// SPDX-License-Identifier: GPL-2.0-only
/*
 * Meizu PRO 5 (m86) NXP PN544/PN547/PN548 raw I2C character device driver
 *
 * Exposes /dev/pn544 for userspace NCI stacks (e.g. Android hardware/nxp/nfc)
 * without requiring the in-kernel net/nfc subsystem.
 */

#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/ioctl.h>
#include <linux/irq.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pm.h>
#include <linux/pm_wakeup.h>
#include <linux/poll.h>
#include <linux/regulator/consumer.h>
#include <linux/spinlock.h>
#include <linux/uaccess.h>
#include <linux/wait.h>

#define PN544_MAX_BUFFER_SIZE		512
#define PN544_WAKE_HOLD_MS		500

#define PN544_MAGIC			0xE9
/*
 * PN544/PN547/PN548 power control ioctl.
 * Accept both long (legacy/stock pn547_i2c_driver.c) and u32 (Android 17
 * hardware/nxp/nfc NfccI2cTransport.h) encodings.
 *
 * arg values (NfccResetType):
 *   0: power off (VEN=0, FW_DL=0)
 *   1: power on (VEN=1, FW_DL=0)
 *   2: power on in firmware download mode (FW_DL=1, VEN toggle)
 *   5: power reset (FW_DL=0, VEN 0 -> 1)
 *   6: deassert firmware download GPIO (FW_DL=0)
 */
#define PN544_SET_PWR			_IOW(PN544_MAGIC, 0x01, long)
#define PN544_SET_PWR_U32		_IOW(PN544_MAGIC, 0x01, u32)

#define PN544_PWR_OFF			0
#define PN544_PWR_ON			1
#define PN544_PWR_FW_DL			2
#define PN544_PWR_RESET			5
#define PN544_PWR_FW_GPIO_LOW		6

struct pn544_m86 {
	struct i2c_client *client;
	struct miscdevice miscdev;

	struct gpio_desc *ven_gpiod;
	struct gpio_desc *fw_gpiod;
	struct gpio_desc *irq_gpiod;

	struct mutex read_mutex;
	struct mutex write_mutex;
	struct mutex pwr_mutex;

	wait_queue_head_t read_wq;
	spinlock_t irq_lock;
	bool irq_enabled;
	bool irq_fired;
	bool ven_enabled;
	bool irq_wake_enabled;

	u8 *rx_buf;
	u8 *tx_buf;
};

static void pn544_disable_irq_nosync(struct pn544_m86 *pn)
{
	unsigned long flags;

	spin_lock_irqsave(&pn->irq_lock, flags);
	if (pn->irq_enabled) {
		disable_irq_nosync(pn->client->irq);
		pn->irq_enabled = false;
	}
	spin_unlock_irqrestore(&pn->irq_lock, flags);
}

static void pn544_enable_irq(struct pn544_m86 *pn)
{
	unsigned long flags;

	spin_lock_irqsave(&pn->irq_lock, flags);
	if (!pn->irq_enabled) {
		pn->irq_enabled = true;
		enable_irq(pn->client->irq);
	}
	spin_unlock_irqrestore(&pn->irq_lock, flags);
}

static bool pn544_irq_line_active(struct pn544_m86 *pn)
{
	bool level = false;

	if (pn->irq_gpiod)
		return gpiod_get_value_cansleep(pn->irq_gpiod) > 0;

	if (!irq_get_irqchip_state(pn->client->irq, IRQCHIP_STATE_LINE_LEVEL,
				   &level))
		return level;

	return READ_ONCE(pn->irq_fired);
}

static irqreturn_t pn544_irq_handler(int irq, void *dev_id)
{
	struct pn544_m86 *pn = dev_id;
	unsigned long flags;

	spin_lock_irqsave(&pn->irq_lock, flags);
	if (pn->irq_enabled) {
		disable_irq_nosync(pn->client->irq);
		pn->irq_enabled = false;
	}
	pn->irq_fired = true;
	spin_unlock_irqrestore(&pn->irq_lock, flags);

	if (READ_ONCE(pn->ven_enabled))
		pm_wakeup_event(&pn->client->dev, PN544_WAKE_HOLD_MS);

	wake_up(&pn->read_wq);
	return IRQ_HANDLED;
}

static int pn544_open(struct inode *inode, struct file *filp)
{
	struct pn544_m86 *pn = container_of(filp->private_data,
					    struct pn544_m86, miscdev);

	filp->private_data = pn;
	return 0;
}

static ssize_t pn544_read(struct file *filp, char __user *buf,
			  size_t count, loff_t *offset)
{
	struct pn544_m86 *pn = filp->private_data;
	unsigned long flags;
	int ret;

	if (!count)
		return 0;
	if (count > PN544_MAX_BUFFER_SIZE)
		count = PN544_MAX_BUFFER_SIZE;

	ret = mutex_lock_interruptible(&pn->read_mutex);
	if (ret)
		return ret;

	if (!pn544_irq_line_active(pn)) {
		if (filp->f_flags & O_NONBLOCK) {
			ret = -EAGAIN;
			goto out_unlock;
		}

		for (;;) {
			spin_lock_irqsave(&pn->irq_lock, flags);
			pn->irq_fired = false;
			if (!pn->irq_enabled) {
				pn->irq_enabled = true;
				enable_irq(pn->client->irq);
			}
			spin_unlock_irqrestore(&pn->irq_lock, flags);

			ret = wait_event_interruptible(pn->read_wq,
						       READ_ONCE(pn->irq_fired));
			pn544_disable_irq_nosync(pn);
			if (ret)
				goto out_unlock;

			if (!pn->irq_gpiod ||
			    gpiod_get_value_cansleep(pn->irq_gpiod) > 0)
				break;
		}
	}

	spin_lock_irqsave(&pn->irq_lock, flags);
	pn->irq_fired = false;
	spin_unlock_irqrestore(&pn->irq_lock, flags);

	ret = i2c_master_recv(pn->client, pn->rx_buf, count);
	if (ret < 0) {
		dev_err_ratelimited(&pn->client->dev,
				    "i2c_master_recv failed: %d\n", ret);
		goto out_unlock;
	}
	if (ret > count) {
		ret = -EIO;
		goto out_unlock;
	}

	/* PN548 requires ~1 ms turnaround between consecutive I2C transfers. */
	usleep_range(1000, 1200);

	if (copy_to_user(buf, pn->rx_buf, ret)) {
		ret = -EFAULT;
		goto out_unlock;
	}

out_unlock:
	mutex_unlock(&pn->read_mutex);
	return ret;
}

static ssize_t pn544_write(struct file *filp, const char __user *buf,
			   size_t count, loff_t *offset)
{
	struct pn544_m86 *pn = filp->private_data;
	int ret;

	if (!count)
		return 0;
	if (count > PN544_MAX_BUFFER_SIZE)
		count = PN544_MAX_BUFFER_SIZE;

	ret = mutex_lock_interruptible(&pn->write_mutex);
	if (ret)
		return ret;

	if (copy_from_user(pn->tx_buf, buf, count)) {
		ret = -EFAULT;
		goto out_unlock;
	}

	ret = i2c_master_send(pn->client, pn->tx_buf, count);
	if (ret != count) {
		dev_err_ratelimited(&pn->client->dev,
				    "i2c_master_send returned %d (expected %zu)\n",
				    ret, count);
		ret = ret < 0 ? ret : -EIO;
		goto out_unlock;
	}

	/* PN548 requires ~1 ms turnaround between consecutive I2C transfers. */
	usleep_range(1000, 1200);

out_unlock:
	mutex_unlock(&pn->write_mutex);
	return ret;
}

static __poll_t pn544_poll(struct file *filp, poll_table *wait)
{
	struct pn544_m86 *pn = filp->private_data;
	__poll_t mask = 0;

	poll_wait(filp, &pn->read_wq, wait);

	if (pn544_irq_line_active(pn))
		mask |= EPOLLIN | EPOLLRDNORM;
	else
		pn544_enable_irq(pn);

	return mask;
}

static void pn544_clear_irq_fired(struct pn544_m86 *pn)
{
	unsigned long flags;

	spin_lock_irqsave(&pn->irq_lock, flags);
	pn->irq_fired = false;
	spin_unlock_irqrestore(&pn->irq_lock, flags);
}

static void pn544_quiesce_irq(struct pn544_m86 *pn)
{
	pn544_disable_irq_nosync(pn);
	synchronize_irq(pn->client->irq);
	pn544_clear_irq_fired(pn);
}

static long pn544_ioctl(struct file *filp, unsigned int cmd, unsigned long arg)
{
	struct pn544_m86 *pn = filp->private_data;
	int ret = 0;

	if (cmd != PN544_SET_PWR && cmd != PN544_SET_PWR_U32)
		return -ENOTTY;

	mutex_lock(&pn->pwr_mutex);
	switch (arg) {
	case PN544_PWR_OFF:
		dev_dbg(&pn->client->dev, "power off\n");
		pn544_disable_irq_nosync(pn);
		gpiod_set_value_cansleep(pn->fw_gpiod, 0);
		gpiod_set_value_cansleep(pn->ven_gpiod, 0);
		WRITE_ONCE(pn->ven_enabled, false);
		synchronize_irq(pn->client->irq);
		pn544_clear_irq_fired(pn);
		msleep(100);
		break;

	case PN544_PWR_ON:
		dev_dbg(&pn->client->dev, "power on\n");
		pn544_quiesce_irq(pn);
		gpiod_set_value_cansleep(pn->fw_gpiod, 0);
		gpiod_set_value_cansleep(pn->ven_gpiod, 1);
		WRITE_ONCE(pn->ven_enabled, true);
		msleep(100);
		if (waitqueue_active(&pn->read_wq))
			pn544_enable_irq(pn);
		break;

	case PN544_PWR_FW_DL:
		dev_info(&pn->client->dev, "power on in firmware download mode\n");
		pn544_quiesce_irq(pn);
		gpiod_set_value_cansleep(pn->ven_gpiod, 1);
		msleep(20);
		gpiod_set_value_cansleep(pn->fw_gpiod, 1);
		msleep(20);
		gpiod_set_value_cansleep(pn->ven_gpiod, 0);
		msleep(100);
		pn544_quiesce_irq(pn);
		gpiod_set_value_cansleep(pn->ven_gpiod, 1);
		WRITE_ONCE(pn->ven_enabled, true);
		msleep(20);
		if (waitqueue_active(&pn->read_wq))
			pn544_enable_irq(pn);
		break;

	case PN544_PWR_RESET:
		dev_dbg(&pn->client->dev, "power reset\n");
		pn544_quiesce_irq(pn);
		gpiod_set_value_cansleep(pn->fw_gpiod, 0);
		gpiod_set_value_cansleep(pn->ven_gpiod, 0);
		msleep(20);
		pn544_quiesce_irq(pn);
		gpiod_set_value_cansleep(pn->ven_gpiod, 1);
		WRITE_ONCE(pn->ven_enabled, true);
		msleep(50);
		if (waitqueue_active(&pn->read_wq))
			pn544_enable_irq(pn);
		break;

	case PN544_PWR_FW_GPIO_LOW:
		dev_dbg(&pn->client->dev, "firmware gpio low\n");
		gpiod_set_value_cansleep(pn->fw_gpiod, 0);
		break;

	default:
		dev_warn(&pn->client->dev, "unsupported PN544_SET_PWR arg %lu\n",
			 arg);
		ret = -EINVAL;
		break;
	}
	mutex_unlock(&pn->pwr_mutex);

	return ret;
}

static const struct file_operations pn544_fops = {
	.owner = THIS_MODULE,
	.llseek = no_llseek,
	.open = pn544_open,
	.read = pn544_read,
	.write = pn544_write,
	.poll = pn544_poll,
	.unlocked_ioctl = pn544_ioctl,
	.compat_ioctl = pn544_ioctl,
};

static int pn544_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct pn544_m86 *pn;
	unsigned long irqflags;
	int ret;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C))
		return -ENODEV;

	if (client->irq <= 0)
		return dev_err_probe(dev, -EINVAL, "NFC IRQ missing\n");

	pn = devm_kzalloc(dev, sizeof(*pn), GFP_KERNEL);
	if (!pn)
		return -ENOMEM;

	pn->rx_buf = devm_kzalloc(dev, PN544_MAX_BUFFER_SIZE, GFP_KERNEL);
	pn->tx_buf = devm_kzalloc(dev, PN544_MAX_BUFFER_SIZE, GFP_KERNEL);
	if (!pn->rx_buf || !pn->tx_buf)
		return -ENOMEM;

	pn->client = client;
	init_waitqueue_head(&pn->read_wq);
	mutex_init(&pn->read_mutex);
	mutex_init(&pn->write_mutex);
	mutex_init(&pn->pwr_mutex);
	spin_lock_init(&pn->irq_lock);

	ret = devm_regulator_get_enable_optional(dev, "vdd");
	if (ret && ret != -ENODEV)
		return dev_err_probe(dev, ret, "failed to enable vdd supply\n");

	pn->ven_gpiod = devm_gpiod_get_optional(dev, "ven", GPIOD_OUT_LOW);
	if (IS_ERR(pn->ven_gpiod))
		return dev_err_probe(dev, PTR_ERR(pn->ven_gpiod),
				     "failed to get ven GPIO\n");
	if (!pn->ven_gpiod) {
		pn->ven_gpiod = devm_gpiod_get(dev, "enable", GPIOD_OUT_LOW);
		if (IS_ERR(pn->ven_gpiod))
			return dev_err_probe(dev, PTR_ERR(pn->ven_gpiod),
					     "failed to get enable/ven GPIO\n");
	}

	pn->fw_gpiod = devm_gpiod_get(dev, "firmware", GPIOD_OUT_LOW);
	if (IS_ERR(pn->fw_gpiod))
		return dev_err_probe(dev, PTR_ERR(pn->fw_gpiod),
				     "failed to get firmware GPIO\n");

	pn->irq_gpiod = devm_gpiod_get_optional(dev, "irq", GPIOD_IN);
	if (IS_ERR(pn->irq_gpiod))
		return dev_err_probe(dev, PTR_ERR(pn->irq_gpiod),
				     "failed to get optional irq GPIO\n");

	irqflags = irq_get_trigger_type(client->irq);
	if (!irqflags)
		irqflags = IRQF_TRIGGER_HIGH;

	ret = devm_request_irq(dev, client->irq, pn544_irq_handler,
			       irqflags | IRQF_NO_AUTOEN, "pn544-m86", pn);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request NFC IRQ\n");

	pn->miscdev.minor = MISC_DYNAMIC_MINOR;
	pn->miscdev.name = "pn544";
	pn->miscdev.fops = &pn544_fops;
	pn->miscdev.parent = dev;

	ret = misc_register(&pn->miscdev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register /dev/pn544\n");

	device_init_wakeup(dev, true);
	i2c_set_clientdata(client, pn);

	dev_info(dev, "registered /dev/pn544 (irq %d)\n", client->irq);
	return 0;
}

static void pn544_remove(struct i2c_client *client)
{
	struct pn544_m86 *pn = i2c_get_clientdata(client);

	misc_deregister(&pn->miscdev);

	mutex_lock(&pn->pwr_mutex);
	if (pn->irq_wake_enabled) {
		disable_irq_wake(client->irq);
		pn->irq_wake_enabled = false;
	}
	pn544_disable_irq_nosync(pn);
	gpiod_set_value_cansleep(pn->fw_gpiod, 0);
	gpiod_set_value_cansleep(pn->ven_gpiod, 0);
	WRITE_ONCE(pn->ven_enabled, false);
	mutex_unlock(&pn->pwr_mutex);

	synchronize_irq(client->irq);
	device_init_wakeup(&client->dev, false);
}

static int pn544_suspend(struct device *dev)
{
	struct pn544_m86 *pn = dev_get_drvdata(dev);

	mutex_lock(&pn->pwr_mutex);
	if (pn->ven_enabled && device_may_wakeup(dev) && !pn->irq_wake_enabled) {
		if (!enable_irq_wake(pn->client->irq))
			pn->irq_wake_enabled = true;
		else
			dev_warn(dev, "failed to enable NFC wake IRQ\n");
	}
	mutex_unlock(&pn->pwr_mutex);

	return 0;
}

static int pn544_resume(struct device *dev)
{
	struct pn544_m86 *pn = dev_get_drvdata(dev);

	mutex_lock(&pn->pwr_mutex);
	if (pn->irq_wake_enabled) {
		disable_irq_wake(pn->client->irq);
		pn->irq_wake_enabled = false;
	}
	mutex_unlock(&pn->pwr_mutex);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(pn544_pm_ops, pn544_suspend, pn544_resume);

static const struct of_device_id pn544_of_match[] = {
	{ .compatible = "nxp,pn544-m86" },
	{ }
};
MODULE_DEVICE_TABLE(of, pn544_of_match);

static const struct i2c_device_id pn544_id_table[] = {
	{ "pn544-m86", 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, pn544_id_table);

static struct i2c_driver pn544_driver = {
	.driver = {
		.name = "pn544-m86",
		.of_match_table = pn544_of_match,
		.pm = pm_sleep_ptr(&pn544_pm_ops),
	},
	.probe = pn544_probe,
	.remove = pn544_remove,
	.id_table = pn544_id_table,
};
module_i2c_driver(pn544_driver);

MODULE_DESCRIPTION("Meizu PRO 5 NXP PN544/PN548 raw I2C char driver");
MODULE_LICENSE("GPL");
