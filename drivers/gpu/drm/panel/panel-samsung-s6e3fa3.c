// SPDX-License-Identifier: GPL-2.0-only
/* Meizu PRO 5 S6E3FA3. Sequence from meizuosc/m576 ubuntu 5a0c442. */
#include <linux/atomic.h>
#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/kstrtox.h>
#include <linux/m86-panel-info.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/regulator/consumer.h>
#include <linux/sysfs.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>

static atomic_t m86_panel_glass_state = ATOMIC_INIT(-ENODEV);
static BLOCKING_NOTIFIER_HEAD(m86_panel_notifier_list);

int m86_panel_is_white_glass(void)
{
	return atomic_read(&m86_panel_glass_state);
}
EXPORT_SYMBOL_GPL(m86_panel_is_white_glass);

int m86_panel_register_notifier(struct notifier_block *nb)
{
	return blocking_notifier_chain_register(&m86_panel_notifier_list, nb);
}
EXPORT_SYMBOL_GPL(m86_panel_register_notifier);

int m86_panel_unregister_notifier(struct notifier_block *nb)
{
	return blocking_notifier_chain_unregister(&m86_panel_notifier_list, nb);
}
EXPORT_SYMBOL_GPL(m86_panel_unregister_notifier);

#define S6E3FA3_NORMAL_MAX_BRIGHTNESS	255
#define S6E3FA3_HBM_MAX_BRIGHTNESS	300
#define S6E3FA3_DEFAULT_BRIGHTNESS	68

struct m86_panel {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct gpio_desc *reset;
	struct regulator_bulk_data supplies[2];
	struct backlight_device *backlight;
	struct mutex lock;
	u8 lcd_id[3];
	u8 last_rddpm;
	u8 acl;
	u8 hw_brightness;
	bool prepared;
	bool id_valid;
	bool rddpm_checked;
	bool hw_brightness_valid;
	bool hbm_manual;
	bool hbm_auto;
	bool hw_hbm;
};

static inline struct m86_panel *to_m86(struct drm_panel *p)
{
	return container_of(p, struct m86_panel, panel);
}

static int m86_set_hw_hbm_locked(struct m86_panel *p, bool enable)
{
	u8 cmd[] = { 0x53, enable ? 0xe0 : 0x20 };
	int ret;

	if (!p->prepared || p->hw_hbm == enable)
		return 0;

	ret = mipi_dsi_dcs_write_buffer(p->dsi, cmd, sizeof(cmd));
	if (ret < 0)
		return ret;

	p->hw_hbm = enable;
	return 0;
}

static int m86_set_hw_brightness_locked(struct m86_panel *p, u8 level)
{
	u8 data[] = { 0x51, level };
	int ret;

	if (!p->prepared || (p->hw_brightness_valid && p->hw_brightness == level))
		return 0;

	ret = mipi_dsi_dcs_write_buffer(p->dsi, data, sizeof(data));
	if (ret < 0)
		return ret;

	p->hw_brightness = level;
	p->hw_brightness_valid = true;
	return 0;
}

static int m86_brightness(struct backlight_device *bl)
{
	struct m86_panel *p = bl_get_data(bl);
	int level = backlight_get_brightness(bl);
	bool want_auto_hbm;
	bool eff_hbm;
	u8 hw_level;
	int ret = 0;

	if (level < 0)
		level = 0;
	else if (level > S6E3FA3_HBM_MAX_BRIGHTNESS)
		level = S6E3FA3_HBM_MAX_BRIGHTNESS;

	want_auto_hbm = level > S6E3FA3_NORMAL_MAX_BRIGHTNESS;
	hw_level = want_auto_hbm ? S6E3FA3_NORMAL_MAX_BRIGHTNESS : (u8)level;

	mutex_lock(&p->lock);
	eff_hbm = want_auto_hbm || p->hbm_manual;
	if (p->prepared) {
		if (eff_hbm) {
			ret = m86_set_hw_brightness_locked(p, hw_level);
			if (!ret)
				ret = m86_set_hw_hbm_locked(p, true);
		} else {
			ret = m86_set_hw_hbm_locked(p, false);
			if (!ret)
				ret = m86_set_hw_brightness_locked(p, hw_level);
		}
	}
	if (!ret)
		p->hbm_auto = want_auto_hbm;
	mutex_unlock(&p->lock);
	return ret < 0 ? -EIO : 0;
}

static const struct backlight_ops m86_bl_ops = {
	.options = BL_CORE_SUSPENDRESUME,
	.update_status = m86_brightness,
};

struct m86_cmd {
	u8 data[3];
	u8 length, delay;
	bool generic;
};

static const struct m86_cmd init_cmds[] = {
	{ { 0xf0, 0x5a, 0x5a }, 3, 0, true },
	{ { 0x11 }, 1, 20 },
	{ { 0xf9, 0x12 }, 2, 0 },
	{ { 0xf0, 0xa5, 0xa5 }, 3, 0, true },
	{ { 0x35, 0x00 }, 2, 20 },
	{ { 0xfc, 0x5a, 0x5a }, 3, 0, true },
	{ { 0xb0, 0x1e }, 2, 0 },
	{ { 0xfd, 0x94 }, 2, 0 },
	{ { 0xfc, 0xa5, 0xa5 }, 3, 0, true },
	{ { 0x53, 0x20 }, 2, 0 },
	{ { 0x51, 0x00 }, 2, 80 },
	{ { 0x55, 0x00 }, 2, 10 },
};

static int m86_prepare(struct drm_panel *panel)
{
	struct m86_panel *p = to_m86(panel);
	int ret, i;

	mutex_lock(&p->lock);
	if (p->prepared) {
		mutex_unlock(&p->lock);
		return 0;
	}
	ret = regulator_bulk_enable(2, p->supplies);
	if (ret) {
		mutex_unlock(&p->lock);
		return ret;
	}
	/* Kick touchscreen wake in parallel with ~155 ms OLED reset + sleep-out. */
	blocking_notifier_call_chain(&m86_panel_notifier_list,
				     M86_PANEL_EVENT_EARLY_PREPARE, NULL);
	gpiod_set_value_cansleep(p->reset, 0);
	usleep_range(5000, 6000);
	gpiod_set_value_cansleep(p->reset, 1);
	usleep_range(5000, 6000);
	gpiod_set_value_cansleep(p->reset, 0);
	usleep_range(10000, 11000);
	for (i = 0; i < ARRAY_SIZE(init_cmds); i++) {
		const struct m86_cmd *c = &init_cmds[i];
		u8 buf[3];

		memcpy(buf, c->data, c->length);
		if (!c->generic && c->length == 2) {
			if (buf[0] == 0x53)
				buf[1] = p->hbm_manual ? 0xe0 : 0x20;
			else if (buf[0] == 0x55)
				buf[1] = p->acl;
		}

		ret = c->generic ? mipi_dsi_generic_write(p->dsi, buf, c->length) :
				   mipi_dsi_dcs_write_buffer(p->dsi, buf, c->length);
		if (ret < 0)
			goto fail;
		if (c->delay)
			msleep(c->delay);
	}
	p->hw_hbm = p->hbm_manual;
	p->hw_brightness = 0;
	p->hw_brightness_valid = true;
	p->prepared = true;

	if (!p->id_valid) {
		ret = mipi_dsi_set_maximum_return_packet_size(p->dsi,
							      sizeof(p->lcd_id));
		if (ret >= 0)
			ret = mipi_dsi_dcs_read(p->dsi, 0x04, p->lcd_id,
						sizeof(p->lcd_id));
		if (ret == sizeof(p->lcd_id)) {
			bool white = !!(p->lcd_id[2] & 0x03);

			p->id_valid = true;
			atomic_set(&m86_panel_glass_state, white ? 1 : 0);
			dev_info(panel->dev,
				 "S6E3FA3 ID: %02x %02x %02x (%s front glass)\n",
				 p->lcd_id[0], p->lcd_id[1], p->lcd_id[2],
				 white ? "white" : "black");
		} else {
			dev_warn(panel->dev, "S6E3FA3 ID read (0x04) failed: %d\n",
				 ret);
		}
	}

	mutex_unlock(&p->lock);
	return 0;
fail:
	gpiod_set_value_cansleep(p->reset, 1);
	regulator_bulk_disable(2, p->supplies);
	mutex_unlock(&p->lock);
	blocking_notifier_call_chain(&m86_panel_notifier_list,
				     M86_PANEL_EVENT_PREPARE_ABORT, NULL);
	return ret;
}

static int m86_enable(struct drm_panel *panel)
{
	struct m86_panel *p = to_m86(panel);
	int ret;

	mutex_lock(&p->lock);
	ret = mipi_dsi_dcs_set_display_on(p->dsi);
	if (ret < 0) {
		mutex_unlock(&p->lock);
		return ret;
	}

	if (!p->rddpm_checked) {
		u8 rddpm = 0;
		int rret;

		rret = mipi_dsi_set_maximum_return_packet_size(p->dsi, 1);
		if (rret >= 0)
			rret = mipi_dsi_dcs_read(p->dsi, 0x0a, &rddpm, 1);
		if (rret == 1) {
			p->last_rddpm = rddpm;
			p->rddpm_checked = true;
			dev_info(panel->dev,
				 "S6E3FA3 power mode (0x0a): 0x%02x\n", rddpm);
		} else {
			dev_warn(panel->dev,
				 "S6E3FA3 power mode read (0x0a) failed: %d\n",
				 rret);
		}
	}

	mutex_unlock(&p->lock);

	return 0;
}

static int m86_disable(struct drm_panel *panel)
{
	struct m86_panel *p = to_m86(panel);
	int ret;

	mutex_lock(&p->lock);
	p->hbm_auto = false;
	if (p->prepared && !p->hbm_manual)
		m86_set_hw_hbm_locked(p, false);
	ret = mipi_dsi_dcs_set_display_off(p->dsi);
	mutex_unlock(&p->lock);

	msleep(10);
	return ret;
}

static int m86_unprepare(struct drm_panel *panel)
{
	struct m86_panel *p = to_m86(panel);
	int ret;

	mutex_lock(&p->lock);
	if (!p->prepared) {
		mutex_unlock(&p->lock);
		return 0;
	}
	mipi_dsi_dcs_enter_sleep_mode(p->dsi);
	msleep(150);
	gpiod_set_value_cansleep(p->reset, 1);
	p->prepared = false;
	p->hw_hbm = false;
	p->hw_brightness = 0;
	p->hw_brightness_valid = false;
	p->hbm_auto = false;
	ret = regulator_bulk_disable(2, p->supplies);
	mutex_unlock(&p->lock);
	return ret;
}

static int m86_modes(struct drm_panel *panel, struct drm_connector *connector)
{
	static const struct drm_display_mode mode = {
		.clock = 125216,
		.hdisplay = 1080,
		.hsync_start = 1081,
		.hsync_end = 1082,
		.htotal = 1083,
		/* Vendor DT timing,v-porch = <5 1 1>: vbp 5, vfp 1, vsa 1. */
		.vdisplay = 1920,
		.vsync_start = 1921,
		.vsync_end = 1922,
		.vtotal = 1927,
		.width_mm = 72,
		.height_mm = 147,
	};
	struct drm_display_mode *m = drm_mode_duplicate(connector->dev, &mode);

	if (!m)
		return -ENOMEM;
	m->type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED;
	drm_mode_set_name(m);
	drm_mode_probed_add(connector, m);
	connector->display_info.width_mm = 72;
	connector->display_info.height_mm = 147;
	return 1;
}

static const struct drm_panel_funcs m86_funcs = {
	.prepare = m86_prepare,
	.enable = m86_enable,
	.disable = m86_disable,
	.unprepare = m86_unprepare,
	.get_modes = m86_modes,
};

static ssize_t panel_id_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	struct m86_panel *p = dev_get_drvdata(dev);
	ssize_t ret;

	mutex_lock(&p->lock);
	if (p->id_valid)
		ret = sysfs_emit(buf, "%02x %02x %02x\n",
				 p->lcd_id[0], p->lcd_id[1], p->lcd_id[2]);
	else
		ret = sysfs_emit(buf, "unknown\n");
	mutex_unlock(&p->lock);
	return ret;
}
static DEVICE_ATTR_RO(panel_id);

static ssize_t panel_color_show(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	struct m86_panel *p = dev_get_drvdata(dev);
	ssize_t ret;

	mutex_lock(&p->lock);
	if (p->id_valid)
		ret = sysfs_emit(buf, "%s\n",
				 (p->lcd_id[2] & 0x03) ? "white" : "black");
	else
		ret = sysfs_emit(buf, "unknown\n");
	mutex_unlock(&p->lock);
	return ret;
}
static DEVICE_ATTR_RO(panel_color);

static ssize_t power_mode_show(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	struct m86_panel *p = dev_get_drvdata(dev);
	u8 val = 0;
	int ret;

	mutex_lock(&p->lock);
	if (!p->prepared) {
		mutex_unlock(&p->lock);
		return sysfs_emit(buf, "off\n");
	}
	ret = mipi_dsi_set_maximum_return_packet_size(p->dsi, 1);
	if (ret >= 0)
		ret = mipi_dsi_dcs_read(p->dsi, 0x0a, &val, 1);
	if (ret != 1) {
		mutex_unlock(&p->lock);
		return ret < 0 ? ret : -EIO;
	}
	p->last_rddpm = val;
	p->rddpm_checked = true;
	mutex_unlock(&p->lock);

	return sysfs_emit(buf, "0x%02x\n", val);
}
static DEVICE_ATTR_RO(power_mode);

static ssize_t hbm_show(struct device *dev, struct device_attribute *attr,
			char *buf)
{
	struct m86_panel *p = dev_get_drvdata(dev);
	ssize_t ret;

	mutex_lock(&p->lock);
	ret = sysfs_emit(buf, "%u\n", (p->hbm_manual || p->hbm_auto) ? 1 : 0);
	mutex_unlock(&p->lock);
	return ret;
}

static ssize_t hbm_store(struct device *dev, struct device_attribute *attr,
			 const char *buf, size_t count)
{
	struct m86_panel *p = dev_get_drvdata(dev);
	bool val;
	int ret;

	ret = kstrtobool(buf, &val);
	if (ret)
		return ret;

	mutex_lock(&p->lock);
	ret = m86_set_hw_hbm_locked(p, val || p->hbm_auto);
	if (ret < 0) {
		mutex_unlock(&p->lock);
		return ret;
	}
	p->hbm_manual = val;
	mutex_unlock(&p->lock);
	return count;
}
static DEVICE_ATTR_RW(hbm);

static ssize_t acl_show(struct device *dev, struct device_attribute *attr,
			char *buf)
{
	struct m86_panel *p = dev_get_drvdata(dev);
	ssize_t ret;

	mutex_lock(&p->lock);
	ret = sysfs_emit(buf, "%u\n", p->acl);
	mutex_unlock(&p->lock);
	return ret;
}

static ssize_t acl_store(struct device *dev, struct device_attribute *attr,
			 const char *buf, size_t count)
{
	struct m86_panel *p = dev_get_drvdata(dev);
	u8 val;
	int ret;

	ret = kstrtou8(buf, 0, &val);
	if (ret)
		return ret;
	if (val > 3)
		return -EINVAL;

	mutex_lock(&p->lock);
	if (p->prepared) {
		u8 cmd[] = { 0x55, val };

		ret = mipi_dsi_dcs_write_buffer(p->dsi, cmd, sizeof(cmd));
		if (ret < 0) {
			mutex_unlock(&p->lock);
			return ret;
		}
	}
	p->acl = val;
	mutex_unlock(&p->lock);
	return count;
}
static DEVICE_ATTR_RW(acl);

static struct attribute *m86_attrs[] = {
	&dev_attr_panel_id.attr,
	&dev_attr_panel_color.attr,
	&dev_attr_power_mode.attr,
	&dev_attr_hbm.attr,
	&dev_attr_acl.attr,
	NULL,
};
ATTRIBUTE_GROUPS(m86);

static int m86_probe(struct mipi_dsi_device *dsi)
{
	struct m86_panel *p;
	struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.max_brightness = S6E3FA3_HBM_MAX_BRIGHTNESS,
		.brightness = S6E3FA3_DEFAULT_BRIGHTNESS,
	};
	int ret;

	p = devm_kzalloc(&dsi->dev, sizeof(*p), GFP_KERNEL);
	if (!p)
		return -ENOMEM;
	mutex_init(&p->lock);
	p->dsi = dsi;
	p->supplies[0].supply = "vci";
	p->supplies[1].supply = "vdd3";
	ret = devm_regulator_bulk_get(&dsi->dev, 2, p->supplies);
	if (ret)
		return dev_err_probe(&dsi->dev, ret, "panel supplies\n");
	p->reset = devm_gpiod_get(&dsi->dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(p->reset))
		return dev_err_probe(&dsi->dev, PTR_ERR(p->reset), "panel reset\n");
	p->backlight = devm_backlight_device_register(&dsi->dev, "m86-panel", &dsi->dev, p,
						      &m86_bl_ops, &props);
	if (IS_ERR(p->backlight))
		return PTR_ERR(p->backlight);
	drm_panel_init(&p->panel, &dsi->dev, &m86_funcs, DRM_MODE_CONNECTOR_DSI);
	p->panel.backlight = p->backlight;
	p->panel.prepare_prev_first = true;
	drm_panel_add(&p->panel);
	mipi_dsi_set_drvdata(dsi, p);
	ret = devm_device_add_groups(&dsi->dev, m86_groups);
	if (ret) {
		drm_panel_remove(&p->panel);
		return ret;
	}
	dsi->lanes = 2;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = 0; /* vendor uses HS command transfers */
	ret = mipi_dsi_attach(dsi);
	if (ret)
		drm_panel_remove(&p->panel);
	return ret;
}

static void m86_remove(struct mipi_dsi_device *dsi)
{
	struct m86_panel *p = mipi_dsi_get_drvdata(dsi);

	mipi_dsi_detach(dsi);
	drm_panel_remove(&p->panel);
}

static const struct of_device_id m86_match[] = {
	{ .compatible = "meizu,m86-s6e3fa3" },
	{}
};
MODULE_DEVICE_TABLE(of, m86_match);

static struct mipi_dsi_driver m86_driver = {
	.probe = m86_probe,
	.remove = m86_remove,
	.driver = {
		.name = "panel-m86-s6e3fa3",
		.of_match_table = m86_match,
	},
};
module_mipi_dsi_driver(m86_driver);
MODULE_LICENSE("GPL");
