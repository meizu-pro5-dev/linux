// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2021 Stephan Gerhold
 *
 * Register definitions/sequences taken from various tfa98xx kernel drivers:
 * Copyright (C) 2014-2020 NXP Semiconductors, All Rights Reserved.
 * Copyright (C) 2013 Sony Mobile Communications Inc.
 */

#include <asm/unaligned.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <sound/soc.h>

#define TFA989X_STATUSREG		0x00
#define TFA989X_STATUS_UVDS		BIT(4)	/* no undervoltage (1 = OK) */
#define TFA989X_STATUS_CLKS		BIT(6)	/* clocks stable */
#define TFA989X_STATUS_MTPB		BIT(8)	/* MTP busy */
#define TFA989X_STATUS_ACS		BIT(11)	/* cold started */
#define TFA989X_STATUS_SWS		BIT(12)	/* amplifier switching */
#define TFA989X_STATUS_AMPS		BIT(14)	/* amplifier enabled */
#define TFA989X_STATUS_AREFS		BIT(15)	/* references ready */
#define TFA989X_BATTERYVOLTAGE		0x01
#define TFA989X_TEMPERATURE		0x02
#define TFA989X_REVISIONNUMBER		0x03
#define TFA989X_REVISIONNUMBER_REV_MSK	GENMASK(7, 0)	/* device revision */
#define TFA989X_I2SREG			0x04
#define TFA989X_I2SREG_RCV		2	/* receiver mode */
#define TFA989X_I2SREG_CHS12		3	/* channel select */
#define TFA989X_I2SREG_CHS12_MSK	GENMASK(4, 3)
#define TFA989X_I2SREG_CHS12_LR		(0x3 << TFA989X_I2SREG_CHS12)
#define TFA989X_I2SREG_CHSA		6	/* amplifier input select */
#define TFA989X_I2SREG_CHSA_MSK		GENMASK(7, 6)
#define TFA989X_I2SREG_CHSA_DSP		(0x2 << TFA989X_I2SREG_CHSA)
#define TFA989X_I2SREG_I2SSR		12	/* sample rate */
#define TFA989X_I2SREG_I2SSR_MSK	GENMASK(15, 12)
#define TFA989X_BAT_PROT		0x05
#define TFA989X_AUDIO_CTR		0x06
#define TFA989X_AUDIO_CTR_CFSM		BIT(5)	/* CoolFlux soft mute */
#define TFA989X_DCDCBOOST		0x07
#define TFA989X_SPKR_CALIBRATION	0x08
#define TFA989X_SYS_CTRL		0x09
#define TFA989X_SYS_CTRL_PWDN		0	/* power down */
#define TFA989X_SYS_CTRL_I2CR		1	/* I2C reset */
#define TFA989X_SYS_CTRL_CFE		2	/* enable CoolFlux DSP */
#define TFA989X_SYS_CTRL_AMPE		3	/* enable amplifier */
#define TFA989X_SYS_CTRL_DCA		4	/* enable boost */
#define TFA989X_SYS_CTRL_SBSL		5	/* DSP configured */
#define TFA989X_SYS_CTRL_AMPC		6	/* amplifier enabled by DSP */
#define TFA989X_I2S_SEL_REG		0x0a
#define TFA989X_I2S_SEL_DOLS_MSK	GENMASK(2, 0)	/* I2S left output */
#define TFA989X_I2S_SEL_DORS_MSK	GENMASK(5, 3)	/* I2S right output */
#define TFA989X_I2S_SEL_REG_SPKR_MSK	GENMASK(10, 9)	/* speaker impedance */
#define TFA989X_I2S_SEL_REG_DCFG_MSK	GENMASK(14, 11)	/* DCDC compensation */
#define TFA989X_MTP_KEY2		0x0b	/* forbidden: MTP unlock key */
#define TFA989X_HIDE_UNHIDE_KEY	0x40
#define TFA989X_PWM_CONTROL		0x41
#define TFA989X_CURRENTSENSE1		0x46
#define TFA989X_CURRENTSENSE2		0x47
#define TFA989X_CURRENTSENSE3		0x48
#define TFA989X_CURRENTSENSE4		0x49
#define TFA989X_CF_CONTROLS		0x70
#define TFA989X_CF_CONTROLS_RST		BIT(0)
#define TFA989X_CF_CONTROLS_DMEM_XMEM	BIT(1)
#define TFA989X_CF_CONTROLS_CF_INT	BIT(4)
#define TFA989X_CF_CONTROLS_ACK		BIT(8)
#define TFA989X_CF_MAD			0x71
#define TFA989X_CF_MEM			0x72
#define TFA989X_CF_STATUS		0x73
#define TFA989X_CF_STATUS_ACK		BIT(8)
#define TFA989X_MTP			0x80	/* read-only: MTP status */
#define TFA989X_MTP_MTPEX		BIT(1)
#define TFA989X_SYS_STATUS		0x84	/* read-only: DSP sys status */

#define TFA9890_REVISION		0x80
#define TFA9895_REVISION		0x12
#define TFA9897_REVISION		0x97

#define TFA_MOD_SPEAKERBOOST		1
#define TFA_MOD_BIQUAD			2
#define TFA_PARAM_SET_LSMODEL		6
#define TFA_PARAM_SET_PRESET		13
#define TFA_PARAM_SET_CONFIG		14
#define TFA_PARAM_SET_ALL_EQ		0

#define TFA_FW_COLDBOOT			"tfa9890/coldboot.patch"
#define TFA_FW_PATCH			"tfa9890/TFA9890_N1C3_2_1_1.patch"
#define TFA_FW_CONFIG			"tfa9890/TFA9890_N1B12_N1C3_v3.config"
#define TFA_FW_SPEAKER			"tfa9890/MZ_M86_speaker.speaker"
#define TFA_FW_MUSIC_PRESET		"tfa9890/music_preset_0.preset"
#define TFA_FW_MUSIC_EQ			"tfa9890/music_eq_0.eq.bin"
#define TFA_FW_SPEECH_PRESET		"tfa9890/speech_preset_0.preset"
#define TFA_FW_SPEECH_EQ		"tfa9890/speech_eq_0.eq.bin"

#define TFA_COLDBOOT_SIZE		16
#define TFA_CONFIG_SIZE			165
#define TFA_SPEAKER_SIZE		423
#define TFA_PRESET_SIZE			87
#define TFA_EQ_SIZE			180
#define TFA_RPC_CHUNK_MAX		144	/* multiple of 3 bytes */

enum tfa_profile {
	TFA_PROFILE_BYPASS = 0,
	TFA_PROFILE_MUSIC,
	TFA_PROFILE_SPEECH,
};

enum tfa_mute {
	TFA_MUTE_OFF = 0,
	TFA_MUTE_DIGITAL = 1,
	TFA_MUTE_AMPLIFIER = 2,
};

struct tfa989x_rev {
	unsigned int rev;
	int (*init)(struct regmap *regmap);
};

struct tfa989x {
	const struct tfa989x_rev *rev;
	struct i2c_client *i2c;
	struct regmap *regmap;
	struct regulator *vddd_supply;
	struct gpio_desc *rcv_gpiod;
	struct gpio_desc *reset_gpiod;
	struct mutex lock;

	unsigned int sample_rate_idx;
	unsigned int amp_input;
	enum tfa_profile profile;
	enum tfa_profile active_profile;
	bool powered;
	bool fw_loaded;
	bool dsp_loaded;
	bool dsp_active;
	bool dsp_failed;
	bool cold_boot_logged;

	const struct firmware *fw_coldboot;
	const struct firmware *fw_patch;
	const struct firmware *fw_config;
	const struct firmware *fw_speaker;
	const struct firmware *fw_preset[2];	/* 0 = Music, 1 = Speech */
	const struct firmware *fw_eq[2];	/* 0 = Music, 1 = Speech */
};

static bool tfa989x_writeable_reg(struct device *dev, unsigned int reg)
{
	/* Hard-block MTP/OTP unlock and programming registers (RAM-only). */
	if (reg == TFA989X_MTP_KEY2 || reg == TFA989X_MTP ||
	    reg == TFA989X_SYS_STATUS)
		return false;

	return reg > TFA989X_REVISIONNUMBER;
}

static bool tfa989x_volatile_reg(struct device *dev, unsigned int reg)
{
	if (reg < TFA989X_REVISIONNUMBER)
		return true;

	switch (reg) {
	case TFA989X_SYS_CTRL:
	case TFA989X_CURRENTSENSE4:
	case TFA989X_CF_CONTROLS:
	case TFA989X_CF_MAD:
	case TFA989X_CF_MEM:
	case TFA989X_CF_STATUS:
	case TFA989X_MTP:
	case TFA989X_SYS_STATUS:
		return true;
	default:
		return false;
	}
}

static const struct regmap_config tfa989x_regmap = {
	.reg_bits = 8,
	.val_bits = 16,

	.writeable_reg	= tfa989x_writeable_reg,
	.volatile_reg	= tfa989x_volatile_reg,
	.cache_type	= REGCACHE_RBTREE,
};

static const char * const tfa9890_profile_text[] = {
	"Bypass", "Music", "Speech",
};
static SOC_ENUM_SINGLE_VIRT_DECL(tfa9890_profile_enum, tfa9890_profile_text);

static const char * const chsa_text[] = { "Left", "Right" };
static SOC_ENUM_SINGLE_VIRT_DECL(chsa_enum, chsa_text);

static int tfa989x_chsa_put(struct snd_kcontrol *kcontrol,
			    struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_dapm_context *dapm = snd_soc_dapm_kcontrol_dapm(kcontrol);
	struct snd_soc_component *component = snd_soc_dapm_to_component(dapm);
	struct tfa989x *tfa989x = snd_soc_component_get_drvdata(component);
	unsigned int val = ucontrol->value.enumerated.item[0];
	int ret;

	if (val >= ARRAY_SIZE(chsa_text))
		return -EINVAL;

	ret = snd_soc_dapm_put_enum_double(kcontrol, ucontrol);
	if (ret < 0)
		return ret;

	mutex_lock(&tfa989x->lock);
	tfa989x->amp_input = val;
	if (!tfa989x->dsp_active)
		regmap_update_bits(tfa989x->regmap, TFA989X_I2SREG,
				   TFA989X_I2SREG_CHSA_MSK,
				   val << TFA989X_I2SREG_CHSA);
	mutex_unlock(&tfa989x->lock);

	return ret;
}

static const struct snd_kcontrol_new chsa_mux =
	SOC_DAPM_ENUM_EXT("Amp Input", chsa_enum,
			  snd_soc_dapm_get_enum_double, tfa989x_chsa_put);

static int tfa989x_amp_event(struct snd_soc_dapm_widget *w,
			     struct snd_kcontrol *kcontrol, int event);

static const struct snd_soc_dapm_widget tfa989x_dapm_widgets[] = {
	SND_SOC_DAPM_OUTPUT("OUT"),
	SND_SOC_DAPM_SUPPLY("POWER", SND_SOC_NOPM, 0, 0, NULL, 0),
	SND_SOC_DAPM_OUT_DRV_E("AMPE", SND_SOC_NOPM, 0, 0, NULL, 0,
			       tfa989x_amp_event,
			       SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_PRE_PMD),

	SND_SOC_DAPM_MUX("Amp Input", SND_SOC_NOPM, 0, 0, &chsa_mux),
	SND_SOC_DAPM_AIF_IN("AIFINL", "HiFi Playback", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("AIFINR", "HiFi Playback", 1, SND_SOC_NOPM, 0, 0),
};

static const struct snd_soc_dapm_route tfa989x_dapm_routes[] = {
	{"OUT", NULL, "AMPE"},
	{"AMPE", NULL, "POWER"},
	{"AMPE", NULL, "Amp Input"},
	{"Amp Input", "Left", "AIFINL"},
	{"Amp Input", "Right", "AIFINR"},
};

static int tfa989x_put_mode(struct snd_kcontrol *kcontrol, struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_soc_kcontrol_component(kcontrol);
	struct tfa989x *tfa989x = snd_soc_component_get_drvdata(component);

	gpiod_set_value_cansleep(tfa989x->rcv_gpiod, ucontrol->value.enumerated.item[0]);

	return snd_soc_put_enum_double(kcontrol, ucontrol);
}

static const char * const mode_text[] = { "Speaker", "Receiver" };
static SOC_ENUM_SINGLE_DECL(mode_enum, TFA989X_I2SREG, TFA989X_I2SREG_RCV, mode_text);
static const struct snd_kcontrol_new tfa989x_mode_controls[] = {
	SOC_ENUM_EXT("Mode", mode_enum, snd_soc_get_enum_double, tfa989x_put_mode),
};

static int tfa989x_dsp_bypass(struct regmap *regmap);
static int tfa9890_init(struct regmap *regmap);

static void tfa989x_release_fw(void *data)
{
	struct tfa989x *tfa989x = data;
	int i;

	release_firmware(tfa989x->fw_coldboot);
	release_firmware(tfa989x->fw_patch);
	release_firmware(tfa989x->fw_config);
	release_firmware(tfa989x->fw_speaker);
	tfa989x->fw_coldboot = NULL;
	tfa989x->fw_patch = NULL;
	tfa989x->fw_config = NULL;
	tfa989x->fw_speaker = NULL;
	for (i = 0; i < 2; i++) {
		release_firmware(tfa989x->fw_preset[i]);
		release_firmware(tfa989x->fw_eq[i]);
		tfa989x->fw_preset[i] = NULL;
		tfa989x->fw_eq[i] = NULL;
	}
	tfa989x->fw_loaded = false;
}

static int tfa989x_request_exact_fw(struct device *dev, const char *name,
				    size_t expected_size,
				    const struct firmware **out)
{
	const struct firmware *fw = NULL;
	int ret;

	ret = request_firmware(&fw, name, dev);
	if (ret)
		return ret;

	if (expected_size && fw->size != expected_size) {
		dev_err(dev, "firmware %s size mismatch: got %zu, expected %zu\n",
			name, fw->size, expected_size);
		release_firmware(fw);
		return -EINVAL;
	}

	*out = fw;
	return 0;
}

static int tfa989x_ensure_fw_locked(struct tfa989x *tfa989x)
{
	struct device *dev = &tfa989x->i2c->dev;
	int ret;

	lockdep_assert_held(&tfa989x->lock);

	if (tfa989x->fw_loaded)
		return 0;

	ret = tfa989x_request_exact_fw(dev, TFA_FW_COLDBOOT, TFA_COLDBOOT_SIZE,
				       &tfa989x->fw_coldboot);
	if (ret)
		goto err;

	ret = tfa989x_request_exact_fw(dev, TFA_FW_PATCH, 0, &tfa989x->fw_patch);
	if (ret)
		goto err;
	if (tfa989x->fw_patch->size < 6) {
		dev_err(dev, "firmware %s too small: %zu\n", TFA_FW_PATCH,
			tfa989x->fw_patch->size);
		ret = -EINVAL;
		goto err;
	}

	ret = tfa989x_request_exact_fw(dev, TFA_FW_CONFIG, TFA_CONFIG_SIZE,
				       &tfa989x->fw_config);
	if (ret)
		goto err;

	ret = tfa989x_request_exact_fw(dev, TFA_FW_SPEAKER, TFA_SPEAKER_SIZE,
				       &tfa989x->fw_speaker);
	if (ret)
		goto err;

	ret = tfa989x_request_exact_fw(dev, TFA_FW_MUSIC_PRESET,
				       TFA_PRESET_SIZE, &tfa989x->fw_preset[0]);
	if (ret)
		goto err;

	ret = tfa989x_request_exact_fw(dev, TFA_FW_MUSIC_EQ, TFA_EQ_SIZE,
				       &tfa989x->fw_eq[0]);
	if (ret)
		goto err;

	ret = tfa989x_request_exact_fw(dev, TFA_FW_SPEECH_PRESET,
				       TFA_PRESET_SIZE, &tfa989x->fw_preset[1]);
	if (ret)
		goto err;

	ret = tfa989x_request_exact_fw(dev, TFA_FW_SPEECH_EQ, TFA_EQ_SIZE,
				       &tfa989x->fw_eq[1]);
	if (ret)
		goto err;

	tfa989x->fw_loaded = true;
	return 0;

err:
	dev_warn_once(dev, "TFA9890 DSP firmware unavailable (%d), using bypass\n",
		      ret);
	tfa989x_release_fw(tfa989x);
	return ret;
}

static int tfa989x_i2c_write_raw(struct i2c_client *client, const u8 *buf,
				 size_t len)
{
	int ret;

	if (!len || len > 256)
		return -EINVAL;

	/* Defense-in-depth: never touch MTP key or MTP control registers. */
	if (buf[0] == TFA989X_MTP_KEY2 || buf[0] == TFA989X_MTP ||
	    buf[0] == TFA989X_SYS_STATUS)
		return -EACCES;

	ret = i2c_master_send(client, buf, len);
	if (ret < 0)
		return ret;
	if (ret != len)
		return -EIO;

	return 0;
}

static int tfa989x_i2c_write_reg_buf(struct i2c_client *client, u8 reg,
				     const u8 *data, size_t len)
{
	u8 stack_buf[16];
	u8 *buf = stack_buf;
	int ret;

	if (len + 1 > sizeof(stack_buf)) {
		buf = kmalloc(len + 1, GFP_KERNEL);
		if (!buf)
			return -ENOMEM;
	}

	buf[0] = reg;
	if (len)
		memcpy(&buf[1], data, len);

	ret = tfa989x_i2c_write_raw(client, buf, len + 1);

	if (buf != stack_buf)
		kfree(buf);

	return ret;
}

static int tfa989x_i2c_read_reg_buf(struct i2c_client *client, u8 reg,
				    u8 *data, size_t len)
{
	struct i2c_msg msgs[2] = {
		{
			.addr = client->addr,
			.flags = 0,
			.len = 1,
			.buf = &reg,
		},
		{
			.addr = client->addr,
			.flags = I2C_M_RD,
			.len = len,
			.buf = data,
		},
	};
	int ret;

	ret = i2c_transfer(client->adapter, msgs, ARRAY_SIZE(msgs));
	if (ret < 0)
		return ret;
	if (ret != ARRAY_SIZE(msgs))
		return -EIO;

	return 0;
}

static int tfa9890_dsp_reset(struct tfa989x *tfa989x, bool state)
{
	unsigned int orig_cs4, ctrl;
	int ret;

	ret = regmap_read(tfa989x->regmap, TFA989X_CURRENTSENSE4, &orig_cs4);
	if (ret)
		return ret;

	ret = regmap_write(tfa989x->regmap, TFA989X_CURRENTSENSE4,
			   orig_cs4 | BIT(2));
	if (ret)
		return ret;

	ret = regmap_read(tfa989x->regmap, TFA989X_CF_CONTROLS, &ctrl);
	if (ret)
		goto restore;

	if (state)
		ctrl |= TFA989X_CF_CONTROLS_RST;
	else
		ctrl &= ~TFA989X_CF_CONTROLS_RST;

	ret = regmap_write(tfa989x->regmap, TFA989X_CF_CONTROLS, ctrl);

restore:
	regmap_write(tfa989x->regmap, TFA989X_CURRENTSENSE4, orig_cs4);
	return ret;
}

static int tfa9890_dsp_system_stable(struct tfa989x *tfa989x, bool *ready)
{
	unsigned int status, sys_stat;
	int ret, tries;

	*ready = false;

	ret = regmap_read(tfa989x->regmap, TFA989X_STATUSREG, &status);
	if (ret)
		return ret;

	if (status & TFA989X_STATUS_AMPS) {
		*ready = true;
		return 0;
	}

	if ((status & (TFA989X_STATUS_AREFS | TFA989X_STATUS_CLKS)) !=
	    (TFA989X_STATUS_AREFS | TFA989X_STATUS_CLKS))
		return 0;

	for (tries = 0; tries < 2; tries++) {
		ret = regmap_read(tfa989x->regmap, TFA989X_STATUSREG, &status);
		if (ret)
			return ret;
		if (!(status & TFA989X_STATUS_MTPB))
			break;
	}
	if (status & TFA989X_STATUS_MTPB)
		return 0;

	ret = regmap_read(tfa989x->regmap, TFA989X_SYS_STATUS, &sys_stat);
	if (ret)
		return ret;

	*ready = (sys_stat != 0);
	return 0;
}

static int tfa9890_wait_dsp_stable(struct tfa989x *tfa989x, unsigned int max_ms)
{
	bool ready = false;
	unsigned int i;
	int ret;

	for (i = 0; i < max_ms; i++) {
		ret = tfa9890_dsp_system_stable(tfa989x, &ready);
		if (ret)
			return ret;
		if (ready)
			return 0;
		usleep_range(1000, 1500);
	}

	return -ETIMEDOUT;
}

static int tfa9890_dsp_read_xmem_word(struct tfa989x *tfa989x, u16 addr,
				      u32 *out)
{
	unsigned int ctrl;
	u8 buf[3];
	int ret;

	ret = regmap_read(tfa989x->regmap, TFA989X_CF_CONTROLS, &ctrl);
	if (ret)
		return ret;

	ctrl = (ctrl & ~0x000e) | TFA989X_CF_CONTROLS_DMEM_XMEM;
	ret = regmap_write(tfa989x->regmap, TFA989X_CF_CONTROLS, ctrl);
	if (ret)
		return ret;

	ret = regmap_write(tfa989x->regmap, TFA989X_CF_MAD, addr);
	if (ret)
		return ret;

	ret = tfa989x_i2c_read_reg_buf(tfa989x->i2c, TFA989X_CF_MEM, buf,
				       sizeof(buf));
	if (ret)
		return ret;

	*out = ((u32)buf[0] << 16) | ((u32)buf[1] << 8) | buf[2];
	return 0;
}

static int tfa9890_dsp_patch(struct tfa989x *tfa989x, const u8 *data,
			     size_t size)
{
	struct device *dev = &tfa989x->i2c->dev;
	u16 check_addr, chunk_len;
	u32 expected, actual;
	size_t pos;
	int ret;

	if (size < 6)
		return -EINVAL;

	if (data[0] != 0xff && data[0] != TFA9890_REVISION) {
		dev_err(dev, "TFA9890 patch revision mismatch: 0x%02x\n",
			data[0]);
		return -EINVAL;
	}

	check_addr = ((u16)data[1] << 8) | data[2];
	if (check_addr != 0xffff) {
		ret = tfa9890_wait_dsp_stable(tfa989x, 50);
		if (ret)
			return ret;

		ret = tfa9890_dsp_read_xmem_word(tfa989x, check_addr, &actual);
		if (ret)
			return ret;

		expected = ((u32)data[3] << 16) | ((u32)data[4] << 8) | data[5];
		if (actual != expected) {
			dev_err(dev,
				"TFA9890 ROM check mismatch @0x%04x: got 0x%06x, exp 0x%06x\n",
				check_addr, actual, expected);
			return -EINVAL;
		}
	}

	for (pos = 6; pos < size; pos += chunk_len) {
		if (size - pos < 2)
			return -EINVAL;
		chunk_len = get_unaligned_le16(&data[pos]);
		pos += 2;
		if (chunk_len < 1 || chunk_len > 255 || chunk_len > size - pos)
			return -EINVAL;

		/* Only CoolFlux control/address/memory registers allowed. */
		if (data[pos] != TFA989X_CF_CONTROLS &&
		    data[pos] != TFA989X_CF_MAD &&
		    data[pos] != TFA989X_CF_MEM) {
			dev_err(dev, "TFA9890 patch blocked reg 0x%02x\n",
				data[pos]);
			return -EACCES;
		}

		ret = tfa989x_i2c_write_raw(tfa989x->i2c, &data[pos],
					    chunk_len);
		if (ret)
			return ret;
	}

	return 0;
}

static int tfa9890_dsp_set_param(struct tfa989x *tfa989x, u8 mod_id,
				 u8 param_id, const u8 *data, size_t len,
				 int max_wait)
{
	const u8 hdr[7] = {
		0x00, 0x02, 0x00, 0x01, 0x00, (u8)(mod_id | 0x80), param_id,
	};
	const u8 status_hdr[4] = { 0x00, 0x02, 0x00, 0x00 };
	u8 rpc_buf[3];
	unsigned int cf_stat = 0;
	u32 rpc_status;
	size_t off = 0;
	int i, ret;

	ret = tfa989x_i2c_write_reg_buf(tfa989x->i2c, TFA989X_CF_CONTROLS,
					hdr, sizeof(hdr));
	if (ret)
		return ret;

	while (off < len) {
		size_t chunk = min_t(size_t, len - off, TFA_RPC_CHUNK_MAX);

		ret = tfa989x_i2c_write_reg_buf(tfa989x->i2c, TFA989X_CF_MEM,
						data + off, chunk);
		if (ret)
			return ret;
		off += chunk;
	}

	ret = regmap_write(tfa989x->regmap, TFA989X_CF_CONTROLS,
			   TFA989X_CF_CONTROLS_ACK |
			   TFA989X_CF_CONTROLS_CF_INT |
			   TFA989X_CF_CONTROLS_DMEM_XMEM);
	if (ret)
		return ret;

	for (i = 0; i < max_wait; i++) {
		ret = regmap_read(tfa989x->regmap, TFA989X_CF_STATUS, &cf_stat);
		if (ret)
			return ret;
		if (cf_stat & TFA989X_CF_STATUS_ACK)
			break;
		usleep_range(500, 1000);
	}
	if (!(cf_stat & TFA989X_CF_STATUS_ACK))
		return -ETIMEDOUT;

	ret = tfa989x_i2c_write_reg_buf(tfa989x->i2c, TFA989X_CF_CONTROLS,
					status_hdr, sizeof(status_hdr));
	if (ret)
		return ret;

	ret = tfa989x_i2c_read_reg_buf(tfa989x->i2c, TFA989X_CF_MEM,
				       rpc_buf, sizeof(rpc_buf));
	if (ret)
		return ret;

	rpc_status = ((u32)rpc_buf[0] << 16) | ((u32)rpc_buf[1] << 8) |
		     rpc_buf[2];
	if (rpc_status) {
		dev_err(&tfa989x->i2c->dev,
			"TFA9890 RPC (mod=%u param=%u) failed: 0x%06x\n",
			mod_id, param_id, rpc_status);
		return -EIO;
	}

	return 0;
}

static int tfa9890_set_mute(struct tfa989x *tfa989x, enum tfa_mute mode)
{
	int ret;

	switch (mode) {
	case TFA_MUTE_OFF:
		ret = regmap_set_bits(tfa989x->regmap, TFA989X_SYS_CTRL,
				      BIT(TFA989X_SYS_CTRL_AMPE) |
				      BIT(TFA989X_SYS_CTRL_DCA));
		if (ret)
			return ret;
		msleep(10);
		return regmap_clear_bits(tfa989x->regmap, TFA989X_AUDIO_CTR,
					 TFA989X_AUDIO_CTR_CFSM);
	case TFA_MUTE_DIGITAL:
		ret = regmap_set_bits(tfa989x->regmap, TFA989X_AUDIO_CTR,
				      TFA989X_AUDIO_CTR_CFSM);
		if (ret)
			return ret;
		return regmap_update_bits(tfa989x->regmap, TFA989X_SYS_CTRL,
					  BIT(TFA989X_SYS_CTRL_AMPE) |
					  BIT(TFA989X_SYS_CTRL_DCA),
					  BIT(TFA989X_SYS_CTRL_AMPE));
	case TFA_MUTE_AMPLIFIER:
		ret = regmap_set_bits(tfa989x->regmap, TFA989X_AUDIO_CTR,
				      TFA989X_AUDIO_CTR_CFSM);
		if (ret)
			return ret;
		return regmap_clear_bits(tfa989x->regmap, TFA989X_SYS_CTRL,
					 BIT(TFA989X_SYS_CTRL_AMPE) |
					 BIT(TFA989X_SYS_CTRL_DCA));
	}

	return -EINVAL;
}

static int tfa9890_load_profile_locked(struct tfa989x *tfa989x,
				       enum tfa_profile profile)
{
	unsigned int idx = (profile == TFA_PROFILE_SPEECH) ? 1 : 0;
	int ret;

	lockdep_assert_held(&tfa989x->lock);

	ret = tfa9890_dsp_set_param(tfa989x, TFA_MOD_SPEAKERBOOST,
				    TFA_PARAM_SET_PRESET,
				    tfa989x->fw_preset[idx]->data,
				    tfa989x->fw_preset[idx]->size, 40);
	if (ret)
		return ret;

	return tfa9890_dsp_set_param(tfa989x, TFA_MOD_BIQUAD,
				     TFA_PARAM_SET_ALL_EQ,
				     tfa989x->fw_eq[idx]->data,
				     tfa989x->fw_eq[idx]->size, 40);
}

static int tfa9890_dsp_cold_startup_locked(struct tfa989x *tfa989x,
					   unsigned int *mtp_out)
{
	unsigned int status = 0, mtp = 0;
	unsigned int i;
	int ret;

	lockdep_assert_held(&tfa989x->lock);

	regcache_cache_bypass(tfa989x->regmap, true);

	ret = regmap_write(tfa989x->regmap, TFA989X_SYS_CTRL,
			   BIT(TFA989X_SYS_CTRL_I2CR));
	if (ret)
		goto out;

	ret = tfa9890_init(tfa989x->regmap);
	if (ret)
		goto out;

	ret = regmap_update_bits(tfa989x->regmap, TFA989X_I2SREG,
				 TFA989X_I2SREG_I2SSR_MSK |
				 TFA989X_I2SREG_CHSA_MSK |
				 TFA989X_I2SREG_CHS12_MSK,
				 (tfa989x->sample_rate_idx <<
				  TFA989X_I2SREG_I2SSR) |
				 TFA989X_I2SREG_CHSA_DSP |
				 TFA989X_I2SREG_CHS12_LR);
	if (ret)
		goto out;

	ret = regmap_update_bits(tfa989x->regmap, TFA989X_I2S_SEL_REG,
				 TFA989X_I2S_SEL_DOLS_MSK |
				 TFA989X_I2S_SEL_DORS_MSK |
				 TFA989X_I2S_SEL_REG_SPKR_MSK,
				 (2 << 0) | (2 << 3));
	if (ret)
		goto out;

	ret = regmap_clear_bits(tfa989x->regmap, TFA989X_SYS_CTRL,
				BIT(TFA989X_SYS_CTRL_PWDN));
	if (ret)
		goto out;

	for (i = 0; i < 50; i++) {
		ret = regmap_read(tfa989x->regmap, TFA989X_STATUSREG, &status);
		if (ret)
			goto out;
		if (status & TFA989X_STATUS_AREFS)
			break;
		usleep_range(1000, 1500);
	}
	if (!(status & TFA989X_STATUS_AREFS)) {
		ret = -ETIMEDOUT;
		goto out;
	}

	ret = tfa9890_dsp_reset(tfa989x, true);
	if (ret)
		goto out;

	ret = tfa9890_wait_dsp_stable(tfa989x, 50);
	if (ret)
		goto out;

	ret = tfa9890_dsp_patch(tfa989x, tfa989x->fw_coldboot->data,
				tfa989x->fw_coldboot->size);
	if (ret)
		goto out;

	ret = regmap_read(tfa989x->regmap, TFA989X_STATUSREG, &status);
	if (ret)
		goto out;

	ret = tfa9890_dsp_patch(tfa989x, tfa989x->fw_patch->data,
				tfa989x->fw_patch->size);
	if (ret)
		goto out;

	/* Read-only factory MTPEX check (NEVER write MTP/MTPK). */
	ret = regmap_read(tfa989x->regmap, TFA989X_MTP, &mtp);
	if (ret)
		goto out;
	*mtp_out = mtp;

	ret = tfa9890_set_mute(tfa989x, TFA_MUTE_DIGITAL);
	if (ret)
		goto out;

	ret = tfa9890_dsp_set_param(tfa989x, TFA_MOD_SPEAKERBOOST,
				    TFA_PARAM_SET_LSMODEL,
				    tfa989x->fw_speaker->data,
				    tfa989x->fw_speaker->size, 2000);
	if (ret)
		goto out;

	ret = tfa9890_dsp_set_param(tfa989x, TFA_MOD_SPEAKERBOOST,
				    TFA_PARAM_SET_CONFIG,
				    tfa989x->fw_config->data,
				    tfa989x->fw_config->size, 40);
	if (ret)
		goto out;

	ret = tfa9890_load_profile_locked(tfa989x, tfa989x->profile);
	if (ret)
		goto out;

	ret = regmap_set_bits(tfa989x->regmap, TFA989X_SYS_CTRL,
			      BIT(TFA989X_SYS_CTRL_SBSL));
	if (ret)
		goto out;

	usleep_range(5000, 7000);
	tfa989x->dsp_loaded = true;
	tfa989x->active_profile = tfa989x->profile;

out:
	regcache_drop_region(tfa989x->regmap, 0x00, 0x8f);
	regcache_cache_bypass(tfa989x->regmap, false);
	return ret;
}

static int tfa9890_dsp_power_on_locked(struct tfa989x *tfa989x)
{
	struct device *dev = &tfa989x->i2c->dev;
	unsigned int status = 0, mtp = 0;
	bool did_cold_boot = false;
	int i, ret;

	lockdep_assert_held(&tfa989x->lock);

	if (tfa989x->dsp_loaded) {
		ret = regmap_read(tfa989x->regmap, TFA989X_STATUSREG, &status);
		if (ret)
			return ret;
	}

	if (!tfa989x->dsp_loaded || (status & TFA989X_STATUS_ACS)) {
cold_boot:
		did_cold_boot = true;
		ret = tfa9890_dsp_cold_startup_locked(tfa989x, &mtp);
		if (ret)
			return ret;
	} else {
		ret = regmap_update_bits(tfa989x->regmap, TFA989X_I2SREG,
					 TFA989X_I2SREG_I2SSR_MSK |
					 TFA989X_I2SREG_CHSA_MSK,
					 (tfa989x->sample_rate_idx <<
					  TFA989X_I2SREG_I2SSR) |
					 TFA989X_I2SREG_CHSA_DSP);
		if (ret)
			return ret;

		ret = regmap_clear_bits(tfa989x->regmap, TFA989X_SYS_CTRL,
					BIT(TFA989X_SYS_CTRL_PWDN));
		if (ret)
			return ret;

		ret = tfa9890_wait_dsp_stable(tfa989x, 50);
		if (ret)
			return ret;

		ret = regmap_read(tfa989x->regmap, TFA989X_STATUSREG, &status);
		if (ret)
			return ret;
		if (status & TFA989X_STATUS_ACS)
			goto cold_boot;

		if (tfa989x->active_profile != tfa989x->profile) {
			ret = tfa9890_load_profile_locked(tfa989x,
							  tfa989x->profile);
			if (ret)
				return ret;
			tfa989x->active_profile = tfa989x->profile;
		}
	}

	ret = tfa9890_set_mute(tfa989x, TFA_MUTE_OFF);
	if (ret)
		return ret;

	for (i = 0; i < 30; i++) {
		ret = regmap_read(tfa989x->regmap, TFA989X_STATUSREG, &status);
		if (ret)
			return ret;
		if (status & TFA989X_STATUS_SWS)
			break;
		usleep_range(1000, 1500);
	}
	if (!(status & TFA989X_STATUS_SWS)) {
		dev_warn(dev, "TFA9890 DSP SWS timeout (status=0x%04x)\n",
			 status);
		return -ETIMEDOUT;
	}
	if (!(status & TFA989X_STATUS_UVDS)) {
		dev_warn(dev, "TFA9890 undervoltage detected (status=0x%04x)\n",
			 status);
		return -EIO;
	}

	tfa989x->dsp_active = true;
	if (did_cold_boot && !tfa989x->cold_boot_logged) {
		tfa989x->cold_boot_logged = true;
		dev_info(dev,
			 "TFA9890 CoolFlux DSP active: profile=%s status=0x%04x mtpex=%d\n",
			 tfa9890_profile_text[tfa989x->active_profile], status,
			 !!(mtp & TFA989X_MTP_MTPEX));
	}
	return 0;
}

static void tfa9890_dsp_power_off_locked(struct tfa989x *tfa989x)
{
	unsigned int status = 0;
	int i;

	lockdep_assert_held(&tfa989x->lock);

	tfa9890_set_mute(tfa989x, TFA_MUTE_AMPLIFIER);
	for (i = 0; i < 20; i++) {
		if (regmap_read(tfa989x->regmap, TFA989X_STATUSREG, &status))
			break;
		if (!(status & TFA989X_STATUS_SWS))
			break;
		usleep_range(1000, 1500);
	}
	regmap_set_bits(tfa989x->regmap, TFA989X_SYS_CTRL,
			BIT(TFA989X_SYS_CTRL_PWDN));
	tfa989x->dsp_active = false;
}

static int tfa989x_enable_bypass_locked(struct tfa989x *tfa989x, bool reinit)
{
	int ret;

	lockdep_assert_held(&tfa989x->lock);

	if (reinit) {
		regcache_cache_bypass(tfa989x->regmap, true);
		regmap_write(tfa989x->regmap, TFA989X_SYS_CTRL,
			     BIT(TFA989X_SYS_CTRL_I2CR));
		tfa989x->rev->init(tfa989x->regmap);
		ret = tfa989x_dsp_bypass(tfa989x->regmap);
		regmap_update_bits(tfa989x->regmap, TFA989X_I2SREG,
				   TFA989X_I2SREG_I2SSR_MSK |
				   TFA989X_I2SREG_CHSA_MSK,
				   (tfa989x->sample_rate_idx <<
				    TFA989X_I2SREG_I2SSR) |
				   (tfa989x->amp_input << TFA989X_I2SREG_CHSA));
		regcache_drop_region(tfa989x->regmap, 0x00, 0x8f);
		regcache_cache_bypass(tfa989x->regmap, false);
		if (ret)
			return ret;
	}

	ret = regmap_clear_bits(tfa989x->regmap, TFA989X_SYS_CTRL,
				BIT(TFA989X_SYS_CTRL_PWDN));
	if (ret)
		return ret;
	return regmap_set_bits(tfa989x->regmap, TFA989X_SYS_CTRL,
			       BIT(TFA989X_SYS_CTRL_AMPE));
}

static int tfa989x_amp_event(struct snd_soc_dapm_widget *w,
			     struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *component = snd_soc_dapm_to_component(w->dapm);
	struct tfa989x *tfa989x = snd_soc_component_get_drvdata(component);
	int ret = 0;

	mutex_lock(&tfa989x->lock);
	switch (event) {
	case SND_SOC_DAPM_POST_PMU:
		tfa989x->powered = true;
		if (tfa989x->rev->rev == TFA9890_REVISION &&
		    tfa989x->profile != TFA_PROFILE_BYPASS &&
		    !tfa989x->dsp_failed &&
		    tfa989x_ensure_fw_locked(tfa989x) == 0) {
			ret = tfa9890_dsp_power_on_locked(tfa989x);
			if (!ret)
				break;

			dev_warn(&tfa989x->i2c->dev,
				 "TFA9890 DSP boot failed (%d), falling back to bypass\n",
				 ret);
			tfa989x->dsp_failed = true;
			tfa989x->dsp_loaded = false;
			tfa989x->dsp_active = false;
			ret = tfa989x_enable_bypass_locked(tfa989x, true);
			break;
		}
		{
			bool reinit = tfa989x->dsp_loaded;

			tfa989x->dsp_loaded = false;
			tfa989x->active_profile = TFA_PROFILE_BYPASS;
			ret = tfa989x_enable_bypass_locked(tfa989x, reinit);
		}
		break;

	case SND_SOC_DAPM_PRE_PMD:
		tfa989x->powered = false;
		if (tfa989x->dsp_active) {
			tfa9890_dsp_power_off_locked(tfa989x);
		} else {
			regmap_clear_bits(tfa989x->regmap, TFA989X_SYS_CTRL,
					  BIT(TFA989X_SYS_CTRL_AMPE));
			regmap_set_bits(tfa989x->regmap, TFA989X_SYS_CTRL,
					BIT(TFA989X_SYS_CTRL_PWDN));
		}
		break;
	}
	mutex_unlock(&tfa989x->lock);

	return ret;
}

static int tfa9890_profile_get(struct snd_kcontrol *kcontrol,
			       struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_soc_kcontrol_component(kcontrol);
	struct tfa989x *tfa989x = snd_soc_component_get_drvdata(component);

	mutex_lock(&tfa989x->lock);
	ucontrol->value.enumerated.item[0] = tfa989x->profile;
	mutex_unlock(&tfa989x->lock);
	return 0;
}

static int tfa9890_profile_put(struct snd_kcontrol *kcontrol,
			       struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_soc_kcontrol_component(kcontrol);
	struct tfa989x *tfa989x = snd_soc_component_get_drvdata(component);
	enum tfa_profile next = ucontrol->value.enumerated.item[0];
	int ret = 0;

	if (next >= ARRAY_SIZE(tfa9890_profile_text))
		return -EINVAL;

	mutex_lock(&tfa989x->lock);
	if (tfa989x->profile == next) {
		mutex_unlock(&tfa989x->lock);
		return 0;
	}

	tfa989x->profile = next;
	if (tfa989x->powered) {
		if (next == TFA_PROFILE_BYPASS) {
			if (tfa989x->dsp_active)
				tfa9890_dsp_power_off_locked(tfa989x);
			tfa989x->dsp_loaded = false;
			ret = tfa989x_enable_bypass_locked(tfa989x, true);
		} else if (tfa989x->dsp_active) {
			/* Soft-mute around live profile switch to avoid clicks. */
			regmap_set_bits(tfa989x->regmap, TFA989X_AUDIO_CTR,
					TFA989X_AUDIO_CTR_CFSM);
			usleep_range(5000, 6000);
			ret = tfa9890_load_profile_locked(tfa989x, next);
			if (!ret)
				tfa989x->active_profile = next;
			regmap_clear_bits(tfa989x->regmap, TFA989X_AUDIO_CTR,
					  TFA989X_AUDIO_CTR_CFSM);
		} else if (!tfa989x->dsp_failed &&
			   tfa989x_ensure_fw_locked(tfa989x) == 0) {
			ret = tfa9890_dsp_power_on_locked(tfa989x);
			if (ret) {
				dev_warn(&tfa989x->i2c->dev,
					 "TFA9890 DSP switch failed (%d), keeping bypass\n",
					 ret);
				tfa989x->dsp_failed = true;
				tfa989x->dsp_loaded = false;
				tfa989x->dsp_active = false;
				ret = tfa989x_enable_bypass_locked(tfa989x,
								   true);
			}
		}
	}
	mutex_unlock(&tfa989x->lock);

	return ret ? ret : 1;
}

static int tfa9890_dsp_ready_info(struct snd_kcontrol *kcontrol,
				  struct snd_ctl_elem_info *uinfo)
{
	uinfo->type = SNDRV_CTL_ELEM_TYPE_INTEGER;
	uinfo->count = 1;
	uinfo->value.integer.min = 0;
	uinfo->value.integer.max = 1;
	return 0;
}

static int tfa9890_dsp_ready_get(struct snd_kcontrol *kcontrol,
				 struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_soc_kcontrol_component(kcontrol);
	struct tfa989x *tfa989x = snd_soc_component_get_drvdata(component);
	bool ready;

	mutex_lock(&tfa989x->lock);
	if (!tfa989x->dsp_failed && tfa989x->profile != TFA_PROFILE_BYPASS)
		tfa989x_ensure_fw_locked(tfa989x);
	ready = tfa989x->fw_loaded && !tfa989x->dsp_failed &&
		tfa989x->profile != TFA_PROFILE_BYPASS;
	ucontrol->value.integer.value[0] = ready ? 1 : 0;
	mutex_unlock(&tfa989x->lock);
	return 0;
}

static const struct snd_kcontrol_new tfa9890_dsp_controls[] = {
	SOC_ENUM_EXT("TFA9890 Profile", tfa9890_profile_enum,
		     tfa9890_profile_get, tfa9890_profile_put),
	{
		.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
		.name = "TFA9890 DSP Ready",
		.access = SNDRV_CTL_ELEM_ACCESS_READ,
		.info = tfa9890_dsp_ready_info,
		.get = tfa9890_dsp_ready_get,
	},
};

static int tfa989x_probe(struct snd_soc_component *component)
{
	struct tfa989x *tfa989x = snd_soc_component_get_drvdata(component);

	if (tfa989x->rev->rev == TFA9890_REVISION)
		return snd_soc_add_component_controls(component,
						      tfa9890_dsp_controls,
						      ARRAY_SIZE(tfa9890_dsp_controls));

	if (tfa989x->rev->rev == TFA9897_REVISION)
		return snd_soc_add_component_controls(component, tfa989x_mode_controls,
						      ARRAY_SIZE(tfa989x_mode_controls));

	return 0;
}

static const struct snd_soc_component_driver tfa989x_component = {
	.probe			= tfa989x_probe,
	.dapm_widgets		= tfa989x_dapm_widgets,
	.num_dapm_widgets	= ARRAY_SIZE(tfa989x_dapm_widgets),
	.dapm_routes		= tfa989x_dapm_routes,
	.num_dapm_routes	= ARRAY_SIZE(tfa989x_dapm_routes),
	.use_pmdown_time	= 1,
	.endianness		= 1,
};

static const unsigned int tfa989x_rates[] = {
	8000, 11025, 12000, 16000, 22050, 24000, 32000, 44100, 48000
};

static int tfa989x_find_sample_rate(unsigned int rate)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(tfa989x_rates); ++i)
		if (tfa989x_rates[i] == rate)
			return i;

	return -EINVAL;
}

static int tfa989x_hw_params(struct snd_pcm_substream *substream,
			     struct snd_pcm_hw_params *params,
			     struct snd_soc_dai *dai)
{
	struct snd_soc_component *component = dai->component;
	struct tfa989x *tfa989x = snd_soc_component_get_drvdata(component);
	int sr, ret;

	sr = tfa989x_find_sample_rate(params_rate(params));
	if (sr < 0)
		return sr;

	mutex_lock(&tfa989x->lock);
	tfa989x->sample_rate_idx = sr;
	ret = snd_soc_component_update_bits(component, TFA989X_I2SREG,
					    TFA989X_I2SREG_I2SSR_MSK,
					    sr << TFA989X_I2SREG_I2SSR);
	mutex_unlock(&tfa989x->lock);

	return ret;
}

static const struct snd_soc_dai_ops tfa989x_dai_ops = {
	.hw_params = tfa989x_hw_params,
};

static struct snd_soc_dai_driver tfa989x_dai = {
	.name = "tfa989x-hifi",
	.playback = {
		.stream_name	= "HiFi Playback",
		.formats	= SNDRV_PCM_FMTBIT_S16_LE,
		.rates		= SNDRV_PCM_RATE_8000_48000,
		.rate_min	= 8000,
		.rate_max	= 48000,
		.channels_min	= 1,
		.channels_max	= 2,
	},
	.ops = &tfa989x_dai_ops,
};

static int tfa9890_init(struct regmap *regmap)
{
	int ret;

	/* temporarily allow access to hidden registers */
	ret = regmap_write(regmap, TFA989X_HIDE_UNHIDE_KEY, 0x5a6b);
	if (ret)
		return ret;

	/* update PLL registers */
	ret = regmap_set_bits(regmap, 0x59, 0x3);
	if (ret)
		return ret;

	/* hide registers again */
	ret = regmap_write(regmap, TFA989X_HIDE_UNHIDE_KEY, 0x0000);
	if (ret)
		return ret;

	return regmap_write(regmap, TFA989X_CURRENTSENSE2, 0x7BE1);
}

static const struct tfa989x_rev tfa9890_rev = {
	.rev	= TFA9890_REVISION,
	.init	= tfa9890_init,
};

static const struct reg_sequence tfa9895_reg_init[] = {
	/* some other registers must be set for optimal amplifier behaviour */
	{ TFA989X_BAT_PROT, 0x13ab },
	{ TFA989X_AUDIO_CTR, 0x001f },

	/* peak voltage protection is always on, but may be written */
	{ TFA989X_SPKR_CALIBRATION, 0x3c4e },

	/* TFA989X_SYSCTRL_DCA = 0 */
	{ TFA989X_SYS_CTRL, 0x024d },
	{ TFA989X_PWM_CONTROL, 0x0308 },
	{ TFA989X_CURRENTSENSE4, 0x0e82 },
};

static int tfa9895_init(struct regmap *regmap)
{
	return regmap_multi_reg_write(regmap, tfa9895_reg_init,
				      ARRAY_SIZE(tfa9895_reg_init));
}

static const struct tfa989x_rev tfa9895_rev = {
	.rev	= TFA9895_REVISION,
	.init	= tfa9895_init,
};

static int tfa9897_init(struct regmap *regmap)
{
	int ret;

	/* Reduce slewrate by clearing iddqtestbst to avoid booster damage */
	ret = regmap_write(regmap, TFA989X_CURRENTSENSE3, 0x0300);
	if (ret)
		return ret;

	/* Enable clipping */
	ret = regmap_clear_bits(regmap, TFA989X_CURRENTSENSE4, 0x1);
	if (ret)
		return ret;

	/* Set required TDM configuration */
	return regmap_write(regmap, 0x14, 0x0);
}

static const struct tfa989x_rev tfa9897_rev = {
	.rev	= TFA9897_REVISION,
	.init	= tfa9897_init,
};

/*
 * Note: At the moment this driver bypasses the "CoolFlux DSP" built into the
 * TFA989X amplifiers. Unfortunately, there seems to be absolutely
 * no documentation for it - the public "short datasheets" do not provide
 * any information about the DSP or available registers.
 *
 * Usually the TFA989X amplifiers are configured through proprietary userspace
 * libraries. There are also some (rather complex) kernel drivers but even those
 * rely on obscure firmware blobs for configuration (so-called "containers").
 * They seem to contain different "profiles" with tuned speaker settings, sample
 * rates and volume steps (which would be better exposed as separate ALSA mixers).
 *
 * Bypassing the DSP disables volume control (and perhaps some speaker
 * optimization?), but at least allows using the speaker without obscure
 * kernel drivers and firmware.
 *
 * Ideally NXP (or now Goodix) should release proper documentation for these
 * amplifiers so that support for the "CoolFlux DSP" can be implemented properly.
 */
static int tfa989x_dsp_bypass(struct regmap *regmap)
{
	int ret;

	/* Clear CHSA to bypass DSP and take input from I2S 1 left channel */
	ret = regmap_clear_bits(regmap, TFA989X_I2SREG, TFA989X_I2SREG_CHSA_MSK);
	if (ret)
		return ret;

	/* Set DCDC compensation to off and speaker impedance to 8 ohm */
	ret = regmap_update_bits(regmap, TFA989X_I2S_SEL_REG,
				 TFA989X_I2S_SEL_REG_DCFG_MSK |
				 TFA989X_I2S_SEL_REG_SPKR_MSK,
				 TFA989X_I2S_SEL_REG_SPKR_MSK);
	if (ret)
		return ret;

	/* Set DCDC to follower mode and disable CoolFlux DSP */
	return regmap_clear_bits(regmap, TFA989X_SYS_CTRL,
				 BIT(TFA989X_SYS_CTRL_DCA) |
				 BIT(TFA989X_SYS_CTRL_CFE) |
				 BIT(TFA989X_SYS_CTRL_AMPC));
}

static void tfa989x_regulator_disable(void *data)
{
	struct tfa989x *tfa989x = data;

	regulator_disable(tfa989x->vddd_supply);
}

static int tfa989x_i2c_probe(struct i2c_client *i2c)
{
	struct device *dev = &i2c->dev;
	const struct tfa989x_rev *rev;
	struct tfa989x *tfa989x;
	struct regmap *regmap;
	unsigned int val;
	int ret;

	rev = device_get_match_data(dev);
	if (!rev) {
		dev_err(dev, "unknown device revision\n");
		return -ENODEV;
	}

	tfa989x = devm_kzalloc(dev, sizeof(*tfa989x), GFP_KERNEL);
	if (!tfa989x)
		return -ENOMEM;

	tfa989x->rev = rev;
	tfa989x->i2c = i2c;
	mutex_init(&tfa989x->lock);
	tfa989x->sample_rate_idx = 8;	/* default 48 kHz */
	tfa989x->profile = TFA_PROFILE_MUSIC;
	tfa989x->active_profile = TFA_PROFILE_BYPASS;
	i2c_set_clientdata(i2c, tfa989x);

	ret = devm_add_action_or_reset(dev, tfa989x_release_fw, tfa989x);
	if (ret)
		return ret;

	tfa989x->vddd_supply = devm_regulator_get(dev, "vddd");
	if (IS_ERR(tfa989x->vddd_supply))
		return dev_err_probe(dev, PTR_ERR(tfa989x->vddd_supply),
				     "Failed to get vddd regulator\n");

	if (tfa989x->rev->rev == TFA9897_REVISION) {
		tfa989x->rcv_gpiod = devm_gpiod_get_optional(dev, "rcv", GPIOD_OUT_LOW);
		if (IS_ERR(tfa989x->rcv_gpiod))
			return PTR_ERR(tfa989x->rcv_gpiod);
	}

	regmap = devm_regmap_init_i2c(i2c, &tfa989x_regmap);
	if (IS_ERR(regmap))
		return PTR_ERR(regmap);
	tfa989x->regmap = regmap;

	ret = regulator_enable(tfa989x->vddd_supply);
	if (ret) {
		dev_err(dev, "Failed to enable vddd regulator: %d\n", ret);
		return ret;
	}

	ret = devm_add_action_or_reset(dev, tfa989x_regulator_disable, tfa989x);
	if (ret)
		return ret;

	tfa989x->reset_gpiod = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(tfa989x->reset_gpiod))
		return PTR_ERR(tfa989x->reset_gpiod);

	if (tfa989x->reset_gpiod) {
		/* Assert reset (high), wait, de-assert (low), wait for PLL/I2C readiness */
		gpiod_set_value_cansleep(tfa989x->reset_gpiod, 1);
		usleep_range(1000, 2000);
		gpiod_set_value_cansleep(tfa989x->reset_gpiod, 0);
		usleep_range(2000, 5000);
	}

	/* Bypass regcache for reset and init sequence */
	regcache_cache_bypass(regmap, true);

	/* Dummy read to generate i2c clocks, required on some devices */
	regmap_read(regmap, TFA989X_REVISIONNUMBER, &val);

	ret = regmap_read(regmap, TFA989X_REVISIONNUMBER, &val);
	if (ret) {
		dev_err(dev, "failed to read revision number: %d\n", ret);
		return ret;
	}

	val &= TFA989X_REVISIONNUMBER_REV_MSK;
	if (val != rev->rev) {
		dev_err(dev, "invalid revision number, expected %#x, got %#x\n",
			rev->rev, val);
		return -ENODEV;
	}

	ret = regmap_write(regmap, TFA989X_SYS_CTRL, BIT(TFA989X_SYS_CTRL_I2CR));
	if (ret) {
		dev_err(dev, "failed to reset I2C registers: %d\n", ret);
		return ret;
	}

	ret = rev->init(regmap);
	if (ret) {
		dev_err(dev, "failed to initialize registers: %d\n", ret);
		return ret;
	}

	ret = tfa989x_dsp_bypass(regmap);
	if (ret) {
		dev_err(dev, "failed to enable DSP bypass: %d\n", ret);
		return ret;
	}
	regcache_cache_bypass(regmap, false);

	return devm_snd_soc_register_component(dev, &tfa989x_component,
					       &tfa989x_dai, 1);
}

static const struct of_device_id tfa989x_of_match[] = {
	{ .compatible = "nxp,tfa9890", .data = &tfa9890_rev },
	{ .compatible = "nxp,tfa9895", .data = &tfa9895_rev },
	{ .compatible = "nxp,tfa9897", .data = &tfa9897_rev },
	{ }
};
MODULE_DEVICE_TABLE(of, tfa989x_of_match);

static struct i2c_driver tfa989x_i2c_driver = {
	.driver = {
		.name = "tfa989x",
		.of_match_table = tfa989x_of_match,
	},
	.probe = tfa989x_i2c_probe,
};
module_i2c_driver(tfa989x_i2c_driver);

MODULE_DESCRIPTION("ASoC NXP/Goodix TFA989X (TFA1) driver");
MODULE_AUTHOR("Stephan Gerhold <stephan@gerhold.net>");
MODULE_LICENSE("GPL");
