// SPDX-License-Identifier: GPL-2.0+
/*
 * Audience ES705 Audio DSP driver (SPI control + DHWPT / PDM mic routing DAI)
 *
 * Boots the ES705 over SPI on first audio prepare so /vendor/firmware is
 * available on the root filesystem, places it into Direct Hardware Pass-Through
 * (Port D <-> Port A), and exposes the "ES705 Route" kcontrol for switching
 * between DHWPT and 48 kHz built-in PDM microphone / VoIP DSP routes.
 */

#include <linux/build_bug.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pm.h>
#include <linux/regulator/consumer.h>
#include <linux/spi/spi.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>

#define ES_SYNC_ACK			0x80000000
#define ES_SPI_SBL_SYNC_CMD		0x80000000
#define ES_SPI_SBL_SYNC_ACK		0x8000FFFF
#define ES_SPI_SYNC_CMD			0x0000
#define ES_SPI_SYNC_ACK			0x0000
#define ES_SPI_BOOT_CMD			0x0001
#define ES_SPI_BOOT_ACK			0x0001
#define ES_SET_EVENT_RESP_RISING	0x901a0004
#define ES_GET_EVENT_CMD		0x806d0000
#define ES_MASK_INTR_EVENT		0x0000ffff
#define ES_NO_EVENT			0x0000
#define ES_EVENT_ROUTE_RECOVER		0x0008
#define ES705_CMD_NO_RESP		BIT(28)
#define ES705_CMD_INVALID_RESP_MASK	0xffff0000
#define ES705_CMD_INVALID_RESP		0xffff0000
#define ES705_FW_NAME			"audience-es705-fw.bin"

/*
 * Bounce buffer and firmware chunk size. Each spi_write() incurs ~5.8 ms
 * of PIO transfer overhead on s3c64xx SPI, so 4 KiB keeps boot ~1.1 s.
 */
#define ES705_SPI_PACKET		4096
#define ES705_CMD_POLL_RETRIES		120
#define ES705_CMD_SEND_RETRIES		3

#define ES705_RATES			SNDRV_PCM_RATE_8000_192000
#define ES705_VOICE_RATES		(SNDRV_PCM_RATE_8000 | SNDRV_PCM_RATE_16000)
#define ES705_FORMATS			(SNDRV_PCM_FMTBIT_S16_LE | \
					 SNDRV_PCM_FMTBIT_S20_3LE | \
					 SNDRV_PCM_FMTBIT_S24_LE | \
					 SNDRV_PCM_FMTBIT_S32_LE)

enum es705_route {
	ES705_ROUTE_DHWPT = 0,
	ES705_ROUTE_BOARD_MIC,
	ES705_ROUTE_BOARD_MIC_NS,
	ES705_ROUTE_BOARD_MIC_DRC,
	ES705_ROUTE_VOIP_HANDSET,
	ES705_ROUTE_VOIP_SPEAKER,
	ES705_ROUTE_VOIP_HEADPHONE,
	ES705_ROUTE_VOIP_HEADSET,
	ES705_ROUTE_VOIP_BT,
	ES705_ROUTE_VOIP_BT_NREC_OFF,
	ES705_ROUTE_VOICE_NB_HANDSET,
	ES705_ROUTE_VOICE_NB_SPEAKER,
	ES705_ROUTE_VOICE_NB_HEADPHONE,
	ES705_ROUTE_VOICE_NB_HEADSET,
	ES705_ROUTE_VOICE_NB_BT,
	ES705_ROUTE_VOICE_NB_BT_NREC_OFF,
	ES705_ROUTE_VOICE_WB_HANDSET,
	ES705_ROUTE_VOICE_WB_SPEAKER,
	ES705_ROUTE_VOICE_WB_HEADPHONE,
	ES705_ROUTE_VOICE_WB_HEADSET,
	ES705_ROUTE_VOICE_WB_BT,
	ES705_ROUTE_VOICE_WB_BT_NREC_OFF,
	ES705_ROUTE_MAX,
};

#define ES705_ROUTE_NONE		(-1)

static const char * const es705_route_texts[] = {
	[ES705_ROUTE_DHWPT]			= "DHWPT",
	[ES705_ROUTE_BOARD_MIC]			= "Board Mic",
	[ES705_ROUTE_BOARD_MIC_NS]		= "Board Mic NS",
	[ES705_ROUTE_BOARD_MIC_DRC]		= "Board Mic DRC",
	[ES705_ROUTE_VOIP_HANDSET]		= "VoIP Handset",
	[ES705_ROUTE_VOIP_SPEAKER]		= "VoIP Speaker",
	[ES705_ROUTE_VOIP_HEADPHONE]		= "VoIP Headphone",
	[ES705_ROUTE_VOIP_HEADSET]		= "VoIP Headset",
	[ES705_ROUTE_VOIP_BT]			= "VoIP BT",
	[ES705_ROUTE_VOIP_BT_NREC_OFF]		= "VoIP BT NREC Off",
	[ES705_ROUTE_VOICE_NB_HANDSET]		= "Voice NB Handset",
	[ES705_ROUTE_VOICE_NB_SPEAKER]		= "Voice NB Speaker",
	[ES705_ROUTE_VOICE_NB_HEADPHONE]	= "Voice NB Headphone",
	[ES705_ROUTE_VOICE_NB_HEADSET]		= "Voice NB Headset",
	[ES705_ROUTE_VOICE_NB_BT]		= "Voice NB BT",
	[ES705_ROUTE_VOICE_NB_BT_NREC_OFF]	= "Voice NB BT NREC Off",
	[ES705_ROUTE_VOICE_WB_HANDSET]		= "Voice WB Handset",
	[ES705_ROUTE_VOICE_WB_SPEAKER]		= "Voice WB Speaker",
	[ES705_ROUTE_VOICE_WB_HEADPHONE]	= "Voice WB Headphone",
	[ES705_ROUTE_VOICE_WB_HEADSET]		= "Voice WB Headset",
	[ES705_ROUTE_VOICE_WB_BT]		= "Voice WB BT",
	[ES705_ROUTE_VOICE_WB_BT_NREC_OFF]	= "Voice WB BT NREC Off",
};

static_assert(ARRAY_SIZE(es705_route_texts) == ES705_ROUTE_MAX);

static inline bool es705_is_voice_route(enum es705_route route)
{
	return route >= ES705_ROUTE_VOICE_NB_HANDSET &&
	       route <= ES705_ROUTE_VOICE_WB_BT_NREC_OFF;
}

static inline bool es705_is_48k_route(enum es705_route route)
{
	return route != ES705_ROUTE_DHWPT && !es705_is_voice_route(route);
}

struct es705_route_desc {
	const u32 *cmds;
	size_t num_cmds;
};

struct es705_priv {
	struct spi_device *spi;
	struct device *dev;
	struct clk *mclk;
	struct clk *clk32k;
	struct regulator *vdd_core;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *wakeup_gpio;
	struct mutex lock; /* Serializes SPI traffic, routing, and power/boot state */
	u8 *spi_buf;
	int irq;
	bool clks_on;
	bool vdd_on;
	bool booted;
	enum es705_route desired_route;
	int active_route;
	unsigned int stream_rate[2];
	unsigned int voice_stream_rate[2];
	unsigned int dhwpt_active;
	unsigned int voice_active;
	unsigned int porta_active;
};

static int es705_set_clocks(struct es705_priv *es705, bool on)
{
	int ret;

	if (on == es705->clks_on)
		return 0;

	if (on) {
		ret = clk_prepare_enable(es705->mclk);
		if (ret)
			return ret;
		ret = clk_prepare_enable(es705->clk32k);
		if (ret) {
			clk_disable_unprepare(es705->mclk);
			return ret;
		}
	} else {
		clk_disable_unprepare(es705->clk32k);
		clk_disable_unprepare(es705->mclk);
	}

	es705->clks_on = on;
	return 0;
}

static void es705_halt_locked(struct es705_priv *es705)
{
	lockdep_assert_held(&es705->lock);

	es705->booted = false;
	es705->active_route = ES705_ROUTE_NONE;

	if (es705->reset_gpio)
		gpiod_set_value_cansleep(es705->reset_gpio, 0);

	if (es705->vdd_on && es705->vdd_core) {
		regulator_disable(es705->vdd_core);
		es705->vdd_on = false;
	}

	es705_set_clocks(es705, false);
}

static int es705_init_hw(struct es705_priv *es705)
{
	struct device *dev = es705->dev;
	int ret;

	/* RESET_N must not be released without reference clocks present. */
	ret = es705_set_clocks(es705, true);
	if (ret) {
		dev_err(dev, "Failed to enable ES705 clocks: %d\n", ret);
		return ret;
	}
	usleep_range(2000, 3000);

	if (es705->reset_gpio)
		gpiod_set_value_cansleep(es705->reset_gpio, 0);

	if (es705->vdd_core) {
		if (!es705->vdd_on) {
			ret = regulator_enable(es705->vdd_core);
			if (ret == 0)
				es705->vdd_on = true;
			else
				dev_warn(dev, "Failed to enable vdd-core: %d\n", ret);
		}
		if (es705->vdd_on) {
			ret = regulator_disable(es705->vdd_core);
			if (ret == 0)
				es705->vdd_on = false;
			else
				dev_warn(dev, "Failed to disable vdd-core: %d\n", ret);
			usleep_range(10000, 12000);
			ret = regulator_enable(es705->vdd_core);
			if (ret == 0)
				es705->vdd_on = true;
			else
				dev_err(dev, "Failed to re-enable vdd-core: %d\n", ret);
		}
		usleep_range(5000, 6000);
	}

	if (es705->reset_gpio) {
		gpiod_set_value_cansleep(es705->reset_gpio, 0);
		usleep_range(5000, 6000);
		gpiod_set_value_cansleep(es705->reset_gpio, 1);
		msleep(20);
	}

	if (es705->wakeup_gpio) {
		gpiod_set_value_cansleep(es705->wakeup_gpio, 1);
		usleep_range(1000, 2000);
	}

	return 0;
}

static int es705_spi_write(struct es705_priv *es705, const void *data, size_t len)
{
	if (WARN_ON(len > ES705_SPI_PACKET))
		return -EINVAL;
	memcpy(es705->spi_buf, data, len);
	return spi_write(es705->spi, es705->spi_buf, len);
}

static int es705_spi_read(struct es705_priv *es705, void *data, size_t len)
{
	int ret;

	if (WARN_ON(len > ES705_SPI_PACKET))
		return -EINVAL;
	ret = spi_read(es705->spi, es705->spi_buf, len);
	if (ret == 0)
		memcpy(data, es705->spi_buf, len);
	return ret;
}

static int es705_spi_cmd(struct es705_priv *es705, u32 cmd, u32 *resp)
{
	struct device *dev = es705->dev;
	__be32 cmd_be = cpu_to_be32(cmd);
	__be16 resp16 = 0, resp16_lo = 0;
	bool no_resp = !!(cmd & ES705_CMD_NO_RESP);
	int ret, retry = ES705_CMD_POLL_RETRIES;

	*resp = 0;

	ret = es705_spi_write(es705, &cmd_be, sizeof(cmd_be));
	if (ret < 0) {
		dev_err(dev, "Failed to write SPI cmd 0x%08x: %d\n", cmd, ret);
		return ret;
	}

	if (no_resp) {
		/* Commands with BIT(28) set are write-only without chip response */
		usleep_range(3000, 5000);
		return 0;
	}

	usleep_range(1000, 1500);

	while (retry-- > 0) {
		ret = es705_spi_read(es705, &resp16, sizeof(resp16));
		if (ret < 0) {
			dev_err(dev, "Failed to read SPI cmd response: %d\n", ret);
			return ret;
		}

		if (resp16 != 0) {
			ret = es705_spi_read(es705, &resp16_lo, sizeof(resp16_lo));
			if (ret < 0) {
				dev_err(dev, "Failed to read SPI cmd response low: %d\n", ret);
				return ret;
			}

			*resp = ((u32)be16_to_cpu(resp16) << 16) | be16_to_cpu(resp16_lo);

			if ((*resp & ES705_CMD_INVALID_RESP_MASK) == ES705_CMD_INVALID_RESP) {
				dev_err(dev, "ES705 rejected cmd 0x%08x (resp 0x%08x)\n",
					cmd, *resp);
				return -EINVAL;
			}
			return 0;
		}

		usleep_range(1000, 1500);
	}

	dev_warn(dev, "ES705 cmd 0x%08x timed out waiting for response\n", cmd);
	return -ETIMEDOUT;
}

static int es705_send_cmd_block_locked(struct es705_priv *es705,
				       const u32 *cmds, size_t num_cmds)
{
	struct device *dev = es705->dev;
	size_t i;

	lockdep_assert_held(&es705->lock);

	for (i = 0; i < num_cmds; i++) {
		u32 cmd = cmds[i];
		u32 resp = 0;
		int attempt, ret = 0;

		for (attempt = 0; attempt < ES705_CMD_SEND_RETRIES; attempt++) {
			ret = es705_spi_cmd(es705, cmd, &resp);
			if (ret == -EINVAL)
				return ret;

			if (ret == 0 && !(cmd & ES705_CMD_NO_RESP) &&
			    (resp & 0xffff0000) != (cmd & 0xffff0000)) {
				dev_warn(dev,
					 "ES705 cmd 0x%08x unexpected resp 0x%08x (attempt %d/%d)\n",
					 cmd, resp, attempt + 1, ES705_CMD_SEND_RETRIES);
				ret = -EIO;
			}

			if (ret == 0)
				break;

			if (attempt + 1 < ES705_CMD_SEND_RETRIES)
				usleep_range(3000, 5000);
		}

		if (ret < 0) {
			dev_err(dev, "Failed to send ES705 cmd 0x%08x: %d\n", cmd, ret);
			return ret;
		}

		dev_dbg(dev, "ES705 cmd 0x%08x -> resp 0x%08x\n", cmd, resp);
		usleep_range(5000, 6000);
	}

	return 0;
}

static const u32 es705_stop_route_cmds[] = {
	0x904e0000, /* Smooth rate to 0 */
	0x903101f7, /* Preset 503: Port A slave */
	0x90310200, /* Preset 512: Port D slave */
	0x90310482, /* Preset 1154: Inactive DSP route */
	0x80620008, /* Stop voice/media algo */
};

static const u32 es705_route_dhwpt_cmds[] = {
	0x904e0000, /* Smooth rate to 0 */
	0x903101f7, /* Preset 503: Port A slave */
	0x90310200, /* Preset 512: Port D slave */
	0x90310482, /* Preset 1154: Inactive DSP route */
	0x80620008, /* Stop voice/media algo */
	0x805200f3, /* DHWPT: Port D to A, clock from Port D */
};

static const u32 es705_route_board_mic_cmds[] = {
	0x90520000, /* DHWPT disable */
	0x903101f5, /* Preset 501: Port A master 48 kHz (Port D remains slave) */
	0x90310a3d, /* Preset 2621: Stereo PDM2+PDM3 record + full-duplex UI/music PB */
	0x8031028e, /* Preset 654: Avalon Record 24K NR-OFF (+25 dB digital mic gain) */
};

static const u32 es705_route_board_mic_ns_cmds[] = {
	0x90520000, /* DHWPT disable */
	0x903101f5, /* Preset 501: Port A master 48 kHz */
	0x90310a3d, /* Preset 2621: Stereo PDM2+PDM3 record + full-duplex UI/music PB */
	0x8031028d, /* Preset 653: Avalon Record 24K NS-ON (10 dB NS) */
};

static const u32 es705_route_board_mic_drc_cmds[] = {
	0x90520000, /* DHWPT disable */
	0x903101f5, /* Preset 501: Port A master 48 kHz */
	0x90310a3d, /* Preset 2621: Stereo PDM2+PDM3 record + full-duplex UI/music PB */
	0x80310290, /* Preset 656: Avalon Record 24K NR-OFF + DRC-ON */
};

static const u32 es705_route_voip_handset_cmds[] = {
	0x90520000, /* DHWPT disable */
	0x903101f5, /* Preset 501: Port A master 48 kHz */
	0x9031041b, /* Preset 1051: 48 kHz 2-Mic CT VoIP + far-end PB */
	0x8031022a, /* Preset 554: CT 2-Mic NS+AEC algo */
};

static const u32 es705_route_voip_speaker_cmds[] = {
	0x90520000, /* DHWPT disable */
	0x903101f5, /* Preset 501: Port A master 48 kHz */
	0x9031044d, /* Preset 1101: 48 kHz 2-Mic FT VoIP + AEC speaker-ref */
	0x8031039d, /* Preset 925: FT 2-Mic NS+AEC algo */
};

static const u32 es705_route_voip_headphone_cmds[] = {
	0x90520000, /* DHWPT disable */
	0x903101f5, /* Preset 501: Port A master 48 kHz */
	0x903103ed, /* Preset 1005: 48 kHz 3-segment headphone VoIP */
	0x80310250, /* Preset 592: 3-segment headphone VoIP algo */
};

static const u32 es705_route_voip_headset_cmds[] = {
	0x90520000, /* DHWPT disable */
	0x903101f5, /* Preset 501: Port A master 48 kHz */
	0x903103ee, /* Preset 1006: 48 kHz BT/WHS VoIP */
	0x8031024e, /* Preset 590: BT/WHS VoIP algo (NS/AEC on) */
};

static const u32 es705_route_voip_bt_nrec_off_cmds[] = {
	0x90520000, /* DHWPT disable */
	0x903101f5, /* Preset 501: Port A master 48 kHz */
	0x903103ee, /* Preset 1006: 48 kHz BT/WHS VoIP */
	0x80310252, /* Preset 594: BT/WHS algo (NS/AEC off) */
};

/*
 * Cellular Voice Call routes (NB = stock 30..35, WB = stock 40..45).
 * Verified byte-for-byte against Flyme 5.1.5.0/8.0.5.0 bno:65152 firmware:
 * Port A is set to 16 kHz (#502), and the route presets (#1332/#1363/#1313/#1315)
 * bridge Port B (Shannon 333 CP PCM) to Port D (16 kHz I2S slave clocked by
 * WM8998 AIF1 master, matching Flyme 8 Media Back End). Returning to DHWPT
 * sends #503/#512 to restore Port A/D slave pass-through.
 */
static const u32 es705_route_voice_nb_handset_cmds[] = {
	0x90520000, /* DHWPT disable */
	0x903101f6, /* Preset 502: Port A master 16 kHz */
	0x80310534, /* Preset 1332: CT 2-Mic NB/WB (wait for route ACK) */
	0x8031022a, /* Preset 554: CT 2-Mic NB algo */
};

static const u32 es705_route_voice_nb_speaker_cmds[] = {
	0x90520000, /* DHWPT disable */
	0x903101f6, /* Preset 502: Port A master 16 kHz */
	0x80310553, /* Preset 1363: FT 2-Mic NB/WB w/ AEC (wait for route ACK) */
	0x8031039d, /* Preset 925: FT 2-Mic NB algo */
};

static const u32 es705_route_voice_nb_headphone_cmds[] = {
	0x90520000, /* DHWPT disable */
	0x903101f6, /* Preset 502: Port A master 16 kHz */
	0x80310521, /* Preset 1313: 3-segment headphone NB/WB (wait for route ACK) */
	0x80310250, /* Preset 592: 3-segment headphone NB algo */
};

static const u32 es705_route_voice_nb_headset_cmds[] = {
	0x90520000, /* DHWPT disable */
	0x903101f6, /* Preset 502: Port A master 16 kHz */
	0x80310523, /* Preset 1315: BT/WHS NB/WB (wait for route ACK) */
	0x8031024e, /* Preset 590: BT/WHS NB algo (NREC on) */
};

static const u32 es705_route_voice_nb_bt_nrec_off_cmds[] = {
	0x90520000, /* DHWPT disable */
	0x903101f6, /* Preset 502: Port A master 16 kHz */
	0x80310523, /* Preset 1315: BT/WHS NB/WB (wait for route ACK) */
	0x80310252, /* Preset 594: BT/WHS NB algo (NREC off) */
};

static const u32 es705_route_voice_wb_handset_cmds[] = {
	0x90520000, /* DHWPT disable */
	0x903101f6, /* Preset 502: Port A master 16 kHz */
	0x80310534, /* Preset 1332: CT 2-Mic NB/WB (wait for route ACK) */
	0x8031022b, /* Preset 555: CT 2-Mic WB algo */
};

static const u32 es705_route_voice_wb_speaker_cmds[] = {
	0x90520000, /* DHWPT disable */
	0x903101f6, /* Preset 502: Port A master 16 kHz */
	0x80310553, /* Preset 1363: FT 2-Mic NB/WB w/ AEC (wait for route ACK) */
	0x8031039e, /* Preset 926: FT 2-Mic WB algo */
};

static const u32 es705_route_voice_wb_headphone_cmds[] = {
	0x90520000, /* DHWPT disable */
	0x903101f6, /* Preset 502: Port A master 16 kHz */
	0x80310521, /* Preset 1313: 3-segment headphone NB/WB (wait for route ACK) */
	0x80310251, /* Preset 593: 3-segment headphone WB algo */
};

static const u32 es705_route_voice_wb_headset_cmds[] = {
	0x90520000, /* DHWPT disable */
	0x903101f6, /* Preset 502: Port A master 16 kHz */
	0x80310523, /* Preset 1315: BT/WHS NB/WB (wait for route ACK) */
	0x8031024f, /* Preset 591: BT/WHS WB algo (NREC on) */
};

static const u32 es705_route_voice_wb_bt_nrec_off_cmds[] = {
	0x90520000, /* DHWPT disable */
	0x903101f6, /* Preset 502: Port A master 16 kHz */
	0x80310523, /* Preset 1315: BT/WHS NB/WB (wait for route ACK) */
	0x80310253, /* Preset 595: BT/WHS WB algo (NREC off) */
};

static const struct es705_route_desc es705_routes[ES705_ROUTE_MAX] = {
	[ES705_ROUTE_DHWPT] = {
		.cmds		= es705_route_dhwpt_cmds,
		.num_cmds	= ARRAY_SIZE(es705_route_dhwpt_cmds),
	},
	[ES705_ROUTE_BOARD_MIC] = {
		.cmds		= es705_route_board_mic_cmds,
		.num_cmds	= ARRAY_SIZE(es705_route_board_mic_cmds),
	},
	[ES705_ROUTE_BOARD_MIC_NS] = {
		.cmds		= es705_route_board_mic_ns_cmds,
		.num_cmds	= ARRAY_SIZE(es705_route_board_mic_ns_cmds),
	},
	[ES705_ROUTE_BOARD_MIC_DRC] = {
		.cmds		= es705_route_board_mic_drc_cmds,
		.num_cmds	= ARRAY_SIZE(es705_route_board_mic_drc_cmds),
	},
	[ES705_ROUTE_VOIP_HANDSET] = {
		.cmds		= es705_route_voip_handset_cmds,
		.num_cmds	= ARRAY_SIZE(es705_route_voip_handset_cmds),
	},
	[ES705_ROUTE_VOIP_SPEAKER] = {
		.cmds		= es705_route_voip_speaker_cmds,
		.num_cmds	= ARRAY_SIZE(es705_route_voip_speaker_cmds),
	},
	[ES705_ROUTE_VOIP_HEADPHONE] = {
		.cmds		= es705_route_voip_headphone_cmds,
		.num_cmds	= ARRAY_SIZE(es705_route_voip_headphone_cmds),
	},
	[ES705_ROUTE_VOIP_HEADSET] = {
		.cmds		= es705_route_voip_headset_cmds,
		.num_cmds	= ARRAY_SIZE(es705_route_voip_headset_cmds),
	},
	[ES705_ROUTE_VOIP_BT] = {
		.cmds		= es705_route_voip_headset_cmds,
		.num_cmds	= ARRAY_SIZE(es705_route_voip_headset_cmds),
	},
	[ES705_ROUTE_VOIP_BT_NREC_OFF] = {
		.cmds		= es705_route_voip_bt_nrec_off_cmds,
		.num_cmds	= ARRAY_SIZE(es705_route_voip_bt_nrec_off_cmds),
	},
	[ES705_ROUTE_VOICE_NB_HANDSET] = {
		.cmds		= es705_route_voice_nb_handset_cmds,
		.num_cmds	= ARRAY_SIZE(es705_route_voice_nb_handset_cmds),
	},
	[ES705_ROUTE_VOICE_NB_SPEAKER] = {
		.cmds		= es705_route_voice_nb_speaker_cmds,
		.num_cmds	= ARRAY_SIZE(es705_route_voice_nb_speaker_cmds),
	},
	[ES705_ROUTE_VOICE_NB_HEADPHONE] = {
		.cmds		= es705_route_voice_nb_headphone_cmds,
		.num_cmds	= ARRAY_SIZE(es705_route_voice_nb_headphone_cmds),
	},
	[ES705_ROUTE_VOICE_NB_HEADSET] = {
		.cmds		= es705_route_voice_nb_headset_cmds,
		.num_cmds	= ARRAY_SIZE(es705_route_voice_nb_headset_cmds),
	},
	[ES705_ROUTE_VOICE_NB_BT] = {
		.cmds		= es705_route_voice_nb_headset_cmds,
		.num_cmds	= ARRAY_SIZE(es705_route_voice_nb_headset_cmds),
	},
	[ES705_ROUTE_VOICE_NB_BT_NREC_OFF] = {
		.cmds		= es705_route_voice_nb_bt_nrec_off_cmds,
		.num_cmds	= ARRAY_SIZE(es705_route_voice_nb_bt_nrec_off_cmds),
	},
	[ES705_ROUTE_VOICE_WB_HANDSET] = {
		.cmds		= es705_route_voice_wb_handset_cmds,
		.num_cmds	= ARRAY_SIZE(es705_route_voice_wb_handset_cmds),
	},
	[ES705_ROUTE_VOICE_WB_SPEAKER] = {
		.cmds		= es705_route_voice_wb_speaker_cmds,
		.num_cmds	= ARRAY_SIZE(es705_route_voice_wb_speaker_cmds),
	},
	[ES705_ROUTE_VOICE_WB_HEADPHONE] = {
		.cmds		= es705_route_voice_wb_headphone_cmds,
		.num_cmds	= ARRAY_SIZE(es705_route_voice_wb_headphone_cmds),
	},
	[ES705_ROUTE_VOICE_WB_HEADSET] = {
		.cmds		= es705_route_voice_wb_headset_cmds,
		.num_cmds	= ARRAY_SIZE(es705_route_voice_wb_headset_cmds),
	},
	[ES705_ROUTE_VOICE_WB_BT] = {
		.cmds		= es705_route_voice_wb_headset_cmds,
		.num_cmds	= ARRAY_SIZE(es705_route_voice_wb_headset_cmds),
	},
	[ES705_ROUTE_VOICE_WB_BT_NREC_OFF] = {
		.cmds		= es705_route_voice_wb_bt_nrec_off_cmds,
		.num_cmds	= ARRAY_SIZE(es705_route_voice_wb_bt_nrec_off_cmds),
	},
};

static int es705_sbl_handshake(struct es705_priv *es705)
{
	struct device *dev = es705->dev;
	__be32 sync_cmd = cpu_to_be32(ES_SPI_SBL_SYNC_CMD);
	__be32 sync_ack = 0;
	__be16 sbl_sync_cmd = cpu_to_be16(ES_SPI_SYNC_CMD);
	__be16 sbl_sync_ack = 0;
	__be16 boot_cmd = cpu_to_be16(ES_SPI_BOOT_CMD);
	__be16 boot_ack = 0;
	int ret, retry, i;

	/* SBL sync: write 0x80000000, expect 0x8000FFFF */
	for (retry = 0; retry < 10; retry++) {
		sync_ack = 0;
		ret = es705_spi_write(es705, &sync_cmd, sizeof(sync_cmd));
		if (ret == 0) {
			for (i = 0; i < 5; i++) {
				ret = es705_spi_read(es705, &sync_ack, sizeof(sync_ack));
				if (ret == 0 && be32_to_cpu(sync_ack) == ES_SPI_SBL_SYNC_ACK)
					break;
				usleep_range(10000, 11000);
			}
			if (be32_to_cpu(sync_ack) == ES_SPI_SBL_SYNC_ACK)
				break;
		}
		dev_dbg(dev, "ES705 SBL sync retry %d: read 0x%08x\n",
			retry, be32_to_cpu(sync_ack));
		usleep_range(10000, 11000);
	}
	if (be32_to_cpu(sync_ack) != ES_SPI_SBL_SYNC_ACK) {
		dev_err(dev, "ES705 SBL sync failed: got 0x%08x, expected 0x%08x\n",
			be32_to_cpu(sync_ack), ES_SPI_SBL_SYNC_ACK);
		return -EIO;
	}

	/* SBL prepare: write 0x0000, wait 4 ms, expect 0x0000 */
	ret = es705_spi_write(es705, &sbl_sync_cmd, sizeof(sbl_sync_cmd));
	if (ret < 0)
		return ret;
	usleep_range(4000, 5000);
	ret = es705_spi_read(es705, &sbl_sync_ack, sizeof(sbl_sync_ack));
	if (ret < 0 || be16_to_cpu(sbl_sync_ack) != ES_SPI_SYNC_ACK) {
		dev_err(dev, "ES705 SBL prepare ack mismatch: 0x%04x (ret %d)\n",
			be16_to_cpu(sbl_sync_ack), ret);
		return -EIO;
	}

	/* SBL boot: write 0x0001, wait 1 ms, expect 0x0001 */
	for (retry = 0; retry < 5; retry++) {
		ret = es705_spi_write(es705, &boot_cmd, sizeof(boot_cmd));
		if (ret == 0) {
			usleep_range(1000, 1500);
			ret = es705_spi_read(es705, &boot_ack, sizeof(boot_ack));
			if (ret == 0 && be16_to_cpu(boot_ack) == ES_SPI_BOOT_ACK)
				return 0;
		}
		usleep_range(1000, 1500);
	}

	dev_err(dev, "ES705 SBL boot ack mismatch: 0x%04x\n", be16_to_cpu(boot_ack));
	return -EIO;
}

static int es705_boot_locked(struct es705_priv *es705)
{
	struct spi_device *spi = es705->spi;
	struct device *dev = es705->dev;
	const struct firmware *fw;
	size_t offset, chunk;
	ktime_t start;
	u32 resp = 0;
	int ret, retry;

	lockdep_assert_held(&es705->lock);

	ret = request_firmware(&fw, ES705_FW_NAME, dev);
	if (ret) {
		dev_err(dev, "ES705 firmware %s unavailable: %d\n",
			ES705_FW_NAME, ret);
		return ret;
	}

	/* SPI mode 1 (CPOL=0, CPHA=1), 4 MHz, 8-bit */
	spi->mode = SPI_MODE_1;
	spi->max_speed_hz = 4000000;
	spi->bits_per_word = 8;
	ret = spi_setup(spi);
	if (ret < 0) {
		dev_err(dev, "Failed to setup SPI for ES705: %d\n", ret);
		goto err_fw;
	}

	start = ktime_get();
	ret = es705_init_hw(es705);
	if (ret)
		goto err_halt;

	ret = es705_sbl_handshake(es705);
	if (ret)
		goto err_halt;

	for (offset = 0; offset < fw->size; offset += chunk) {
		chunk = min_t(size_t, fw->size - offset, ES705_SPI_PACKET);
		ret = es705_spi_write(es705, fw->data + offset, chunk);
		if (ret < 0) {
			dev_err(dev, "ES705 firmware write failed at %zu: %d\n",
				offset, ret);
			goto err_halt;
		}
	}

	msleep(50);
	for (retry = 0; retry < 50; retry++) {
		ret = es705_spi_cmd(es705, ES_SPI_SBL_SYNC_CMD, &resp);
		if (ret == 0 && resp == ES_SYNC_ACK)
			break;
		usleep_range(10000, 11000);
	}
	if (resp != ES_SYNC_ACK) {
		dev_err(dev, "ES705 post-boot sync failed: resp=0x%08x\n", resp);
		ret = -EIO;
		goto err_halt;
	}

	if (es705->irq > 0) {
		int ev_ret = es705_spi_cmd(es705, ES_SET_EVENT_RESP_RISING, &resp);

		if (ev_ret < 0)
			dev_warn(dev, "Failed to configure ES705 IRQ event response: %d\n",
				 ev_ret);
	}

	/*
	 * Always initialize into DHWPT so Port D is configured as slave (#512)
	 * before any subsequent non-DHWPT capture/VoIP route is loaded.
	 */
	ret = es705_send_cmd_block_locked(es705, es705_route_dhwpt_cmds,
					  ARRAY_SIZE(es705_route_dhwpt_cmds));
	if (ret)
		goto err_halt;

	es705->booted = true;
	es705->active_route = ES705_ROUTE_DHWPT;
	dev_info(dev, "ES705 booted with %zu-byte firmware in %lld ms (DHWPT active)\n",
		 fw->size, ktime_ms_delta(ktime_get(), start));
	release_firmware(fw);
	return 0;

err_halt:
	es705_halt_locked(es705);
err_fw:
	release_firmware(fw);
	return ret;
}

static int es705_apply_route_locked(struct es705_priv *es705,
				    enum es705_route target,
				    bool allow_recover)
{
	struct device *dev = es705->dev;
	const struct es705_route_desc *desc;
	int ret;

	lockdep_assert_held(&es705->lock);

	if (target >= ES705_ROUTE_MAX)
		return -EINVAL;

	if (es705->active_route == (int)target)
		return 0;

	desc = &es705_routes[target];

	/* Tear down an active non-DHWPT DSP route before loading another one. */
	if (target != ES705_ROUTE_DHWPT &&
	    es705->active_route != ES705_ROUTE_DHWPT &&
	    es705->active_route != ES705_ROUTE_NONE) {
		ret = es705_send_cmd_block_locked(es705, es705_stop_route_cmds,
						  ARRAY_SIZE(es705_stop_route_cmds));
		if (ret < 0)
			goto err_route;
		es705->active_route = ES705_ROUTE_NONE;
	}

	ret = es705_send_cmd_block_locked(es705, desc->cmds, desc->num_cmds);
	if (ret < 0)
		goto err_route;

	es705->active_route = target;
	dev_info(dev, "ES705 route active: %s\n", es705_route_texts[target]);
	return 0;

err_route:
	if (allow_recover && (ret == -ETIMEDOUT || ret == -EIO)) {
		int boot_ret;

		dev_warn(dev, "ES705 route '%s' failed (%d), attempting cold recovery\n",
			 es705_route_texts[target], ret);
		es705_halt_locked(es705);
		boot_ret = es705_boot_locked(es705);
		if (boot_ret < 0) {
			dev_err(dev, "ES705 cold recovery boot failed: %d\n", boot_ret);
			return boot_ret;
		}
		if (target == ES705_ROUTE_DHWPT)
			return 0;

		return es705_apply_route_locked(es705, target, false);
	}

	/*
	 * Best-effort return to DHWPT so Port D <-> Port A playback is not left
	 * stranded after a failed route transition.
	 */
	if (es705->booted && target != ES705_ROUTE_DHWPT) {
		int dhwpt_ret;

		dhwpt_ret = es705_send_cmd_block_locked(es705,
							es705_route_dhwpt_cmds,
							ARRAY_SIZE(es705_route_dhwpt_cmds));
		if (dhwpt_ret == 0) {
			es705->active_route = ES705_ROUTE_DHWPT;
		} else {
			dev_err(dev, "ES705 DHWPT fallback failed (%d), halting DSP\n",
				dhwpt_ret);
			es705_halt_locked(es705);
		}
	} else if (es705->booted) {
		es705_halt_locked(es705);
	}

	return ret;
}

static bool es705_primary_active_locked(struct es705_priv *es705)
{
	lockdep_assert_held(&es705->lock);

	return es705->dhwpt_active > 0 ||
	       es705->stream_rate[SNDRV_PCM_STREAM_PLAYBACK] ||
	       es705->stream_rate[SNDRV_PCM_STREAM_CAPTURE];
}

static unsigned int es705_active_non_48k_rate_locked(struct es705_priv *es705)
{
	lockdep_assert_held(&es705->lock);

	if (es705->stream_rate[SNDRV_PCM_STREAM_PLAYBACK] &&
	    es705->stream_rate[SNDRV_PCM_STREAM_PLAYBACK] != 48000)
		return es705->stream_rate[SNDRV_PCM_STREAM_PLAYBACK];
	if (es705->stream_rate[SNDRV_PCM_STREAM_CAPTURE] &&
	    es705->stream_rate[SNDRV_PCM_STREAM_CAPTURE] != 48000)
		return es705->stream_rate[SNDRV_PCM_STREAM_CAPTURE];

	return 0;
}

static int es705_route_get(struct snd_kcontrol *kcontrol,
			   struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_soc_kcontrol_component(kcontrol);
	struct es705_priv *es705 = snd_soc_component_get_drvdata(component);

	mutex_lock(&es705->lock);
	ucontrol->value.enumerated.item[0] = es705->desired_route;
	mutex_unlock(&es705->lock);

	return 0;
}

static int es705_route_put(struct snd_kcontrol *kcontrol,
			   struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_soc_kcontrol_component(kcontrol);
	struct es705_priv *es705 = snd_soc_component_get_drvdata(component);
	unsigned int val = ucontrol->value.enumerated.item[0];
	unsigned int conflict_rate;
	enum es705_route route;
	int ret;

	if (val >= ES705_ROUTE_MAX)
		return -EINVAL;

	route = (enum es705_route)val;

	mutex_lock(&es705->lock);

	if (route == ES705_ROUTE_DHWPT) {
		if (es705->voice_active || es705->porta_active) {
			dev_warn(es705->dev,
				 "Cannot select DHWPT while voice/Port A stream is active (voice=%u porta=%u)\n",
				 es705->voice_active, es705->porta_active);
			mutex_unlock(&es705->lock);
			return -EBUSY;
		}
	} else if (es705_is_48k_route(route)) {
		if (es705->voice_active || es705->porta_active) {
			dev_warn(es705->dev,
				 "Cannot select 48 kHz ES705 route '%s' while voice/Port A is active\n",
				 es705_route_texts[route]);
			mutex_unlock(&es705->lock);
			return -EBUSY;
		}
		conflict_rate = es705_active_non_48k_rate_locked(es705);
		if (conflict_rate) {
			dev_warn(es705->dev,
				 "Cannot select ES705 route '%s' while stream is active at %u Hz\n",
				 es705_route_texts[route], conflict_rate);
			mutex_unlock(&es705->lock);
			return -EBUSY;
		}
	} else if (es705_is_voice_route(route)) {
		if (es705_primary_active_locked(es705)) {
			dev_warn(es705->dev,
				 "Cannot select voice ES705 route '%s' while primary PCM is active\n",
				 es705_route_texts[route]);
			mutex_unlock(&es705->lock);
			return -EBUSY;
		}
	}

	if (route == es705->desired_route &&
	    (!es705->booted || es705->active_route == (int)route)) {
		mutex_unlock(&es705->lock);
		return 0;
	}

	if (!es705->booted) {
		es705->desired_route = route;
		mutex_unlock(&es705->lock);
		return 1;
	}

	ret = es705_apply_route_locked(es705, route, true);
	if (ret == 0) {
		es705->desired_route = route;
		mutex_unlock(&es705->lock);
		return 1;
	}

	es705->desired_route = es705->active_route != ES705_ROUTE_NONE ?
			       (enum es705_route)es705->active_route :
			       ES705_ROUTE_DHWPT;
	mutex_unlock(&es705->lock);
	return ret;
}

static SOC_ENUM_SINGLE_EXT_DECL(es705_route_enum, es705_route_texts);

static const struct snd_kcontrol_new es705_snd_controls[] = {
	SOC_ENUM_EXT("ES705 Route", es705_route_enum,
		     es705_route_get, es705_route_put),
};

static int es705_dai_startup(struct snd_pcm_substream *substream,
			     struct snd_soc_dai *dai)
{
	struct es705_priv *es705 = snd_soc_component_get_drvdata(dai->component);

	mutex_lock(&es705->lock);
	if (es705->voice_active || es705->porta_active) {
		mutex_unlock(&es705->lock);
		return -EBUSY;
	}
	es705->dhwpt_active++;
	mutex_unlock(&es705->lock);
	return 0;
}

static int es705_dai_hw_params(struct snd_pcm_substream *substream,
			       struct snd_pcm_hw_params *params,
			       struct snd_soc_dai *dai)
{
	struct es705_priv *es705 = snd_soc_component_get_drvdata(dai->component);
	unsigned int rate = params_rate(params);
	int ret = 0;

	mutex_lock(&es705->lock);
	if (es705->voice_active || es705->porta_active ||
	    es705_is_voice_route(es705->desired_route)) {
		dev_err(es705->dev,
			"Primary PCM unavailable while ES705 voice route '%s' is active\n",
			es705_route_texts[es705->desired_route]);
		ret = -EBUSY;
		goto out;
	}
	if (es705_is_48k_route(es705->desired_route) && rate != 48000) {
		dev_err(es705->dev,
			"ES705 route '%s' requires 48000 Hz (got %u Hz)\n",
			es705_route_texts[es705->desired_route], rate);
		ret = -EINVAL;
		goto out;
	}
	es705->stream_rate[substream->stream] = rate;
out:
	mutex_unlock(&es705->lock);
	return ret;
}

static int es705_dai_hw_free(struct snd_pcm_substream *substream,
			     struct snd_soc_dai *dai)
{
	struct es705_priv *es705 = snd_soc_component_get_drvdata(dai->component);

	mutex_lock(&es705->lock);
	es705->stream_rate[substream->stream] = 0;
	mutex_unlock(&es705->lock);

	return 0;
}

static void es705_dai_shutdown(struct snd_pcm_substream *substream,
			       struct snd_soc_dai *dai)
{
	struct es705_priv *es705 = snd_soc_component_get_drvdata(dai->component);

	mutex_lock(&es705->lock);
	es705->stream_rate[substream->stream] = 0;
	if (es705->dhwpt_active > 0)
		es705->dhwpt_active--;
	mutex_unlock(&es705->lock);
}

static int es705_dai_prepare(struct snd_pcm_substream *substream,
			     struct snd_soc_dai *dai)
{
	struct es705_priv *es705 = snd_soc_component_get_drvdata(dai->component);
	int ret = 0;

	mutex_lock(&es705->lock);
	if (!es705->booted) {
		ret = es705_boot_locked(es705);
		if (ret < 0)
			goto out;
	}

	if (es705->active_route != (int)es705->desired_route) {
		ret = es705_apply_route_locked(es705, es705->desired_route, true);
		if (ret < 0)
			es705->desired_route =
				es705->active_route != ES705_ROUTE_NONE ?
				(enum es705_route)es705->active_route :
				ES705_ROUTE_DHWPT;
	}
out:
	mutex_unlock(&es705->lock);
	return ret;
}

static const struct snd_soc_dai_ops es705_dai_ops = {
	.startup	= es705_dai_startup,
	.hw_params	= es705_dai_hw_params,
	.hw_free	= es705_dai_hw_free,
	.shutdown	= es705_dai_shutdown,
	.prepare	= es705_dai_prepare,
};

static void es705_maybe_restore_dhwpt_locked(struct es705_priv *es705)
{
	lockdep_assert_held(&es705->lock);

	/*
	 * Restore DHWPT only once BOTH voice (hw:0,2) and Port A voice-mix
	 * (hw:0,4) substreams have closed so Port A clocks are never torn down
	 * underneath an active voice-mix stream.
	 */
	if (es705->voice_active == 0 && es705->porta_active == 0 &&
	    (es705_is_voice_route(es705->desired_route) ||
	     (es705->active_route >= 0 &&
	      es705_is_voice_route((enum es705_route)es705->active_route)))) {
		es705->desired_route = ES705_ROUTE_DHWPT;
		if (es705->booted)
			es705_apply_route_locked(es705, ES705_ROUTE_DHWPT, true);
	}
}

static int es705_voice_dai_startup(struct snd_pcm_substream *substream,
				   struct snd_soc_dai *dai)
{
	struct es705_priv *es705 = snd_soc_component_get_drvdata(dai->component);

	mutex_lock(&es705->lock);
	es705->voice_active++;
	mutex_unlock(&es705->lock);
	return 0;
}

static int es705_voice_dai_hw_params(struct snd_pcm_substream *substream,
				     struct snd_pcm_hw_params *params,
				     struct snd_soc_dai *dai)
{
	struct es705_priv *es705 = snd_soc_component_get_drvdata(dai->component);
	unsigned int rate = params_rate(params);
	int ret = 0;

	if (rate != 8000 && rate != 16000) {
		dev_err(es705->dev, "ES705 voice DAI requires 8000 or 16000 Hz (got %u Hz)\n",
			rate);
		return -EINVAL;
	}

	mutex_lock(&es705->lock);
	if (es705_is_48k_route(es705->desired_route)) {
		dev_err(es705->dev,
			"Cannot open voice DAI while 48 kHz ES705 route '%s' is selected\n",
			es705_route_texts[es705->desired_route]);
		ret = -EBUSY;
		goto out;
	}
	es705->voice_stream_rate[substream->stream] = rate;
out:
	mutex_unlock(&es705->lock);
	return ret;
}

static int es705_voice_dai_hw_free(struct snd_pcm_substream *substream,
				   struct snd_soc_dai *dai)
{
	struct es705_priv *es705 = snd_soc_component_get_drvdata(dai->component);

	mutex_lock(&es705->lock);
	es705->voice_stream_rate[substream->stream] = 0;
	mutex_unlock(&es705->lock);
	return 0;
}

static void es705_voice_dai_shutdown(struct snd_pcm_substream *substream,
				     struct snd_soc_dai *dai)
{
	struct es705_priv *es705 = snd_soc_component_get_drvdata(dai->component);

	mutex_lock(&es705->lock);
	es705->voice_stream_rate[substream->stream] = 0;
	if (es705->voice_active > 0)
		es705->voice_active--;
	es705_maybe_restore_dhwpt_locked(es705);
	mutex_unlock(&es705->lock);
}

static const struct snd_soc_dai_ops es705_voice_dai_ops = {
	.startup	= es705_voice_dai_startup,
	.hw_params	= es705_voice_dai_hw_params,
	.hw_free	= es705_voice_dai_hw_free,
	.shutdown	= es705_voice_dai_shutdown,
	.prepare	= es705_dai_prepare,
};

static int es705_porta_dai_startup(struct snd_pcm_substream *substream,
				   struct snd_soc_dai *dai)
{
	struct es705_priv *es705 = snd_soc_component_get_drvdata(dai->component);

	mutex_lock(&es705->lock);
	if (!es705->voice_active || es705->dhwpt_active) {
		mutex_unlock(&es705->lock);
		return -EBUSY;
	}
	es705->porta_active++;
	mutex_unlock(&es705->lock);
	return 0;
}

static int es705_porta_dai_hw_params(struct snd_pcm_substream *substream,
				     struct snd_pcm_hw_params *params,
				     struct snd_soc_dai *dai)
{
	struct es705_priv *es705 = snd_soc_component_get_drvdata(dai->component);
	unsigned int rate = params_rate(params);
	int ret = 0;

	if (rate != 16000) {
		dev_err(es705->dev,
			"ES705 Port A voice mix requires 16000 Hz (got %u Hz)\n",
			rate);
		return -EINVAL;
	}

	mutex_lock(&es705->lock);
	if (!es705->voice_active || !es705_is_voice_route(es705->desired_route)) {
		dev_err(es705->dev,
			"ES705 Port A voice mix requires an active cellular voice route\n");
		ret = -EBUSY;
	}
	mutex_unlock(&es705->lock);
	return ret;
}

static void es705_porta_dai_shutdown(struct snd_pcm_substream *substream,
				     struct snd_soc_dai *dai)
{
	struct es705_priv *es705 = snd_soc_component_get_drvdata(dai->component);

	mutex_lock(&es705->lock);
	if (es705->porta_active > 0)
		es705->porta_active--;
	es705_maybe_restore_dhwpt_locked(es705);
	mutex_unlock(&es705->lock);
}

static const struct snd_soc_dai_ops es705_porta_dai_ops = {
	.startup	= es705_porta_dai_startup,
	.hw_params	= es705_porta_dai_hw_params,
	.shutdown	= es705_porta_dai_shutdown,
	.prepare	= es705_dai_prepare,
};

static struct snd_soc_dai_driver es705_dais[] = {
	{
		.name = "es705-dhwpt",
		.id = 0,
		.playback = {
			.stream_name = "DHWPT Playback",
			.channels_min = 1,
			.channels_max = 6,
			.rates = ES705_RATES,
			.formats = ES705_FORMATS,
		},
		.capture = {
			.stream_name = "DHWPT Capture",
			.channels_min = 1,
			.channels_max = 6,
			.rates = ES705_RATES,
			.formats = ES705_FORMATS,
		},
		.ops = &es705_dai_ops,
	},
	{
		.name = "es705-voice",
		.id = 1,
		.playback = {
			.stream_name = "Voice Playback",
			.channels_min = 1,
			.channels_max = 2,
			.rates = ES705_VOICE_RATES,
			.formats = ES705_FORMATS,
		},
		.capture = {
			.stream_name = "Voice Capture",
			.channels_min = 1,
			.channels_max = 2,
			.rates = ES705_VOICE_RATES,
			.formats = ES705_FORMATS,
		},
		.ops = &es705_voice_dai_ops,
	},
	{
		.name = "es705-porta",
		.id = 2,
		.playback = {
			.stream_name = "Voice Mix Playback",
			.channels_min = 2,
			.channels_max = 2,
			.rates = SNDRV_PCM_RATE_16000,
			.formats = SNDRV_PCM_FMTBIT_S16_LE,
		},
		.ops = &es705_porta_dai_ops,
	},
};

static const struct snd_soc_dapm_widget es705_dapm_widgets[] = {
	SND_SOC_DAPM_INPUT("PORTA IN"),
	SND_SOC_DAPM_INPUT("PORTB IN"),
	SND_SOC_DAPM_INPUT("ES705 DMIC"),
	SND_SOC_DAPM_OUTPUT("PORTA OUT"),
	SND_SOC_DAPM_OUTPUT("PORTB OUT"),
};

static const struct snd_soc_dapm_route es705_dapm_routes[] = {
	{ "PORTA OUT", NULL, "DHWPT Playback" },
	{ "PORTA OUT", NULL, "Voice Mix Playback" },
	{ "DHWPT Capture", NULL, "PORTA IN" },
	{ "DHWPT Capture", NULL, "ES705 DMIC" },
	{ "PORTB OUT", NULL, "Voice Playback" },
	{ "Voice Capture", NULL, "PORTB IN" },
	{ "Voice Capture", NULL, "ES705 DMIC" },
};

/*
 * Reject conflicting hw:0,0 (es705-dhwpt) vs hw:0,4 (es705-porta) opens before
 * dmaengine_pcm_open() runs on the shared Samsung I2S1 / pdma0 TX channel.
 */
static int es705_component_open(struct snd_soc_component *component,
				struct snd_pcm_substream *substream)
{
	struct es705_priv *es705 = snd_soc_component_get_drvdata(component);
	struct snd_soc_pcm_runtime *rtd = asoc_substream_to_rtd(substream);
	struct snd_soc_dai *codec_dai;
	int i, ret = 0;

	mutex_lock(&es705->lock);
	for_each_rtd_codec_dais(rtd, i, codec_dai) {
		if (codec_dai->component != component)
			continue;
		if (codec_dai->id == 0) {
			if (es705->voice_active || es705->porta_active) {
				ret = -EBUSY;
				break;
			}
		} else if (codec_dai->id == 2) {
			if (!es705->voice_active || es705->dhwpt_active) {
				ret = -EBUSY;
				break;
			}
		}
	}
	mutex_unlock(&es705->lock);

	return ret;
}

static const struct snd_soc_component_driver es705_component_driver = {
	.open			= es705_component_open,
	.controls		= es705_snd_controls,
	.num_controls		= ARRAY_SIZE(es705_snd_controls),
	.dapm_widgets		= es705_dapm_widgets,
	.num_dapm_widgets	= ARRAY_SIZE(es705_dapm_widgets),
	.dapm_routes		= es705_dapm_routes,
	.num_dapm_routes	= ARRAY_SIZE(es705_dapm_routes),
	.use_pmdown_time	= 1,
	.endianness		= 1,
};

static irqreturn_t es705_irq_thread(int irq, void *data)
{
	struct es705_priv *es705 = data;
	struct device *dev = es705->dev;
	u32 resp = 0;
	u16 event;
	int ret;

	mutex_lock(&es705->lock);
	if (!es705->booted)
		goto out;

	ret = es705_spi_cmd(es705, ES_GET_EVENT_CMD, &resp);
	if (ret < 0) {
		dev_warn(dev, "ES705 IRQ event query failed: %d\n", ret);
		goto out;
	}

	if ((resp & 0xffff0000) != ES_GET_EVENT_CMD) {
		dev_warn(dev, "ES705 IRQ unexpected event resp 0x%08x\n", resp);
		goto out;
	}

	event = resp & ES_MASK_INTR_EVENT;
	if (event == ES_EVENT_ROUTE_RECOVER &&
	    es705->active_route != ES705_ROUTE_DHWPT &&
	    es705->active_route != ES705_ROUTE_NONE) {
		enum es705_route target = (enum es705_route)es705->active_route;

		dev_warn(dev, "ES705 route recovery event (0x%04x), re-applying '%s'\n",
			 event, es705_route_texts[target]);
		es705->active_route = ES705_ROUTE_NONE;
		ret = es705_apply_route_locked(es705, target, true);
		if (ret < 0) {
			dev_err(dev, "ES705 route recovery for '%s' failed: %d\n",
				es705_route_texts[target], ret);
			es705->desired_route =
				es705->active_route != ES705_ROUTE_NONE ?
				(enum es705_route)es705->active_route :
				ES705_ROUTE_DHWPT;
		}
	} else if (event != ES_NO_EVENT) {
		dev_dbg(dev, "ES705 IRQ event 0x%04x (active='%s')\n", event,
			es705->active_route != ES705_ROUTE_NONE ?
			es705_route_texts[es705->active_route] : "none");
	}

out:
	mutex_unlock(&es705->lock);
	return IRQ_HANDLED;
}

static void es705_cleanup(void *data)
{
	struct es705_priv *es705 = data;

	mutex_lock(&es705->lock);
	es705_halt_locked(es705);
	mutex_unlock(&es705->lock);
}

static int es705_pm_prepare(struct device *dev)
{
	struct es705_priv *es705 = dev_get_drvdata(dev);

	mutex_lock(&es705->lock);
	if (es705->voice_active || es705->porta_active) {
		dev_info(dev, "ES705 staying active across suspend (voice call active)\n");
		mutex_unlock(&es705->lock);
		return 0;
	}
	es705_halt_locked(es705);
	mutex_unlock(&es705->lock);

	return 0;
}

static const struct dev_pm_ops es705_pm_ops = {
	.prepare = es705_pm_prepare,
};

static int es705_spi_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct es705_priv *es705;
	int ret;

	es705 = devm_kzalloc(dev, sizeof(*es705), GFP_KERNEL);
	if (!es705)
		return -ENOMEM;

	es705->spi = spi;
	es705->dev = dev;
	es705->irq = spi->irq;
	es705->desired_route = ES705_ROUTE_DHWPT;
	es705->active_route = ES705_ROUTE_NONE;
	mutex_init(&es705->lock);
	spi_set_drvdata(spi, es705);

	es705->spi_buf = devm_kzalloc(dev, ES705_SPI_PACKET, GFP_KERNEL);
	if (!es705->spi_buf)
		return -ENOMEM;

	es705->mclk = devm_clk_get_optional(dev, "mclk");
	if (IS_ERR(es705->mclk))
		return dev_err_probe(dev, PTR_ERR(es705->mclk),
				     "failed to get mclk\n");

	es705->clk32k = devm_clk_get_optional(dev, "clk32k");
	if (IS_ERR(es705->clk32k))
		return dev_err_probe(dev, PTR_ERR(es705->clk32k),
				     "failed to get clk32k\n");

	es705->vdd_core = devm_regulator_get_optional(dev, "vdd-core");
	if (IS_ERR(es705->vdd_core))
		return dev_err_probe(dev, PTR_ERR(es705->vdd_core),
				     "failed to get vdd-core supply\n");

	es705->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(es705->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(es705->reset_gpio),
				     "failed to get reset GPIO\n");

	es705->wakeup_gpio = devm_gpiod_get_optional(dev, "wakeup", GPIOD_OUT_HIGH);
	if (IS_ERR(es705->wakeup_gpio))
		return dev_err_probe(dev, PTR_ERR(es705->wakeup_gpio),
				     "failed to get wakeup GPIO\n");

	/* Register halt cleanup before IRQ so devm frees the IRQ first on remove. */
	ret = devm_add_action_or_reset(dev, es705_cleanup, es705);
	if (ret)
		return ret;

	if (es705->irq > 0) {
		ret = devm_request_threaded_irq(dev, es705->irq, NULL,
						es705_irq_thread,
						IRQF_TRIGGER_RISING | IRQF_ONESHOT,
						"es705", es705);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to request IRQ %d\n",
					     es705->irq);
	}

	return devm_snd_soc_register_component(dev, &es705_component_driver,
					       es705_dais, ARRAY_SIZE(es705_dais));
}

static const struct of_device_id es705_of_match[] = {
	{ .compatible = "audience,es705" },
	{ }
};
MODULE_DEVICE_TABLE(of, es705_of_match);

static const struct spi_device_id es705_spi_id[] = {
	{ "es705", 0 },
	{ }
};
MODULE_DEVICE_TABLE(spi, es705_spi_id);

static struct spi_driver es705_spi_driver = {
	.driver = {
		.name		= "es705",
		.pm		= &es705_pm_ops,
		.of_match_table	= es705_of_match,
	},
	.probe		= es705_spi_probe,
	.id_table	= es705_spi_id,
};
module_spi_driver(es705_spi_driver);

MODULE_DESCRIPTION("Audience ES705 SPI Audio DSP driver");
MODULE_LICENSE("GPL");
MODULE_FIRMWARE(ES705_FW_NAME);
