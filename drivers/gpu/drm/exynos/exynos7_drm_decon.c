// SPDX-License-Identifier: GPL-2.0-or-later
/* drivers/gpu/drm/exynos/exynos7_drm_decon.c
 *
 * Copyright (C) 2014 Samsung Electronics Co.Ltd
 * Authors:
 *	Akshu Agarwal <akshua@gmail.com>
 *	Ajay Kumar <ajaykumar.rs@samsung.com>
 */

#include <linux/clk.h>
#include <linux/component.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/interconnect.h>
#include <linux/interrupt.h>
#include <linux/iommu.h>
#include <linux/iopoll.h>
#include <linux/kernel.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/of_platform.h>
#include <linux/pm_runtime.h>
#include <linux/pm_qos.h>
#include <linux/soc/samsung/exynos7420-bus-qos.h>

#include <video/of_display_timing.h>
#include <video/of_videomode.h>

#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_color_mgmt.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_vblank.h>
#include <drm/exynos_drm.h>

#include "exynos_drm_crtc.h"
#include "exynos_drm_drv.h"
#include "exynos_drm_fb.h"
#include "exynos_drm_plane.h"
#include "regs-decon7.h"

/*
 * DECON stands for Display and Enhancement controller.
 */

#define MIN_FB_WIDTH_FOR_16WORD_BURST 128

/*
 * Exynos7420 DECON-INT contains 2 internal DMA channels:
 *   - Channel 0 (IDMA_G0, DISP1 / sysmmu_disp_rw)
 *   - Channel 1 (IDMA_G1, DISP0 / sysmmu_disp_ro)
 * Channels 2..5 (VG0, VG1, VGR0, VGR1) are external VPP OTF input ports
 * driven by separate VPP hardware IP blocks (0x13970000..0x139a0000).
 * Expose both internal DMA planes (WIN0 = PRIMARY on IDMA_G0, WIN1 = CURSOR
 * on IDMA_G1) and program WINCHMAP0 / BLENDE / BLENDCON per decon_reg_7420.c.
 */
#define WINDOWS_NR	2
#define HW_WINDOWS_MAX	5

/* A frame in flight must finish within this (vendor decon_reg_stop()). */
#define DECON_FRAME_TIMEOUT_MS	50

struct decon_context {
	struct device			*dev;
	struct drm_device		*drm_dev;
	void				*dma_priv;
	struct exynos_drm_crtc		*crtc;
	struct exynos_drm_plane		planes[WINDOWS_NR];
	struct exynos_drm_plane_config	configs[WINDOWS_NR];
	struct clk			*pclk;
	struct clk			*aclk;
	struct clk			*eclk;
	struct clk			*vclk;
	struct clk			*aclk_disp;
	void __iomem			*regs;
	unsigned long			irq_flags;
	bool				i80_if;
	wait_queue_head_t		wait_vsync_queue;
	atomic_t			wait_vsync_event;
	struct gpio_desc		*te_gpio;
	int				irq;
	int				te_irq;
	spinlock_t			te_lock;
	bool				te_irq_enabled;
	atomic_t			frame_pending;
	/* Command mode: flip event held until its frame is triggered. */
	struct drm_pending_vblank_event	*event;
	/* Start of the frame in flight (0 if none), under te_lock. */
	ktime_t				xfer_start;
	bool				xfer_retried;
	bool				dpu_enabled;
	bool				crc_enabled;
	bool				crc_armed;
	bool				crtc_active;
	atomic_t			dpu_frames;

	struct drm_encoder *encoder;
	struct device			*bus_dev;
	struct dev_pm_qos_request	bus_qos_req;
	bool				bus_qos_active;
	u32				cur_bus_qos;
	struct icc_path			*icc;
};

static const struct of_device_id decon_driver_dt_match[] = {
	{.compatible = "samsung,exynos7-decon"},
	{},
};
MODULE_DEVICE_TABLE(of, decon_driver_dt_match);

static const uint32_t decon_formats[] = {
	DRM_FORMAT_RGB565,
	DRM_FORMAT_XRGB8888,
	DRM_FORMAT_XBGR8888,
	DRM_FORMAT_RGBX8888,
	DRM_FORMAT_BGRX8888,
	DRM_FORMAT_ARGB8888,
	DRM_FORMAT_ABGR8888,
	DRM_FORMAT_RGBA8888,
	DRM_FORMAT_BGRA8888,
};

static const enum drm_plane_type decon_win_types[WINDOWS_NR] = {
	DRM_PLANE_TYPE_PRIMARY,
	DRM_PLANE_TYPE_CURSOR,
};

static void decon_enable_te_irq(struct decon_context *ctx)
{
	unsigned long flags;

	if (ctx->te_irq <= 0)
		return;

	spin_lock_irqsave(&ctx->te_lock, flags);
	if (!ctx->te_irq_enabled && pm_runtime_active(ctx->dev)) {
		enable_irq(ctx->te_irq);
		ctx->te_irq_enabled = true;
	}
	spin_unlock_irqrestore(&ctx->te_lock, flags);
}

static void decon_disable_te_irq_nosync(struct decon_context *ctx)
{
	unsigned long flags;

	if (ctx->te_irq <= 0)
		return;

	spin_lock_irqsave(&ctx->te_lock, flags);
	if (ctx->te_irq_enabled) {
		disable_irq_nosync(ctx->te_irq);
		ctx->te_irq_enabled = false;
	}
	spin_unlock_irqrestore(&ctx->te_lock, flags);
}

/**
 * decon_shadow_protect_win() - disable updating values from shadow registers at vsync
 *
 * @ctx: display and enhancement controller context
 * @win: window to protect registers for
 * @protect: 1 to protect (disable updates)
 */
static void decon_shadow_protect_win(struct decon_context *ctx,
				     unsigned int win, bool protect)
{
	u32 bits, val;

	bits = SHADOWCON_WINx_PROTECT(win);

	val = readl(ctx->regs + SHADOWCON);
	if (protect)
		val |= bits;
	else
		val &= ~bits;
	writel(val, ctx->regs + SHADOWCON);
}

static void decon_wait_for_vblank(struct decon_context *ctx)
{
	atomic_set(&ctx->wait_vsync_event, 1);
	decon_enable_te_irq(ctx);

	/*
	 * wait for DECON to signal VSYNC interrupt or return after
	 * timeout which is set to 50ms (refresh rate of 20).
	 */
	if (!wait_event_timeout(ctx->wait_vsync_queue,
				!atomic_read(&ctx->wait_vsync_event),
				HZ/20))
		DRM_DEV_DEBUG_KMS(ctx->dev, "vblank wait timed out.\n");
}

static void decon_clear_channels(struct decon_context *ctx)
{
	unsigned int win, ch_enabled = 0;
	u32 chmap = readl(ctx->regs + WINCHMAP0);
	u32 val;

	/* Check if any hardware window is enabled and unmap unused channels. */
	for (win = 0; win < HW_WINDOWS_MAX; win++) {
		val = readl(ctx->regs + WINCON(win));

		if (val & WINCONx_ENWIN) {
			decon_shadow_protect_win(ctx, win, true);

			val &= ~WINCONx_ENWIN;
			writel(val, ctx->regs + WINCON(win));
			ch_enabled = 1;

			decon_shadow_protect_win(ctx, win, false);
		}
		chmap &= ~WINCHMAP_MASK(win);
		chmap |= WINCHMAP_DMA(0x7, win);
	}
	writel(chmap, ctx->regs + WINCHMAP0);

	val = readl(ctx->regs + DECON_UPDATE);
	val |= DECON_UPDATE_STANDALONE_F;
	writel(val, ctx->regs + DECON_UPDATE);

	/* Wait for vsync, as disable channel takes effect at next vsync */
	if (ch_enabled)
		decon_wait_for_vblank(ctx);
}

static int decon_ctx_initialize(struct decon_context *ctx,
			struct drm_device *drm_dev)
{
	int ret;

	ctx->drm_dev = drm_dev;

	/* The DISP bus clocks only run while DECON is resumed. */
	ret = pm_runtime_resume_and_get(ctx->dev);
	if (ret < 0)
		return ret;
	decon_clear_channels(ctx);
	pm_runtime_put_sync(ctx->dev);

	return exynos_drm_register_dma(drm_dev, ctx->dev, &ctx->dma_priv);
}

static void decon_ctx_remove(struct decon_context *ctx)
{
	/* detach this sub driver from iommu mapping if supported. */
	exynos_drm_unregister_dma(ctx->drm_dev, ctx->dev, &ctx->dma_priv);
}

static u32 decon_calc_clkdiv(struct decon_context *ctx,
		const struct drm_display_mode *mode)
{
	unsigned long ideal_clk = (unsigned long)mode->clock * 1000;
	u32 clkdiv;

	if (!ideal_clk)
		return 1;

	/* Find the clock divider value that gets us closest to ideal_clk */
	clkdiv = DIV_ROUND_UP(clk_get_rate(ctx->vclk), ideal_clk);

	return (clkdiv < 0x100) ? clkdiv : 0xff;
}

static u16 decon_lut_channel(const struct drm_color_lut *entry, unsigned int ch)
{
	switch (ch) {
	case 0:
		return entry->red;
	case 1:
		return entry->green;
	default:
		return entry->blue;
	}
}

static void decon_apply_dpu_gamma(struct decon_context *ctx,
				  struct drm_crtc_state *crtc_state)
{
	const struct drm_color_lut *lut;
	unsigned int c, k;
	u32 ctrl, w, h;

	if (!pm_runtime_active(ctx->dev))
		return;

	if (!crtc_state || !crtc_state->gamma_lut) {
		if (ctx->dpu_enabled) {
			ctrl = readl(ctx->regs + ENHANCER_MIC_CTRL);
			ctrl |= ENHANCER_MIC_CTRL_DPU_APB_CLK_GATE;
			writel(ctrl, ctx->regs + ENHANCER_MIC_CTRL);
			(void)readl(ctx->regs + ENHANCER_MIC_CTRL);

			writel(1, ctx->regs + DECON_DPU_BASE + DPU_MASK_CTRL);
			writel(0, ctx->regs + DECON_DPU_BASE + DPUCON);
			writel(0, ctx->regs + DECON_DPU_BASE + DPU_MASK_CTRL);

			ctrl &= ~(ENHANCER_MIC_CTRL_DPU_ON_F |
				  ENHANCER_MIC_CTRL_DPU_APB_CLK_GATE);
			writel(ctrl, ctx->regs + ENHANCER_MIC_CTRL);
			ctx->dpu_enabled = false;
		}
		return;
	}

	if (drm_color_lut_size(crtc_state->gamma_lut) != DPU_GAMMA_LUT_SIZE)
		return;

	w = crtc_state->adjusted_mode.hdisplay;
	h = crtc_state->adjusted_mode.vdisplay;
	if (!w || !h)
		return;

	lut = crtc_state->gamma_lut->data;

	ctrl = readl(ctx->regs + ENHANCER_MIC_CTRL);
	ctrl |= ENHANCER_MIC_CTRL_DPU_APB_CLK_GATE;
	writel(ctrl, ctx->regs + ENHANCER_MIC_CTRL);
	/* Flush the APB gate write before accessing DECON_DPU_BASE (+0x4000). */
	(void)readl(ctx->regs + ENHANCER_MIC_CTRL);

	writel((w / 2) * h, ctx->regs + DPU_PIXEL_COUNT_SE);
	writel((((w / 2) - 1) << 16) | (h - 1), ctx->regs + DPU_IMG_SIZE_SE);
	writel(4000, ctx->regs + DPU_VTIME1_SE);
	writel(0, ctx->regs + DPU_VTIME0_SE);
	writel(0, ctx->regs + DPU_HTIME1_SE);
	writel(0, ctx->regs + DPU_HTIME0_SE);
	writel(0x2, ctx->regs + DPU_BIT_ORDER_SE);

	writel(1, ctx->regs + DECON_DPU_BASE + DPU_MASK_CTRL);
	writel((h << 16) | w, ctx->regs + DECON_DPU_BASE + DPUIMG_SIZESET);

	for (c = 0; c < 3; c++) {
		for (k = 0; k < 33; k++) {
			u32 even = DIV_ROUND_CLOSEST(
				(u32)decon_lut_channel(&lut[2 * k], c) * 256,
				65535);
			u32 odd = (2 * k + 1 < DPU_GAMMA_LUT_SIZE) ?
				DIV_ROUND_CLOSEST(
					(u32)decon_lut_channel(&lut[2 * k + 1], c) * 256,
					65535) : 0;

			writel(DPU_GAMMA_LUT_X(odd) | DPU_GAMMA_LUT_Y(even),
			       ctx->regs + DECON_DPU_BASE +
			       DPUGAMMALUT_X_Y_BASE +
			       c * DPU_GAMMA_CH_STRIDE + k * 4);
		}
	}

	writel(DPU_GAMMA_ON_MASK, ctx->regs + DECON_DPU_BASE + DPUCON);
	writel(0, ctx->regs + DECON_DPU_BASE + DPU_MASK_CTRL);

	ctrl |= ENHANCER_MIC_CTRL_DPU_ON_F;
	writel(ctrl, ctx->regs + ENHANCER_MIC_CTRL);
	ctx->dpu_enabled = true;
}

static void decon_commit(struct exynos_drm_crtc *crtc)
{
	struct decon_context *ctx = crtc->ctx;
	struct drm_display_mode *mode = &crtc->base.state->adjusted_mode;
	int vsync_len, vbpd, vfpd, hsync_len, hbpd, hfpd;
	u32 val, clkdiv;

	/* nothing to do if we haven't set the mode yet */
	if (mode->htotal == 0 || mode->vtotal == 0)
		return;

	/* setup vertical timing values. */
	vsync_len = mode->crtc_vsync_end - mode->crtc_vsync_start;
	vbpd = mode->crtc_vtotal - mode->crtc_vsync_end;
	vfpd = mode->crtc_vsync_start - mode->crtc_vdisplay;

	val = VIDTCON0_VBPD(vbpd - 1) | VIDTCON0_VFPD(vfpd - 1);
	writel(val, ctx->regs + VIDTCON0);

	val = VIDTCON1_VSPW(vsync_len - 1);
	writel(val, ctx->regs + VIDTCON1);

	/* setup horizontal timing values.  */
	hsync_len = mode->crtc_hsync_end - mode->crtc_hsync_start;
	hbpd = mode->crtc_htotal - mode->crtc_hsync_end;
	hfpd = mode->crtc_hsync_start - mode->crtc_hdisplay;

	val = VIDTCON2_HBPD(hbpd - 1) | VIDTCON2_HFPD(hfpd - 1);
	writel(val, ctx->regs + VIDTCON2);

	val = VIDTCON3_HSPW(hsync_len - 1);
	writel(val, ctx->regs + VIDTCON3);

	/* setup horizontal and vertical display size. */
	val = VIDTCON4_LINEVAL(mode->vdisplay - 1) |
	       VIDTCON4_HOZVAL(mode->hdisplay - 1);
	writel(val, ctx->regs + VIDTCON4);

	writel(mode->vdisplay - 1, ctx->regs + LINECNT_OP_THRESHOLD);

	/*
	 * The PRO 5 panel takes a MIC-compressed stream (vendor DT mic = <1>),
	 * as decon_reg_config_mic() (decon_reg_7420.c:363-379) sets it up.
	 */
	if (ctx->i80_if) {
		val = VIDTCON5_LINEVAL(mode->vdisplay / 2 - 1) |
		      VIDTCON5_HOZVAL(mode->hdisplay * 2 / 3 - 1);
		writel(val, ctx->regs + VIDTCON5);

		val = VIDTCON6_LINEVAL(mode->vdisplay - 1) |
		      VIDTCON6_HOZVAL(mode->hdisplay / 3 - 1);
		writel(val, ctx->regs + VIDTCON6);

		val = DECON_MIC_CON0_WIDTH_C(mode->hdisplay * 2) |
		      DECON_MIC_CON0_MIC_PIXEL_ORDER_F |
		      DECON_MIC_CON0_MIC_PARA_CR_CTRL_F;
		writel(val, ctx->regs + DECON_MIC_CON0);

		writel(readl(ctx->regs + ENHANCER_MIC_CTRL) |
		       ENHANCER_MIC_CTRL_MIC_ON_F, ctx->regs + ENHANCER_MIC_CTRL);
	}

	decon_apply_dpu_gamma(ctx, crtc->base.state);

	/*
	 * fields of register with prefix '_F' would be updated
	 * at vsync(same as dma start)
	 */
	val = readl(ctx->regs + VIDCON0);
	val |= VIDCON0_ENVID | VIDCON0_ENVID_F;
	writel(val, ctx->regs + VIDCON0);

	/*
	 * In command (i80) mode, pixel data is pushed to DSIM FIFO using high-speed
	 * burst clock without VCLK division. Only divide VCLK for RGB video mode.
	 */
	if (!ctx->i80_if) {
		clkdiv = decon_calc_clkdiv(ctx, mode);
		if (clkdiv > 1) {
			val = VCLKCON1_CLKVAL_NUM_VCLK(clkdiv - 1);
			writel(val, ctx->regs + VCLKCON1);
			writel(val, ctx->regs + VCLKCON2);
		}
	}

	val = readl(ctx->regs + DECON_UPDATE);
	val |= DECON_UPDATE_STANDALONE_F;
	writel(val, ctx->regs + DECON_UPDATE);
}

static int decon_enable_vblank(struct exynos_drm_crtc *crtc)
{
	struct decon_context *ctx = crtc->ctx;
	u32 val;

	if (!test_and_set_bit(0, &ctx->irq_flags)) {
		val = readl(ctx->regs + VIDINTCON0);

		/* Command mode keeps frame done on while active, see enable. */
		if (!ctx->i80_if) {
			val |= VIDINTCON0_INT_ENABLE | VIDINTCON0_INT_FRAME;
			val &= ~VIDINTCON0_FRAMESEL0_MASK;
			val |= VIDINTCON0_FRAMESEL0_VSYNC;
			writel(val, ctx->regs + VIDINTCON0);
		}
	}

	decon_enable_te_irq(ctx);

	return 0;
}

static void decon_disable_vblank(struct exynos_drm_crtc *crtc)
{
	struct decon_context *ctx = crtc->ctx;
	u32 val;

	if (test_and_clear_bit(0, &ctx->irq_flags) && !ctx->i80_if) {
		val = readl(ctx->regs + VIDINTCON0);
		val &= ~(VIDINTCON0_INT_ENABLE | VIDINTCON0_INT_FRAME);
		writel(val, ctx->regs + VIDINTCON0);
	}

	if (!atomic_read(&ctx->frame_pending) &&
	    !atomic_read(&ctx->wait_vsync_event) && !ctx->xfer_start)
		decon_disable_te_irq_nosync(ctx);
}

static void decon_win_set_pixfmt(struct decon_context *ctx, unsigned int win,
				 struct drm_framebuffer *fb)
{
	unsigned long val;
	int padding;

	val = readl(ctx->regs + WINCON(win));
	val &= ~WINCONx_BPPMODE_MASK;

	switch (fb->format->format) {
	case DRM_FORMAT_RGB565:
		val |= WINCONx_BPPMODE_16BPP_565;
		val |= WINCONx_BURSTLEN_16WORD;
		break;
	case DRM_FORMAT_XRGB8888:
		val |= WINCONx_BPPMODE_24BPP_xRGB;
		val |= WINCONx_BURSTLEN_16WORD;
		break;
	case DRM_FORMAT_XBGR8888:
		val |= WINCONx_BPPMODE_24BPP_xBGR;
		val |= WINCONx_BURSTLEN_16WORD;
		break;
	case DRM_FORMAT_RGBX8888:
		val |= WINCONx_BPPMODE_24BPP_RGBx;
		val |= WINCONx_BURSTLEN_16WORD;
		break;
	case DRM_FORMAT_BGRX8888:
		val |= WINCONx_BPPMODE_24BPP_BGRx;
		val |= WINCONx_BURSTLEN_16WORD;
		break;
	case DRM_FORMAT_ARGB8888:
		val |= WINCONx_BPPMODE_32BPP_ARGB | WINCONx_BLD_PIX |
			WINCONx_ALPHA_SEL;
		val |= WINCONx_BURSTLEN_16WORD;
		break;
	case DRM_FORMAT_ABGR8888:
		val |= WINCONx_BPPMODE_32BPP_ABGR | WINCONx_BLD_PIX |
			WINCONx_ALPHA_SEL;
		val |= WINCONx_BURSTLEN_16WORD;
		break;
	case DRM_FORMAT_RGBA8888:
		val |= WINCONx_BPPMODE_32BPP_RGBA | WINCONx_BLD_PIX |
			WINCONx_ALPHA_SEL;
		val |= WINCONx_BURSTLEN_16WORD;
		break;
	case DRM_FORMAT_BGRA8888:
	default:
		val |= WINCONx_BPPMODE_32BPP_BGRA | WINCONx_BLD_PIX |
			WINCONx_ALPHA_SEL;
		val |= WINCONx_BURSTLEN_16WORD;
		break;
	}

	DRM_DEV_DEBUG_KMS(ctx->dev, "cpp = %d\n", fb->format->cpp[0]);

	/*
	 * In case of exynos, setting dma-burst to 16Word causes permanent
	 * tearing for very small buffers, e.g. cursor buffer. Burst Mode
	 * switching which is based on plane size is not recommended as
	 * plane size varies a lot towards the end of the screen and rapid
	 * movement causes unstable DMA which results into iommu crash/tear.
	 */

	padding = (fb->pitches[0] / fb->format->cpp[0]) - fb->width;
	if (fb->width + padding < MIN_FB_WIDTH_FOR_16WORD_BURST) {
		val &= ~WINCONx_BURSTLEN_MASK;
		val |= WINCONx_BURSTLEN_8WORD;
	}

	writel(val, ctx->regs + WINCON(win));
}

static void decon_win_set_colkey(struct decon_context *ctx, unsigned int win)
{
	unsigned int keycon0 = 0, keycon1 = 0;

	keycon0 = ~(WxKEYCON0_KEYBL_EN | WxKEYCON0_KEYEN_F |
			WxKEYCON0_DIRCON) | WxKEYCON0_COMPKEY(0);

	keycon1 = WxKEYCON1_COLVAL(0xffffffff);

	writel(keycon0, ctx->regs + WKEYCON0_BASE(win));
	writel(keycon1, ctx->regs + WKEYCON1_BASE(win));
}

static void decon_atomic_begin(struct exynos_drm_crtc *crtc)
{
	struct decon_context *ctx = crtc->ctx;
	int i;

	for (i = 0; i < WINDOWS_NR; i++)
		decon_shadow_protect_win(ctx, i, true);
}

static void decon_update_plane(struct exynos_drm_crtc *crtc,
			       struct exynos_drm_plane *plane)
{
	struct exynos_drm_plane_state *state =
				to_exynos_plane_state(plane->base.state);
	struct decon_context *ctx = crtc->ctx;
	struct drm_framebuffer *fb = state->base.fb;
	int padding;
	unsigned long val, alpha;
	unsigned int last_x;
	unsigned int last_y;
	unsigned int win = plane->index;
	unsigned int cpp = fb->format->cpp[0];
	unsigned int pitch = fb->pitches[0];

	/*
	 * SHADOWCON/PRTCON register is used for enabling timing.
	 *
	 * for example, once only width value of a register is set,
	 * if the dma is started then decon hardware could malfunction so
	 * with protect window setting, the register fields with prefix '_F'
	 * wouldn't be updated at vsync also but updated once unprotect window
	 * is set.
	 */

	/* buffer start address */
	val = (unsigned long)exynos_drm_fb_dma_addr(fb, 0);
	writel(val, ctx->regs + VIDW_BUF_START(win));
	/*
	 * The window runs in triple buffer mode; program all three buffer
	 * start registers with the same address.  Only writing ADD0 made the
	 * hardware rotate through stale ADD1/ADD2 addresses, which showed up
	 * as flickering content on every repaint.
	 */
	writel(val, ctx->regs + VIDW_BUF_START1(win));
	writel(val, ctx->regs + VIDW_BUF_START2(win));

	padding = (pitch / cpp) - fb->width;

	/* buffer size */
	writel(fb->width + padding, ctx->regs + VIDW_WHOLE_X(win));
	writel(fb->height, ctx->regs + VIDW_WHOLE_Y(win));

	/* offset from the start of the buffer to read */
	writel(state->src.x, ctx->regs + VIDW_OFFSET_X(win));
	writel(state->src.y, ctx->regs + VIDW_OFFSET_Y(win));

	DRM_DEV_DEBUG_KMS(ctx->dev, "start addr = 0x%lx\n",
			(unsigned long)val);
	DRM_DEV_DEBUG_KMS(ctx->dev, "ovl_width = %d, ovl_height = %d\n",
			state->crtc.w, state->crtc.h);

	val = VIDOSDxA_TOPLEFT_X(state->crtc.x) |
		VIDOSDxA_TOPLEFT_Y(state->crtc.y);
	writel(val, ctx->regs + VIDOSD_A(win));

	last_x = state->crtc.x + state->crtc.w;
	if (last_x)
		last_x--;
	last_y = state->crtc.y + state->crtc.h;
	if (last_y)
		last_y--;

	val = VIDOSDxB_BOTRIGHT_X(last_x) | VIDOSDxB_BOTRIGHT_Y(last_y);

	writel(val, ctx->regs + VIDOSD_B(win));

	DRM_DEV_DEBUG_KMS(ctx->dev, "osd pos: tx = %d, ty = %d, bx = %d, by = %d\n",
			state->crtc.x, state->crtc.y, last_x, last_y);

	/* OSD alpha */
	alpha = VIDOSDxC_ALPHA0_R_F(0x0) |
			VIDOSDxC_ALPHA0_G_F(0x0) |
			VIDOSDxC_ALPHA0_B_F(0x0);

	writel(alpha, ctx->regs + VIDOSD_C(win));

	alpha = VIDOSDxD_ALPHA1_R_F(0xff) |
			VIDOSDxD_ALPHA1_G_F(0xff) |
			VIDOSDxD_ALPHA1_B_F(0xff);

	writel(alpha, ctx->regs + VIDOSD_D(win));

	decon_win_set_pixfmt(ctx, win, fb);

	/* hardware window 0 doesn't support color key or blender equation. */
	if (win != 0) {
		u32 blendeq;

		decon_win_set_colkey(ctx, win);

		if (fb->format->has_alpha) {
			blendeq = BLENDE_A_FUNC(BLENDE_COEF_ONE) |
				  BLENDE_B_FUNC(BLENDE_COEF_ONE_MINUS_ALPHA_A) |
				  BLENDE_P_FUNC(BLENDE_COEF_ZERO) |
				  BLENDE_Q_FUNC(BLENDE_COEF_ZERO);
		} else {
			blendeq = BLENDE_A_FUNC(BLENDE_COEF_ONE) |
				  BLENDE_B_FUNC(BLENDE_COEF_ZERO) |
				  BLENDE_P_FUNC(BLENDE_COEF_ZERO) |
				  BLENDE_Q_FUNC(BLENDE_COEF_ZERO);
		}
		writel(blendeq, ctx->regs + BLENDE(win - 1));
		writel(BLENDCON_NEW_8BIT_ALPHA_VALUE, ctx->regs + BLENDCON);
	}

	/* Map WIN0 -> IDMA_G0 (0), WIN1 -> IDMA_G1 (1) in WINCHMAP0 */
	val = readl(ctx->regs + WINCHMAP0);
	val &= ~WINCHMAP_MASK(win);
	val |= WINCHMAP_DMA(win, win);
	writel(val, ctx->regs + WINCHMAP0);

	/* wincon */
	val = readl(ctx->regs + WINCON(win));
	val &= ~WINCONx_OUTSTAND_MAX_MASK;
	val |= WINCONx_OUTSTAND_MAX_DEFAULT;
	val |= WINCONx_TRIPLE_BUF_MODE;
	val |= WINCONx_ENWIN;
	writel(val, ctx->regs + WINCON(win));
}

static void decon_disable_plane(struct exynos_drm_crtc *crtc,
				struct exynos_drm_plane *plane)
{
	struct decon_context *ctx = crtc->ctx;
	unsigned int win = plane->index;
	u32 val;

	/* protect windows */
	decon_shadow_protect_win(ctx, win, true);

	/* wincon */
	val = readl(ctx->regs + WINCON(win));
	val &= ~WINCONx_ENWIN;
	writel(val, ctx->regs + WINCON(win));

	/* Unmap DMA channel for disabled window (0x7 = disabled in 3.10) */
	val = readl(ctx->regs + WINCHMAP0);
	val &= ~WINCHMAP_MASK(win);
	val |= WINCHMAP_DMA(0x7, win);
	writel(val, ctx->regs + WINCHMAP0);

	decon_shadow_protect_win(ctx, win, false);

	val = readl(ctx->regs + DECON_UPDATE);
	val |= DECON_UPDATE_STANDALONE_F;
	writel(val, ctx->regs + DECON_UPDATE);
}

/*
 * Send one command-mode frame with the software trigger (vendor
 * DECON_SW_TRIG, decon_reg_7420.c:253-267, :703-713). HWTRIGMASK_DISPIF0
 * gates every trigger, not only the hardware one, so it stays set. The
 * hardware TE trigger stays off: armed, it resends the current frame on
 * each TE edge that finds DECON idle.
 */
static void decon_i80_trigger(struct decon_context *ctx)
{
	u32 val = readl(ctx->regs + TRIGCON);

	val &= ~(TRIGCON_HWTRIG_INV_I80_RGB | TRIGCON_HWTRIGEN_I80_RGB |
		 TRIGCON_TRIG_SAVE_DISABLE_SYNCMGR);
	val |= TRIGCON_SWTRIGEN_I80_RGB | TRIGCON_HWTRIGMASK_DISPIF0 |
	       TRIGCON_HWTRIGMASK_DISPIF1;
	writel(val, ctx->regs + TRIGCON);
	writel(val | TRIGCON_SWTRIGCMD_I80_RGB, ctx->regs + TRIGCON);
}

/* Send the flip event held for the frame that was just triggered. */
static void decon_send_event(struct decon_context *ctx)
{
	struct drm_crtc *crtc = &ctx->crtc->base;
	struct drm_pending_vblank_event *event;
	unsigned long flags;

	spin_lock_irqsave(&crtc->dev->event_lock, flags);
	event = ctx->event;
	ctx->event = NULL;
	if (event)
		drm_crtc_send_vblank_event(crtc, event);
	spin_unlock_irqrestore(&crtc->dev->event_lock, flags);

	if (event)
		drm_crtc_vblank_put(crtc);
}

/*
 * Whether the frame triggered last is still being sent. Frame done may
 * still be pending when the next TE arrives, which also ends the
 * transfer; an idle DECON without it means the trigger was lost. A lost
 * or timed out frame is reported and sent once more; if that fails too,
 * wait for the next commit.
 */
static bool decon_i80_frame_busy(struct decon_context *ctx)
{
	unsigned long flags;
	bool busy = false;
	s64 ms;
	u32 val;

	spin_lock_irqsave(&ctx->te_lock, flags);
	if (!ctx->xfer_start)
		goto out;

	ms = ktime_ms_delta(ktime_get(), ctx->xfer_start);
	val = readl(ctx->regs + VIDCON1(0));
	if (!VIDCON1_LINECNT_GET(val) &&
	    (val & VIDCON1_VSTATUS_MASK) == VIDCON1_VSTATUS_IDLE) {
		if (readl(ctx->regs + VIDINTCON1) & VIDINTCON1_INT_I80) {
			ctx->xfer_start = 0;
			ctx->xfer_retried = false;
			goto out;
		}
	} else if (ms < DECON_FRAME_TIMEOUT_MS) {
		busy = true;
		goto out;
	}

	dev_warn_ratelimited(ctx->dev,
			     "frame not done after %lld ms (VIDCON1 0x%08x TRIGCON 0x%08x)%s\n",
			     ms, val, readl(ctx->regs + TRIGCON),
			     ctx->xfer_retried ? ", giving up" : ", resending");
	ctx->xfer_start = 0;
	if (!ctx->xfer_retried) {
		ctx->xfer_retried = true;
		atomic_set(&ctx->frame_pending, 1);
	}
out:
	spin_unlock_irqrestore(&ctx->te_lock, flags);
	return busy;
}

static irqreturn_t decon_te_irq_handler(int irq, void *dev_id)
{
	struct decon_context *ctx = dev_id;
	unsigned long flags;

	if (!pm_runtime_active(ctx->dev) || !ctx->drm_dev) {
		decon_disable_te_irq_nosync(ctx);
		return IRQ_HANDLED;
	}

	/*
	 * True hardware VBLANK: Panel physical TE pin asserted at V-Blank.
	 * Feed DRM CRTC vblank to align compositor flips with panel refresh.
	 */
	if (test_bit(0, &ctx->irq_flags))
		drm_crtc_handle_vblank(&ctx->crtc->base);

	/* set wait vsync event to zero and wake up queue. */
	if (atomic_read(&ctx->wait_vsync_event)) {
		atomic_set(&ctx->wait_vsync_event, 0);
		wake_up(&ctx->wait_vsync_queue);
	}

	/*
	 * Trigger a pending frame on this TE edge, unless the previous frame
	 * is still being sent: a trigger during a transfer is dropped by the
	 * hardware, so wait for the next edge instead.
	 */
	if (!decon_i80_frame_busy(ctx) && atomic_xchg(&ctx->frame_pending, 0)) {
		writel(readl(ctx->regs + DECON_UPDATE) |
		       DECON_UPDATE_STANDALONE_F, ctx->regs + DECON_UPDATE);
		decon_i80_trigger(ctx);

		spin_lock_irqsave(&ctx->te_lock, flags);
		ctx->xfer_start = ktime_get();
		spin_unlock_irqrestore(&ctx->te_lock, flags);
		decon_send_event(ctx);
	}

	/*
	 * If vblank is disabled, no frame is pending, and no waiter is active,
	 * gate the 60Hz TE GPIO interrupt on static screen (matching 3.10 DECON LPD).
	 */
	spin_lock_irqsave(&ctx->te_lock, flags);
	if (ctx->te_irq_enabled &&
	    (!pm_runtime_active(ctx->dev) ||
	     (!test_bit(0, &ctx->irq_flags) &&
	      !atomic_read(&ctx->frame_pending) &&
	      !atomic_read(&ctx->wait_vsync_event) &&
	      !ctx->xfer_start))) {
		disable_irq_nosync(ctx->te_irq);
		ctx->te_irq_enabled = false;
	}
	spin_unlock_irqrestore(&ctx->te_lock, flags);

	return IRQ_HANDLED;
}

static void decon_atomic_flush(struct exynos_drm_crtc *crtc)
{
	struct decon_context *ctx = crtc->ctx;
	int i;

	for (i = 0; i < WINDOWS_NR; i++)
		decon_shadow_protect_win(ctx, i, false);

	if (crtc->base.state && crtc->base.state->color_mgmt_changed) {
		decon_apply_dpu_gamma(ctx, crtc->base.state);
		if (ctx->i80_if)
			atomic_set(&ctx->dpu_frames, 1);
	}

	writel(readl(ctx->regs + DECON_UPDATE) |
	       DECON_UPDATE_STANDALONE_F, ctx->regs + DECON_UPDATE);

	/*
	 * Command mode has no continuous vsync from controller:
	 * If physical TE pin IRQ is registered, gate transmission on the next
	 * TE rising edge (V-Blank) to eliminate tearing.
	 * Otherwise fall back to blind software trigger.
	 */
	if (ctx->i80_if) {
		if (ctx->te_irq > 0) {
			struct drm_crtc *drm_crtc = &crtc->base;
			struct drm_pending_vblank_event *event;
			unsigned long flags;

			event = drm_crtc->state->event;
			drm_crtc->state->event = NULL;
			if (event) {
				WARN_ON(drm_crtc_vblank_get(drm_crtc) != 0);
				spin_lock_irqsave(&drm_crtc->dev->event_lock, flags);
				WARN_ON(ctx->event);
				ctx->event = event;
				spin_unlock_irqrestore(&drm_crtc->dev->event_lock, flags);
			}
			atomic_set(&ctx->frame_pending, 1);
			decon_enable_te_irq(ctx);
		} else {
			decon_i80_trigger(ctx);
		}
	}

	exynos_crtc_handle_event(crtc);
}

/*
 * Stop the i80 output only after the frame in flight has been sent.
 * Gating the clocks mid-frame leaves the window DMA suspended on the old
 * framebuffer; once the compositor frees it, the next atomic_enable
 * resumes the fetch from an unmapped IOVA and the SYSMMU faults forever.
 * Same sequence as the vendor decon_reg_stop() for command mode.
 */
static void decon_i80_stop(struct decon_context *ctx)
{
	u32 val;
	int ret;

	val = readl(ctx->regs + TRIGCON);
	val &= ~(TRIGCON_HWTRIGEN_I80_RGB | TRIGCON_HWTRIGMASK_DISPIF0 |
		 TRIGCON_HWTRIGMASK_DISPIF1 | TRIGCON_SWTRIGCMD_I80_RGB);
	writel(val, ctx->regs + TRIGCON);

	if (!(readl(ctx->regs + VIDCON0) & VIDCON0_DECON_STOP_STATUS))
		return;

	ret = readl_poll_timeout(ctx->regs + VIDCON1(0), val,
				 !VIDCON1_LINECNT_GET(val) &&
				 (val & VIDCON1_VSTATUS_MASK) == VIDCON1_VSTATUS_IDLE,
				 10, 50 * USEC_PER_MSEC);
	if (ret)
		dev_warn(ctx->dev, "frame still in flight at stop: VIDCON1 0x%08x\n",
			 val);

	val = readl(ctx->regs + VIDCON0);
	val &= ~(VIDCON0_ENVID | VIDCON0_ENVID_F);
	writel(val, ctx->regs + VIDCON0);
	writel(readl(ctx->regs + DECON_UPDATE) | DECON_UPDATE_STANDALONE_F,
	       ctx->regs + DECON_UPDATE);

	ret = readl_poll_timeout(ctx->regs + VIDCON0, val,
				 !(val & VIDCON0_DECON_STOP_STATUS),
				 10, 20 * USEC_PER_MSEC);
	if (ret)
		dev_warn(ctx->dev, "DECON did not stop: VIDCON0 0x%08x\n", val);
}

/*
 * Command mode setup from reset, as the vendor decon_reg_init()
 * (decon_reg_7420.c:489-537) does it for DECON-INT on one DSI with the
 * software trigger. Geometry and MIC follow in decon_commit(). The DPU
 * stays off with its APB clock gated, as S-Boot leaves it.
 */
static void decon_i80_init(struct decon_context *ctx)
{
	unsigned long flags;
	u32 val;
	int ret;

	/* S-Boot leaves DECON running on its framebuffer. */
	decon_i80_stop(ctx);

	writel(VIDCON0_SWRESET, ctx->regs + VIDCON0);
	ret = readl_poll_timeout(ctx->regs + VIDCON0, val,
				 !(val & VIDCON0_SWRESET), 10, 20 * USEC_PER_MSEC);
	if (ret)
		dev_warn(ctx->dev, "DECON reset did not finish: VIDCON0 0x%08x\n",
			 val);

	writel(readl(ctx->regs + DECON_CMU) & ~DECON_CMU_ALL_CLKGATE_ENABLE,
	       ctx->regs + DECON_CMU);
	writel(BLENDCON_NEW_8BIT_ALPHA_VALUE, ctx->regs + BLENDCON);

	val = readl(ctx->regs + VIDOUTCON0) & ~VIDOUTCON0_IF_MASK;
	val |= VIDOUTCON0_I80IF | VIDOUTCON0_DISP_IF_0_ON;
	writel(val, ctx->regs + VIDOUTCON0);

	spin_lock_irqsave(&ctx->te_lock, flags);
	ctx->dpu_enabled = false;
	val = readl(ctx->regs + CRCCTRL) &
	      ~(CRCCTRL_CRCCLKEN | CRCCTRL_CRCEN | CRCCTRL_CRCSTART_F);
	if (ctx->crc_enabled) {
		val |= CRCCTRL_CRCCLKEN | CRCCTRL_CRCEN | CRCCTRL_CRCSTART_F;
		ctx->crc_armed = true;
	} else {
		ctx->crc_armed = false;
	}
	writel(val, ctx->regs + CRCCTRL);
	spin_unlock_irqrestore(&ctx->te_lock, flags);

	val = readl(ctx->regs + VIDCON1(0));
	val &= ~(VIDCON1_VCLK_MASK | VIDCON1_RGB_ORDER_O_MASK);
	val |= VIDCON1_VCLK_RUN_VDEN_DISABLE | VIDCON1_RGB_ORDER_O_RGB;
	writel(val, ctx->regs + VIDCON1(0));

	/*
	 * ECLK gates itself while idle and VCLK only runs while a frame is
	 * sent: no free run, as decon_reg_init_probe() (:580-582) leaves it.
	 */
	val = readl(ctx->regs + VCLKCON0) & ~VCLKCON0_VCLKFREE;
	val |= VCLKCON0_ECLK_IDLE_GATE_EN | VCLKCON0_CLKVALUP;
	writel(val, ctx->regs + VCLKCON0);

	/* decon_reg_configure_trigger(DECON_SW_TRIG), :253-267 */
	val = readl(ctx->regs + TRIGCON);
	val &= ~(TRIGCON_HWTRIGEN_I80_RGB | TRIGCON_TRIG_SAVE_DISABLE_SYNCMGR);
	val |= TRIGCON_SWTRIGEN_I80_RGB;
	writel(val, ctx->regs + TRIGCON);
}

static void decon_init(struct decon_context *ctx)
{
	u32 val;

	if (ctx->i80_if) {
		decon_i80_init(ctx);
		return;
	}

	writel(VIDCON0_SWRESET, ctx->regs + VIDCON0);

	val = VIDOUTCON0_DISP_IF_0_ON;
	val |= VIDOUTCON0_RGBIF;
	writel(val, ctx->regs + VIDOUTCON0);

	writel(VCLKCON0_CLKVALUP | VCLKCON0_VCLKFREE, ctx->regs + VCLKCON0);

	writel(VIDCON1_VCLK_HOLD, ctx->regs + VIDCON1(0));
}

static void decon_atomic_enable(struct exynos_drm_crtc *crtc)
{
	struct decon_context *ctx = crtc->ctx;
	int ret;

	if (ctx->bus_qos_active) {
		dev_pm_qos_update_request(&ctx->bus_qos_req, 416000);
		ctx->cur_bus_qos = 416000;
	}
	if (ctx->icc)
		icc_set_bw(ctx->icc, 500000, 1000000);

	ret = pm_runtime_resume_and_get(ctx->dev);
	if (ret < 0) {
		DRM_DEV_ERROR(ctx->dev, "failed to enable DECON device.\n");
		return;
	}

	/* Stop and reset DECON before its SYSMMUs start translating. */
	decon_init(ctx);

	exynos_iommu_master_ready(ctx->dev);

	if (ctx->i80_if)
		writel(readl(ctx->regs + VIDINTCON0) | VIDINTCON0_INT_ENABLE |
		       VIDINTCON0_INT_I80_EN, ctx->regs + VIDINTCON0);
	WRITE_ONCE(ctx->crtc_active, true);
	enable_irq(ctx->irq);

	/* if vblank was enabled status, enable it again. */
	if (test_and_clear_bit(0, &ctx->irq_flags))
		decon_enable_vblank(ctx->crtc);

	decon_commit(ctx->crtc);
}

static void decon_atomic_disable(struct exynos_drm_crtc *crtc)
{
	struct decon_context *ctx = crtc->ctx;
	int i;

	/*
	 * We need to make sure that all windows are disabled before we
	 * suspend that connector. Otherwise we might try to scan from
	 * a destroyed buffer later.
	 */
	for (i = 0; i < WINDOWS_NR; i++)
		decon_disable_plane(crtc, &ctx->planes[i]);

	WRITE_ONCE(ctx->crtc_active, false);
	atomic_set(&ctx->dpu_frames, 0);
	atomic_set(&ctx->frame_pending, 0);
	decon_disable_te_irq_nosync(ctx);
	if (ctx->te_irq > 0)
		synchronize_irq(ctx->te_irq);

	if (ctx->i80_if) {
		decon_i80_stop(ctx);
		writel(readl(ctx->regs + VIDINTCON0) & ~(VIDINTCON0_INT_ENABLE |
		       VIDINTCON0_INT_I80_EN), ctx->regs + VIDINTCON0);
		ctx->xfer_start = 0;
		ctx->xfer_retried = false;
		decon_send_event(ctx);
	}

	disable_irq(ctx->irq);
	pm_runtime_put_sync(ctx->dev);

	if (ctx->bus_qos_active) {
		dev_pm_qos_update_request(&ctx->bus_qos_req, 0);
		ctx->cur_bus_qos = 0;
	}
	if (ctx->icc)
		icc_set_bw(ctx->icc, 0, 0);
}

/*
 * DECON cannot fetch a window narrower than 128 bytes a line (32 pixels
 * at 32 bpp), the limit the 3.10 driver enforced. Such a window starts a
 * frame that never ends: DECON stays ACTIVE at line 0, no frame done
 * comes, and the display is frozen until DECON is reset. A rejected test
 * commit makes the composer use the GPU for that layer.
 */
#define DECON_WIN_MIN_BYTES	128

static unsigned int decon_win_narrow;
module_param_named(win_narrow, decon_win_narrow, uint, 0444);

static int decon_atomic_check(struct exynos_drm_crtc *crtc,
			      struct drm_crtc_state *state)
{
	const struct drm_plane_state *ps;
	struct drm_plane *plane;

	if (state->gamma_lut &&
	    drm_color_lut_size(state->gamma_lut) != DPU_GAMMA_LUT_SIZE)
		return -EINVAL;

	drm_atomic_crtc_state_for_each_plane_state(plane, ps, state) {
		const struct exynos_drm_plane_state *s =
			container_of_const(ps, struct exynos_drm_plane_state,
					   base);

		if (!ps->fb ||
		    s->crtc.w * ps->fb->format->cpp[0] >= DECON_WIN_MIN_BYTES)
			continue;
		WRITE_ONCE(decon_win_narrow, decon_win_narrow + 1);
		DRM_DEV_DEBUG_KMS(crtc->base.dev->dev,
				  "[PLANE:%d] %u pixels wide, below %u bytes\n",
				  plane->base.id, s->crtc.w,
				  DECON_WIN_MIN_BYTES);
		return -EINVAL;
	}

	return 0;
}

static int decon_verify_crc_source(struct exynos_drm_crtc *crtc,
				   const char *source_name,
				   size_t *values_cnt)
{
	if (!values_cnt)
		return -EINVAL;

	*values_cnt = 2;
	if (!source_name || !strcmp(source_name, "auto") ||
	    !strcmp(source_name, "enhancer"))
		return 0;

	return -EINVAL;
}

static int decon_set_crc_source(struct exynos_drm_crtc *crtc,
				const char *source_name)
{
	struct decon_context *ctx = crtc->ctx;
	unsigned long flags;
	bool active, enable;
	u32 val;

	if (!source_name)
		enable = false;
	else if (!strcmp(source_name, "auto") ||
		 !strcmp(source_name, "enhancer"))
		enable = true;
	else
		return -EINVAL;

	spin_lock_irqsave(&ctx->te_lock, flags);
	ctx->crc_enabled = enable;
	ctx->crc_armed = false;
	active = pm_runtime_active(ctx->dev);
	if (active) {
		val = readl(ctx->regs + CRCCTRL) &
		      ~(CRCCTRL_CRCCLKEN | CRCCTRL_CRCEN | CRCCTRL_CRCSTART_F);
		if (enable)
			val |= CRCCTRL_CRCCLKEN;
		writel(val, ctx->regs + CRCCTRL);
		writel(readl(ctx->regs + DECON_UPDATE) |
		       DECON_UPDATE_STANDALONE_F, ctx->regs + DECON_UPDATE);
	}
	spin_unlock_irqrestore(&ctx->te_lock, flags);

	if (enable && active && ctx->i80_if && READ_ONCE(ctx->crtc_active)) {
		atomic_set(&ctx->frame_pending, 1);
		decon_enable_te_irq(ctx);
	}

	return 0;
}

static const struct exynos_drm_crtc_ops decon_crtc_ops = {
	.atomic_enable = decon_atomic_enable,
	.atomic_disable = decon_atomic_disable,
	.enable_vblank = decon_enable_vblank,
	.disable_vblank = decon_disable_vblank,
	.atomic_check = decon_atomic_check,
	.atomic_begin = decon_atomic_begin,
	.update_plane = decon_update_plane,
	.disable_plane = decon_disable_plane,
	.atomic_flush = decon_atomic_flush,
	.set_crc_source = decon_set_crc_source,
	.verify_crc_source = decon_verify_crc_source,
};


static irqreturn_t decon_irq_handler(int irq, void *dev_id)
{
	struct decon_context *ctx = (struct decon_context *)dev_id;
	bool emit_crc = false;
	bool kick_i80 = false;
	u32 crcs[2] = { 0, 0 };
	u32 val, clear_bit;

	/* Ack and end the transfer together, see decon_i80_frame_busy(). */
	spin_lock(&ctx->te_lock);
	val = readl(ctx->regs + VIDINTCON1);

	clear_bit = ctx->i80_if ? VIDINTCON1_INT_I80 : VIDINTCON1_INT_FRAME;
	if (val & clear_bit) {
		writel(clear_bit, ctx->regs + VIDINTCON1);
		ctx->xfer_start = 0;
		ctx->xfer_retried = false;

		if (ctx->crc_enabled && ctx->drm_dev) {
			u32 crcctl = readl(ctx->regs + CRCCTRL) &
				     ~(CRCCTRL_CRCCLKEN | CRCCTRL_CRCEN |
				       CRCCTRL_CRCSTART_F);

			if (ctx->crc_armed) {
				crcs[0] = readl(ctx->regs + CRCRDATA_E);
				crcs[1] = readl(ctx->regs + CRCRDATA_V);
				emit_crc = true;
				ctx->crc_armed = false;
				writel(crcctl | CRCCTRL_CRCCLKEN,
				       ctx->regs + CRCCTRL);
			} else {
				ctx->crc_armed = true;
				writel(crcctl | CRCCTRL_CRCCLKEN |
				       CRCCTRL_CRCEN | CRCCTRL_CRCSTART_F,
				       ctx->regs + CRCCTRL);
			}
			writel(readl(ctx->regs + DECON_UPDATE) |
			       DECON_UPDATE_STANDALONE_F,
			       ctx->regs + DECON_UPDATE);
			kick_i80 = true;
		}
	}
	spin_unlock(&ctx->te_lock);

	if (emit_crc)
		drm_crtc_add_crc_entry(&ctx->crtc->base, false, 0, crcs);

	if ((val & clear_bit) && ctx->i80_if && READ_ONCE(ctx->crtc_active) &&
	    (atomic_xchg(&ctx->dpu_frames, 0) || kick_i80)) {
		atomic_set(&ctx->frame_pending, 1);
		decon_enable_te_irq(ctx);
	}

	/* check the crtc is detached already from encoder */
	if (!ctx->drm_dev)
		goto out;

	/* check if crtc and vblank have been initialized properly */
	if (!drm_dev_has_vblank(ctx->drm_dev))
		goto out;

	/*
	 * If TE IRQ is active, TE handler drives vblank at true 60Hz.
	 * Only use frame-done (INT_I80) as fallback when TE IRQ is unavailable.
	 */
	if (ctx->te_irq <= 0) {
		drm_crtc_handle_vblank(&ctx->crtc->base);

		/* set wait vsync event to zero and wake up queue. */
		if (atomic_read(&ctx->wait_vsync_event)) {
			atomic_set(&ctx->wait_vsync_event, 0);
			wake_up(&ctx->wait_vsync_queue);
		}
	}
out:
	return IRQ_HANDLED;
}

/*
 * SYSMMU fault on the window DMA, called from the SYSMMU interrupt: a window
 * scans an unmapped IOVA. Stop the window DMA so it does not fault again
 * every frame. The next commit re-enables the windows with valid buffers.
 */
static int decon_iommu_fault(struct iommu_domain *domain, struct device *dev,
			     unsigned long iova, int flags, void *token)
{
	struct decon_context *ctx = token;
	unsigned int win;

	dev_err_ratelimited(ctx->dev,
			    "SYSMMU fault at %#lx, disabling windows\n", iova);
	for (win = 0; win < WINDOWS_NR; win++)
		writel(readl(ctx->regs + WINCON(win)) & ~WINCONx_ENWIN,
		       ctx->regs + WINCON(win));
	writel(readl(ctx->regs + DECON_UPDATE) | DECON_UPDATE_STANDALONE_F,
	       ctx->regs + DECON_UPDATE);

	return 0;
}

static int decon_bind(struct device *dev, struct device *master, void *data)
{
	struct decon_context *ctx = dev_get_drvdata(dev);
	struct drm_device *drm_dev = data;
	struct exynos_drm_plane *exynos_plane;
	struct iommu_domain *domain;
	unsigned int i;
	int ret;

	ret = decon_ctx_initialize(ctx, drm_dev);
	if (ret) {
		DRM_DEV_ERROR(dev, "decon_ctx_initialize failed.\n");
		return ret;
	}

	domain = iommu_get_domain_for_dev(dev);
	if (domain)
		iommu_set_fault_handler(domain, decon_iommu_fault, ctx);

	for (i = 0; i < WINDOWS_NR; i++) {
		ctx->configs[i].pixel_formats = decon_formats;
		ctx->configs[i].num_pixel_formats = ARRAY_SIZE(decon_formats);
		ctx->configs[i].zpos = i;
		ctx->configs[i].type = decon_win_types[i];

		ret = exynos_plane_init(drm_dev, &ctx->planes[i], i,
					&ctx->configs[i]);
		if (ret) {
			decon_ctx_remove(ctx);
			return ret;
		}
	}

	exynos_plane = &ctx->planes[DEFAULT_WIN];
	ctx->crtc = exynos_drm_crtc_create(drm_dev, &exynos_plane->base,
			EXYNOS_DISPLAY_TYPE_LCD, &decon_crtc_ops, ctx);
	if (IS_ERR(ctx->crtc)) {
		decon_ctx_remove(ctx);
		return PTR_ERR(ctx->crtc);
	}

	drm_mode_crtc_set_gamma_size(&ctx->crtc->base, DPU_GAMMA_LUT_SIZE);
	drm_crtc_enable_color_mgmt(&ctx->crtc->base, 0, false,
				   DPU_GAMMA_LUT_SIZE);

	if (ctx->encoder)
		exynos_dpi_bind(drm_dev, ctx->encoder);

	return 0;

}

static void decon_unbind(struct device *dev, struct device *master,
			void *data)
{
	struct decon_context *ctx = dev_get_drvdata(dev);
	struct iommu_domain *domain = iommu_get_domain_for_dev(dev);

	decon_atomic_disable(ctx->crtc);

	if (domain)
		iommu_set_fault_handler(domain, NULL, NULL);

	if (ctx->encoder)
		exynos_dpi_remove(ctx->encoder);

	decon_ctx_remove(ctx);
}

static const struct component_ops decon_component_ops = {
	.bind	= decon_bind,
	.unbind = decon_unbind,
};

static int decon_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct decon_context *ctx;
	struct device_node *i80_if_timings;
	int ret;

	if (!dev->of_node)
		return -ENODEV;

	ctx = devm_kzalloc(dev, sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;

	ctx->dev = dev;

	i80_if_timings = of_get_child_by_name(dev->of_node, "i80-if-timings");
	if (i80_if_timings)
		ctx->i80_if = true;
	of_node_put(i80_if_timings);

	ctx->regs = of_iomap(dev->of_node, 0);
	if (!ctx->regs)
		return -ENOMEM;

	ctx->pclk = devm_clk_get(dev, "pclk_decon0");
	if (IS_ERR(ctx->pclk)) {
		dev_err(dev, "failed to get bus clock pclk\n");
		ret = PTR_ERR(ctx->pclk);
		goto err_iounmap;
	}

	ctx->aclk = devm_clk_get(dev, "aclk_decon0");
	if (IS_ERR(ctx->aclk)) {
		dev_err(dev, "failed to get bus clock aclk\n");
		ret = PTR_ERR(ctx->aclk);
		goto err_iounmap;
	}

	ctx->eclk = devm_clk_get(dev, "decon0_eclk");
	if (IS_ERR(ctx->eclk)) {
		dev_err(dev, "failed to get eclock\n");
		ret = PTR_ERR(ctx->eclk);
		goto err_iounmap;
	}

	ctx->vclk = devm_clk_get(dev, "decon0_vclk");
	if (IS_ERR(ctx->vclk)) {
		dev_err(dev, "failed to get vclock\n");
		ret = PTR_ERR(ctx->vclk);
		goto err_iounmap;
	}

	/* Exynos7420 DISP bus write path, see exynos7_decon_resume(). */
	ctx->aclk_disp = devm_clk_get_optional(dev, "aclk_disp");
	if (IS_ERR(ctx->aclk_disp)) {
		ret = dev_err_probe(dev, PTR_ERR(ctx->aclk_disp),
				    "failed to get aclk_disp\n");
		goto err_iounmap;
	}

	ret =  platform_get_irq_byname(pdev, ctx->i80_if ? "lcd_sys" : "vsync");
	if (ret < 0)
		goto err_iounmap;

	ctx->irq = ret;

	/*
	 * Only take interrupts while DECON is enabled: the handler reads
	 * DECON, whose bus clocks stop when it is suspended.
	 */
	ret = devm_request_irq(dev, ctx->irq, decon_irq_handler, IRQF_NO_AUTOEN,
			       "drm_decon", ctx);
	if (ret) {
		dev_err(dev, "irq request failed.\n");
		goto err_iounmap;
	}

	ctx->te_gpio = devm_gpiod_get_optional(dev, "te", GPIOD_IN);
	if (IS_ERR(ctx->te_gpio)) {
		ret = dev_err_probe(dev, PTR_ERR(ctx->te_gpio), "failed to get te gpio\n");
		goto err_iounmap;
	}

	spin_lock_init(&ctx->te_lock);
	if (ctx->te_gpio) {
		ctx->te_irq = gpiod_to_irq(ctx->te_gpio);
		if (ctx->te_irq > 0) {
			ret = devm_request_irq(dev, ctx->te_irq, decon_te_irq_handler,
					       IRQF_TRIGGER_RISING, "decon_te", ctx);
			if (ret) {
				dev_err(dev, "failed to request te irq: %d\n", ret);
				ctx->te_irq = 0;
			} else {
				ctx->te_irq_enabled = true;
				decon_disable_te_irq_nosync(ctx);
				dev_info(dev, "hardware TE interrupt registered (irq %d)\n",
					 ctx->te_irq);
			}
		}
	}
	atomic_set(&ctx->frame_pending, 0);
	atomic_set(&ctx->dpu_frames, 0);

	init_waitqueue_head(&ctx->wait_vsync_queue);
	atomic_set(&ctx->wait_vsync_event, 0);

	platform_set_drvdata(pdev, ctx);

	{
		struct device_node *bnode = of_parse_phandle(dev->of_node, "samsung,bus", 0);
		if (bnode) {
			struct platform_device *bsup = of_find_device_by_node(bnode);
			of_node_put(bnode);
			if (!bsup) {
				ret = -EPROBE_DEFER;
				goto err_iounmap;
			}
			if (device_link_add(dev, &bsup->dev, DL_FLAG_AUTOREMOVE_CONSUMER))
				ctx->bus_dev = &bsup->dev;
			put_device(&bsup->dev);
		}
		if (!ctx->bus_dev)
			ctx->bus_dev = exynos_bus_get_dev("bus-mif");
		if (!ctx->bus_dev)
			ctx->bus_dev = exynos_bus_get_dev(NULL);
		ctx->icc = devm_of_icc_get(dev, NULL);
		if (IS_ERR(ctx->icc)) {
			ret = PTR_ERR(ctx->icc);
			if (ret == -EPROBE_DEFER)
				goto err_iounmap;
			dev_dbg(dev, "no interconnect path: %d\n", ret);
			ctx->icc = NULL;
			ret = 0;
		} else if (ctx->icc) {
			dev_info(dev, "ICC bandwidth path registered on bus-mif\n");
		}
		if (ctx->bus_dev) {
			ctx->cur_bus_qos = 416000;
			ret = dev_pm_qos_add_request(ctx->bus_dev, &ctx->bus_qos_req,
						     DEV_PM_QOS_MIN_FREQUENCY, ctx->cur_bus_qos);
			if (ret >= 0) {
				ctx->bus_qos_active = true;
				dev_info(dev, "registered DECON PM QoS request on %s: %u kHz\n",
					 dev_name(ctx->bus_dev), ctx->cur_bus_qos);
			}
		}
	}

	ctx->encoder = exynos_dpi_probe(dev);
	if (IS_ERR(ctx->encoder)) {
		ret = PTR_ERR(ctx->encoder);
		goto err_remove_qos;
	}

	pm_runtime_enable(dev);

	ret = component_add(dev, &decon_component_ops);
	if (ret)
		goto err_disable_pm_runtime;

	return ret;

err_disable_pm_runtime:
	pm_runtime_disable(dev);

err_remove_qos:
	if (ctx->bus_qos_active) {
		dev_pm_qos_remove_request(&ctx->bus_qos_req);
		ctx->bus_qos_active = false;
	}

err_iounmap:
	iounmap(ctx->regs);

	return ret;
}

static int decon_remove(struct platform_device *pdev)
{
	struct decon_context *ctx = dev_get_drvdata(&pdev->dev);

	component_del(&pdev->dev, &decon_component_ops);

	pm_runtime_disable(&pdev->dev);

	if (ctx && ctx->bus_qos_active) {
		dev_pm_qos_remove_request(&ctx->bus_qos_req);
		ctx->bus_qos_active = false;
	}

	iounmap(ctx->regs);

	return 0;
}

static int exynos7_decon_suspend(struct device *dev)
{
	struct decon_context *ctx = dev_get_drvdata(dev);

	clk_disable_unprepare(ctx->vclk);
	clk_disable_unprepare(ctx->eclk);
	clk_disable_unprepare(ctx->aclk);
	clk_disable_unprepare(ctx->pclk);
	clk_disable_unprepare(ctx->aclk_disp);

	return 0;
}

static int exynos7_decon_resume(struct device *dev)
{
	struct decon_context *ctx = dev_get_drvdata(dev);
	int ret;

	ret = clk_prepare_enable(ctx->pclk);
	if (ret < 0) {
		DRM_DEV_ERROR(dev, "Failed to prepare_enable the pclk [%d]\n",
			      ret);
		goto err_pclk_enable;
	}

	ret = clk_prepare_enable(ctx->aclk);
	if (ret < 0) {
		DRM_DEV_ERROR(dev, "Failed to prepare_enable the aclk [%d]\n",
			      ret);
		goto err_aclk_enable;
	}

	ret = clk_prepare_enable(ctx->eclk);
	if  (ret < 0) {
		DRM_DEV_ERROR(dev, "Failed to prepare_enable the eclk [%d]\n",
			      ret);
		goto err_eclk_enable;
	}

	ret = clk_prepare_enable(ctx->vclk);
	if  (ret < 0) {
		DRM_DEV_ERROR(dev, "Failed to prepare_enable the vclk [%d]\n",
			      ret);
		goto err_vclk_enable;
	}

	/*
	 * The vendor decon_runtime_resume() (decon_core.c:3942-3946) also
	 * runs aclk_disp, the DISP to TOP bus path the window DMA uses.
	 */
	ret = clk_prepare_enable(ctx->aclk_disp);
	if (ret < 0) {
		DRM_DEV_ERROR(dev, "Failed to prepare_enable the aclk_disp [%d]\n",
			      ret);
		goto err_aclk_disp_enable;
	}

	return 0;

err_aclk_disp_enable:
	clk_disable_unprepare(ctx->vclk);
err_vclk_enable:
	clk_disable_unprepare(ctx->eclk);
err_eclk_enable:
	clk_disable_unprepare(ctx->aclk);
err_aclk_enable:
	clk_disable_unprepare(ctx->pclk);
err_pclk_enable:
	return ret;
}

static DEFINE_RUNTIME_DEV_PM_OPS(exynos7_decon_pm_ops, exynos7_decon_suspend,
				 exynos7_decon_resume, NULL);

struct platform_driver decon_driver = {
	.probe		= decon_probe,
	.remove		= decon_remove,
	.driver		= {
		.name	= "exynos-decon",
		.pm	= pm_ptr(&exynos7_decon_pm_ops),
		.of_match_table = decon_driver_dt_match,
	},
};
