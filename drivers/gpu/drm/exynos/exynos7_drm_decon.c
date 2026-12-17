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
#include <linux/gpio/consumer.h>
#include <linux/interconnect.h>
#include <linux/interrupt.h>
#include <linux/iommu.h>
#include <linux/iopoll.h>
#include <linux/kernel.h>
#include <linux/mfd/syscon.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/workqueue.h>

#include <video/of_display_timing.h>
#include <video/of_videomode.h>

#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_blend.h>
#include <drm/drm_color_mgmt.h>
#include <drm/drm_file.h>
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

/* Exynos 7420 SYSREG_TOP (0x10050000, BLK_TOP — reset across SYS_SLEEP). */
#define EXYNOS7420_SYSREG_DISP_CFG		0x2910
#define EXYNOS7420_DISP_CFG_UNMASK_GLOBAL	BIT(4)

/*
 * Exynos7420 DECON-INT contains 2 internal DMA channels:
 *   - Channel 0 (IDMA_G0, DISP1 / sysmmu_disp_rw)
 *   - Channel 1 (IDMA_G1, DISP0 / sysmmu_disp_ro)
 * Channels 2..5 (VG0, VG1, VGR0, VGR1) are external VPP OTF input ports
 * driven by separate VPP hardware IP blocks (0x13970000..0x139a0000).
 * Expose both internal DMA planes (WIN0 = PRIMARY on IDMA_G0, WIN1 = OVERLAY
 * on IDMA_G1) with per-pixel alpha blending on WIN1 via WINCHMAP0 / BLENDE.
 */
#define WINDOWS_NR	2
#define HW_WINDOWS_MAX	5

/* A command-mode panel holds its frame: release the bus after this. */
#define DECON_BW_IDLE_MS	100

/*
 * Command mode with the panel's tearing-effect (TE) line: each frame is
 * sent at a TE edge, when the panel starts reading its frame memory, and
 * vblank counts TE edges, so vblank events and flip completions follow
 * the panel's own refresh. Without TE a frame is sent as soon as it is
 * committed. te_sync=0 keeps that behaviour; a change applies the next
 * time the display is turned on. te_active reports whether frames
 * currently go out at TE.
 */
static bool decon_te_enable = true;
module_param_named(te_sync, decon_te_enable, bool, 0644);
static bool decon_te_active;
module_param_named(te_active, decon_te_active, bool, 0444);

/*
 * Shadow-latch check: commits programmed while a transfer was running, and
 * frame-done interrupts that found such a commit already applied (its
 * DECON_UPDATE standalone bit cleared before its own trigger). The second
 * must stay 0: a nonzero value means the active registers changed under a
 * running transfer.
 */
static unsigned int decon_te_mid_xfer;
module_param_named(te_mid_xfer, decon_te_mid_xfer, uint, 0444);
static unsigned int decon_te_early_latch;
module_param_named(te_early_latch, decon_te_early_latch, uint, 0444);

/* The TE period in use for stamping flips ahead of TE, in ns. */
static unsigned int decon_te_period;
module_param_named(te_period_ns, decon_te_period, uint, 0444);

/*
 * TE edges dropped as replays of an edge latched while the irq was off:
 * those within te_replay_us of enabling the irq. te_first counts the
 * first edge after each enable by its delay: under 100 us, 100-250 us,
 * 250 us-1 ms and later. Replays fill the first two; the third staying
 * near 0 shows the window catches them all.
 */
static unsigned int decon_te_replay;
static unsigned int decon_te_replay_us = 250;
static unsigned int decon_te_first[4];
module_param_named(te_replay, decon_te_replay, uint, 0444);
module_param_named(te_replay_us, decon_te_replay_us, uint, 0644);
module_param_array_named(te_first, decon_te_first, uint, NULL, 0444);

/*
 * Vblank (the TE interrupt) goes off at the first TE with no user left,
 * instead of waiting for vblankoffdelay: with TE timestamps the vblank
 * count stays exact across off and on. Applies from the next vblank enable.
 */
static bool decon_vblank_fast_off = true;
module_param_named(vblank_fast_off, decon_vblank_fast_off, bool, 0644);

/*
 * Flip stamps, for checking SurfaceFlinger's present times: flips sent at
 * the TE that sends their frame, at frame done stamped with the next TE,
 * and at frame done with the last vblank's stamp because the next TE was
 * already past (fb_late, with the last such lateness in us) or the period
 * unknown. te_novbl counts TEs while vblank was off; te_overwrite counts
 * commits that replaced one still waiting for its TE, a frame never shown.
 */
static unsigned int decon_st_te, decon_st_next, decon_st_fb_late,
		    decon_st_fb_noper, decon_st_late_us, decon_te_novbl,
		    decon_te_overwrite;
module_param_named(st_te, decon_st_te, uint, 0444);
module_param_named(st_next, decon_st_next, uint, 0444);
module_param_named(st_fb_late, decon_st_fb_late, uint, 0444);
module_param_named(st_fb_noper, decon_st_fb_noper, uint, 0444);
module_param_named(st_late_us, decon_st_late_us, uint, 0444);
module_param_named(te_novbl, decon_te_novbl, uint, 0444);
module_param_named(te_overwrite, decon_te_overwrite, uint, 0444);

/*
 * Flips that no TE or frame done completed in time, so the TE watchdog
 * did (flip_late), and of those the ones sent before DECON was seen done
 * with the old state (flip_forced). Such a flip otherwise leaves its CRTC
 * out-fence unsignalled for good: SurfaceFlinger then never presents
 * again, and on Android 15-17 synchronous screenshots wait on that fence
 * and stall system_server until its watchdog kills it.
 */
static unsigned int decon_flip_late, decon_flip_forced;
module_param_named(flip_late, decon_flip_late, uint, 0444);
module_param_named(flip_forced, decon_flip_forced, uint, 0444);

/*
 * TE-sent transfers by trigger-to-frame-done time, in 2 ms steps (the last
 * bucket: 18 ms or more). A transfer longer than the TE period makes the
 * next frame miss its TE.
 */
static unsigned int decon_xfer_ms[10];
module_param_array_named(xfer_ms, decon_xfer_ms, uint, NULL, 0444);

/*
 * The share of the memory bus rate DECON gets next to the CPUs and GPU, in
 * percent; the interconnect request is divided by it. At 35% on PRO 5
 * (1080p60, exynos-generic-icc bus_clk_ratio=8), two full-screen windows
 * ask for 533 MHz -> 543 MHz MIF OPP while one window asks for 267 MHz ->
 * 276 MHz / baseline floor, keeping dual-plane transfers inside one TE
 * period without raising MIF for single-plane frames.
 */
static unsigned int decon_bw_util = 35;
module_param_named(bw_util, decon_bw_util, uint, 0644);

/* A pending frame waits at most this long for TE before it is sent anyway. */
#define DECON_TE_TIMEOUT_MS	50
/* After this many such frames in a row, frames go out on commit again. */
#define DECON_TE_MISS_MAX	3
/* Watchdog runs a pending flip waits for DECON to drop the old state. */
#define DECON_FLIP_WAIT_MAX	10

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
	struct regmap			*sysreg;
	unsigned long			irq_flags;
	bool				i80_if;
	wait_queue_head_t		wait_vsync_queue;
	atomic_t			wait_vsync_event;
	struct gpio_desc		*te_gpio;
	int				irq;
	bool				dpu_enabled;
	bool				crc_enabled;
	bool				crc_armed;
	bool				crtc_active;
	atomic_t			dpu_frames;

	struct drm_encoder		*encoder;

	/* Display bus bandwidth, kB/s, requested for the last frame. */
	struct icc_path			*icc_path;
	u32				icc_bw;
	u32				icc_cur;
	struct delayed_work		bw_idle_work;

	/* TE-synchronised frame transfers, under te_lock. */
	int				te_irq;
	spinlock_t			te_lock;
	bool				te_sync;	/* send frames at TE */
	bool				te_irq_on;
	bool				vblank_on;
	bool				vblank_synced;	/* DRM vblank->time seeded */
	bool				trig_pending;	/* committed, waits for TE */
	bool				xfer_busy;	/* sending, until frame done */
	unsigned int			te_misses;	/* watchdog sends in a row */
	ktime_t				te_last;	/* last TE edge */
	u32				te_period_ns;	/* measured, 0 = not yet */
	ktime_t				te_on_time;	/* TE irq last enabled */
	ktime_t				trig_time;	/* last triggered transfer */
	bool				te_first;	/* no edge since the enable */
	/* i80: completes once DECON scans the committed state, under te_lock */
	struct drm_pending_vblank_event	*flip_event;
	unsigned int			flip_waits;	/* watchdog runs on it */
	struct delayed_work		te_watchdog;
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

/*
 * Window 0 reads through DMA channel G0 and window 1 through G1, the two
 * channels that need no VPP. Window 1 is an overlay that blends over
 * window 0, so the composer can scan out one layer on window 0 and the
 * GPU's client target (or another layer) over it.
 */
static const enum drm_plane_type decon_win_types[WINDOWS_NR] = {
	DRM_PLANE_TYPE_PRIMARY,
	DRM_PLANE_TYPE_OVERLAY,
};

static const unsigned int decon_win_dma[WINDOWS_NR] = {
	WINCHMAP_DMA_G0,
	WINCHMAP_DMA_G1,
};

/* Called with te_lock held. */
static void decon_te_irq_get(struct decon_context *ctx)
{
	if (ctx->te_irq > 0 && !ctx->te_irq_on && pm_runtime_active(ctx->dev)) {
		ctx->te_irq_on = true;
		ctx->te_on_time = ktime_get();
		ctx->te_first = true;
		enable_irq(ctx->te_irq);
	}
}

static bool decon_hw_idle(struct decon_context *ctx)
{
	u32 val = readl(ctx->regs + VIDCON1(0));

	return !VIDCON1_LINECNT_GET(val) &&
	       (val & VIDCON1_VSTATUS_MASK) == VIDCON1_VSTATUS_IDLE;
}

/*
 * Whether DECON has stopped reading the buffers of the state before the
 * last commit. It copies the shadow registers to the active set at the
 * start of a frame and then clears DECON_UPDATE_STANDALONE_F. While that
 * request is still pending, no frame in flight means the next one starts
 * with the new state; a frame with no window enabled may never start at
 * all, so the bit alone is not enough.
 */
static bool decon_old_state_done(struct decon_context *ctx)
{
	if (!(readl(ctx->regs + DECON_UPDATE) & DECON_UPDATE_STANDALONE_F))
		return true;
	return decon_hw_idle(ctx);
}

/*
 * A flip completes, and its old framebuffers may go, only once DECON is
 * done with them. Completing it unconditionally on commit or TE lets a
 * framebuffer be freed and unmapped while a transfer still fetches it,
 * causing SysMMU faults on teardown. Called with te_lock held; caller
 * sends the event outside te_lock.
 */
static struct drm_pending_vblank_event *
decon_take_latched_flip(struct decon_context *ctx)
{
	struct drm_pending_vblank_event *event = ctx->flip_event;

	if (!event || !decon_old_state_done(ctx))
		return NULL;
	ctx->flip_event = NULL;
	return event;
}

/* Send a flip event taken from ctx->flip_event. Not with te_lock held. */
static void decon_send_flip(struct decon_context *ctx,
			    struct drm_pending_vblank_event *event)
{
	struct drm_crtc *crtc = &ctx->crtc->base;
	unsigned long flags;

	if (!event)
		return;
	spin_lock_irqsave(&crtc->dev->event_lock, flags);
	drm_crtc_send_vblank_event(crtc, event);
	spin_unlock_irqrestore(&crtc->dev->event_lock, flags);
	drm_crtc_vblank_put(crtc);
}

/*
 * Send a flip whose frame goes out at the next TE, stamped with that TE:
 * its vblank count and the time the panel starts showing the frame. The
 * event and the out-fence carry this stamp, as drm_crtc_send_vblank_event()
 * would give them at that TE. Returns false, sending nothing, when the TE
 * period or base vblank time is not known yet or that TE is already past.
 * Not with te_lock held.
 */
static bool decon_send_flip_next_te(struct decon_context *ctx,
				    struct drm_pending_vblank_event *e,
				    u32 period_ns)
{
	struct drm_crtc *crtc = &ctx->crtc->base;
	struct drm_device *dev = crtc->dev;
	struct timespec64 tv;
	unsigned long flags;
	ktime_t when, now;
	u64 seq;

	if (!period_ns || !READ_ONCE(ctx->vblank_synced)) {
		WRITE_ONCE(decon_st_fb_noper, decon_st_fb_noper + 1);
		return false;
	}
	seq = drm_crtc_vblank_count_and_time(crtc, &when) + 1;
	if (!when) {
		WRITE_ONCE(decon_st_fb_noper, decon_st_fb_noper + 1);
		return false;
	}
	when = ktime_add_ns(when, period_ns);
	now = ktime_get();
	if (ktime_before(when, now)) {
		WRITE_ONCE(decon_st_fb_late, decon_st_fb_late + 1);
		WRITE_ONCE(decon_st_late_us, ktime_us_delta(now, when));
		return false;
	}
	WRITE_ONCE(decon_st_next, decon_st_next + 1);

	tv = ktime_to_timespec64(when);
	spin_lock_irqsave(&dev->event_lock, flags);
	e->pipe = drm_crtc_index(crtc);
	switch (e->event.base.type) {
	case DRM_EVENT_VBLANK:
	case DRM_EVENT_FLIP_COMPLETE:
		e->event.vbl.sequence = seq;
		e->event.vbl.tv_sec = tv.tv_sec;
		e->event.vbl.tv_usec = tv.tv_nsec / 1000;
		break;
	case DRM_EVENT_CRTC_SEQUENCE:
		e->event.seq.sequence = seq;
		e->event.seq.time_ns = ktime_to_ns(when);
		break;
	}
	drm_send_event_timestamp_locked(dev, &e->base, when);
	spin_unlock_irqrestore(&dev->event_lock, flags);
	drm_crtc_vblank_put(crtc);
	return true;
}

/*
 * The vblank time is the last TE edge, carried forward by the measured TE
 * period to the latest edge before now. The vblank core then counts the
 * TEs that passed while vblank was off, so the TE interrupt can go off as
 * soon as nobody waits for vblank.
 */
static bool decon_get_vblank_timestamp(struct exynos_drm_crtc *crtc,
				       ktime_t *vblank_time)
{
	struct decon_context *ctx = crtc->ctx;
	unsigned long flags;
	ktime_t last;
	u32 period;
	s64 d;

	spin_lock_irqsave(&ctx->te_lock, flags);
	last = ctx->te_last;
	period = (ctx->te_sync && ctx->vblank_synced) ? ctx->te_period_ns : 0;
	spin_unlock_irqrestore(&ctx->te_lock, flags);
	if (!period || !last)
		return false;

	d = ktime_to_ns(ktime_sub(ktime_get(), last));
	if (d > 0)
		last = ktime_add_ns(last, div_u64((u64)d, period) * period);
	*vblank_time = last;
	return true;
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
	writel(readl(ctx->regs + DECON_UPDATE) | DECON_UPDATE_STANDALONE_F,
	       ctx->regs + DECON_UPDATE);
	writel(val | TRIGCON_SWTRIGCMD_I80_RGB, ctx->regs + TRIGCON);
}

/* Start sending the committed frame. Called with te_lock held. */
static void decon_te_send(struct decon_context *ctx)
{
	decon_i80_trigger(ctx);
	ctx->trig_pending = false;
	ctx->xfer_busy = true;
	ctx->trig_time = ktime_get();
}

/* Kick an internal command-mode frame (CRC or DPU LUT flush). */
static void decon_i80_kick(struct decon_context *ctx)
{
	unsigned long flags;

	spin_lock_irqsave(&ctx->te_lock, flags);
	if (ctx->crtc_active) {
		if (ctx->te_sync) {
			ctx->trig_pending = true;
			decon_te_irq_get(ctx);
			mod_delayed_work(system_highpri_wq, &ctx->te_watchdog,
					 msecs_to_jiffies(DECON_TE_TIMEOUT_MS));
		} else {
			decon_te_send(ctx);
		}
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
	unsigned long flags;

	atomic_set(&ctx->wait_vsync_event, 1);
	if (ctx->te_irq > 0) {
		spin_lock_irqsave(&ctx->te_lock, flags);
		decon_te_irq_get(ctx);
		spin_unlock_irqrestore(&ctx->te_lock, flags);
	}

	/*
	 * wait for DECON to signal VSYNC interrupt or return after
	 * timeout which is set to 50ms (refresh rate of 20).
	 */
	if (!wait_event_timeout(ctx->wait_vsync_queue,
				!atomic_read(&ctx->wait_vsync_event),
				HZ/20))
		DRM_DEV_DEBUG_KMS(ctx->dev, "vblank wait timed out.\n");

	atomic_set(&ctx->wait_vsync_event, 0);
	if (ctx->te_irq > 0) {
		spin_lock_irqsave(&ctx->te_lock, flags);
		if (!ctx->te_sync && ctx->te_irq_on) {
			ctx->te_irq_on = false;
			disable_irq_nosync(ctx->te_irq);
		}
		spin_unlock_irqrestore(&ctx->te_lock, flags);
	}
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
		chmap |= WINCHMAP_DMA(WINCHMAP_DMA_DISABLED, win);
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

static bool decon_parse_diag_ctm(const struct drm_color_ctm *ctm,
				 u32 gains[3], bool *is_identity)
{
	static const unsigned int off_diag[6] = { 1, 2, 3, 5, 6, 7 };
	static const unsigned int diag[3] = { 0, 4, 8 };
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(off_diag); i++) {
		if (ctm->matrix[off_diag[i]] & ~BIT_ULL(63))
			return false;
	}

	*is_identity = true;
	for (i = 0; i < 3; i++) {
		u64 v = ctm->matrix[diag[i]];
		u64 mag = v & ~BIT_ULL(63);

		/* Reject negative or > 1.0 gains; let HWC fall back to GPU. */
		if ((v & BIT_ULL(63)) || mag > BIT_ULL(32))
			return false;

		gains[i] = (u32)((mag * 65535ULL + BIT_ULL(31)) >> 32);
		if (gains[i] != 65535U)
			*is_identity = false;
	}

	return true;
}

static u32 decon_dpu_lut_sample(const struct drm_color_lut *lut,
				unsigned int idx, unsigned int ch, u32 gain)
{
	u32 base = lut ? decon_lut_channel(&lut[idx], ch) :
		DIV_ROUND_CLOSEST(idx * 65535U, DPU_GAMMA_LUT_SIZE - 1);
	u32 scaled = (u32)DIV_ROUND_CLOSEST_ULL((u64)base * gain, 65535ULL);

	return DIV_ROUND_CLOSEST(scaled * 256U, 65535U);
}

static void decon_apply_dpu_gamma(struct decon_context *ctx,
				  struct drm_crtc_state *crtc_state)
{
	const struct drm_color_lut *lut = NULL;
	u32 ctm_gains[3] = { 65535U, 65535U, 65535U };
	bool ctm_active = false;
	unsigned int c, k;
	u32 ctrl, w, h;

	if (!pm_runtime_active(ctx->dev))
		return;

	if (crtc_state && crtc_state->gamma_lut &&
	    drm_color_lut_size(crtc_state->gamma_lut) == DPU_GAMMA_LUT_SIZE)
		lut = crtc_state->gamma_lut->data;

	if (crtc_state && crtc_state->ctm &&
	    crtc_state->ctm->length == sizeof(struct drm_color_ctm)) {
		bool is_identity = true;

		if (decon_parse_diag_ctm(crtc_state->ctm->data, ctm_gains,
					 &is_identity))
			ctm_active = !is_identity;
	}

	if (!lut && !ctm_active) {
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

	w = crtc_state->adjusted_mode.hdisplay;
	h = crtc_state->adjusted_mode.vdisplay;
	if (!w || !h)
		return;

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
			u32 even = decon_dpu_lut_sample(lut, 2 * k, c,
							ctm_gains[c]);
			u32 odd = (2 * k + 1 < DPU_GAMMA_LUT_SIZE) ?
				decon_dpu_lut_sample(lut, 2 * k + 1, c,
						     ctm_gains[c]) : 0;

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
	unsigned long flags;
	u32 val;

	if (READ_ONCE(ctx->te_sync)) {
		ctx->drm_dev->vblank_disable_immediate =
			READ_ONCE(decon_vblank_fast_off);
		spin_lock_irqsave(&ctx->te_lock, flags);
		if (ctx->te_sync) {
			ctx->vblank_on = true;
			decon_te_irq_get(ctx);
		}
		spin_unlock_irqrestore(&ctx->te_lock, flags);
	}

	if (!test_and_set_bit(0, &ctx->irq_flags)) {
		/* Command mode keeps frame done on while active, see enable. */
		if (!ctx->i80_if) {
			val = readl(ctx->regs + VIDINTCON0);
			val |= VIDINTCON0_INT_ENABLE | VIDINTCON0_INT_FRAME;
			val &= ~VIDINTCON0_FRAMESEL0_MASK;
			val |= VIDINTCON0_FRAMESEL0_VSYNC;
			writel(val, ctx->regs + VIDINTCON0);
		}
	}

	return 0;
}

static void decon_disable_vblank(struct exynos_drm_crtc *crtc)
{
	struct decon_context *ctx = crtc->ctx;
	unsigned long flags;
	u32 val;

	if (test_and_clear_bit(0, &ctx->irq_flags) && !ctx->i80_if) {
		val = readl(ctx->regs + VIDINTCON0);
		val &= ~(VIDINTCON0_INT_ENABLE | VIDINTCON0_INT_FRAME);
		writel(val, ctx->regs + VIDINTCON0);
	}

	if (ctx->i80_if) {
		/*
		 * Vblank counts TE edges when TE sync is active. The frame-done
		 * interrupt stays on while CRTC is active (for transfers, CRC,
		 * and DPU LUT). The TE handler turns its interrupt off once no
		 * frame or flip waits for it.
		 */
		spin_lock_irqsave(&ctx->te_lock, flags);
		ctx->vblank_on = false;
		spin_unlock_irqrestore(&ctx->te_lock, flags);
	}
}

/*
 * Blend window win (1 and up) over the windows below it: A is this
 * window, B what lies under it, as in the 3.10 decon driver's blendeq().
 * Window 0 has no blend equation; it lies on the background.
 *
 *   opaque format or NONE:  A = 1,       B = 0
 *   PREMULTI (the default): A = 1,       B = 1 - alpha_A
 *   COVERAGE:               A = alpha_A, B = 1 - alpha_A
 *
 * Per-pixel alpha (BLD_PIX, ALPHA_SEL) is on only when the equation
 * uses it. Returns the WINCON value with the blend bits set.
 */
static u32 decon_win_set_blend(struct decon_context *ctx, unsigned int win,
			       struct drm_framebuffer *fb, u32 wincon)
{
	const struct drm_plane_state *state = ctx->planes[win].base.state;
	unsigned int mode = DRM_MODE_BLEND_PIXEL_NONE;
	u32 a = BLENDE_COEF_ONE, b = BLENDE_COEF_ZERO;

	if (fb->format->has_alpha)
		mode = state->pixel_blend_mode;

	switch (mode) {
	case DRM_MODE_BLEND_PREMULTI:
		b = BLENDE_COEF_ONE_MINUS_ALPHA_A;
		break;
	case DRM_MODE_BLEND_COVERAGE:
		a = BLENDE_COEF_ALPHA_A;
		b = BLENDE_COEF_ONE_MINUS_ALPHA_A;
		break;
	default:
		break;
	}

	wincon &= ~(WINCONx_BLD_PIX | WINCONx_ALPHA_SEL | WINCONx_ALPHA_MUL);
	if (mode != DRM_MODE_BLEND_PIXEL_NONE)
		wincon |= WINCONx_BLD_PIX | WINCONx_ALPHA_SEL;

	writel(BLENDCON_NEW_8BIT_ALPHA_VALUE, ctx->regs + BLENDCON);
	writel(BLENDE_A_FUNC(a) | BLENDE_B_FUNC(b) |
	       BLENDE_P_FUNC(BLENDE_COEF_ZERO) |
	       BLENDE_Q_FUNC(BLENDE_COEF_ZERO),
	       ctx->regs + BLENDE(win - 1));

	return wincon;
}

static void decon_win_set_pixfmt(struct decon_context *ctx, unsigned int win,
				 struct drm_framebuffer *fb)
{
	u32 val;
	int padding;

	val = readl(ctx->regs + WINCON(win));
	val &= ~(WINCONx_BPPMODE_MASK | WINCONx_BURSTLEN_MASK |
		 WINCONx_BLD_PIX | WINCONx_ALPHA_SEL | WINCONx_ALPHA_MUL);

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

	if (win)
		val = decon_win_set_blend(ctx, win, fb, val);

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

static void decon_release_bandwidth(struct decon_context *ctx)
{
	if (ctx->icc_path)
		icc_set_bw(ctx->icc_path, 0, 0);
	ctx->icc_bw = 0;
	ctx->icc_cur = 0;
}

static void decon_bw_idle_work(struct work_struct *work)
{
	struct decon_context *ctx = container_of(to_delayed_work(work),
						 struct decon_context,
						 bw_idle_work);

	decon_release_bandwidth(ctx);
}

/*
 * Ask the display/memory interconnect for the bandwidth the enabled windows
 * read: their clipped source size times the refresh rate divided by the bus
 * share DECON gets (bw_util), with half again as peak headroom for the burst
 * at the start of each frame. While the previous frame may still be scanned
 * out, keep the larger of its request and this one; a drop takes effect at
 * the next update.
 *
 * In command mode DECON reads memory only while it sends a frame, so the
 * request is released once no update arrives for DECON_BW_IDLE_MS. The
 * pending release is cancelled before a new frame raises the request.
 */
static void decon_update_bandwidth(struct decon_context *ctx)
{
	struct drm_crtc *crtc = &ctx->crtc->base;
	struct drm_plane *plane;
	u64 bytes = 0;
	u32 bw, req;

	if (!ctx->icc_path)
		return;

	cancel_delayed_work_sync(&ctx->bw_idle_work);

	drm_for_each_plane_mask(plane, crtc->dev, crtc->state->plane_mask) {
		const struct exynos_drm_plane_state *state =
					to_exynos_plane_state(plane->state);

		if (!state->base.fb)
			continue;
		/* The clipped source the window really fetches. */
		bytes += (u64)state->src.w * state->src.h *
			 state->base.fb->format->cpp[0];
	}

	bw = div_u64(bytes * drm_mode_vrefresh(&crtc->state->adjusted_mode) * 100,
		     1000 * clamp(READ_ONCE(decon_bw_util), 10U, 100U));
	req = max(bw, ctx->icc_bw);
	icc_set_bw(ctx->icc_path, kBps_to_icc(req),
		   kBps_to_icc(req / 2 * 3));
	ctx->icc_bw = bw;
	ctx->icc_cur = req;
}

static void decon_atomic_begin(struct exynos_drm_crtc *crtc)
{
	struct decon_context *ctx = crtc->ctx;
	int i;

	/*
	 * No wait for the previous transfer: the window registers written
	 * here are shadow copies. DECON copies them to the active set only
	 * when the next frame is triggered, so a transfer in progress keeps
	 * reading the old state.
	 */
	if (READ_ONCE(ctx->te_sync) && READ_ONCE(ctx->xfer_busy))
		WRITE_ONCE(decon_te_mid_xfer, decon_te_mid_xfer + 1);

	decon_update_bandwidth(ctx);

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

	/* Map WIN0 -> IDMA_G0 (0), WIN1 -> IDMA_G1 (1) in WINCHMAP0. */
	val = readl(ctx->regs + WINCHMAP0);
	val &= ~WINCHMAP_MASK(win);
	val |= WINCHMAP_DMA(decon_win_dma[win], win);
	writel(val, ctx->regs + WINCHMAP0);

	/* Hardware window 0 doesn't support color key. */
	if (win != 0)
		decon_win_set_colkey(ctx, win);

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

	/* Protect window; atomic_flush or decon_stop_windows unprotects it. */
	decon_shadow_protect_win(ctx, win, true);

	/* wincon */
	val = readl(ctx->regs + WINCON(win));
	val &= ~WINCONx_ENWIN;
	writel(val, ctx->regs + WINCON(win));

	/* Unmap DMA channel for disabled window (0x7 = disabled in 3.10). */
	val = readl(ctx->regs + WINCHMAP0);
	val &= ~WINCHMAP_MASK(win);
	val |= WINCHMAP_DMA(WINCHMAP_DMA_DISABLED, win);
	writel(val, ctx->regs + WINCHMAP0);
}

/*
 * A frame that got no TE in time is sent anyway, so the display never
 * stalls. A flip left pending once its frame is out (no frame done, or
 * DECON still latching when it came, and the TE interrupt off) is
 * completed here as soon as DECON is done with the old state, and after
 * DECON_FLIP_WAIT_MAX runs regardless: its out-fence must signal.
 */
static void decon_te_watchdog(struct work_struct *work)
{
	struct decon_context *ctx = container_of(to_delayed_work(work),
						 struct decon_context,
						 te_watchdog);
	struct drm_pending_vblank_event *flip = NULL;
	unsigned long flags;
	bool sent = false, off = false, again = false, forced = false;
	u32 upd = 0, vc1 = 0;
	bool busy = false, irq_on = false, vbl = false, sync = false;

	spin_lock_irqsave(&ctx->te_lock, flags);
	if (!pm_runtime_active(ctx->dev) || !READ_ONCE(ctx->crtc_active)) {
		spin_unlock_irqrestore(&ctx->te_lock, flags);
		return;
	}
	if (!ctx->trig_pending && ctx->flip_event) {
		flip = decon_take_latched_flip(ctx);
		if (!flip && ++ctx->flip_waits >= DECON_FLIP_WAIT_MAX) {
			flip = ctx->flip_event;
			ctx->flip_event = NULL;
			forced = true;
		}
		if (flip) {
			upd = readl(ctx->regs + DECON_UPDATE);
			vc1 = readl(ctx->regs + VIDCON1(0));
			busy = ctx->xfer_busy;
			irq_on = ctx->te_irq_on;
			vbl = ctx->vblank_on;
			sync = ctx->te_sync;
		} else {
			again = true;
		}
	}
	if (ctx->trig_pending) {
		/* A lost frame-done must not hold the display either. */
		decon_te_send(ctx);
		sent = true;
		if (++ctx->te_misses >= DECON_TE_MISS_MAX) {
			/* Frame done feeds vblank again, as without TE. */
			ctx->te_sync = false;
			WRITE_ONCE(decon_te_active, false);
			ctx->vblank_synced = false;
			ctx->xfer_busy = false;
			if (ctx->te_irq_on) {
				ctx->te_irq_on = false;
				disable_irq_nosync(ctx->te_irq);
			}
			off = true;
		}
		/* Its flip completes at frame done; check on it. */
		again = !!ctx->flip_event;
	}
	if (again)
		mod_delayed_work(system_highpri_wq, &ctx->te_watchdog,
				 msecs_to_jiffies(DECON_TE_TIMEOUT_MS));
	spin_unlock_irqrestore(&ctx->te_lock, flags);

	if (flip) {
		WRITE_ONCE(decon_flip_late, decon_flip_late + 1);
		if (forced)
			WRITE_ONCE(decon_flip_forced, decon_flip_forced + 1);
		dev_warn_ratelimited(ctx->dev,
				     "flip completed by watchdog%s: te_sync %d xfer_busy %d te_irq %d vblank %d UPDATE %#x VIDCON1 %#x\n",
				     forced ? " before latch" : "", sync, busy,
				     irq_on, vbl, upd, vc1);
		decon_send_flip(ctx, flip);
	}

	if (sent) {
		dev_warn_ratelimited(ctx->dev,
				     "no TE for %u ms, frame sent without it\n",
				     DECON_TE_TIMEOUT_MS);
		drm_crtc_handle_vblank(&ctx->crtc->base);
	}
	if (off) {
		if (ctx->drm_dev)
			ctx->drm_dev->vblank_disable_immediate = false;
		dev_warn(ctx->dev, "TE lost, frames sent on commit\n");
	}
}

static irqreturn_t decon_te_irq_handler(int irq, void *dev_id)
{
	struct decon_context *ctx = dev_id;
	struct drm_pending_vblank_event *flip = NULL;
	ktime_t now = ktime_get();
	s64 d_on, stale_ms = 0;
	u32 stale_vc1 = 0, stale_trig = 0;
	bool vblank, wake_vsync = false;

	spin_lock(&ctx->te_lock);
	if (!pm_runtime_active(ctx->dev) || !ctx->drm_dev) {
		if (ctx->te_irq_on) {
			ctx->te_irq_on = false;
			disable_irq_nosync(irq);
		}
		spin_unlock(&ctx->te_lock);
		return IRQ_HANDLED;
	}

	/*
	 * The Exynos 7420 EINT latches a TE edge while its interrupt is masked
	 * and replays it as soon as the interrupt is enabled again: at an
	 * arbitrary point of the panel's refresh, not at a TE. Sending a frame
	 * then could tear, and its time would be a false vblank. A real TE
	 * inside that window is skipped too; its frame goes out one refresh
	 * later.
	 */
	d_on = ktime_us_delta(now, ctx->te_on_time);
	if (ctx->te_first) {
		ctx->te_first = false;
		decon_te_first[d_on < 100 ? 0 : d_on < 250 ? 1 :
			       d_on < 1000 ? 2 : 3]++;
	}
	if (d_on < (s64)READ_ONCE(decon_te_replay_us)) {
		WRITE_ONCE(decon_te_replay, decon_te_replay + 1);
		spin_unlock(&ctx->te_lock);
		return IRQ_HANDLED;
	}

	/*
	 * The panel's own refresh period, for stamping flips ahead of TE.
	 * It starts from the display mode and follows the measured TE
	 * intervals; a gap that is not one period (a missed TE, the
	 * interrupt off) is not a sample.
	 */
	if (ctx->te_last) {
		s64 d = ktime_to_ns(ktime_sub(now, ctx->te_last));
		s64 p = ctx->te_period_ns;

		if (!p && d >= 8000000 && d <= 34000000)
			ctx->te_period_ns = d;
		else if (p && d > p * 7 / 8 && d < p * 9 / 8)
			ctx->te_period_ns = p + (d - p) / 16;
		WRITE_ONCE(decon_te_period, ctx->te_period_ns);
	}
	ctx->te_last = now;

	if (atomic_read(&ctx->wait_vsync_event)) {
		atomic_set(&ctx->wait_vsync_event, 0);
		wake_vsync = true;
	}

	/* Recover cleanly if a previous frame-done IRQ was ever lost. */
	if (ctx->te_sync && ctx->trig_pending && ctx->xfer_busy &&
	    ctx->trig_time &&
	    ktime_ms_delta(now, ctx->trig_time) >= DECON_TE_TIMEOUT_MS &&
	    decon_hw_idle(ctx) &&
	    !(readl(ctx->regs + VIDINTCON1) & VIDINTCON1_INT_I80)) {
		stale_ms = ktime_ms_delta(now, ctx->trig_time);
		stale_vc1 = readl(ctx->regs + VIDCON1(0));
		stale_trig = readl(ctx->regs + TRIGCON);
		ctx->xfer_busy = false;
	}

	if (ctx->te_sync && ctx->trig_pending && !ctx->xfer_busy) {
		decon_te_send(ctx);
		ctx->te_misses = 0;
		/*
		 * A commit made after the last frame done: its frame goes
		 * out from this TE, so complete its flip here, stamped with
		 * this TE.
		 */
		flip = ctx->flip_event;
		ctx->flip_event = NULL;
		if (flip)
			decon_st_te++;
	} else if (ctx->te_sync && ctx->trig_pending) {
		flip = NULL;
	} else {
		flip = decon_take_latched_flip(ctx);
	}

	vblank = ctx->te_sync && ctx->vblank_on;
	if (ctx->te_sync && !vblank)
		decon_te_novbl++;

	/*
	 * Gate the TE interrupt once idle. Keep it on while a flip waits for
	 * its latch so it is checked again on the next TE.
	 */
	if (ctx->te_irq_on && !atomic_read(&ctx->wait_vsync_event) &&
	    (!ctx->te_sync ||
	     (!ctx->trig_pending && !vblank && !ctx->flip_event))) {
		disable_irq_nosync(irq);
		ctx->te_irq_on = false;
	}
	spin_unlock(&ctx->te_lock);

	if (stale_ms)
		dev_warn_ratelimited(ctx->dev,
				     "frame done missed after %lld ms (VIDCON1 %#x TRIGCON %#x)\n",
				     stale_ms, stale_vc1, stale_trig);

	if (wake_vsync)
		wake_up(&ctx->wait_vsync_queue);

	if (vblank && drm_crtc_handle_vblank(&ctx->crtc->base) &&
	    !READ_ONCE(ctx->vblank_synced)) {
		spin_lock(&ctx->te_lock);
		if (ctx->te_sync)
			ctx->vblank_synced = true;
		spin_unlock(&ctx->te_lock);
	}

	/* After the vblank count, so the event carries this TE's time. */
	decon_send_flip(ctx, flip);

	return IRQ_HANDLED;
}

/*
 * Prepare TE-synchronised command-mode state when the CRTC enables.
 * On PRO 5 the native samsung-dsim + S6E3FA3 panel pipeline turns on the
 * panel and enables TE (DCS 0x35) after crtc->atomic_enable(), so we seed
 * the TE period from the display mode and activate TE sync without blocking
 * here; the TE watchdog falls back to commit-triggered frames if TE is ever
 * absent.
 */
static void decon_te_init_state(struct decon_context *ctx)
{
	const struct drm_display_mode *mode;
	unsigned long flags;
	bool use_te;
	u32 period;

	mode = &ctx->crtc->base.state->adjusted_mode;
	period = mode->clock ? div_u64((u64)mode->htotal * mode->vtotal *
				       1000000, mode->clock) : 0;
	use_te = ctx->i80_if && ctx->te_irq > 0 && READ_ONCE(decon_te_enable);

	spin_lock_irqsave(&ctx->te_lock, flags);
	WRITE_ONCE(ctx->crtc_active, true);
	ctx->te_sync = use_te;
	WRITE_ONCE(decon_te_active, use_te);
	ctx->vblank_on = false;
	ctx->vblank_synced = false;
	ctx->te_last = 0;
	ctx->te_period_ns = period;
	WRITE_ONCE(decon_te_period, period);
	ctx->te_misses = 0;
	ctx->trig_pending = false;
	ctx->xfer_busy = false;
	ctx->trig_time = 0;
	ctx->flip_waits = 0;
	spin_unlock_irqrestore(&ctx->te_lock, flags);

	if (ctx->drm_dev)
		ctx->drm_dev->vblank_disable_immediate =
			use_te && READ_ONCE(decon_vblank_fast_off);
}

static void decon_te_stop(struct decon_context *ctx)
{
	unsigned long flags;

	spin_lock_irqsave(&ctx->te_lock, flags);
	WRITE_ONCE(ctx->crtc_active, false);
	ctx->te_sync = false;
	WRITE_ONCE(decon_te_active, false);
	ctx->vblank_on = false;
	ctx->vblank_synced = false;
	ctx->trig_pending = false;
	ctx->xfer_busy = false;
	ctx->trig_time = 0;
	if (ctx->te_irq > 0 && ctx->te_irq_on) {
		ctx->te_irq_on = false;
		disable_irq_nosync(ctx->te_irq);
	}
	spin_unlock_irqrestore(&ctx->te_lock, flags);

	if (ctx->te_irq > 0)
		synchronize_irq(ctx->te_irq);

	/*
	 * crtc_active and te_sync are now false under te_lock, so no
	 * concurrent flush, IRQ kick, or watchdog run can re-arm te_watchdog.
	 */
	cancel_delayed_work_sync(&ctx->te_watchdog);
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

	/*
	 * Request the latch only now that every window is unprotected,
	 * so a cleared STANDALONE_F means all of this commit is active.
	 */
	writel(readl(ctx->regs + DECON_UPDATE) |
	       DECON_UPDATE_STANDALONE_F, ctx->regs + DECON_UPDATE);

	if (ctx->i80_if) {
		struct drm_crtc *crtc_base = &crtc->base;
		struct drm_pending_vblank_event *event = crtc_base->state->event;
		struct drm_pending_vblank_event *old = NULL;
		unsigned long flags;
		bool te_sync;

		if (event) {
			crtc_base->state->event = NULL;
			WARN_ON(drm_crtc_vblank_get(crtc_base) != 0);
		}

		if (ctx->icc_cur)
			mod_delayed_work(system_wq, &ctx->bw_idle_work,
					 msecs_to_jiffies(DECON_BW_IDLE_MS));

		/*
		 * Arm the flip event and pending trigger under one te_lock
		 * section so a TE between them cannot complete the flip
		 * without its frame. Without TE, trigger immediately and let
		 * frame done (or the watchdog) complete the flip.
		 */
		spin_lock_irqsave(&ctx->te_lock, flags);
		te_sync = ctx->te_sync;
		if (te_sync) {
			if (ctx->trig_pending)
				WRITE_ONCE(decon_te_overwrite,
					   decon_te_overwrite + 1);
			if (event) {
				old = ctx->flip_event;
				ctx->flip_event = event;
				ctx->flip_waits = 0;
			}
			ctx->trig_pending = true;
			decon_te_irq_get(ctx);
		} else {
			if (event) {
				old = ctx->flip_event;
				ctx->flip_event = event;
				ctx->flip_waits = 0;
			}
			decon_te_send(ctx);
		}
		if (ctx->crtc_active && (te_sync || event))
			mod_delayed_work(system_highpri_wq, &ctx->te_watchdog,
					 msecs_to_jiffies(DECON_TE_TIMEOUT_MS));
		spin_unlock_irqrestore(&ctx->te_lock, flags);

		/* Only after a flip_done timeout: do not leak it. */
		if (WARN_ON_ONCE(old))
			decon_send_flip(ctx, old);
		return;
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

	if (!(readl(ctx->regs + VIDCON0) &
	      (VIDCON0_ENVID | VIDCON0_ENVID_F | VIDCON0_DECON_STOP_STATUS)))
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

	/*
	 * SYSREG_TOP DISP_CFG loses power in SYS_SLEEP (BLK_TOP); unmask the
	 * global DECON-to-DSIM path on every init, matching stock
	 * decon_set_sysreg_disp_cfg().
	 */
	if (ctx->sysreg)
		regmap_update_bits(ctx->sysreg, EXYNOS7420_SYSREG_DISP_CFG,
				   EXYNOS7420_DISP_CFG_UNMASK_GLOBAL,
				   EXYNOS7420_DISP_CFG_UNMASK_GLOBAL);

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

	decon_te_init_state(ctx);

	enable_irq(ctx->irq);

	/* if vblank was enabled status, enable it again. */
	if (test_and_clear_bit(0, &ctx->irq_flags))
		decon_enable_vblank(ctx->crtc);

	decon_commit(ctx->crtc);
}

/*
 * The helpers skip atomic_begin/flush for a CRTC being turned off, so the
 * window disables above are still shadow-protected and unlatched. Unprotect
 * them, request a latch/trigger, and wait until DECON no longer reads the
 * old buffers, so they can be freed safely once decon_atomic_disable returns.
 */
static void decon_stop_windows(struct decon_context *ctx)
{
	bool done;
	int i, ret;

	for (i = 0; i < WINDOWS_NR; i++)
		decon_shadow_protect_win(ctx, i, false);
	decon_i80_trigger(ctx);

	ret = read_poll_timeout(decon_old_state_done, done, done, 100, 100000,
				false, ctx);
	if (ret)
		dev_warn(ctx->dev, "window disable not latched\n");
}

static void decon_atomic_disable(struct exynos_drm_crtc *crtc)
{
	struct decon_context *ctx = crtc->ctx;
	struct drm_pending_vblank_event *flip;
	unsigned long flags;
	int i;

	atomic_set(&ctx->dpu_frames, 0);
	decon_te_stop(ctx);

	/*
	 * We need to make sure that all windows are disabled before we
	 * suspend that connector. Otherwise we might try to scan from
	 * a destroyed buffer later.
	 */
	for (i = 0; i < WINDOWS_NR; i++)
		decon_disable_plane(crtc, &ctx->planes[i]);

	if (ctx->i80_if) {
		decon_stop_windows(ctx);
		decon_i80_stop(ctx);
		writel(readl(ctx->regs + VIDINTCON0) & ~(VIDINTCON0_INT_ENABLE |
		       VIDINTCON0_INT_I80_EN), ctx->regs + VIDINTCON0);
	} else {
		for (i = 0; i < WINDOWS_NR; i++)
			decon_shadow_protect_win(ctx, i, false);
		writel(readl(ctx->regs + DECON_UPDATE) |
		       DECON_UPDATE_STANDALONE_F, ctx->regs + DECON_UPDATE);
	}

	disable_irq(ctx->irq);

	/* Drain any flip still waiting for its latch: the CRTC is off now. */
	spin_lock_irqsave(&ctx->te_lock, flags);
	flip = ctx->flip_event;
	ctx->flip_event = NULL;
	spin_unlock_irqrestore(&ctx->te_lock, flags);
	decon_send_flip(ctx, flip);

	pm_runtime_put_sync(ctx->dev);

	cancel_delayed_work_sync(&ctx->bw_idle_work);
	decon_release_bandwidth(ctx);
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
	    drm_color_lut_size(state->gamma_lut) != DPU_GAMMA_LUT_SIZE) {
		dev_warn_ratelimited(crtc->base.dev->dev,
				     "decon: reject gamma_lut size=%d (want %u)\n",
				     drm_color_lut_size(state->gamma_lut),
				     DPU_GAMMA_LUT_SIZE);
		return -EINVAL;
	}

	if (state->ctm) {
		u32 gains[3];
		bool is_identity;

		if (state->ctm->length != sizeof(struct drm_color_ctm) ||
		    !decon_parse_diag_ctm(state->ctm->data, gains,
					  &is_identity)) {
			const struct drm_color_ctm *m = state->ctm->data;

			dev_warn_ratelimited(crtc->base.dev->dev,
					     "decon: reject ctm len=%zu [%016llx %016llx %016llx | %016llx %016llx %016llx | %016llx %016llx %016llx]\n",
					     state->ctm->length,
					     m->matrix[0], m->matrix[1], m->matrix[2],
					     m->matrix[3], m->matrix[4], m->matrix[5],
					     m->matrix[6], m->matrix[7], m->matrix[8]);
			return -EINVAL;
		}
	}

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

	if (enable && active && ctx->i80_if && READ_ONCE(ctx->crtc_active))
		decon_i80_kick(ctx);

	return 0;
}

static const struct exynos_drm_crtc_ops decon_crtc_ops = {
	.atomic_enable = decon_atomic_enable,
	.atomic_disable = decon_atomic_disable,
	.enable_vblank = decon_enable_vblank,
	.disable_vblank = decon_disable_vblank,
	.get_vblank_timestamp = decon_get_vblank_timestamp,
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
	struct drm_pending_vblank_event *flip = NULL;
	bool emit_crc = false;
	bool kick_i80 = false;
	bool te_sync = false;
	bool ahead = false;
	u32 crcs[2] = { 0, 0 };
	u32 val, clear_bit, period = 0;

	spin_lock(&ctx->te_lock);
	val = readl(ctx->regs + VIDINTCON1);
	clear_bit = ctx->i80_if ? VIDINTCON1_INT_I80 : VIDINTCON1_INT_FRAME;
	if (val & clear_bit)
		writel(clear_bit, ctx->regs + VIDINTCON1);

	te_sync = ctx->te_sync;
	if ((val & clear_bit) && ctx->i80_if) {
		if (te_sync) {
			if (ctx->trig_pending &&
			    !(readl(ctx->regs + DECON_UPDATE) &
			      DECON_UPDATE_STANDALONE_F))
				decon_te_early_latch++;
			if (ctx->xfer_busy && ctx->trig_time) {
				s64 x = ktime_us_delta(ktime_get(),
						       ctx->trig_time) / 2000;

				decon_xfer_ms[clamp_t(s64, x, 0, 9)]++;
			}
		}
		ctx->xfer_busy = false;

		/*
		 * Take any pending flip before CRC re-arm modifies DECON_UPDATE.
		 * A commit made while this transfer ran: DECON is done with the
		 * old framebuffers now, so complete the flip and let them go,
		 * stamped with the next TE that will show the new frame.
		 */
		flip = decon_take_latched_flip(ctx);
		ahead = te_sync && ctx->trig_pending;
		period = ctx->te_period_ns;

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

	/* check the crtc is detached already from encoder */
	if (!ctx->drm_dev)
		goto out;

	/* check if crtc and vblank have been initialized properly */
	if (!drm_dev_has_vblank(ctx->drm_dev))
		goto out;

	/*
	 * With TE sync active, TE drives vblank at true panel refresh.
	 * Without TE sync (RGB mode, te_sync=0, or TE lost), frame-done
	 * stands in for vsync.
	 */
	if (!te_sync && (val & clear_bit)) {
		drm_crtc_handle_vblank(&ctx->crtc->base);

		/* set wait vsync event to zero and wake up queue. */
		if (atomic_read(&ctx->wait_vsync_event)) {
			atomic_set(&ctx->wait_vsync_event, 0);
			wake_up(&ctx->wait_vsync_queue);
		}
	}

	if (flip) {
		if (!ahead || !decon_send_flip_next_te(ctx, flip, period))
			decon_send_flip(ctx, flip);
	}

	if ((val & clear_bit) && ctx->i80_if && READ_ONCE(ctx->crtc_active) &&
	    (atomic_xchg(&ctx->dpu_frames, 0) || kick_i80))
		decon_i80_kick(ctx);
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
		if (i)
			ctx->configs[i].capabilities =
				EXYNOS_DRM_PLANE_CAP_PIX_BLEND;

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
	drm_crtc_enable_color_mgmt(&ctx->crtc->base, 0, true,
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
	struct icc_path *icc_path;
	int ret;

	if (!dev->of_node)
		return -ENODEV;

	/* Acquire interconnect path early as bus providers may still defer. */
	icc_path = devm_of_icc_get(dev, NULL);
	if (IS_ERR(icc_path))
		return dev_err_probe(dev, PTR_ERR(icc_path),
				     "failed to get the display bus path\n");

	ctx = devm_kzalloc(dev, sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;

	ctx->dev = dev;
	ctx->icc_path = icc_path;
	if (ctx->icc_path)
		dev_info(dev, "ICC display bandwidth path registered\n");
	spin_lock_init(&ctx->te_lock);
	INIT_DELAYED_WORK(&ctx->bw_idle_work, decon_bw_idle_work);
	INIT_DELAYED_WORK(&ctx->te_watchdog, decon_te_watchdog);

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

	ctx->sysreg = syscon_regmap_lookup_by_phandle_optional(dev->of_node,
							       "samsung,disp-sysreg");
	if (IS_ERR(ctx->sysreg)) {
		ret = dev_err_probe(dev, PTR_ERR(ctx->sysreg),
				    "failed to get disp sysreg\n");
		goto err_iounmap;
	}
	if (!ctx->sysreg) {
		ctx->sysreg = syscon_regmap_lookup_by_compatible("samsung,exynos7420-sysreg");
		if (IS_ERR(ctx->sysreg))
			ctx->sysreg = NULL;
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

	if (ctx->te_gpio) {
		ctx->te_irq = gpiod_to_irq(ctx->te_gpio);
		if (ctx->te_irq > 0) {
			ret = devm_request_irq(dev, ctx->te_irq,
					       decon_te_irq_handler,
					       IRQF_TRIGGER_RISING |
					       IRQF_NO_AUTOEN,
					       "decon_te", ctx);
			if (ret) {
				dev_err(dev, "failed to request te irq: %d\n",
					ret);
				ctx->te_irq = 0;
			} else {
				dev_info(dev, "hardware TE interrupt registered (irq %d)\n",
					 ctx->te_irq);
			}
		} else {
			dev_warn(dev, "failed to map TE gpio irq: %d\n",
				 ctx->te_irq);
			ctx->te_irq = 0;
		}
	}
	atomic_set(&ctx->dpu_frames, 0);

	init_waitqueue_head(&ctx->wait_vsync_queue);
	atomic_set(&ctx->wait_vsync_event, 0);

	platform_set_drvdata(pdev, ctx);

	ctx->encoder = exynos_dpi_probe(dev);
	if (IS_ERR(ctx->encoder)) {
		ret = PTR_ERR(ctx->encoder);
		goto err_iounmap;
	}

	pm_runtime_enable(dev);

	ret = component_add(dev, &decon_component_ops);
	if (ret)
		goto err_disable_pm_runtime;

	return ret;

err_disable_pm_runtime:
	pm_runtime_disable(dev);

err_iounmap:
	iounmap(ctx->regs);

	return ret;
}

static int decon_remove(struct platform_device *pdev)
{
	struct decon_context *ctx = dev_get_drvdata(&pdev->dev);

	component_del(&pdev->dev, &decon_component_ops);

	pm_runtime_disable(&pdev->dev);

	cancel_delayed_work_sync(&ctx->te_watchdog);
	cancel_delayed_work_sync(&ctx->bw_idle_work);

	iounmap(ctx->regs);

	return 0;
}

static int exynos7_decon_suspend(struct device *dev)
{
	struct decon_context *ctx = dev_get_drvdata(dev);

	/*
	 * Ensure no TE-triggered command-mode frame fetch stays active across
	 * system sleep if DECON was suspended outside decon_atomic_disable().
	 */
	if (ctx->i80_if)
		decon_i80_stop(ctx);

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
