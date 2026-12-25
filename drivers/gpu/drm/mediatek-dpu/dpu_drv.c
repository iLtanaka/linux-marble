// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek Dimensity display processor
 *
 * The bootloader powers the display up, programs the whole pipeline and
 * leaves it scanning out its splash buffer. This driver takes that running
 * pipeline over, flips its overlay engines between framebuffers and drives
 * the panel on its DSI links.
 */

#include <linux/align.h>
#include <linux/aperture.h>
#include <linux/clk.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/ktime.h>
#include <linux/math.h>
#include <linux/math64.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include <linux/string.h>

#include <drm/clients/drm_client_setup.h>
#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_color_mgmt.h>
#include <drm/drm_drv.h>
#include <drm/drm_edid.h>
#include <drm/drm_fb_dma_helper.h>
#include <drm/drm_fbdev_dma.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_atomic_helper.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_panel.h>
#include <drm/drm_print.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_property.h>
#include <drm/drm_vblank.h>

#include "dpu.h"

#define DPU_AFBC_BLOCK_W	32
#define DPU_AFBC_BLOCK_H	8
#define DPU_AFBC_HDR_BYTES	16
#define DPU_AFBC_HDR_ALIGN	64

#define DPU_AFBC_MOD DRM_FORMAT_MOD_ARM_AFBC( \
	AFBC_FORMAT_MOD_BLOCK_SIZE_32x8 | \
	AFBC_FORMAT_MOD_YTR | \
	AFBC_FORMAT_MOD_SPLIT | \
	AFBC_FORMAT_MOD_SPARSE)

static const u32 dpu_formats[] = {
	DRM_FORMAT_XRGB8888,
};

static const u32 dpu_primary_formats[] = {
	DRM_FORMAT_XRGB8888,
	DRM_FORMAT_XBGR8888,
};

static const u32 dpu_overlay_formats[] = {
	DRM_FORMAT_ARGB8888,
	DRM_FORMAT_ABGR8888,
};

static const u64 dpu_afbc_modifiers[] = {
	DPU_AFBC_MOD,
	DRM_FORMAT_MOD_LINEAR,
	DRM_FORMAT_MOD_INVALID,
};

static const u64 dpu_linear_modifiers[] = {
	DRM_FORMAT_MOD_LINEAR,
	DRM_FORMAT_MOD_INVALID,
};

static unsigned int dpu_plane_layer(struct dpu *dpu, struct drm_plane *plane)
{
	return plane == &dpu->overlay ? 1 : 0;
}

/* Take over a finished update: the frame that starts next shows it. */
static void dpu_apply(struct dpu *dpu)
{
	unsigned int pipe;

	for (pipe = 0; pipe < dpu->soc->num_pipes; pipe++)
		dpu_ovl_scanout(dpu, &dpu->pending, pipe);
	if (dpu->soc->ccorr &&
	    memcmp(&dpu->pending.ccorr, &dpu->ccorr_hw, sizeof(dpu->ccorr_hw)))
		dpu_pq_ccorr_apply(dpu, &dpu->pending.ccorr);

	dpu->has_pending = false;
	dpu->armed = true;
	dpu->armed_event = dpu->pending_event;
	dpu->pending_event = NULL;

	if (dpu->cmd_mode) {
		bool te_pending = dpu_dsi_te_pending(dpu);

		dpu->transmitting = true;
		dpu->armed_seq = dpu->te_count + (te_pending ? 1 : 0);
		dpu_dsi_cmd_trigger(dpu);
	} else {
		dpu->armed_seq = dpu->start_seq;
	}
}

void dpu_cmd_kick(struct dpu *dpu)
{
	if (dpu->has_pending && !dpu->transmitting && !dpu->dsi_xfer_busy &&
	    dpu_dsi_idle(dpu))
		dpu_apply(dpu);
}

/*
 * Check that we are safely inside the active frame after the last SOF, with at
 * least 1.5 ms left before the next SOF. MT6877 DISP_MUTEX has no MUTEX_GET
 * register to hold off SOF while programming OVL0 shadow registers, so writing
 * them only well clear of SOF prevents half-updated frames (such as mismatched
 * AFBC header and body addresses) from ever latching across a SOF edge.
 */
static bool dpu_video_shadow_window_open(struct dpu *dpu)
{
	u64 elapsed, safe_window;

	if (!dpu->last_start_ns || !dpu->frame_period_ns)
		return false;

	safe_window = dpu->frame_period_ns > 2000000ULL ?
		      dpu->frame_period_ns - 1500000ULL :
		      dpu->frame_period_ns / 2;
	elapsed = ktime_get_mono_fast_ns() - dpu->last_start_ns;
	if (elapsed >= safe_window)
		return false;

	return !dpu_ovl_frame_start_pending(dpu->ovl[0]);
}

/*
 * Program OVL0 shadow registers on unified_dispsys video mode. If a SOF edge
 * ever fires during programming, advance armed_seq by one so the flip completes
 * on the following SOF that actually latches the new shadow registers.
 */
static void dpu_apply_video_shadow(struct dpu *dpu)
{
	dpu_apply(dpu);
	if (dpu_ovl_frame_start_pending(dpu->ovl[0]))
		dpu->armed_seq = dpu->start_seq + 1;
}

static irqreturn_t dpu_dsi_irq(int irq, void *data)
{
	struct dpu *dpu = data;
	u32 status;
	bool te, done;
	u64 te_seq;

	spin_lock(&dpu->drm.event_lock);
	status = dpu_dsi_irq_status(dpu);
	te = dpu_dsi_te_rdy(status);
	done = dpu_dsi_frame_done(status);
	if (te)
		dpu->te_count++;
	te_seq = dpu->te_count;
	spin_unlock(&dpu->drm.event_lock);

	if (!status)
		return IRQ_NONE;

	if (te)
		drm_crtc_handle_vblank(&dpu->crtc);

	spin_lock(&dpu->drm.event_lock);

	if (done) {
		if (dpu->armed) {
			if (dpu->armed_event)
				drm_crtc_send_vblank_event(&dpu->crtc,
							   dpu->armed_event);
			dpu->armed_event = NULL;
			dpu->armed = false;
			drm_crtc_vblank_put(&dpu->crtc);
		}
		if (dpu->transmitting) {
			dpu->transmitting = false;
			wake_up(&dpu->applied);
		}
	}

	/*
	 * Complete the flip on the TE edge that latches this frame onto the
	 * panel: the previous frame already finished at its FRAME_DONE before
	 * this TE, so the old framebuffer is safe to release now while the new
	 * one stays pinned until the next commit completes. Keep transmitting
	 * set until FRAME_DONE so OVL registers are never overwritten mid-frame.
	 */
	if (te && dpu->armed && te_seq != dpu->armed_seq) {
		if (dpu->armed_event)
			drm_crtc_send_vblank_event(&dpu->crtc,
						   dpu->armed_event);
		dpu->armed_event = NULL;
		dpu->armed = false;
		drm_crtc_vblank_put(&dpu->crtc);
	}

	if (done || te)
		dpu_cmd_kick(dpu);

	spin_unlock(&dpu->drm.event_lock);

	return IRQ_HANDLED;
}

static irqreturn_t dpu_irq(int irq, void *data)
{
	struct dpu *dpu = data;
	u32 status;
	bool done, start;
	u64 seq;

	spin_lock(&dpu->drm.event_lock);
	status = dpu_ovl_irq_status(dpu->ovl[0]);
	done = dpu_ovl_frame_done(status);
	start = dpu_ovl_frame_start(status);
	if (start) {
		dpu->start_seq++;
		dpu->last_start_ns = ktime_get_mono_fast_ns();
	}
	seq = dpu->start_seq;
	spin_unlock(&dpu->drm.event_lock);

	if (!status)
		return IRQ_NONE;

	if (start)
		drm_crtc_handle_vblank(&dpu->crtc);

	spin_lock(&dpu->drm.event_lock);

	/*
	 * An update armed before this frame started (armed_seq != seq) is on
	 * screen now. Updates armed after this SOF (including during
	 * drm_crtc_handle_vblank above) carry armed_seq == seq and wait for
	 * the next SOF so the currently scanning buffer is never freed early.
	 */
	if (start && dpu->armed && dpu->armed_seq != seq) {
		if (dpu->armed_event)
			drm_crtc_send_vblank_event(&dpu->crtc,
						   dpu->armed_event);
		dpu->armed_event = NULL;
		dpu->armed = false;
		drm_crtc_vblank_put(&dpu->crtc);
		wake_up(&dpu->applied);
	}

	if (dpu->soc->unified_dispsys) {
		if (start && !dpu->armed && dpu->has_pending &&
		    dpu_video_shadow_window_open(dpu))
			dpu_apply_video_shadow(dpu);
	} else if (done && dpu->has_pending) {
		/*
		 * Both bits together mean the next frame already started:
		 * the update lands mid-frame, so it completes one frame
		 * later.
		 */
		if (start)
			dpu->late_updates++;
		dpu_apply(dpu);
	}

	spin_unlock(&dpu->drm.event_lock);

	return IRQ_HANDLED;
}

static void dpu_dp_unmute_work_fn(struct work_struct *work)
{
	struct dpu *dpu = container_of(work, struct dpu, dp_unmute_work);

	if (dpu->dp && dpu->dp_active)
		dpu_dp_unmute(dpu->dp);
}

static void dpu_dp_apply(struct dpu *dpu)
{
	dpu_ovl_scanout_one(dpu, dpu->ovl2, &dpu->dp_pending, 0);
	if (dpu->dp_dual)
		dpu_ovl_scanout_one(dpu, dpu->ovl6, &dpu->dp_pending, 1);
	dpu->dp_has_pending = false;
	dpu->dp_armed = true;
	dpu->dp_armed_event = dpu->dp_pending_event;
	dpu->dp_pending_event = NULL;
	dpu->dp_armed_seq = dpu->dp_start_seq;
}

static irqreturn_t dpu_ovl2_irq(int irq, void *data)
{
	struct dpu *dpu = data;
	u32 status;
	bool done, start;
	u64 seq;

	spin_lock(&dpu->drm.event_lock);
	if (!dpu->dp_active) {
		spin_unlock(&dpu->drm.event_lock);
		return IRQ_NONE;
	}
	status = dpu_ovl_irq_status(dpu->ovl2);
	done = dpu_ovl_frame_done(status);
	start = dpu_ovl_frame_start(status);
	if (start)
		dpu->dp_start_seq++;
	seq = dpu->dp_start_seq;
	spin_unlock(&dpu->drm.event_lock);

	if (!status)
		return IRQ_NONE;

	if (start)
		drm_crtc_handle_vblank(&dpu->dp_crtc);

	spin_lock(&dpu->drm.event_lock);
	if (start && dpu->dp_armed && dpu->dp_armed_seq != seq) {
		if (dpu->dp_armed_event)
			drm_crtc_send_vblank_event(&dpu->dp_crtc,
						   dpu->dp_armed_event);
		dpu->dp_armed_event = NULL;
		dpu->dp_armed = false;
		drm_crtc_vblank_put(&dpu->dp_crtc);
	}

	if (done && dpu->dp_has_pending)
		dpu_dp_apply(dpu);
	spin_unlock(&dpu->drm.event_lock);

	return IRQ_HANDLED;
}

static irqreturn_t dpu_dp_intf_irq(int irq, void *data)
{
	struct dpu *dpu = data;
	u32 status;

	if (!dpu->dp_active)
		return IRQ_NONE;

	status = dpu_dp_intf_irq_status(dpu);
	if (!status)
		return IRQ_NONE;

	if (dpu_dp_intf_underflow(status)) {
		dpu_dp_intf_mask_underflow(dpu);
		dev_warn(dpu->drm.dev, "DP_INTF0 underflow (dual=%d)\n",
			 dpu->dp_dual);
	}

	if (dpu_dp_intf_vsync(status)) {
		if (dpu->dp_vsync_count < 4) {
			dpu->dp_vsync_count++;
			if (dpu->dp_vsync_count == 3)
				schedule_work(&dpu->dp_unmute_work);
		}
	}

	return IRQ_HANDLED;
}

static int dpu_plane_atomic_check(struct drm_plane *plane,
				  struct drm_atomic_commit *state)
{
	struct dpu *dpu = to_dpu(plane->dev);
	struct drm_plane_state *plane_state =
		drm_atomic_get_new_plane_state(state, plane);
	struct drm_crtc_state *crtc_state = NULL;
	bool is_overlay = plane == &dpu->overlay;
	struct drm_framebuffer *fb;
	int ret;

	if (plane_state->crtc)
		crtc_state = drm_atomic_get_new_crtc_state(state,
							   plane_state->crtc);

	/* Primary plane fills the CRTC; overlay may position without scaling. */
	ret = drm_atomic_helper_check_plane_state(plane_state, crtc_state,
						  DRM_PLANE_NO_SCALING,
						  DRM_PLANE_NO_SCALING,
						  is_overlay, true);
	if (ret || !plane_state->visible)
		return ret;

	fb = plane_state->fb;
	if (fb->modifier == DPU_AFBC_MOD) {
		unsigned int w_blocks, h_blocks;
		size_t hdr_size, body_size;

		if (!dpu->soc->afbc || dpu->soc->num_pipes != 1)
			return -EINVAL;
		if (plane_state->src.x1 != 0 || plane_state->src.y1 != 0 ||
		    (plane_state->src.x2 >> 16) != fb->width ||
		    (plane_state->src.y2 >> 16) != fb->height)
			return -EINVAL;

		w_blocks = DIV_ROUND_UP(fb->width, DPU_AFBC_BLOCK_W);
		h_blocks = DIV_ROUND_UP(fb->height, DPU_AFBC_BLOCK_H);
		hdr_size = ALIGN((size_t)w_blocks * h_blocks *
				 DPU_AFBC_HDR_BYTES, DPU_AFBC_HDR_ALIGN);
		body_size = (size_t)w_blocks * h_blocks *
			    DPU_AFBC_BLOCK_W * DPU_AFBC_BLOCK_H *
			    fb->format->cpp[0];
		if ((size_t)fb->offsets[0] + hdr_size + body_size >
		    fb->obj[0]->size)
			return -EINVAL;
	} else if (fb->modifier != DRM_FORMAT_MOD_LINEAR) {
		return -EINVAL;
	}

	return 0;
}

static void dpu_plane_atomic_update(struct drm_plane *plane,
				    struct drm_atomic_commit *state)
{
	struct dpu *dpu = to_dpu(plane->dev);
	struct drm_plane_state *plane_state =
		drm_atomic_get_new_plane_state(state, plane);
	struct dpu_layer *layer = &dpu->next.layers[dpu_plane_layer(dpu, plane)];
	struct drm_framebuffer *fb = plane_state->fb;
	unsigned int width = drm_rect_width(&plane_state->dst);
	unsigned int height = drm_rect_height(&plane_state->dst);
	unsigned int pipe;

	if (!plane_state->visible) {
		layer->enabled = false;
		return;
	}

	layer->enabled = true;
	layer->format = fb->format->format;
	layer->x = plane_state->dst.x1;
	layer->y = plane_state->dst.y1;
	layer->width = width;
	layer->height = height;

	if (fb->modifier == DPU_AFBC_MOD) {
		unsigned int w_blocks = DIV_ROUND_UP(fb->width,
						     DPU_AFBC_BLOCK_W);
		unsigned int h_blocks = DIV_ROUND_UP(fb->height,
						     DPU_AFBC_BLOCK_H);
		size_t hdr_size = ALIGN((size_t)w_blocks * h_blocks *
					DPU_AFBC_HDR_BYTES,
					DPU_AFBC_HDR_ALIGN);
		struct drm_gem_dma_object *dma_obj =
			drm_fb_dma_get_gem_obj(fb, 0);
		dma_addr_t base = dma_obj->dma_addr + fb->offsets[0];

		layer->afbc = true;
		layer->aligned_width = w_blocks * DPU_AFBC_BLOCK_W;
		layer->aligned_height = h_blocks * DPU_AFBC_BLOCK_H;
		layer->hdr_pitch = w_blocks * DPU_AFBC_HDR_BYTES;
		layer->pitch = w_blocks * DPU_AFBC_BLOCK_W *
			       DPU_AFBC_BLOCK_H * fb->format->cpp[0];
		layer->hdr_addr[0] = base;
		layer->addr[0] = base + hdr_size;
	} else {
		unsigned int stripe = width / dpu->soc->num_pipes;
		dma_addr_t addr = drm_fb_dma_get_gem_addr(fb, plane_state, 0);

		layer->afbc = false;
		layer->aligned_width = width;
		layer->aligned_height = height;
		layer->hdr_pitch = 0;
		layer->pitch = fb->pitches[0];
		for (pipe = 0; pipe < dpu->soc->num_pipes; pipe++) {
			layer->hdr_addr[pipe] = 0;
			layer->addr[pipe] = addr +
				pipe * stripe * fb->format->cpp[0];
		}
	}
}

static void dpu_plane_atomic_disable(struct drm_plane *plane,
				     struct drm_atomic_commit *state)
{
	struct dpu *dpu = to_dpu(plane->dev);

	dpu->next.layers[dpu_plane_layer(dpu, plane)].enabled = false;
}

static bool dpu_plane_format_mod_supported(struct drm_plane *plane,
					   u32 format, u64 modifier)
{
	struct dpu *dpu = to_dpu(plane->dev);

	if (modifier == DRM_FORMAT_MOD_LINEAR)
		return true;
	if (dpu->soc->afbc && modifier == DPU_AFBC_MOD &&
	    (format == DRM_FORMAT_XRGB8888 || format == DRM_FORMAT_XBGR8888 ||
	     format == DRM_FORMAT_ARGB8888 || format == DRM_FORMAT_ABGR8888))
		return true;

	return false;
}

static const struct drm_plane_helper_funcs dpu_plane_helper_funcs = {
	.prepare_fb = drm_gem_plane_helper_prepare_fb,
	.atomic_check = dpu_plane_atomic_check,
	.atomic_update = dpu_plane_atomic_update,
	.atomic_disable = dpu_plane_atomic_disable,
};

static const struct drm_plane_funcs dpu_plane_funcs = {
	.update_plane = drm_atomic_helper_update_plane,
	.disable_plane = drm_atomic_helper_disable_plane,
	.destroy = drm_plane_cleanup,
	.reset = drm_atomic_helper_plane_reset,
	.atomic_duplicate_state = drm_atomic_helper_plane_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_plane_destroy_state,
	.format_mod_supported = dpu_plane_format_mod_supported,
};

/* Queue @dpu->next for the next frame; the caller holds a vblank reference. */
static void dpu_queue(struct dpu *dpu, struct drm_pending_vblank_event *event)
{
	unsigned long flags;

	spin_lock_irqsave(&dpu->drm.event_lock, flags);
	if (dpu->has_pending) {
		/* Replaced before it reached the hardware. */
		if (dpu->pending_event)
			drm_crtc_send_vblank_event(&dpu->crtc,
						   dpu->pending_event);
		drm_crtc_vblank_put(&dpu->crtc);
	}
	dpu->pending = dpu->next;
	dpu->pending_event = event;
	dpu->has_pending = true;
	if (dpu->cmd_mode)
		dpu_cmd_kick(dpu);
	else if (dpu->soc->unified_dispsys && !dpu->armed &&
		 dpu_video_shadow_window_open(dpu))
		dpu_apply_video_shadow(dpu);
	spin_unlock_irqrestore(&dpu->drm.event_lock, flags);
}

static void dpu_crtc_atomic_flush(struct drm_crtc *crtc,
				  struct drm_atomic_commit *state)
{
	struct dpu *dpu = to_dpu(crtc->dev);
	struct drm_pending_vblank_event *event = crtc->state->event;

	crtc->state->event = NULL;

	if (crtc->state->color_mgmt_changed)
		dpu_pq_ccorr_from_ctm(crtc->state->ctm ?
				      crtc->state->ctm->data : NULL,
				      &dpu->next.ccorr);

	if (!crtc->state->active || drm_crtc_vblank_get(crtc)) {
		if (event) {
			spin_lock_irq(&crtc->dev->event_lock);
			drm_crtc_send_vblank_event(crtc, event);
			spin_unlock_irq(&crtc->dev->event_lock);
		}
		return;
	}

	dpu_queue(dpu, event);
}

static void dpu_crtc_atomic_enable(struct drm_crtc *crtc,
				   struct drm_atomic_commit *state)
{
	struct dpu *dpu = to_dpu(crtc->dev);

	dpu->dsi_active = true;
	if (dpu->cmd_mode)
		dpu_dsi_frame_irq_enable(dpu, true);
	else if (!dpu->soc->unified_dispsys)
		dpu_route_clocks_on(dpu);
	drm_crtc_vblank_on(crtc);
}

/*
 * The encoder stopped the DSI links before this runs, so no frame starts:
 * drop the queued updates and turn the overlays off at once.
 */
static void dpu_crtc_atomic_disable(struct drm_crtc *crtc,
				    struct drm_atomic_commit *state)
{
	struct dpu *dpu = to_dpu(crtc->dev);
	const struct dpu_scanout off = { };
	unsigned int pipe;

	spin_lock_irq(&crtc->dev->event_lock);
	if (dpu->has_pending) {
		if (dpu->pending_event)
			drm_crtc_send_vblank_event(crtc, dpu->pending_event);
		dpu->pending_event = NULL;
		dpu->has_pending = false;
		drm_crtc_vblank_put(crtc);
	}
	if (dpu->armed) {
		if (dpu->armed_event)
			drm_crtc_send_vblank_event(crtc, dpu->armed_event);
		dpu->armed_event = NULL;
		dpu->armed = false;
		drm_crtc_vblank_put(crtc);
	}
	dpu->last_start_ns = 0;
	if (dpu->transmitting) {
		dpu->transmitting = false;
		wake_up(&dpu->applied);
	}
	spin_unlock_irq(&crtc->dev->event_lock);

	for (pipe = 0; pipe < dpu->soc->num_pipes; pipe++)
		dpu_ovl_scanout(dpu, &off, pipe);

	drm_crtc_vblank_off(crtc);

	spin_lock_irq(&crtc->dev->event_lock);
	if (crtc->state->event) {
		drm_crtc_send_vblank_event(crtc, crtc->state->event);
		crtc->state->event = NULL;
	}
	spin_unlock_irq(&crtc->dev->event_lock);

	/* The engines stop with their clocks: nothing may touch them now. */
	dpu->dsi_active = false;
	if (dpu->cmd_mode) {
		dpu_dsi_frame_irq_enable(dpu, false);
		synchronize_irq(dpu->dsi_irq);
	} else {
		synchronize_irq(dpu->irq);
		if (!dpu->soc->unified_dispsys)
			dpu_route_clocks_off(dpu);
	}
}

static int dpu_crtc_enable_vblank(struct drm_crtc *crtc)
{
	struct dpu *dpu = to_dpu(crtc->dev);

	if (dpu->cmd_mode)
		dpu_dsi_te_irq_enable(dpu, true);
	else if (dpu->soc->unified_dispsys)
		dpu_ovl_irq_enable_start(dpu->ovl[0], true);
	else
		dpu_ovl_irq_enable(dpu->ovl[0], true);
	return 0;
}

static void dpu_crtc_disable_vblank(struct drm_crtc *crtc)
{
	struct dpu *dpu = to_dpu(crtc->dev);

	if (dpu->cmd_mode)
		dpu_dsi_te_irq_enable(dpu, false);
	else if (dpu->soc->unified_dispsys)
		dpu_ovl_irq_enable_start(dpu->ovl[0], false);
	else
		dpu_ovl_irq_enable(dpu->ovl[0], false);
}

static enum drm_mode_status dpu_crtc_mode_valid(struct drm_crtc *crtc,
						const struct drm_display_mode *mode)
{
	struct dpu *dpu = to_dpu(crtc->dev);

	/* Each pipe takes an equal stripe. */
	if (mode->hdisplay % dpu->soc->num_pipes)
		return MODE_BAD_HVALUE;
	if (mode->hdisplay / dpu->soc->num_pipes > DPU_MAX_STRIPE)
		return MODE_H_ILLEGAL;
	if (mode->vdisplay > DPU_MAX_STRIPE)
		return MODE_V_ILLEGAL;

	return MODE_OK;
}

static const struct drm_crtc_helper_funcs dpu_crtc_helper_funcs = {
	.mode_valid = dpu_crtc_mode_valid,
	.atomic_flush = dpu_crtc_atomic_flush,
	.atomic_enable = dpu_crtc_atomic_enable,
	.atomic_disable = dpu_crtc_atomic_disable,
};

static const struct drm_crtc_funcs dpu_crtc_funcs = {
	.reset = drm_atomic_helper_crtc_reset,
	.destroy = drm_crtc_cleanup,
	.set_config = drm_atomic_helper_set_config,
	.page_flip = drm_atomic_helper_page_flip,
	.atomic_duplicate_state = drm_atomic_helper_crtc_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_crtc_destroy_state,
	.enable_vblank = dpu_crtc_enable_vblank,
	.disable_vblank = dpu_crtc_disable_vblank,
};

/* The panel needs command mode to power up, then gets its video stream. */
static void dpu_encoder_atomic_enable(struct drm_encoder *encoder,
				      struct drm_atomic_commit *state)
{
	struct dpu *dpu = to_dpu(encoder->dev);
	struct drm_crtc_state *crtc_state =
		drm_atomic_get_new_crtc_state(state, encoder->crtc);
	int ret;

	if (dpu->soc->unified_dispsys) {
		if (dpu->soc->ovl_2l_offset)
			dpu_ovl_disable_layers(dpu->dispsys[0] +
					       dpu->soc->ovl_2l_offset);
		dpu_route_cmd_init(dpu, &crtc_state->adjusted_mode);
		dpu_ovl_config(dpu->ovl[0], crtc_state->adjusted_mode.hdisplay,
			       crtc_state->adjusted_mode.vdisplay);
		if (dpu->cmd_mode) {
			dpu_dsi_cmd_enable(dpu);
			drm_panel_prepare(dpu->panel);
			drm_panel_enable(dpu->panel);
		} else {
			unsigned int vrefresh =
				drm_mode_vrefresh(&crtc_state->adjusted_mode);

			dpu->frame_period_ns = vrefresh ?
				div_u64(NSEC_PER_SEC, vrefresh) : 16666667ULL;
			dpu->last_start_ns = 0;
			dpu_ovl_enable_shadow(dpu->ovl[0]);
			if (dpu_dsi_in_video_mode(dpu))
				dpu_dsi_video_stop(dpu);
			dpu_dsi_set_vfp(dpu, &crtc_state->adjusted_mode);
			drm_panel_prepare(dpu->panel);
			dpu_dsi_video_start(dpu);
			drm_panel_enable(dpu->panel);
		}
		return;
	}

	ret = dpu_dsi_power_on(dpu);
	if (ret) {
		drm_err(&dpu->drm, "failed to power the DSI PHYs: %d\n", ret);
		return;
	}

	dpu_route_enable(dpu, &crtc_state->adjusted_mode);
	dpu_dsi_config(dpu, &crtc_state->adjusted_mode);
	dpu_dsc_enable(dpu, dpu->dsi_device->dsc);
	drm_panel_prepare(dpu->panel);
	dpu_dsi_video_start(dpu);
	drm_panel_enable(dpu->panel);
}

static void dpu_encoder_atomic_disable(struct drm_encoder *encoder,
				       struct drm_atomic_commit *state)
{
	struct dpu *dpu = to_dpu(encoder->dev);

	if (dpu->soc->unified_dispsys) {
		drm_panel_disable(dpu->panel);
		if (!dpu->cmd_mode)
			dpu_dsi_video_stop(dpu);
		drm_panel_unprepare(dpu->panel);
		return;
	}

	drm_panel_disable(dpu->panel);
	dpu_dsi_video_stop(dpu);
	dpu_dsc_disable(dpu);
	dpu_route_disable(dpu);
	drm_panel_unprepare(dpu->panel);
	dpu_dsi_power_off(dpu);
}

static const struct drm_encoder_helper_funcs dpu_encoder_helper_funcs = {
	.atomic_enable = dpu_encoder_atomic_enable,
	.atomic_disable = dpu_encoder_atomic_disable,
};

static const struct drm_encoder_funcs dpu_encoder_funcs = {
	.destroy = drm_encoder_cleanup,
};

static int dpu_connector_get_modes(struct drm_connector *connector)
{
	struct dpu *dpu = to_dpu(connector->dev);

	return drm_panel_get_modes(dpu->panel, connector);
}

static const struct drm_connector_helper_funcs dpu_connector_helper_funcs = {
	.get_modes = dpu_connector_get_modes,
};

static const struct drm_connector_funcs dpu_connector_funcs = {
	.reset = drm_atomic_helper_connector_reset,
	.fill_modes = drm_helper_probe_single_connector_modes,
	.destroy = drm_connector_cleanup,
	.atomic_duplicate_state = drm_atomic_helper_connector_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_connector_destroy_state,
};

/* --- External DisplayPort CRTC / plane / encoder / connector --- */

static int dpu_dp_plane_atomic_check(struct drm_plane *plane,
				     struct drm_atomic_commit *state)
{
	struct drm_plane_state *plane_state =
		drm_atomic_get_new_plane_state(state, plane);
	struct drm_crtc_state *crtc_state = NULL;
	int ret;

	if (plane_state->crtc)
		crtc_state = drm_atomic_get_new_crtc_state(state,
							   plane_state->crtc);

	ret = drm_atomic_helper_check_plane_state(plane_state, crtc_state,
						  DRM_PLANE_NO_SCALING,
						  DRM_PLANE_NO_SCALING,
						  false, true);
	if (ret || !plane_state->visible)
		return ret;

	if (plane_state->fb->modifier != DRM_FORMAT_MOD_LINEAR)
		return -EINVAL;

	return 0;
}

static void dpu_dp_plane_atomic_update(struct drm_plane *plane,
				       struct drm_atomic_commit *state)
{
	struct dpu *dpu = to_dpu(plane->dev);
	struct drm_plane_state *plane_state =
		drm_atomic_get_new_plane_state(state, plane);
	struct dpu_layer *layer = &dpu->dp_next.layers[0];
	struct drm_framebuffer *fb = plane_state->fb;

	if (!plane_state->visible) {
		layer->enabled = false;
		return;
	}

	layer->enabled = true;
	layer->afbc = false;
	layer->format = fb->format->format;
	layer->width = drm_rect_width(&plane_state->dst);
	layer->height = drm_rect_height(&plane_state->dst);
	layer->pitch = fb->pitches[0];
	layer->addr[0] = drm_fb_dma_get_gem_addr(fb, plane_state, 0);
	layer->addr[1] = layer->addr[0] +
			 (layer->width / 2) * fb->format->cpp[0];
}

static void dpu_dp_plane_atomic_disable(struct drm_plane *plane,
					struct drm_atomic_commit *state)
{
	struct dpu *dpu = to_dpu(plane->dev);

	dpu->dp_next.layers[0].enabled = false;
}

static bool dpu_dp_plane_format_mod_supported(struct drm_plane *plane,
					      u32 format, u64 modifier)
{
	return modifier == DRM_FORMAT_MOD_LINEAR;
}

static const struct drm_plane_helper_funcs dpu_dp_plane_helper_funcs = {
	.prepare_fb = drm_gem_plane_helper_prepare_fb,
	.atomic_check = dpu_dp_plane_atomic_check,
	.atomic_update = dpu_dp_plane_atomic_update,
	.atomic_disable = dpu_dp_plane_atomic_disable,
};

static const struct drm_plane_funcs dpu_dp_plane_funcs = {
	.update_plane = drm_atomic_helper_update_plane,
	.disable_plane = drm_atomic_helper_disable_plane,
	.destroy = drm_plane_cleanup,
	.reset = drm_atomic_helper_plane_reset,
	.atomic_duplicate_state = drm_atomic_helper_plane_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_plane_destroy_state,
	.format_mod_supported = dpu_dp_plane_format_mod_supported,
};

static void dpu_dp_crtc_atomic_flush(struct drm_crtc *crtc,
				     struct drm_atomic_commit *state)
{
	struct dpu *dpu = to_dpu(crtc->dev);
	struct drm_pending_vblank_event *event = crtc->state->event;
	unsigned long flags;

	crtc->state->event = NULL;

	if (!crtc->state->active || drm_crtc_vblank_get(crtc)) {
		if (event) {
			spin_lock_irq(&crtc->dev->event_lock);
			drm_crtc_send_vblank_event(crtc, event);
			spin_unlock_irq(&crtc->dev->event_lock);
		}
		return;
	}

	spin_lock_irqsave(&dpu->drm.event_lock, flags);
	if (dpu->dp_has_pending) {
		if (dpu->dp_pending_event)
			drm_crtc_send_vblank_event(crtc, dpu->dp_pending_event);
		drm_crtc_vblank_put(crtc);
	}
	dpu->dp_pending = dpu->dp_next;
	dpu->dp_pending_event = event;
	dpu->dp_has_pending = true;
	spin_unlock_irqrestore(&dpu->drm.event_lock, flags);
}

static void dpu_dp_crtc_atomic_enable(struct drm_crtc *crtc,
				      struct drm_atomic_commit *state)
{
	struct dpu *dpu = to_dpu(crtc->dev);
	struct drm_crtc_state *crtc_state =
		drm_atomic_get_new_crtc_state(state, crtc);

	dpu->dp_dual = dpu->ovl6 && dpu->dp_merge &&
		       crtc_state->adjusted_mode.clock > 600000 &&
		       (crtc_state->adjusted_mode.hdisplay % 2) == 0;
	dpu->dp_active = true;
	dpu->dp_vsync_count = 0;
	dpu_route_dp_clocks_on(dpu);
	drm_crtc_vblank_on(crtc);
	dev_info(dpu->drm.dev, "DP CRTC enable: %dx%d@%d pclk=%u kHz dual=%d\n",
		 crtc_state->adjusted_mode.hdisplay,
		 crtc_state->adjusted_mode.vdisplay,
		 drm_mode_vrefresh(&crtc_state->adjusted_mode),
		 crtc_state->adjusted_mode.clock, dpu->dp_dual);
}

static void dpu_dp_crtc_atomic_disable(struct drm_crtc *crtc,
				       struct drm_atomic_commit *state)
{
	struct dpu *dpu = to_dpu(crtc->dev);
	const struct dpu_scanout off = {};

	cancel_work_sync(&dpu->dp_unmute_work);

	spin_lock_irq(&crtc->dev->event_lock);
	if (dpu->dp_has_pending) {
		if (dpu->dp_pending_event)
			drm_crtc_send_vblank_event(crtc, dpu->dp_pending_event);
		dpu->dp_pending_event = NULL;
		dpu->dp_has_pending = false;
		drm_crtc_vblank_put(crtc);
	}
	if (dpu->dp_armed) {
		if (dpu->dp_armed_event)
			drm_crtc_send_vblank_event(crtc, dpu->dp_armed_event);
		dpu->dp_armed_event = NULL;
		dpu->dp_armed = false;
		drm_crtc_vblank_put(crtc);
	}
	spin_unlock_irq(&crtc->dev->event_lock);

	dpu_ovl_scanout_one(dpu, dpu->ovl2, &off, 0);
	if (dpu->dp_dual)
		dpu_ovl_scanout_one(dpu, dpu->ovl6, &off, 1);
	drm_crtc_vblank_off(crtc);

	spin_lock_irq(&crtc->dev->event_lock);
	if (crtc->state->event) {
		drm_crtc_send_vblank_event(crtc, crtc->state->event);
		crtc->state->event = NULL;
	}
	spin_unlock_irq(&crtc->dev->event_lock);

	dpu->dp_active = false;
	synchronize_irq(dpu->ovl2_irq);
	synchronize_irq(dpu->dp_intf_irq);
	dpu_route_dp_clocks_off(dpu);
	dpu->dp_dual = false;
}

static int dpu_dp_crtc_enable_vblank(struct drm_crtc *crtc)
{
	struct dpu *dpu = to_dpu(crtc->dev);

	dpu_ovl_irq_enable(dpu->ovl2, true);
	return 0;
}

static void dpu_dp_crtc_disable_vblank(struct drm_crtc *crtc)
{
	struct dpu *dpu = to_dpu(crtc->dev);

	dpu_ovl_irq_enable(dpu->ovl2, false);
}

static enum drm_mode_status dpu_dp_crtc_mode_valid(struct drm_crtc *crtc,
						   const struct drm_display_mode *mode)
{
	struct dpu *dpu = to_dpu(crtc->dev);

	if (dpu->dp)
		return dpu_dp_mode_valid(dpu->dp, mode);
	if (mode->hdisplay > 3840 || mode->vdisplay > 2160)
		return MODE_BAD;
	return MODE_OK;
}

static const struct drm_crtc_helper_funcs dpu_dp_crtc_helper_funcs = {
	.mode_valid = dpu_dp_crtc_mode_valid,
	.atomic_flush = dpu_dp_crtc_atomic_flush,
	.atomic_enable = dpu_dp_crtc_atomic_enable,
	.atomic_disable = dpu_dp_crtc_atomic_disable,
};

static const struct drm_crtc_funcs dpu_dp_crtc_funcs = {
	.reset = drm_atomic_helper_crtc_reset,
	.destroy = drm_crtc_cleanup,
	.set_config = drm_atomic_helper_set_config,
	.page_flip = drm_atomic_helper_page_flip,
	.atomic_duplicate_state = drm_atomic_helper_crtc_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_crtc_destroy_state,
	.enable_vblank = dpu_dp_crtc_enable_vblank,
	.disable_vblank = dpu_dp_crtc_disable_vblank,
};

static void dpu_dp_encoder_atomic_enable(struct drm_encoder *encoder,
					 struct drm_atomic_commit *state)
{
	struct dpu *dpu = to_dpu(encoder->dev);
	struct drm_crtc_state *crtc_state =
		drm_atomic_get_new_crtc_state(state, encoder->crtc);
	const struct drm_display_mode *mode = &crtc_state->adjusted_mode;

	dpu_dp_enable(dpu->dp, mode);
	dpu_dp_intf_clk_enable(dpu, mode);
	dpu_route_dp_enable(dpu, mode);
	dpu_dp_intf_config(dpu, mode);
	dpu_dp_intf_start(dpu);
}

static void dpu_dp_encoder_atomic_disable(struct drm_encoder *encoder,
					  struct drm_atomic_commit *state)
{
	struct dpu *dpu = to_dpu(encoder->dev);

	dpu_dp_disable(dpu->dp);
	dpu_dp_intf_stop(dpu);
	dpu_route_dp_disable(dpu);
	dpu_dp_intf_clk_disable(dpu);
}

static const struct drm_encoder_helper_funcs dpu_dp_encoder_helper_funcs = {
	.atomic_enable = dpu_dp_encoder_atomic_enable,
	.atomic_disable = dpu_dp_encoder_atomic_disable,
};

static enum drm_connector_status dpu_dp_connector_detect(struct drm_connector *connector,
							 bool force)
{
	struct dpu *dpu = to_dpu(connector->dev);

	return dpu_dp_is_connected(dpu->dp) ?
	       connector_status_connected : connector_status_disconnected;
}

static int dpu_dp_connector_get_modes(struct drm_connector *connector)
{
	struct dpu *dpu = to_dpu(connector->dev);
	const struct drm_edid *edid;
	int count;

	edid = dpu_dp_read_edid(dpu->dp, connector);
	drm_edid_connector_update(connector, edid);
	if (edid) {
		count = drm_edid_connector_add_modes(connector);
		drm_edid_free(edid);
		if (count > 0)
			return count;
	}

	return drm_add_modes_noedid(connector, 1920, 1080);
}

static const struct drm_connector_helper_funcs dpu_dp_connector_helper_funcs = {
	.get_modes = dpu_dp_connector_get_modes,
};

static const struct drm_connector_funcs dpu_dp_connector_funcs = {
	.detect = dpu_dp_connector_detect,
	.reset = drm_atomic_helper_connector_reset,
	.fill_modes = drm_helper_probe_single_connector_modes,
	.destroy = drm_connector_cleanup,
	.atomic_duplicate_state = drm_atomic_helper_connector_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_connector_destroy_state,
};

static const struct drm_mode_config_funcs dpu_mode_config_funcs = {
	.fb_create = drm_gem_fb_create,
	.atomic_check = drm_atomic_helper_check,
	.atomic_commit = drm_atomic_helper_commit,
};

static const struct drm_mode_config_funcs dpu_cmd_mode_config_funcs = {
	.fb_create = drm_gem_fb_create_with_dirty,
	.atomic_check = drm_atomic_helper_check,
	.atomic_commit = drm_atomic_helper_commit,
};

/*
 * Enable the CRTC before its planes: updates queue only on a live CRTC.
 * An update reaches the screen one or two frame starts after its flush, so
 * the commit waits for its event, not for the next vblank, before the old
 * framebuffers go.
 */
static void dpu_commit_tail(struct drm_atomic_commit *state)
{
	struct drm_device *drm = state->dev;

	drm_atomic_helper_commit_modeset_disables(drm, state);
	drm_atomic_helper_commit_modeset_enables(drm, state);
	drm_atomic_helper_commit_planes(drm, state,
					DRM_PLANE_COMMIT_ACTIVE_ONLY);
	drm_atomic_helper_fake_vblank(state);
	drm_atomic_helper_commit_hw_done(state);
	drm_atomic_helper_wait_for_flip_done(drm, state);
	drm_atomic_helper_cleanup_planes(drm, state);
}

static const struct drm_mode_config_helper_funcs dpu_mode_config_helpers = {
	.atomic_commit_tail = dpu_commit_tail,
};

static int dpu_kms_init(struct dpu *dpu)
{
	struct drm_device *drm = &dpu->drm;
	int ret;

	ret = drmm_mode_config_init(drm);
	if (ret)
		return ret;

	drm->mode_config.min_width = dpu->soc->num_pipes;
	drm->mode_config.max_width = DPU_MAX_STRIPE * dpu->soc->num_pipes;
	drm->mode_config.min_height = 1;
	drm->mode_config.max_height = DPU_MAX_STRIPE;
	drm->mode_config.preferred_depth = 24;
	drm->mode_config.funcs = dpu->cmd_mode ?
				 &dpu_cmd_mode_config_funcs :
				 &dpu_mode_config_funcs;
	drm->mode_config.helper_private = &dpu_mode_config_helpers;

	ret = drm_universal_plane_init(drm, &dpu->plane, 0, &dpu_plane_funcs,
				       dpu->soc->ovl_l0_con ?
						dpu_primary_formats :
						dpu_formats,
				       dpu->soc->ovl_l0_con ?
						ARRAY_SIZE(dpu_primary_formats) :
						ARRAY_SIZE(dpu_formats),
				       dpu->soc->afbc ? dpu_afbc_modifiers :
							dpu_linear_modifiers,
				       DRM_PLANE_TYPE_PRIMARY, NULL);
	if (ret)
		return ret;
	drm_plane_helper_add(&dpu->plane, &dpu_plane_helper_funcs);
	if (dpu->cmd_mode)
		drm_plane_enable_fb_damage_clips(&dpu->plane);

	ret = drm_crtc_init_with_planes(drm, &dpu->crtc, &dpu->plane, NULL,
					&dpu_crtc_funcs, NULL);
	if (ret)
		return ret;
	drm_crtc_helper_add(&dpu->crtc, &dpu_crtc_helper_funcs);
	if (dpu->soc->ccorr)
		drm_crtc_enable_color_mgmt(&dpu->crtc, 0, true, 0);

	if (dpu->soc->ovl_l1_con) {
		ret = drm_universal_plane_init(drm, &dpu->overlay,
					       drm_crtc_mask(&dpu->crtc),
					       &dpu_plane_funcs,
					       dpu_overlay_formats,
					       ARRAY_SIZE(dpu_overlay_formats),
					       dpu->soc->afbc ?
							dpu_afbc_modifiers :
							dpu_linear_modifiers,
					       DRM_PLANE_TYPE_OVERLAY, NULL);
		if (ret)
			return ret;
		drm_plane_helper_add(&dpu->overlay, &dpu_plane_helper_funcs);
		if (dpu->cmd_mode)
			drm_plane_enable_fb_damage_clips(&dpu->overlay);
	}

	ret = drm_encoder_init(drm, &dpu->encoder, &dpu_encoder_funcs,
			       DRM_MODE_ENCODER_DSI, NULL);
	if (ret)
		return ret;
	drm_encoder_helper_add(&dpu->encoder, &dpu_encoder_helper_funcs);
	dpu->encoder.possible_crtcs = drm_crtc_mask(&dpu->crtc);

	ret = drm_connector_init(drm, &dpu->connector, &dpu_connector_funcs,
				 DRM_MODE_CONNECTOR_DSI);
	if (ret)
		return ret;
	drm_connector_helper_add(&dpu->connector, &dpu_connector_helper_funcs);

	ret = drm_connector_attach_encoder(&dpu->connector, &dpu->encoder);
	if (ret)
		return ret;

	if (dpu->dp) {
		ret = drm_universal_plane_init(drm, &dpu->dp_plane, 0,
					       &dpu_dp_plane_funcs,
					       dpu_formats,
					       ARRAY_SIZE(dpu_formats),
					       dpu_linear_modifiers,
					       DRM_PLANE_TYPE_PRIMARY, NULL);
		if (ret)
			return ret;
		drm_plane_helper_add(&dpu->dp_plane,
				     &dpu_dp_plane_helper_funcs);

		ret = drm_crtc_init_with_planes(drm, &dpu->dp_crtc,
						&dpu->dp_plane, NULL,
						&dpu_dp_crtc_funcs, NULL);
		if (ret)
			return ret;
		drm_crtc_helper_add(&dpu->dp_crtc, &dpu_dp_crtc_helper_funcs);

		ret = drm_encoder_init(drm, &dpu->dp_encoder,
				       &dpu_encoder_funcs,
				       DRM_MODE_ENCODER_TMDS, NULL);
		if (ret)
			return ret;
		drm_encoder_helper_add(&dpu->dp_encoder,
				       &dpu_dp_encoder_helper_funcs);
		dpu->dp_encoder.possible_crtcs = drm_crtc_mask(&dpu->dp_crtc);

		ret = drm_connector_init(drm, &dpu->dp_connector,
					 &dpu_dp_connector_funcs,
					 DRM_MODE_CONNECTOR_DisplayPort);
		if (ret)
			return ret;
		drm_connector_helper_add(&dpu->dp_connector,
					 &dpu_dp_connector_helper_funcs);
		dpu->dp_connector.polled = DRM_CONNECTOR_POLL_HPD;

		ret = drm_connector_attach_encoder(&dpu->dp_connector,
						   &dpu->dp_encoder);
		if (ret)
			return ret;
	}

	ret = drm_vblank_init(drm, dpu->dp ? 2 : 1);
	if (ret)
		return ret;

	drm_mode_config_reset(drm);

	return 0;
}

DEFINE_DRM_GEM_DMA_FOPS(dpu_fops);

static const struct drm_driver dpu_driver = {
	.driver_features = DRIVER_GEM | DRIVER_MODESET | DRIVER_ATOMIC,
	DRM_GEM_DMA_DRIVER_OPS,
	DRM_FBDEV_DMA_DRIVER_OPS,
	.fops = &dpu_fops,
	.name = "mediatek-dpu",
	.desc = "MediaTek Dimensity display processor",
	.major = 1,
	.minor = 0,
};

/*
 * The panel attached to the DSI host: stop the bootloader's video stream,
 * which leaves the panel to this driver, and bring the DRM device up. The
 * first modeset powers the panel up again.
 */
int dpu_bind(struct dpu *dpu, struct mipi_dsi_device *device)
{
	struct drm_panel *panel;
	int ret;

	/* KMS is set up once; a panel that comes back needs a new device. */
	if (dpu->attached)
		return -EBUSY;

	panel = of_drm_find_panel(device->dev.of_node);
	if (IS_ERR(panel))
		return PTR_ERR(panel);

	dpu->attached = true;
	dpu->panel = panel;
	dpu->dsi_device = device;
	dpu->cmd_mode = !(device->mode_flags & MIPI_DSI_MODE_VIDEO);

	ret = dpu_kms_init(dpu);
	if (ret)
		return ret;

	if (!dpu->soc->unified_dispsys && !dpu->cmd_mode) {
		ret = dpu_dsi_video_stop(dpu);
		if (ret)
			return ret;
		dpu_route_clocks_unused_off(dpu);
	}

	ret = aperture_remove_all_conflicting_devices(dpu_driver.name);
	if (ret)
		return ret;

	ret = drm_dev_register(&dpu->drm, 0);
	if (ret)
		return ret;

	drm_client_setup(&dpu->drm, NULL);

	return 0;
}

void dpu_unbind(struct dpu *dpu)
{
	if (!dpu->drm.registered)
		return;

	drm_dev_unplug(&dpu->drm);
	drm_atomic_helper_shutdown(&dpu->drm);
	drm_panel_put(dpu->panel);
}

static int dpu_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct dpu *dpu;
	unsigned int pipe;
	int ret;

	dpu = devm_drm_dev_alloc(dev, &dpu_driver, struct dpu, drm);
	if (IS_ERR(dpu))
		return PTR_ERR(dpu);

	dpu->soc = of_device_get_match_data(dev);
	init_waitqueue_head(&dpu->applied);
	mutex_init(&dpu->dsi_xfer_lock);
	platform_set_drvdata(pdev, dpu);

	for (pipe = 0; pipe < dpu->soc->num_pipes; pipe++) {
		char name[12];

		snprintf(name, sizeof(name), "dispsys%u", pipe);
		dpu->dispsys[pipe] = devm_platform_ioremap_resource_byname(pdev,
									   name);
		if (IS_ERR(dpu->dispsys[pipe]))
			return PTR_ERR(dpu->dispsys[pipe]);
		dpu->dsc[pipe] = dpu->dispsys[pipe] + dpu->soc->dsc_offset;
		dpu->dsi[pipe] = dpu->dispsys[pipe] + dpu->soc->dsi_offset;

		if (dpu->soc->unified_dispsys) {
			dpu->ovlsys[pipe] = dpu->dispsys[pipe];
			dpu->ovl[pipe] = dpu->dispsys[pipe] +
					 dpu->soc->ovl_offset;
			continue;
		}

		snprintf(name, sizeof(name), "ovlsys%u", pipe);
		dpu->ovlsys[pipe] = devm_platform_ioremap_resource_byname(pdev,
									  name);
		if (IS_ERR(dpu->ovlsys[pipe]))
			return PTR_ERR(dpu->ovlsys[pipe]);
		dpu->ovl[pipe] = dpu->ovlsys[pipe] + dpu->soc->ovl_offset;

		snprintf(name, sizeof(name), "dsi%u", pipe);
		dpu->dsi_phy[pipe] = devm_phy_get(dev, name);
		if (IS_ERR(dpu->dsi_phy[pipe]))
			return dev_err_probe(dev, PTR_ERR(dpu->dsi_phy[pipe]),
					     "no PHY for %s\n", name);

		snprintf(name, sizeof(name), "dsi%u-hs", pipe);
		dpu->dsi_hs[pipe] = devm_clk_get(dev, name);
		if (IS_ERR(dpu->dsi_hs[pipe]))
			return dev_err_probe(dev, PTR_ERR(dpu->dsi_hs[pipe]),
					     "no %s clock\n", name);
	}

	/*
	 * The overlays read physical memory: the bootloader leaves their
	 * ports outside the IOMMU.
	 */
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(dpu->soc->dma_bits));
	if (ret)
		return ret;

	/* A driver unbound before may have left them gated. */
	if (!dpu->soc->unified_dispsys) {
		dpu_route_clocks_on(dpu);
		dpu_ovl_save_defaults(dpu);
	}
	dpu_ovl_irq_enable(dpu->ovl[0], false);
	dpu->irq = platform_get_irq_byname(pdev, "ovl0");
	if (dpu->irq < 0)
		return dpu->irq;
	ret = devm_request_irq(dev, dpu->irq, dpu_irq, 0, dev_name(dev), dpu);
	if (ret)
		return ret;

	if (dpu->soc->ovl2_offset && dpu->soc->dp_intf_offset) {
		struct device_node *dp_np = of_parse_phandle(dev->of_node,
							     "mediatek,dp-tx", 0);

		if (dp_np) {
			dpu->dp = dpu_dp_find_by_of_node(dp_np);
			of_node_put(dp_np);
			if (IS_ERR(dpu->dp))
				return dev_err_probe(dev, PTR_ERR(dpu->dp),
						     "waiting for dp-tx\n");

			dpu->topckgen = syscon_regmap_lookup_by_phandle(dev->of_node,
									"mediatek,topckgen");
			if (IS_ERR(dpu->topckgen))
				return PTR_ERR(dpu->topckgen);
			dpu->apmixedsys = syscon_regmap_lookup_by_phandle(dev->of_node,
									  "mediatek,apmixedsys");
			if (IS_ERR(dpu->apmixedsys))
				return PTR_ERR(dpu->apmixedsys);
			dpu->hwv = syscon_regmap_lookup_by_phandle(dev->of_node,
								   "mediatek,hwv");
			if (IS_ERR(dpu->hwv))
				dpu->hwv = NULL;

			dpu->ovl2 = dpu->ovlsys[0] + dpu->soc->ovl2_offset;
			if (dpu->soc->num_pipes > 1 && dpu->soc->dp_merge_offset) {
				dpu->ovl6 = dpu->ovlsys[1] + dpu->soc->ovl2_offset;
				dpu->dp_merge = dpu->dispsys[0] +
						dpu->soc->dp_merge_offset;
			}
			dpu->dp_intf = dpu->dispsys[0] + dpu->soc->dp_intf_offset;
			INIT_WORK(&dpu->dp_unmute_work, dpu_dp_unmute_work_fn);

			dpu->ovl2_irq = platform_get_irq_byname(pdev, "ovl2");
			if (dpu->ovl2_irq < 0)
				return dpu->ovl2_irq;
			ret = devm_request_irq(dev, dpu->ovl2_irq, dpu_ovl2_irq,
					       0, "dpu-ovl2", dpu);
			if (ret)
				return ret;

			dpu->dp_intf_irq = platform_get_irq_byname(pdev, "dp-intf0");
			if (dpu->dp_intf_irq < 0)
				return dpu->dp_intf_irq;
			ret = devm_request_irq(dev, dpu->dp_intf_irq,
					       dpu_dp_intf_irq, 0,
					       "dpu-dp-intf0", dpu);
			if (ret)
				return ret;

			dpu_dp_attach_dpu(dpu->dp, dpu);
		}
	}

	if (dpu->soc->unified_dispsys) {
		dpu_route_postmask_bypass(dpu);
		dpu_dsi_te_irq_enable(dpu, false);
		dpu_dsi_frame_irq_enable(dpu, false);
		dpu->dsi_irq = platform_get_irq_byname(pdev, "dsi0");
		if (dpu->dsi_irq < 0)
			return dpu->dsi_irq;
		ret = devm_request_irq(dev, dpu->dsi_irq, dpu_dsi_irq, 0,
				       dev_name(dev), dpu);
		if (ret)
			return ret;
	}

	/* The rest waits for the panel to attach. */
	return dpu_dsi_host_register(dpu);
}

static void dpu_remove(struct platform_device *pdev)
{
	struct dpu *dpu = platform_get_drvdata(pdev);

	if (dpu->dp)
		cancel_work_sync(&dpu->dp_unmute_work);
	mipi_dsi_host_unregister(&dpu->dsi_host);
	dpu_unbind(dpu);
}

static void dpu_shutdown(struct platform_device *pdev)
{
	struct dpu *dpu = platform_get_drvdata(pdev);

	if (dpu->drm.registered)
		drm_atomic_helper_shutdown(&dpu->drm);
}

static const struct dpu_soc mt6877_dpu = {
	.num_pipes = 1,
	.dma_bits = 32,
	.ovl_offset = 0x5000,
	.ovl_2l_offset = 0x6000,
	.rdma_offset = 0x7000,
	.postmask_offset = 0xe000,
	.smi_common_offset = 0x2000,
	.smi_larb0_offset = 0x3000,
	.smi_sub0_offset = 0x1b000,
	.smi_sub1_offset = 0x1c000,
	.dsc_offset = 0x12000,
	.dsi_offset = 0x13000,
	.cmdq_offset = 0x200,
	.vm_cmd_offset = 0x130,
	.ovl_l0_con = 0x000021ff,
	.ovl_l1_con = 0x008031ff,
	.afbc = true,
	.unified_dispsys = true,
};

static const struct dpu_soc mt6897_dpu = {
	.num_pipes = 2,
	.dma_bits = 36,
	.ovl_offset = 0x2000,
	.ovl2_offset = 0x4000,
	.dp_intf_offset = 0xb000,
	.dp_merge_offset = 0x11000,
	.dsc_offset = 0xc000,
	.dsi_offset = 0xd000,
	.cmdq_offset = 0xd00,
	.ccorr = true,
	.mmsys_mhz = 208,
	.dsi_buf_size = 2426,
	.dsi_sram_unit = 18,
	.dsi_buf_unit = 32,
	.dsi_urgent_high_us = 15,
	.dsi_urgent_low_us = 14,
};

static const struct of_device_id dpu_of_match[] = {
	{ .compatible = "mediatek,mt6877-dpu", .data = &mt6877_dpu },
	{ .compatible = "mediatek,mt6897-dpu", .data = &mt6897_dpu },
	{ }
};
MODULE_DEVICE_TABLE(of, dpu_of_match);

static struct platform_driver dpu_platform_driver = {
	.probe = dpu_probe,
	.remove = dpu_remove,
	.shutdown = dpu_shutdown,
	.driver = {
		.name = "mediatek-dpu",
		.of_match_table = dpu_of_match,
	},
};

static struct platform_driver * const dpu_drivers[] = {
	&dpu_dp_platform_driver,
	&dpu_platform_driver,
};

static int __init dpu_module_init(void)
{
	return platform_register_drivers(dpu_drivers, ARRAY_SIZE(dpu_drivers));
}
module_init(dpu_module_init);

static void __exit dpu_module_exit(void)
{
	platform_unregister_drivers(dpu_drivers, ARRAY_SIZE(dpu_drivers));
}
module_exit(dpu_module_exit);

MODULE_DESCRIPTION("MediaTek Dimensity display processor");
MODULE_LICENSE("GPL");
