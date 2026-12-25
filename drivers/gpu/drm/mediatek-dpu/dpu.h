/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MediaTek Dimensity display processor
 */

#ifndef __MEDIATEK_DPU_H__
#define __MEDIATEK_DPU_H__

#include <linux/mutex.h>
#include <linux/types.h>
#include <linux/wait.h>

#include <drm/drm_connector.h>
#include <drm/drm_crtc.h>
#include <drm/drm_device.h>
#include <drm/drm_encoder.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_plane.h>

struct clk;
struct device_node;
struct dpu_dp;
struct drm_color_ctm;
struct drm_dsc_config;
struct drm_edid;
struct phy;
struct platform_driver;
struct regmap;

#define DPU_MAX_PIPES	2
#define DPU_MAX_LAYERS	2
/* The engines take sizes of up to 13 bits. */
#define DPU_MAX_STRIPE	8191

/*
 * A frame is split into one vertical stripe per pipe. Each pipe runs
 * through an OVL subsystem and a display subsystem, and the engines sit at
 * fixed offsets in their subsystem.
 */
struct dpu_soc {
	unsigned int num_pipes;
	unsigned int dma_bits;
	unsigned int ovl_offset;
	unsigned int ovl_2l_offset;
	unsigned int ovl2_offset;
	unsigned int dp_intf_offset;
	unsigned int dp_merge_offset;
	unsigned int rdma_offset;
	unsigned int postmask_offset;
	unsigned int smi_common_offset;
	unsigned int smi_larb0_offset;
	unsigned int smi_sub0_offset;
	unsigned int smi_sub1_offset;
	unsigned int dsc_offset;
	unsigned int dsi_offset;
	unsigned int cmdq_offset;
	unsigned int vm_cmd_offset;
	u32 ovl_l0_con;
	u32 ovl_l1_con;
	bool afbc;
	bool unified_dispsys;
	/* The stream runs through the picture quality engines' matrix. */
	bool ccorr;

	/* The display clock and the link buffers, for their thresholds. */
	unsigned int mmsys_mhz;
	unsigned int dsi_buf_size;
	unsigned int dsi_sram_unit;
	unsigned int dsi_buf_unit;
	unsigned int dsi_urgent_high_us;
	unsigned int dsi_urgent_low_us;
};

struct dpu_layer {
	bool enabled;
	bool afbc;
	u32 format;
	dma_addr_t addr[DPU_MAX_PIPES];
	dma_addr_t hdr_addr[DPU_MAX_PIPES];
	u32 pitch;
	u32 hdr_pitch;
	u32 width;
	u32 height;
	u32 aligned_width;
	u32 aligned_height;
	u32 x;
	u32 y;
};

/* The color correction matrix, as its registers take it. */
struct dpu_ccorr {
	bool enabled;
	u32 coef[5];
};

/* What the OVLs scan out, and the matrix, as one update for all pipes. */
struct dpu_scanout {
	struct dpu_layer layers[DPU_MAX_LAYERS];
	struct dpu_ccorr ccorr;
};

struct dpu {
	struct drm_device drm;
	struct drm_plane plane;
	struct drm_plane overlay;
	struct drm_crtc crtc;
	struct drm_encoder encoder;
	struct drm_connector connector;

	/* Optional external DisplayPort CRTC path (OVL2_2L -> DP_INTF0). */
	struct dpu_dp *dp;
	struct drm_plane dp_plane;
	struct drm_crtc dp_crtc;
	struct drm_encoder dp_encoder;
	struct drm_connector dp_connector;

	const struct dpu_soc *soc;
	void __iomem *ovlsys[DPU_MAX_PIPES];
	void __iomem *dispsys[DPU_MAX_PIPES];
	void __iomem *ovl[DPU_MAX_PIPES];
	void __iomem *ovl2;
	void __iomem *ovl6;
	void __iomem *dp_intf;
	void __iomem *dp_merge;
	void __iomem *dsc[DPU_MAX_PIPES];
	void __iomem *dsi[DPU_MAX_PIPES];
	struct regmap *topckgen;
	struct regmap *apmixedsys;
	struct regmap *hwv;
	struct clk *dsi_hs[DPU_MAX_PIPES];
	struct phy *dsi_phy[DPU_MAX_PIPES];
	bool dsi_powered;
	bool dsi_active;
	bool dp_active;
	bool dp_dual;
	int irq;
	int dsi_irq;
	int ovl2_irq;
	int dp_intf_irq;

	/* Snapshot of bootloader-programmed OVL0 config for OVL2_2L init. */
	u32 ovl0_en;
	u32 ovl0_datapath;
	u32 ovl0_l0_con;
	u32 ovl0_rdma_ctrl;
	u32 ovl0_rdma_gmc;
	u32 ovl0_rdma_fifo;
	bool ovl0_saved;

	/* The panel on the DSI links; set once, when it attaches. */
	struct mipi_dsi_host dsi_host;
	struct mipi_dsi_device *dsi_device;
	struct drm_panel *panel;
	struct mutex dsi_xfer_lock;
	bool dsi_xfer_busy;
	bool cmd_mode;
	bool attached;

	/*
	 * The OVLs have no shadow registers: a write takes effect at once,
	 * mid-frame. Updates wait in @pending until the frame-done
	 * interrupt, which leaves a short gap before the next frame starts,
	 * and complete at that frame's start. The DRM event lock guards
	 * them.
	 */
	struct dpu_scanout next;
	struct dpu_scanout pending;
	/* The matrix on screen, loaded again whenever the route is set up. */
	struct dpu_ccorr ccorr_hw;
	bool has_pending;
	struct drm_pending_vblank_event *pending_event;
	bool armed;
	bool transmitting;
	u64 te_count;
	u64 start_seq;
	u64 armed_seq;
	u64 last_start_ns;
	u64 frame_period_ns;
	struct drm_pending_vblank_event *armed_event;
	wait_queue_head_t applied;
	unsigned int late_updates;

	/* External DP CRTC scanout & vblank state (guarded by event_lock). */
	struct dpu_scanout dp_next;
	struct dpu_scanout dp_pending;
	bool dp_has_pending;
	struct drm_pending_vblank_event *dp_pending_event;
	bool dp_armed;
	u64 dp_start_seq;
	u64 dp_armed_seq;
	struct drm_pending_vblank_event *dp_armed_event;
	unsigned int dp_vsync_count;
	struct work_struct dp_unmute_work;
};

static inline struct dpu *to_dpu(struct drm_device *drm)
{
	return container_of(drm, struct dpu, drm);
}

int dpu_bind(struct dpu *dpu, struct mipi_dsi_device *device);
void dpu_unbind(struct dpu *dpu);
void dpu_cmd_kick(struct dpu *dpu);

void dpu_dsc_enable(struct dpu *dpu, const struct drm_dsc_config *cfg);
void dpu_dsc_disable(struct dpu *dpu);

void dpu_pq_config(struct dpu *dpu, unsigned int pipe, unsigned int width,
		   unsigned int height);
void dpu_pq_ccorr_apply(struct dpu *dpu, const struct dpu_ccorr *m);
void dpu_pq_ccorr_from_ctm(const struct drm_color_ctm *ctm,
			   struct dpu_ccorr *m);

void dpu_route_enable(struct dpu *dpu, const struct drm_display_mode *mode);
void dpu_route_disable(struct dpu *dpu);
void dpu_route_cmd_init(struct dpu *dpu, const struct drm_display_mode *mode);
void dpu_route_postmask_bypass(struct dpu *dpu);
void dpu_route_trigger(struct dpu *dpu);
void dpu_route_clocks_on(struct dpu *dpu);
void dpu_route_clocks_off(struct dpu *dpu);
void dpu_route_clocks_unused_off(struct dpu *dpu);
void dpu_route_dp_clocks_on(struct dpu *dpu);
void dpu_route_dp_clocks_off(struct dpu *dpu);
void dpu_route_dp_enable(struct dpu *dpu, const struct drm_display_mode *mode);
void dpu_route_dp_disable(struct dpu *dpu);

void dpu_dp_intf_clk_enable(struct dpu *dpu, const struct drm_display_mode *mode);
void dpu_dp_intf_clk_disable(struct dpu *dpu);
void dpu_dp_intf_config(struct dpu *dpu, const struct drm_display_mode *mode);
void dpu_dp_intf_start(struct dpu *dpu);
void dpu_dp_intf_stop(struct dpu *dpu);
u32 dpu_dp_intf_irq_status(struct dpu *dpu);
bool dpu_dp_intf_vsync(u32 status);
bool dpu_dp_intf_underflow(u32 status);
void dpu_dp_intf_mask_underflow(struct dpu *dpu);

extern struct platform_driver dpu_dp_platform_driver;
struct dpu_dp *dpu_dp_find_by_of_node(struct device_node *np);
void dpu_dp_attach_dpu(struct dpu_dp *dp, struct dpu *dpu);
bool dpu_dp_is_connected(struct dpu_dp *dp);
enum drm_mode_status dpu_dp_mode_valid(struct dpu_dp *dp,
				       const struct drm_display_mode *mode);
const struct drm_edid *dpu_dp_read_edid(struct dpu_dp *dp,
					struct drm_connector *connector);
int dpu_dp_enable(struct dpu_dp *dp, const struct drm_display_mode *mode);
void dpu_dp_unmute(struct dpu_dp *dp);
void dpu_dp_disable(struct dpu_dp *dp);

int dpu_dsi_host_register(struct dpu *dpu);
int dpu_dsi_power_on(struct dpu *dpu);
void dpu_dsi_power_off(struct dpu *dpu);
void dpu_dsi_config(struct dpu *dpu, const struct drm_display_mode *mode);
void dpu_dsi_set_vfp(struct dpu *dpu, const struct drm_display_mode *mode);
bool dpu_dsi_in_video_mode(struct dpu *dpu);
int dpu_dsi_video_stop(struct dpu *dpu);
void dpu_dsi_video_start(struct dpu *dpu);
void dpu_dsi_cmd_enable(struct dpu *dpu);
bool dpu_dsi_idle(struct dpu *dpu);
bool dpu_dsi_te_pending(struct dpu *dpu);
void dpu_dsi_cmd_trigger(struct dpu *dpu);
void dpu_dsi_te_irq_enable(struct dpu *dpu, bool enable);
void dpu_dsi_frame_irq_enable(struct dpu *dpu, bool enable);
u32 dpu_dsi_irq_status(struct dpu *dpu);
bool dpu_dsi_te_rdy(u32 status);
bool dpu_dsi_frame_done(u32 status);

void dpu_ovl_save_defaults(struct dpu *dpu);
void dpu_ovl_restore_defaults(struct dpu *dpu, void __iomem *ovl);
void dpu_ovl_config(void __iomem *ovl, unsigned int width,
		    unsigned int height);
void dpu_ovl_enable_shadow(void __iomem *ovl);
void dpu_ovl_disable_layers(void __iomem *ovl);
void dpu_ovl_scanout(struct dpu *dpu, const struct dpu_scanout *scanout,
		     unsigned int pipe);
void dpu_ovl_scanout_one(struct dpu *dpu, void __iomem *ovl,
			 const struct dpu_scanout *scanout,
			 unsigned int pipe);
void dpu_ovl_irq_enable(void __iomem *ovl, bool enable);
void dpu_ovl_irq_enable_start(void __iomem *ovl, bool enable);
bool dpu_ovl_frame_start_pending(void __iomem *ovl);
u32 dpu_ovl_irq_status(void __iomem *ovl);
bool dpu_ovl_frame_done(u32 status);
bool dpu_ovl_frame_start(u32 status);

#endif /* __MEDIATEK_DPU_H__ */
