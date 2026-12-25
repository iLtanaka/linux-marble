// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek Dimensity display processor: overlay engine (OVL)
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/io.h>
#include <linux/kernel.h>

#include <drm/drm_fourcc.h>

#include "dpu.h"

#define OVL_INTEN			0x004
#define OVL_INTSTA			0x008
#define  OVL_INT_FRAME_DONE		BIT(1)
#define  OVL_INT_FRAME_START		BIT(14)
#define OVL_EN				0x00c
#define  OVL_EN_BYPASS_SHADOW		BIT(22)
#define OVL_ROI_SIZE			0x020
#define  OVL_ROI_WIDTH			GENMASK(12, 0)
#define  OVL_ROI_HEIGHT			GENMASK(28, 16)
#define OVL_DATAPATH_CON		0x024
#define  OVL_DATAPATH_AFBC_EN(n)	BIT(4 + (n))
#define OVL_BGCLR			0x028
#define  OVL_BGCLR_BLACK		0xff000000
#define OVL_SRC_CON			0x02c
#define  OVL_SRC_CON_LAYER_EN(n)	BIT(n)
#define OVL_L_CON(n)			(0x030 + 0x20 * (n))
#define  OVL_CON_BYTE_SWAP		BIT(24)
#define  OVL_CON_RGB_SWAP		BIT(25)
#define OVL_L_SRC_SIZE(n)		(0x038 + 0x20 * (n))
#define OVL_L_OFFSET(n)			(0x03c + 0x20 * (n))
#define OVL_L_PITCH_MSB(n)		(0x040 + 0x20 * (n))
#define  OVL_L_PITCH_MSB_SRC		GENMASK(3, 0)
#define  OVL_L_PITCH_MSB_YUV_TRANS	BIT(20)
#define OVL_L_PITCH(n)			(0x044 + 0x20 * (n))
#define  OVL_L_PITCH_SRC		GENMASK(15, 0)
#define  OVL_L_PITCH_CONST_BLEND	BIT(28)
#define OVL_L_CLIP(n)			(0x04c + 0x20 * (n))
#define  OVL_L_CLIP_RIGHT		GENMASK(15, 8)
#define  OVL_L_CLIP_BOTTOM		GENMASK(31, 24)
#define OVL_RDMA_CTRL(n)		(0x0c0 + 0x20 * (n))
#define  OVL_RDMA_EN			BIT(0)
#define OVL_RDMA_GMC(n)			(0x0c8 + 0x20 * (n))
#define OVL_RDMA_FIFO_CTRL(n)		(0x0d0 + 0x20 * (n))
#define OVL_L_ADDR(n)			(0xf40 + 0x20 * (n))
#define OVL_L_HDR_ADDR(n)		(0xf44 + 0x20 * (n))
#define OVL_L_HDR_PITCH(n)		(0xf48 + 0x20 * (n))
#define OVL_L_ADDR_MSB(n)		(0xf4c + 0x20 * (n))
#define  OVL_L_ADDR_MSB_BODY		GENMASK(3, 0)

static void ovl_update_bits(void __iomem *ovl, u32 reg, u32 mask, u32 val)
{
	writel((readl(ovl + reg) & ~mask) | (val & mask), ovl + reg);
}

void dpu_ovl_save_defaults(struct dpu *dpu)
{
	void __iomem *ovl0 = dpu->ovl[0];

	dpu->ovl0_en = readl(ovl0 + OVL_EN);
	dpu->ovl0_datapath = readl(ovl0 + OVL_DATAPATH_CON);
	dpu->ovl0_l0_con = readl(ovl0 + OVL_L_CON(0));
	dpu->ovl0_rdma_ctrl = readl(ovl0 + OVL_RDMA_CTRL(0));
	dpu->ovl0_rdma_gmc = readl(ovl0 + OVL_RDMA_GMC(0));
	dpu->ovl0_rdma_fifo = readl(ovl0 + OVL_RDMA_FIFO_CTRL(0));
	dpu->ovl0_saved = true;
}

void dpu_ovl_restore_defaults(struct dpu *dpu, void __iomem *ovl)
{
	if (!dpu->ovl0_saved)
		return;

	writel(dpu->ovl0_datapath, ovl + OVL_DATAPATH_CON);
	writel(dpu->ovl0_l0_con, ovl + OVL_L_CON(0));
	writel(dpu->ovl0_rdma_gmc, ovl + OVL_RDMA_GMC(0));
	writel(dpu->ovl0_rdma_fifo, ovl + OVL_RDMA_FIFO_CTRL(0));
	writel(dpu->ovl0_rdma_ctrl | OVL_RDMA_EN, ovl + OVL_RDMA_CTRL(0));
	writel(dpu->ovl0_en | BIT(0), ovl + OVL_EN);
}

/*
 * Size the blend area and layer 0 for this pipe's stripe of the frame,
 * with every layer off until the plane turns layer 0 on. The bootloader
 * leaves other layers on, set up for its own frame: their fetch never
 * finishes in this one, and the OVL never completes a frame.
 */
void dpu_ovl_config(void __iomem *ovl, unsigned int width,
		    unsigned int height)
{
	u32 size = FIELD_PREP(OVL_ROI_HEIGHT, height) |
		   FIELD_PREP(OVL_ROI_WIDTH, width);

	writel(0, ovl + OVL_SRC_CON);
	writel(size, ovl + OVL_ROI_SIZE);
	writel(OVL_BGCLR_BLACK, ovl + OVL_BGCLR);
	writel(size, ovl + OVL_L_SRC_SIZE(0));
	writel(0, ovl + OVL_L_OFFSET(0));
}

void dpu_ovl_enable_shadow(void __iomem *ovl)
{
	ovl_update_bits(ovl, OVL_EN, OVL_EN_BYPASS_SHADOW, 0);
}

void dpu_ovl_disable_layers(void __iomem *ovl)
{
	writel(0, ovl + OVL_SRC_CON);
	writel(0, ovl + OVL_RDMA_CTRL(0));
	writel(0, ovl + OVL_RDMA_CTRL(1));
}

/*
 * Program the active layers of this pipe's stripe, or turn the layers off.
 * On SoCs without explicit ovl_l0_con, layer 0 keeps the format that the
 * bootloader set up and blends with constant alpha. On MT6877 (ovl_l0_con
 * set), layer 0 scans out XRGB8888 (linear or AFBC 32x8 YTR) and layer 1
 * optionally blends a premultiplied ARGB8888 overlay on top.
 */
void dpu_ovl_scanout(struct dpu *dpu, const struct dpu_scanout *scanout,
		     unsigned int pipe)
{
	void __iomem *ovl = dpu->ovl[pipe];
	unsigned int num_layers = dpu->soc->ovl_l1_con ? DPU_MAX_LAYERS : 1;
	u32 src_con = 0;
	unsigned int idx;

	for (idx = 0; idx < num_layers; idx++) {
		const struct dpu_layer *layer = &scanout->layers[idx];
		u32 const_blend = idx == 0 ? OVL_L_PITCH_CONST_BLEND : 0;

		if (!layer->enabled) {
			if (dpu->soc->ovl_l0_con)
				writel(0, ovl + OVL_RDMA_CTRL(idx));
			if (dpu->soc->afbc)
				ovl_update_bits(ovl, OVL_DATAPATH_CON,
						OVL_DATAPATH_AFBC_EN(idx), 0);
			continue;
		}

		src_con |= OVL_SRC_CON_LAYER_EN(idx);

		if (dpu->soc->ovl_l0_con) {
			u32 con = idx == 0 ? dpu->soc->ovl_l0_con :
					     dpu->soc->ovl_l1_con;

			if (idx == 0 && layer->format == DRM_FORMAT_XBGR8888)
				con |= OVL_CON_BYTE_SWAP;
			else if (idx > 0 &&
				 layer->format == DRM_FORMAT_ABGR8888)
				con |= OVL_CON_RGB_SWAP;

			writel(con, ovl + OVL_L_CON(idx));
			if (idx > 0) {
				writel(readl(ovl + OVL_RDMA_GMC(0)),
				       ovl + OVL_RDMA_GMC(idx));
				writel(readl(ovl + OVL_RDMA_FIFO_CTRL(0)),
				       ovl + OVL_RDMA_FIFO_CTRL(idx));
			}
			writel(OVL_RDMA_EN, ovl + OVL_RDMA_CTRL(idx));
		}

		writel(lower_32_bits(layer->addr[pipe]), ovl + OVL_L_ADDR(idx));
		if (dpu->soc->dma_bits > 32)
			ovl_update_bits(ovl, OVL_L_ADDR_MSB(idx),
					OVL_L_ADDR_MSB_BODY,
					upper_32_bits(layer->addr[pipe]));

		if (layer->afbc) {
			u32 size = FIELD_PREP(OVL_ROI_HEIGHT, layer->aligned_height) |
				   FIELD_PREP(OVL_ROI_WIDTH, layer->aligned_width);
			u32 clip = FIELD_PREP(OVL_L_CLIP_RIGHT,
					      layer->aligned_width - layer->width) |
				   FIELD_PREP(OVL_L_CLIP_BOTTOM,
					      layer->aligned_height - layer->height);

			ovl_update_bits(ovl, OVL_DATAPATH_CON,
					OVL_DATAPATH_AFBC_EN(idx),
					OVL_DATAPATH_AFBC_EN(idx));
			writel(lower_32_bits(layer->hdr_addr[pipe]),
			       ovl + OVL_L_HDR_ADDR(idx));
			writel(layer->hdr_pitch, ovl + OVL_L_HDR_PITCH(idx));
			writel(OVL_L_PITCH_MSB_YUV_TRANS |
			       FIELD_PREP(OVL_L_PITCH_MSB_SRC, layer->pitch >> 16),
			       ovl + OVL_L_PITCH_MSB(idx));
			writel(size, ovl + OVL_L_SRC_SIZE(idx));
			writel(FIELD_PREP(OVL_ROI_HEIGHT, layer->y) |
			       FIELD_PREP(OVL_ROI_WIDTH, layer->x),
			       ovl + OVL_L_OFFSET(idx));
			writel(clip, ovl + OVL_L_CLIP(idx));
		} else if (dpu->soc->afbc) {
			u32 size = FIELD_PREP(OVL_ROI_HEIGHT, layer->height) |
				   FIELD_PREP(OVL_ROI_WIDTH, layer->width);

			ovl_update_bits(ovl, OVL_DATAPATH_CON,
					OVL_DATAPATH_AFBC_EN(idx), 0);
			writel(FIELD_PREP(OVL_L_PITCH_MSB_SRC, layer->pitch >> 16),
			       ovl + OVL_L_PITCH_MSB(idx));
			writel(size, ovl + OVL_L_SRC_SIZE(idx));
			writel(FIELD_PREP(OVL_ROI_HEIGHT, layer->y) |
			       FIELD_PREP(OVL_ROI_WIDTH, layer->x),
			       ovl + OVL_L_OFFSET(idx));
			writel(0, ovl + OVL_L_CLIP(idx));
		}

		ovl_update_bits(ovl, OVL_L_PITCH(idx),
				OVL_L_PITCH_SRC | OVL_L_PITCH_CONST_BLEND,
				FIELD_PREP(OVL_L_PITCH_SRC, layer->pitch & 0xffff) |
				const_blend);
	}

	if (!dpu->soc->ovl_l1_con && dpu->soc->ovl_l0_con)
		writel(0, ovl + OVL_RDMA_CTRL(1));

	writel(src_con, ovl + OVL_SRC_CON);
}

void dpu_ovl_scanout_one(struct dpu *dpu, void __iomem *ovl,
			 const struct dpu_scanout *scanout,
			 unsigned int pipe)
{
	const struct dpu_layer *layer = &scanout->layers[0];
	u32 src_con = 0;

	if (layer->enabled) {
		src_con = OVL_SRC_CON_LAYER_EN(0);
		writel(lower_32_bits(layer->addr[pipe]), ovl + OVL_L_ADDR(0));
		if (dpu->soc->dma_bits > 32)
			ovl_update_bits(ovl, OVL_L_ADDR_MSB(0),
					OVL_L_ADDR_MSB_BODY,
					upper_32_bits(layer->addr[pipe]));
		writel(FIELD_PREP(OVL_L_PITCH_MSB_SRC, layer->pitch >> 16),
		       ovl + OVL_L_PITCH_MSB(0));
		writel(0, ovl + OVL_L_CLIP(0));
		ovl_update_bits(ovl, OVL_L_PITCH(0),
				OVL_L_PITCH_SRC | OVL_L_PITCH_CONST_BLEND,
				FIELD_PREP(OVL_L_PITCH_SRC, layer->pitch & 0xffff) |
				OVL_L_PITCH_CONST_BLEND);
	}

	writel(src_con, ovl + OVL_SRC_CON);
}

void dpu_ovl_irq_enable(void __iomem *ovl, bool enable)
{
	/*
	 * The status keeps latching while the interrupts are masked: drop
	 * it, or the first interrupt reports a frame that ended long ago.
	 */
	if (enable)
		writel(0, ovl + OVL_INTSTA);
	writel(enable ? OVL_INT_FRAME_DONE | OVL_INT_FRAME_START : 0,
	       ovl + OVL_INTEN);
}

void dpu_ovl_irq_enable_start(void __iomem *ovl, bool enable)
{
	if (enable)
		writel(0, ovl + OVL_INTSTA);
	writel(enable ? OVL_INT_FRAME_START : 0, ovl + OVL_INTEN);
}

bool dpu_ovl_frame_start_pending(void __iomem *ovl)
{
	return readl(ovl + OVL_INTSTA) & OVL_INT_FRAME_START;
}

/* Read and acknowledge the pending interrupts. */
u32 dpu_ovl_irq_status(void __iomem *ovl)
{
	u32 status = readl(ovl + OVL_INTSTA);

	/* Writing 0 clears a bit. */
	if (status)
		writel(~status, ovl + OVL_INTSTA);

	return status & readl(ovl + OVL_INTEN);
}

bool dpu_ovl_frame_done(u32 status)
{
	return status & OVL_INT_FRAME_DONE;
}

bool dpu_ovl_frame_start(u32 status)
{
	return status & OVL_INT_FRAME_START;
}
