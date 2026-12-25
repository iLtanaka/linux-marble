// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek Dimensity display processor: picture quality engines
 *
 * Between the incoming bridge and the DSC encoder, each pipe of the
 * display subsystem runs its stripe through a fixed chain of picture
 * quality engines: a resizer, sharpness, color, two color correction
 * matrices, 3D LUT, two adaptive luma engines, gamma, the rounded corner
 * mask and dither. All pass the stream through untouched, except the first
 * color correction matrix (CCORR0), which carries the CRTC's CTM.
 *
 * Every engine has shadow registers, latched by the frame sync. The driver
 * bypasses them, so a write takes effect at once; the matrix is written in
 * the gap between frames, as the OVLs are.
 */

#include <linux/array_size.h>
#include <linux/bits.h>
#include <linux/io.h>
#include <linux/minmax.h>

#include <drm/drm_mode.h>

#include "dpu.h"

/* The engines, at fixed offsets in each display subsystem. */
#define PQ_AAL0				0x02000
#define PQ_C3D0				0x03000
#define PQ_CCORR0			0x04000
#define PQ_CCORR1			0x05000
#define PQ_COLOR0			0x08000
#define PQ_DITHER0			0x09000
#define PQ_GAMMA0			0x0e000
#define PQ_MDP_AAL0			0x0f000
#define PQ_POSTMASK0			0x15000
#define PQ_RSZ0				0x16000
#define PQ_TDSHP0			0x18000

/* Most engines: enable, configuration with a relay bit, and the size. */
#define PQ_EN				0x000
#define PQ_CFG				0x020
#define  PQ_CFG_RELAY			BIT(0)
#define PQ_SIZE				0x030

#define RSZ_INPUT_IMAGE			0x010
#define RSZ_OUTPUT_IMAGE		0x014
#define RSZ_SHADOW_CTRL			0x0f0
#define  RSZ_BYPASS_SHADOW		BIT(0)

#define TDSHP_00			0x000
#define  TDSHP_00_BYPASS		BIT(31)
#define TDSHP_CTRL			0x100
#define  TDSHP_CTRL_EN			BIT(0)
#define  TDSHP_CTRL_8BIT		BIT(2)
#define TDSHP_CFG			0x110
#define  TDSHP_CFG_RELAY		BIT(0)
#define  TDSHP_CFG_ON			BIT(1)
#define  TDSHP_CFG_SWITCH		BIT(13)
#define TDSHP_INPUT_SIZE		0x120
#define TDSHP_OUTPUT_OFFSET		0x124
#define TDSHP_OUTPUT_SIZE		0x128
#define TDSHP_SHADOW_CTRL		0x724
#define  TDSHP_BYPASS_SHADOW		BIT(0)

#define COLOR_CFG_MAIN			0x400
#define  COLOR_BYPASS_ALL		BIT(7)
#define  COLOR_8BIT			BIT(25)
#define COLOR_START			0xc00
#define  COLOR_START_EN			BIT(0)
#define COLOR_OUT_SEL			0xc0c
#define  COLOR_OUT_SEL_ALL		0x333
#define COLOR_WIDTH			0xc50
#define COLOR_HEIGHT			0xc54
#define COLOR_SHADOW_CTRL		0xcb0
#define  COLOR_BYPASS_SHADOW		BIT(0)

/*
 * The matrix: thirteen-bit two's complement coefficients where 0x800 is
 * 1.0, two to a register, row by row.
 */
#define CCORR_CFG_RELAY			BIT(0)
#define CCORR_CFG_MATRIX		BIT(1)
#define CCORR_CFG_NO_GAMMA		BIT(2)
#define CCORR_CFG_8BIT			BIT(10)
#define CCORR_COEF(n)			(0x080 + 4 * (n))
#define CCORR_SHADOW			0x0a0
#define  CCORR_BYPASS_SHADOW		BIT(2)
#define CCORR_ONE			0x800
#define CCORR_MIN			-4096
#define CCORR_MAX			4095
#define CCORR_MASK			0x1fff

#define C3D_EN				0x000
#define C3D_CFG				0x004
#define  C3D_CFG_RELAY			BIT(0)
#define  C3D_CFG_ON			BIT(1)
#define C3D_SIZE			0x024
#define C3D_SHADOW_CTL			0x030
#define  C3D_BYPASS_SHADOW		BIT(0)
#define C3D_R2Y_09			0x0c0
#define C3D_Y2R_09			0x0e8

#define MDP_AAL_CFG_RELAY		0x00400003
#define MDP_AAL_OUTPUT_SIZE		0x034
#define MDP_AAL_OUTPUT_OFFSET		0x038
#define MDP_AAL_SHADOW_CTRL		0x0f0
#define  MDP_AAL_BYPASS_SHADOW		BIT(0)
#define MDP_AAL_CFG_MAIN		0x200

#define AAL_CFG_8BIT			BIT(8)
#define AAL_SHADOW_CTRL			0x0f0
#define  AAL_BYPASS_SHADOW		BIT(0)
#define AAL_OUTPUT_SIZE			0x4d8
#define AAL_OUTPUT_OFFSET		0x4dc

#define POSTMASK_SHADOW_CTRL		0x024
#define  POSTMASK_FORCE_COMMIT		BIT(0)
#define  POSTMASK_BYPASS_SHADOW		BIT(1)
#define POSTMASK_CFG_RELAY_ONLY		0x147
#define POSTMASK_BLEND_CFG		0x050
#define POSTMASK_ROI_BGCLR		0x054
#define POSTMASK_MASK_CLR		0x058
#define  POSTMASK_OPAQUE_BLACK		0xff000000

#define DITHER_SHADOW			0x100
#define  DITHER_BYPASS_SHADOW		BIT(0)

static void dpu_pq_set(void __iomem *reg, u32 bits)
{
	writel(readl(reg) | bits, reg);
}

static void dpu_pq_ccorr_write(void __iomem *ccorr, const struct dpu_ccorr *m)
{
	unsigned int i;

	if (!m->enabled) {
		writel(CCORR_CFG_RELAY | CCORR_CFG_MATRIX | CCORR_CFG_8BIT,
		       ccorr + PQ_CFG);
		return;
	}

	for (i = 0; i < ARRAY_SIZE(m->coef); i++)
		writel(m->coef[i], ccorr + CCORR_COEF(i));
	writel(CCORR_CFG_MATRIX | CCORR_CFG_NO_GAMMA | CCORR_CFG_8BIT,
	       ccorr + PQ_CFG);
}

/* Put the matrix on the stream of every pipe, between frames. */
void dpu_pq_ccorr_apply(struct dpu *dpu, const struct dpu_ccorr *m)
{
	unsigned int pipe;

	for (pipe = 0; pipe < dpu->soc->num_pipes; pipe++)
		dpu_pq_ccorr_write(dpu->dispsys[pipe] + PQ_CCORR0, m);
	dpu->ccorr_hw = *m;
}

/* An S31.32 sign-magnitude CTM entry as a matrix coefficient. */
static u32 dpu_pq_ccorr_coef(u64 entry)
{
	u64 magnitude = entry & ~BIT_ULL(63);
	s64 value;

	/* 2^32 is 1.0 in the CTM, 2^11 in the matrix: round to the nearest. */
	value = min_t(u64, (magnitude + BIT_ULL(20)) >> 21, -CCORR_MIN);
	if (entry & BIT_ULL(63))
		value = -value;
	return clamp_t(s64, value, CCORR_MIN, CCORR_MAX) & CCORR_MASK;
}

/* The CRTC's CTM in matrix registers; no CTM leaves the matrix relayed. */
void dpu_pq_ccorr_from_ctm(const struct drm_color_ctm *ctm,
			   struct dpu_ccorr *m)
{
	u32 c[9];
	unsigned int i;

	*m = (struct dpu_ccorr){ };
	if (!ctm)
		return;

	for (i = 0; i < ARRAY_SIZE(c); i++)
		c[i] = dpu_pq_ccorr_coef(ctm->matrix[i]);

	m->enabled = true;
	m->coef[0] = c[0] << 16 | c[1];
	m->coef[1] = c[2] << 16 | c[3];
	m->coef[2] = c[4] << 16 | c[5];
	m->coef[3] = c[6] << 16 | c[7];
	m->coef[4] = c[8] << 16;
}

/*
 * Set each engine of a pipe to pass its stripe through, as the vendor
 * driver leaves them when it has no picture quality settings, and load the
 * matrix the CRTC last put on screen. The resizer passes the stream while
 * it is off; the others run in relay mode, which still takes the size.
 */
void dpu_pq_config(struct dpu *dpu, unsigned int pipe, unsigned int width,
		   unsigned int height)
{
	void __iomem *disp = dpu->dispsys[pipe];
	void __iomem *rsz = disp + PQ_RSZ0;
	void __iomem *tdshp = disp + PQ_TDSHP0;
	void __iomem *color = disp + PQ_COLOR0;
	void __iomem *ccorr0 = disp + PQ_CCORR0;
	void __iomem *ccorr1 = disp + PQ_CCORR1;
	void __iomem *c3d = disp + PQ_C3D0;
	void __iomem *mdp_aal = disp + PQ_MDP_AAL0;
	void __iomem *aal = disp + PQ_AAL0;
	void __iomem *gamma = disp + PQ_GAMMA0;
	void __iomem *postmask = disp + PQ_POSTMASK0;
	void __iomem *dither = disp + PQ_DITHER0;
	u32 size = width << 16 | height;

	dpu_pq_set(rsz + RSZ_SHADOW_CTRL, RSZ_BYPASS_SHADOW);
	writel(0, rsz + PQ_EN);
	writel(0, rsz + RSZ_INPUT_IMAGE);
	writel(0, rsz + RSZ_OUTPUT_IMAGE);

	dpu_pq_set(tdshp + TDSHP_SHADOW_CTRL, TDSHP_BYPASS_SHADOW);
	writel(TDSHP_CTRL_EN | TDSHP_CTRL_8BIT, tdshp + TDSHP_CTRL);
	writel(size, tdshp + TDSHP_INPUT_SIZE);
	writel(size, tdshp + TDSHP_OUTPUT_SIZE);
	writel(0, tdshp + TDSHP_OUTPUT_OFFSET);
	dpu_pq_set(tdshp + TDSHP_00, TDSHP_00_BYPASS);
	writel(TDSHP_CFG_SWITCH | TDSHP_CFG_ON | TDSHP_CFG_RELAY,
	       tdshp + TDSHP_CFG);

	dpu_pq_set(color + COLOR_SHADOW_CTRL, COLOR_BYPASS_SHADOW);
	writel(width, color + COLOR_WIDTH);
	writel(height, color + COLOR_HEIGHT);
	writel(COLOR_BYPASS_ALL | COLOR_8BIT, color + COLOR_CFG_MAIN);
	writel(COLOR_OUT_SEL_ALL, color + COLOR_OUT_SEL);
	writel(COLOR_START_EN, color + COLOR_START);

	dpu_pq_set(ccorr0 + CCORR_SHADOW, CCORR_BYPASS_SHADOW);
	writel(size, ccorr0 + PQ_SIZE);
	dpu_pq_ccorr_write(ccorr0, &dpu->ccorr_hw);
	writel(1, ccorr0 + PQ_EN);

	dpu_pq_set(ccorr1 + CCORR_SHADOW, CCORR_BYPASS_SHADOW);
	writel(size, ccorr1 + PQ_SIZE);
	writel(CCORR_CFG_RELAY | CCORR_CFG_MATRIX | CCORR_CFG_8BIT,
	       ccorr1 + PQ_CFG);
	writel(1, ccorr1 + PQ_EN);

	dpu_pq_set(c3d + C3D_SHADOW_CTL, C3D_BYPASS_SHADOW);
	writel(size, c3d + C3D_SIZE);
	writel(readl(c3d + C3D_R2Y_09) & ~BIT(0), c3d + C3D_R2Y_09);
	writel(readl(c3d + C3D_Y2R_09) & ~BIT(0), c3d + C3D_Y2R_09);
	writel(C3D_CFG_ON | C3D_CFG_RELAY, c3d + C3D_CFG);
	writel(1, c3d + C3D_EN);

	dpu_pq_set(mdp_aal + MDP_AAL_SHADOW_CTRL, MDP_AAL_BYPASS_SHADOW);
	writel(size, mdp_aal + PQ_SIZE);
	writel(size, mdp_aal + MDP_AAL_OUTPUT_SIZE);
	writel(0, mdp_aal + MDP_AAL_OUTPUT_OFFSET);
	writel(0, mdp_aal + MDP_AAL_CFG_MAIN);
	writel(MDP_AAL_CFG_RELAY, mdp_aal + PQ_CFG);
	writel(1, mdp_aal + PQ_EN);

	dpu_pq_set(aal + AAL_SHADOW_CTRL, AAL_BYPASS_SHADOW);
	writel(size, aal + PQ_SIZE);
	writel(size, aal + AAL_OUTPUT_SIZE);
	writel(0, aal + AAL_OUTPUT_OFFSET);
	writel(AAL_CFG_8BIT | PQ_CFG_RELAY, aal + PQ_CFG);
	writel(1, aal + PQ_EN);

	writel(size, gamma + PQ_SIZE);
	writel(PQ_CFG_RELAY, gamma + PQ_CFG);
	writel(1, gamma + PQ_EN);

	writel(POSTMASK_FORCE_COMMIT | POSTMASK_BYPASS_SHADOW,
	       postmask + POSTMASK_SHADOW_CTRL);
	writel(1, postmask + POSTMASK_BLEND_CFG);
	writel(POSTMASK_OPAQUE_BLACK, postmask + POSTMASK_ROI_BGCLR);
	writel(POSTMASK_OPAQUE_BLACK, postmask + POSTMASK_MASK_CLR);
	writel(size, postmask + PQ_SIZE);
	writel(POSTMASK_CFG_RELAY_ONLY, postmask + PQ_CFG);
	writel(1, postmask + PQ_EN);

	/* With the engine off, dither holds the whole stream back. */
	dpu_pq_set(dither + DITHER_SHADOW, DITHER_BYPASS_SHADOW);
	writel(size, dither + PQ_SIZE);
	writel(PQ_CFG_RELAY, dither + PQ_CFG);
	writel(1, dither + PQ_EN);
}
