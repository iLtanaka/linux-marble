// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek Dimensity display processor: routing and frame sync
 *
 * Each pipe runs through two subsystems. In the OVL subsystem, OVL0 blends
 * the stripe and hands it over an asynchronous bridge to the display
 * subsystem, where it runs through the picture quality engines on its way
 * to the DSC encoder and the DSI link. The engines pass the stream through
 * untouched, except the color correction matrix, which carries the CRTC's
 * CTM. Crossbars in each subsystem's config block make these connections,
 * and a mutex in each subsystem starts its engines together on every frame
 * of the link. The config blocks also gate the clock of each engine.
 */

#include <linux/array_size.h>
#include <linux/bits.h>
#include <linux/io.h>
#include <linux/math.h>
#include <linux/math64.h>

#include <drm/drm_modes.h>

#include "dpu.h"

#define DPU_MUTEX			0x1000
#define DISPSYS_MMSYS_MISC		0x0f0
#define  MMSYS_MISC_CMD_TRIGGER		BIT(0)

/* POSTMASK: put bootloader rounded-corner DMA into relay pass-through. */
#define POSTMASK_INTEN			0x008
#define POSTMASK_INTSTA			0x00c
#define POSTMASK_CFG			0x020
#define  POSTMASK_CFG_RELAY_MODE	BIT(0)
#define  POSTMASK_CFG_DRAM_MODE		BIT(1)
#define  POSTMASK_CFG_BGCLR_IN_SEL	BIT(2)
#define  POSTMASK_CFG_GCLAST_EN		BIT(6)
#define  POSTMASK_CFG_STALL_CG_ON	BIT(8)
#define POSTMASK_MEM_ADDR		0x100
#define POSTMASK_MEM_LENGTH		0x104

/* SMI common, sub-common, and LARB0 memory QoS registers (MT6877). */
#define SMI_L1LEN			0x100
#define SMI_BUS_SEL			0x220
#define SMI_M4U_TH			0x234
#define SMI_FIFO_TH1			0x238
#define SMI_FIFO_TH2			0x23c
#define SMI_PREULTRA_MASK1		0x244
#define SMI_DCM				0x300
#define SMI_DUMMY			0x444
#define SMI_LARB_CMD_THRT_CON		0x024
#define SMI_LARB_SW_FLAG		0x040
#define SMI_LARB_NON_SEC_CON(port)	(0x380 + 4 * (port))
#define  SMI_LARB_CMD_GP_EN		BIT(1)

/* RDMA0 FIFO and ultra/preultra thresholds for 1080x2400 @ 90 Hz. */
#define RDMA_MEM_GMC_S0			0x030
#define RDMA_MEM_GMC_S1			0x034
#define RDMA_MEM_GMC_S2			0x03c
#define RDMA_FIFO_CON			0x040
#define RDMA_THRESHOLD_FOR_SODI		0x0a8
#define RDMA_THRESHOLD_FOR_DVFS		0x0ac
#define RDMA_DVFS_SETTING_PRE		0x0d0
#define RDMA_DVFS_SETTING_ULTRA		0x0d4
#define RDMA_LEAVE_DRS_SETTING		0x0d8
#define RDMA_ENTER_DRS_SETTING		0x0dc
#define RDMA_MEM_GMC_S3			0x0e8

/* OVL subsystem: OVL0 straight to its outgoing bridge, OVL2_2L to DP. */
#define OVLSYS_BYPASS_MUX_SHADOW	0xf00
#define  OVLSYS_BYPASS_MUX_SHADOW_ALL	0x00ff0001
#define OVLSYS_OVL_CON			0xf08
#define  OVL0_TO_BLEND_CROSSBAR0	BIT(0)
#define  OVL2_TO_BLEND_CROSSBAR2	BIT(4)
#define OVL_BG_CROSSBAR0_MOUT_EN	0xf10
#define OVL_BG_CROSSBAR1_MOUT_EN	0xf14
#define OVL_BG_CROSSBAR2_MOUT_EN	0xf18
#define OVL_BLEND_CROSSBAR0_MOUT_EN	0xf38
#define  OVL0_TO_DLO_RELAY3		BIT(0)
#define OVL_BLEND_CROSSBAR2_MOUT_EN	0xf40
#define  OVL2_TO_DLO_RELAY5		BIT(2)

/*
 * Display subsystem: incoming bridges through the picture quality engines
 * to DSC0/DSI0, and past them to DP_INTF0. The engines are chained in
 * hardware; the path select picks their order.
 */
#define PQ_PATH_SEL			0x034
#define  PQ_PATH_ORDER1			1
#define DISP_BYPASS_MUX_SHADOW		0xc30
#define  DISP_BYPASS_MUX_SHADOW_ALL	0x00ff0001
#define COMP_OUT_CROSSBAR1_MOUT_EN	0xea4
#define  DSC0_TO_MERGE_OUT_CROSSBAR0	BIT(0)
#define COMP_OUT_CROSSBAR4_MOUT_EN	0xeb0
#define  PANEL_COMP_OUT_CB4_TO_MERGE_OUT_CB1 BIT(1)
#define  PANEL_COMP_OUT_CB4_TO_MERGE0_0	BIT(4)
#define COMP_OUT_CROSSBAR6_MOUT_EN	0xeb8
#define  DLI_RELAY5_TO_MERGE0_1		BIT(5)
#define MERGE_OUT_CROSSBAR0_MOUT_EN	0xf0c
#define  COMP_OUT_CROSSBAR0_TO_DSI0	BIT(0)
#define MERGE_OUT_CROSSBAR1_MOUT_EN	0xf10
#define  COMP_OUT_CROSSBAR1_TO_DP_INTF0	BIT(1)
#define  COMP_OUT_CROSSBAR1_TO_DLO_RELAY1 BIT(5)
#define MERGE_OUT_CROSSBAR4_MOUT_EN	0xf1c
#define  MERGE0_0_TO_DP_INTF0		BIT(1)

/* DISP_MERGE0 (dispsys0 + 0x11000) for dual-pipe DP above 600 MHz. */
#define VPP_MERGE_ENABLE		0x000
#define VPP_MERGE_CFG_0			0x010
#define VPP_MERGE_CFG_1			0x014
#define VPP_MERGE_CFG_4			0x020
#define VPP_MERGE_CFG_12		0x040
#define VPP_MERGE_CFG_24		0x070
#define VPP_MERGE_CFG_25		0x074
#define VPP_MERGE_CFG_26		0x078
#define VPP_MERGE_CFG_27		0x07c
#define PANEL_COMP_OUT_CROSSBAR0_MOUT_EN 0xf48
#define PANEL_COMP_OUT_CROSSBAR1_MOUT_EN 0xf4c
#define  PQ_OUT_CROSSBAR1_TO_DSC0	BIT(1)
#define PANEL_COMP_OUT_CROSSBAR2_MOUT_EN 0xf50
#define  PQ_OUT_CROSSBAR2_TO_COMP_OUT_CB4 BIT(4)
#define DSC0_SEL_IN			0xf60
#define  DSC0_FROM_PANEL_COMP_OUT_CROSSBAR1 1
#define PQ_IN_CROSSBAR0_MOUT_EN		0xf74
#define  DLI_RELAY0_TO_RSZ0		BIT(0)
#define PQ_IN_CROSSBAR2_MOUT_EN		0xf7c
#define  DLI_RELAY2_TO_PQ_OUT_CROSSBAR4	BIT(3)
#define PQ_OUT_CROSSBAR0_MOUT_EN	0xf98
#define  DITHER0_TO_PANEL_COMP_OUT_CROSSBAR1 BIT(1)
#define PQ_OUT_CROSSBAR3_MOUT_EN	0xfa4
#define PQ_OUT_CROSSBAR4_MOUT_EN	0xfa8
#define  PQ_IN_CROSSBAR3_TO_PANEL_COMP_OUT_CROSSBAR2 BIT(2)

/* Mutexes: mutex 0 for DSI, mutex 1 for DP_INTF0 (stride 0x20). */
#define MUTEX_EN			(DPU_MUTEX + 0x020)
#define MUTEX_SOF			(DPU_MUTEX + 0x02c)
#define MUTEX_MOD0			(DPU_MUTEX + 0x030)
#define MUTEX_MOD1			(DPU_MUTEX + 0x034)
#define MUTEX1_EN			(DPU_MUTEX + 0x040)
#define MUTEX1_SOF			(DPU_MUTEX + 0x04c)
#define MUTEX1_MOD0			(DPU_MUTEX + 0x050)
#define MUTEX1_MOD1			(DPU_MUTEX + 0x054)
#define  OVLSYS_MOD_OVL0		BIT(0)
#define  OVLSYS_MOD_OVL2		BIT(2)
#define  OVLSYS_MOD_DLO_ASYNC3		BIT(15)
#define  OVLSYS_MOD_DLO_ASYNC5		BIT(17)
#define  DISP_MOD_AAL0			BIT(0)
#define  DISP_MOD_C3D0			BIT(1)
#define  DISP_MOD_CCORR0		BIT(2)
#define  DISP_MOD_CCORR1		BIT(3)
#define  DISP_MOD_COLOR0		BIT(6)
#define  DISP_MOD_DITHER0		BIT(7)
#define  DISP_MOD_DLI_ASYNC0		BIT(9)
#define  DISP_MOD_DLI_ASYNC2		BIT(11)
#define  DISP_MOD_DLI_ASYNC5		BIT(14)
#define  DISP_MOD_DLO_ASYNC1		BIT(16)
#define  DISP_MOD_DP_INTF0		BIT(17)
#define  DISP_MOD_DSC0			BIT(18)
#define  DISP_MOD_DSI0			BIT(20)
#define  DISP_MOD_GAMMA0		BIT(21)
#define  DISP_MOD_MDP_AAL0		BIT(22)
#define  DISP_MOD_MERGE0		BIT(24)
#define  DISP_MOD_POSTMASK0		BIT(28)
#define  DISP_MOD_RSZ0			BIT(31)
#define  DISP_MOD1_TDSHP0		BIT(1)

/* The picture quality engines, in their order on the stream. */
#define DISP_MOD_PQ	(DISP_MOD_RSZ0 | DISP_MOD_COLOR0 | DISP_MOD_CCORR0 | \
			 DISP_MOD_CCORR1 | DISP_MOD_C3D0 | DISP_MOD_MDP_AAL0 | \
			 DISP_MOD_AAL0 | DISP_MOD_GAMMA0 | DISP_MOD_POSTMASK0 | \
			 DISP_MOD_DITHER0)

/*
 * Clock gates, in banks of three registers: the status, then one where a
 * 1 gates a clock and one where a 1 opens it.
 */
#define CG_SET				0x4
#define CG_CLR				0x8

#define CG_CONFIG			BIT(0)
#define OVLSYS_CG			0x100
#define  OVLSYS_CG_MUTEX0		BIT(3)
#define  OVLSYS_CG_OVL0			BIT(4)
#define  OVLSYS_CG_OVL2			BIT(6)
#define  OVLSYS_CG_DLO_ASYNC3		BIT(19)
#define  OVLSYS_CG_DLO_ASYNC5		BIT(21)
#define  OVLSYS_CG_SMI			BIT(24)
#define DISP_CG0			0x100
#define  DISP_CG0_MUTEX0		BIT(1)
#define  DISP_CG0_AAL0			BIT(2)
#define  DISP_CG0_C3D0			BIT(3)
#define  DISP_CG0_CCORR0		BIT(4)
#define  DISP_CG0_CCORR1		BIT(5)
#define  DISP_CG0_COLOR0		BIT(8)
#define  DISP_CG0_DITHER0		BIT(9)
#define  DISP_CG0_DLI_ASYNC0		BIT(11)
#define  DISP_CG0_DLI_ASYNC2		BIT(13)
#define  DISP_CG0_DLI_ASYNC5		BIT(16)
#define  DISP_CG0_DLO_ASYNC1		BIT(18)
#define  DISP_CG0_DP_INTF0		BIT(19)
#define  DISP_CG0_DSC0			BIT(20)
#define  DISP_CG0_DSI0			BIT(21)
#define  DISP_CG0_GAMMA0		BIT(22)
#define  DISP_CG0_MDP_AAL0		BIT(23)
#define  DISP_CG0_MERGE0		BIT(25)
#define  DISP_CG0_POSTMASK0		BIT(29)
#define  DISP_CG0_RSZ0			BIT(31)
#define  DISP_CG0_PQ	(DISP_CG0_AAL0 | DISP_CG0_C3D0 | DISP_CG0_CCORR0 | \
			 DISP_CG0_CCORR1 | DISP_CG0_COLOR0 | DISP_CG0_DITHER0 | \
			 DISP_CG0_GAMMA0 | DISP_CG0_MDP_AAL0 | \
			 DISP_CG0_POSTMASK0 | DISP_CG0_RSZ0)
#define DISP_CG1			0x110
#define  DISP_CG1_TDSHP0		BIT(1)
#define  DISP_CG1_SMI			BIT(6)
#define DISP_CG2			0x1a0
#define  DISP_CG2_DSI_DIGITAL		BIT(0)
#define  DISP_CG2_DP_CLK		BIT(1)
#define  DISP_CG2_26M			BIT(10)

/*
 * A bank, the clocks of the engines that each pipe runs through, and the
 * clocks that always run: the config block's own, as it holds the gates.
 */
struct dpu_gates {
	unsigned int bank;
	u32 path;
	u32 always;
};

static const struct dpu_gates dpu_ovlsys_gates[] = {
	{ OVLSYS_CG, OVLSYS_CG_MUTEX0 | OVLSYS_CG_OVL0 | OVLSYS_CG_DLO_ASYNC3 |
		     OVLSYS_CG_SMI, CG_CONFIG },
};

static const struct dpu_gates dpu_dispsys_gates[] = {
	{ DISP_CG0, DISP_CG0_MUTEX0 | DISP_CG0_DLI_ASYNC0 | DISP_CG0_PQ |
		    DISP_CG0_DSC0 | DISP_CG0_DSI0, CG_CONFIG },
	{ DISP_CG1, DISP_CG1_TDSHP0 | DISP_CG1_SMI },
	{ DISP_CG2, DISP_CG2_DSI_DIGITAL | DISP_CG2_26M },
};

/* Start and end of frame come from the link: source 1 in its own subsystem. */
#define MUTEX_SOF_LINK(src)		((src) | (src) << 6)

/*
 * The OVL subsystem of the second pipe takes its frame sync from source 2,
 * as the bootloader sets it up.
 */
static const u32 dpu_ovlsys_sof[DPU_MAX_PIPES] = {
	MUTEX_SOF_LINK(1), MUTEX_SOF_LINK(2),
};

void dpu_route_enable(struct dpu *dpu, const struct drm_display_mode *mode)
{
	unsigned int width = mode->hdisplay / dpu->soc->num_pipes;
	unsigned int pipe;

	for (pipe = 0; pipe < dpu->soc->num_pipes; pipe++) {
		void __iomem *ovlsys = dpu->ovlsys[pipe];
		void __iomem *disp = dpu->dispsys[pipe];

		dpu_ovl_config(dpu->ovl[pipe], width, mode->vdisplay);

		writel(OVLSYS_BYPASS_MUX_SHADOW_ALL,
		       ovlsys + OVLSYS_BYPASS_MUX_SHADOW);
		if ((pipe == 0 && dpu->dp_active) ||
		    (pipe == 1 && dpu->dp_active && dpu->dp_dual)) {
			writel(OVL0_TO_BLEND_CROSSBAR0 | OVL2_TO_BLEND_CROSSBAR2,
			       ovlsys + OVLSYS_OVL_CON);
		} else {
			writel(OVL0_TO_BLEND_CROSSBAR0, ovlsys + OVLSYS_OVL_CON);
			writel(0, ovlsys + OVL_BLEND_CROSSBAR2_MOUT_EN);
		}
		writel(0, ovlsys + OVL_BG_CROSSBAR0_MOUT_EN);
		writel(0, ovlsys + OVL_BG_CROSSBAR1_MOUT_EN);
		writel(OVL0_TO_DLO_RELAY3, ovlsys + OVL_BLEND_CROSSBAR0_MOUT_EN);

		dpu_pq_config(dpu, pipe, width, mode->vdisplay);

		writel(DISP_BYPASS_MUX_SHADOW_ALL, disp + DISP_BYPASS_MUX_SHADOW);
		writel(DLI_RELAY0_TO_RSZ0, disp + PQ_IN_CROSSBAR0_MOUT_EN);
		writel(PQ_PATH_ORDER1, disp + PQ_PATH_SEL);
		writel(DITHER0_TO_PANEL_COMP_OUT_CROSSBAR1,
		       disp + PQ_OUT_CROSSBAR0_MOUT_EN);
		writel(0, disp + PQ_OUT_CROSSBAR3_MOUT_EN);
		writel(0, disp + PANEL_COMP_OUT_CROSSBAR0_MOUT_EN);
		writel(PQ_OUT_CROSSBAR1_TO_DSC0,
		       disp + PANEL_COMP_OUT_CROSSBAR1_MOUT_EN);
		writel(DSC0_FROM_PANEL_COMP_OUT_CROSSBAR1, disp + DSC0_SEL_IN);
		writel(DSC0_TO_MERGE_OUT_CROSSBAR0,
		       disp + COMP_OUT_CROSSBAR1_MOUT_EN);
		writel(COMP_OUT_CROSSBAR0_TO_DSI0,
		       disp + MERGE_OUT_CROSSBAR0_MOUT_EN);

		writel(OVLSYS_MOD_OVL0 | OVLSYS_MOD_DLO_ASYNC3,
		       ovlsys + MUTEX_MOD0);
		writel(0, ovlsys + MUTEX_MOD1);
		writel(dpu_ovlsys_sof[pipe], ovlsys + MUTEX_SOF);
		writel(1, ovlsys + MUTEX_EN);

		writel(DISP_MOD_DLI_ASYNC0 | DISP_MOD_PQ | DISP_MOD_DSC0 |
		       DISP_MOD_DSI0, disp + MUTEX_MOD0);
		writel(DISP_MOD1_TDSHP0, disp + MUTEX_MOD1);
		writel(MUTEX_SOF_LINK(1), disp + MUTEX_SOF);
		writel(1, disp + MUTEX_EN);
	}
}

/* The links are stopped: release the engines from the frame sync. */
void dpu_route_disable(struct dpu *dpu)
{
	unsigned int pipe;

	for (pipe = 0; pipe < dpu->soc->num_pipes; pipe++) {
		writel(0, dpu->dispsys[pipe] + MUTEX_EN);
		writel(0, dpu->ovlsys[pipe] + MUTEX_EN);
	}
}

/*
 * The bootloader leaves POSTMASK0 enabled in DRAM mode reading a splash-time
 * rounded-corner mask buffer from system RAM that Linux reclaims. Switch it
 * into relay mode so it passes pixels through without DRAM reads.
 */
void dpu_route_postmask_bypass(struct dpu *dpu)
{
	void __iomem *pm;

	if (!dpu->soc->postmask_offset)
		return;

	pm = dpu->dispsys[0] + dpu->soc->postmask_offset;
	writel(0, pm + POSTMASK_INTEN);
	writel(0, pm + POSTMASK_INTSTA);
	writel(POSTMASK_CFG_RELAY_MODE | POSTMASK_CFG_DRAM_MODE |
	       POSTMASK_CFG_BGCLR_IN_SEL | POSTMASK_CFG_GCLAST_EN |
	       POSTMASK_CFG_STALL_CG_ON, pm + POSTMASK_CFG);
	writel(0, pm + POSTMASK_MEM_ADDR);
	writel(0, pm + POSTMASK_MEM_LENGTH);
}

/*
 * Program SMI arbitration and RDMA0 golden thresholds for MT6877 scanout
 * (command or video mode, scaled to the active refresh rate). The bootloader
 * leaves SMI at reset defaults and RDMA0 at its 60 Hz thresholds.
 */
void dpu_route_cmd_init(struct dpu *dpu, const struct drm_display_mode *mode)
{
	void __iomem *disp = dpu->dispsys[0];

	dpu_route_postmask_bypass(dpu);

	if (dpu->soc->smi_common_offset) {
		void __iomem *comm = disp + dpu->soc->smi_common_offset;

		writel(0x0000000b, comm + SMI_L1LEN);
		writel(0x00001414, comm + SMI_BUS_SEL);
		writel(0x0e100e10, comm + SMI_M4U_TH);
		writel(0x090a090a, comm + SMI_FIFO_TH1);
		writel(0x0506090a, comm + SMI_FIFO_TH2);
		writel(0x000004f1, comm + SMI_DCM);
		writel(0x00000001, comm + SMI_DUMMY);
	}

	if (dpu->soc->smi_sub0_offset) {
		void __iomem *sub0 = disp + dpu->soc->smi_sub0_offset;

		writel(0x0000000a, sub0 + SMI_L1LEN);
		writel(0x00002105, sub0 + SMI_PREULTRA_MASK1);
		writel(0x000004f1, sub0 + SMI_DCM);
		writel(0x00000001, sub0 + SMI_DUMMY);
	}

	if (dpu->soc->smi_sub1_offset) {
		void __iomem *sub1 = disp + dpu->soc->smi_sub1_offset;

		writel(0x0000000a, sub1 + SMI_L1LEN);
		writel(0x00002105, sub1 + SMI_PREULTRA_MASK1);
		writel(0x000004f1, sub1 + SMI_DCM);
		writel(0x00000001, sub1 + SMI_DUMMY);
	}

	if (dpu->soc->smi_larb0_offset) {
		void __iomem *larb = disp + dpu->soc->smi_larb0_offset;
		u32 val;

		writel(0x00370256, larb + SMI_LARB_CMD_THRT_CON);
		writel(0x00000001, larb + SMI_LARB_SW_FLAG);
		val = readl(larb + SMI_LARB_NON_SEC_CON(2));
		writel(val | SMI_LARB_CMD_GP_EN,
		       larb + SMI_LARB_NON_SEC_CON(2));
	}

	if (dpu->soc->rdma_offset) {
		void __iomem *rdma = disp + dpu->soc->rdma_offset;
		unsigned int fps = mode ? drm_mode_vrefresh(mode) : 0;
		unsigned int w = mode ? mode->hdisplay : 1080;
		unsigned int h = mode ? mode->vdisplay : 2400;
		bool vdo = !dpu->cmd_mode;
		u64 rate;
		u32 fifo = 2240;
		u32 pre_lo, pre_hi, ult_lo, sodi_lo, sodi_hi;
		u32 dvfs_pre_lo, dvfs_pre_hi, dvfs_ult_lo;
		u32 leave_drs, enter_drs, urg_lo, urg_hi, issue;
		u32 s0_flags, s1_flags, fifo_con;

		if (!fps)
			fps = 60;

		rate = div_u64((u64)w * h * fps * 3, 1000);
		rate = div_u64(rate * 125, 16000);

		pre_lo = DIV_ROUND_UP_ULL(rate * 250, 1000);
		pre_hi = DIV_ROUND_UP_ULL(rate * 260, 1000);
		ult_lo = DIV_ROUND_UP_ULL(rate * 230, 1000);
		sodi_lo = DIV_ROUND_UP_ULL(rate * 280, 1000);
		sodi_hi = fifo - 1;
		dvfs_pre_lo = DIV_ROUND_UP_ULL(rate * 290, 1000);
		dvfs_pre_hi = DIV_ROUND_UP_ULL(rate * 300, 1000);
		dvfs_ult_lo = DIV_ROUND_UP_ULL(rate * 270, 1000);
		leave_drs = DIV_ROUND_UP_ULL(rate * 270, 1000);
		enter_drs = DIV_ROUND_UP_ULL(rate * 290, 1000);
		urg_lo = DIV_ROUND_UP_ULL(rate * 110, 1000);
		urg_hi = DIV_ROUND_UP_ULL(rate * 120, 1000);
		issue = (fifo > pre_lo && fifo - pre_lo >= 256) ? 256 :
			(fifo > pre_lo ? fifo - pre_lo : 1);

		if (vdo) {
			s0_flags = BIT(31);
			s1_flags = BIT(31);
			fifo_con = fifo << 16;
		} else {
			s0_flags = BIT(30);
			s1_flags = BIT(30);
			fifo_con = BIT(31) | (fifo << 16) | pre_lo;
		}

		writel(s0_flags | (pre_hi << 16) | pre_lo,
		       rdma + RDMA_MEM_GMC_S0);
		writel(s1_flags | (pre_lo << 16) | ult_lo,
		       rdma + RDMA_MEM_GMC_S1);
		writel(issue, rdma + RDMA_MEM_GMC_S2);
		writel(fifo_con, rdma + RDMA_FIFO_CON);
		writel((sodi_hi << 16) | sodi_lo,
		       rdma + RDMA_THRESHOLD_FOR_SODI);
		writel(((pre_lo + 1) << 16) | pre_lo,
		       rdma + RDMA_THRESHOLD_FOR_DVFS);
		writel((dvfs_pre_hi << 16) | dvfs_pre_lo,
		       rdma + RDMA_DVFS_SETTING_PRE);
		writel((dvfs_pre_lo << 16) | dvfs_ult_lo,
		       rdma + RDMA_DVFS_SETTING_ULTRA);
		writel((leave_drs << 16) | leave_drs,
		       rdma + RDMA_LEAVE_DRS_SETTING);
		writel((enter_drs << 16) | enter_drs,
		       rdma + RDMA_ENTER_DRS_SETTING);
		writel((urg_hi << 16) | urg_lo, rdma + RDMA_MEM_GMC_S3);
	}
}

/* Trigger one command-mode frame through the display mutex. */
void dpu_route_trigger(struct dpu *dpu)
{
	void __iomem *disp = dpu->dispsys[0];

	writel(readl(disp + DISPSYS_MMSYS_MISC) | MMSYS_MISC_CMD_TRIGGER,
	       disp + DISPSYS_MMSYS_MISC);
	writel(1, disp + MUTEX_EN);
}

static void dpu_gates_write(void __iomem *base, const struct dpu_gates *gates,
			    unsigned int num, unsigned int reg, bool path)
{
	unsigned int i;

	for (i = 0; i < num; i++)
		writel(path ? gates[i].path : ~(gates[i].path | gates[i].always),
		       base + gates[i].bank + reg);
}

static void dpu_gates(struct dpu *dpu, unsigned int reg, bool path)
{
	unsigned int pipe;

	for (pipe = 0; pipe < dpu->soc->num_pipes; pipe++) {
		dpu_gates_write(dpu->ovlsys[pipe], dpu_ovlsys_gates,
				ARRAY_SIZE(dpu_ovlsys_gates), reg, path);
		dpu_gates_write(dpu->dispsys[pipe], dpu_dispsys_gates,
				ARRAY_SIZE(dpu_dispsys_gates), reg, path);
	}
}

/* Run the engines of the pipes; their registers need the clock too. */
void dpu_route_clocks_on(struct dpu *dpu)
{
	dpu_gates(dpu, CG_CLR, true);
}

void dpu_route_clocks_off(struct dpu *dpu)
{
	unsigned int pipe;

	for (pipe = 0; pipe < dpu->soc->num_pipes; pipe++) {
		if ((pipe == 0 && dpu->dp_active) ||
		    (pipe == 1 && dpu->dp_active && dpu->dp_dual)) {
			/* Keep shared MUTEX0, SMI, and 26M running for DP. */
			writel(OVLSYS_CG_OVL0 | OVLSYS_CG_DLO_ASYNC3,
			       dpu->ovlsys[pipe] + OVLSYS_CG + CG_SET);
			writel(DISP_CG0_DLI_ASYNC0 | DISP_CG0_PQ |
			       DISP_CG0_DSC0 | DISP_CG0_DSI0,
			       dpu->dispsys[pipe] + DISP_CG0 + CG_SET);
			writel(DISP_CG1_TDSHP0,
			       dpu->dispsys[pipe] + DISP_CG1 + CG_SET);
			writel(DISP_CG2_DSI_DIGITAL,
			       dpu->dispsys[pipe] + DISP_CG2 + CG_SET);
			continue;
		}
		dpu_gates_write(dpu->ovlsys[pipe], dpu_ovlsys_gates,
				ARRAY_SIZE(dpu_ovlsys_gates), CG_SET, true);
		dpu_gates_write(dpu->dispsys[pipe], dpu_dispsys_gates,
				ARRAY_SIZE(dpu_dispsys_gates), CG_SET, true);
	}
}

/*
 * The bootloader leaves every engine clock running. Gate the ones the
 * pipes do not use, once its frames have stopped.
 */
void dpu_route_clocks_unused_off(struct dpu *dpu)
{
	dpu_gates(dpu, CG_SET, false);
}

void dpu_route_dp_clocks_on(struct dpu *dpu)
{
	void __iomem *ovlsys = dpu->ovlsys[0];
	void __iomem *disp = dpu->dispsys[0];
	u32 disp0_mask = DISP_CG0_MUTEX0 | DISP_CG0_DLI_ASYNC2 |
			 DISP_CG0_DP_INTF0;

	if (dpu->dp_dual)
		disp0_mask |= DISP_CG0_DLI_ASYNC5 | DISP_CG0_MERGE0;

	writel(OVLSYS_CG_MUTEX0 | OVLSYS_CG_OVL2 | OVLSYS_CG_DLO_ASYNC5 |
	       OVLSYS_CG_SMI, ovlsys + OVLSYS_CG + CG_CLR);
	writel(disp0_mask, disp + DISP_CG0 + CG_CLR);
	writel(DISP_CG1_SMI, disp + DISP_CG1 + CG_CLR);
	writel(DISP_CG2_DP_CLK | DISP_CG2_26M, disp + DISP_CG2 + CG_CLR);

	if (dpu->dp_dual) {
		void __iomem *ovlsys1 = dpu->ovlsys[1];
		void __iomem *disp1 = dpu->dispsys[1];

		writel(OVLSYS_CG_MUTEX0 | OVLSYS_CG_OVL2 |
		       OVLSYS_CG_DLO_ASYNC5 | OVLSYS_CG_SMI,
		       ovlsys1 + OVLSYS_CG + CG_CLR);
		writel(DISP_CG0_MUTEX0 | DISP_CG0_DLI_ASYNC2 |
		       DISP_CG0_DLO_ASYNC1, disp1 + DISP_CG0 + CG_CLR);
		writel(DISP_CG1_SMI, disp1 + DISP_CG1 + CG_CLR);
		writel(DISP_CG2_26M, disp1 + DISP_CG2 + CG_CLR);
	}
}

void dpu_route_dp_clocks_off(struct dpu *dpu)
{
	void __iomem *ovlsys = dpu->ovlsys[0];
	void __iomem *disp = dpu->dispsys[0];
	u32 ovl_mask = OVLSYS_CG_OVL2 | OVLSYS_CG_DLO_ASYNC5;
	u32 disp0_mask = DISP_CG0_DLI_ASYNC2 | DISP_CG0_DP_INTF0;
	u32 disp2_mask = DISP_CG2_DP_CLK;

	if (dpu->dp_dual)
		disp0_mask |= DISP_CG0_DLI_ASYNC5 | DISP_CG0_MERGE0;

	if (!dpu->dsi_active) {
		ovl_mask |= OVLSYS_CG_MUTEX0 | OVLSYS_CG_SMI;
		disp0_mask |= DISP_CG0_MUTEX0;
		disp2_mask |= DISP_CG2_26M;
		writel(DISP_CG1_SMI, disp + DISP_CG1 + CG_SET);
	}

	writel(ovl_mask, ovlsys + OVLSYS_CG + CG_SET);
	writel(disp0_mask, disp + DISP_CG0 + CG_SET);
	writel(disp2_mask, disp + DISP_CG2 + CG_SET);

	if (dpu->dp_dual) {
		void __iomem *ovlsys1 = dpu->ovlsys[1];
		void __iomem *disp1 = dpu->dispsys[1];
		u32 ovl1_mask = OVLSYS_CG_OVL2 | OVLSYS_CG_DLO_ASYNC5;
		u32 disp1_0_mask = DISP_CG0_DLI_ASYNC2 | DISP_CG0_DLO_ASYNC1;

		if (!dpu->dsi_active) {
			ovl1_mask |= OVLSYS_CG_MUTEX0 | OVLSYS_CG_SMI;
			disp1_0_mask |= DISP_CG0_MUTEX0;
			writel(DISP_CG1_SMI, disp1 + DISP_CG1 + CG_SET);
			writel(DISP_CG2_26M, disp1 + DISP_CG2 + CG_SET);
		}
		writel(ovl1_mask, ovlsys1 + OVLSYS_CG + CG_SET);
		writel(disp1_0_mask, disp1 + DISP_CG0 + CG_SET);
	}
}

void dpu_route_dp_enable(struct dpu *dpu, const struct drm_display_mode *mode)
{
	void __iomem *ovlsys = dpu->ovlsys[0];
	void __iomem *disp = dpu->dispsys[0];
	unsigned int stripe = dpu->dp_dual ? mode->hdisplay / 2 : mode->hdisplay;
	u32 ovl_con;

	dpu_ovl_restore_defaults(dpu, dpu->ovl2);
	dpu_ovl_config(dpu->ovl2, stripe, mode->vdisplay);

	writel(OVLSYS_BYPASS_MUX_SHADOW_ALL, ovlsys + OVLSYS_BYPASS_MUX_SHADOW);
	ovl_con = readl(ovlsys + OVLSYS_OVL_CON) | OVL2_TO_BLEND_CROSSBAR2;
	writel(ovl_con, ovlsys + OVLSYS_OVL_CON);
	writel(0, ovlsys + OVL_BG_CROSSBAR2_MOUT_EN);
	writel(OVL2_TO_DLO_RELAY5, ovlsys + OVL_BLEND_CROSSBAR2_MOUT_EN);

	writel(DISP_BYPASS_MUX_SHADOW_ALL, disp + DISP_BYPASS_MUX_SHADOW);
	writel(DLI_RELAY2_TO_PQ_OUT_CROSSBAR4, disp + PQ_IN_CROSSBAR2_MOUT_EN);
	writel(PQ_IN_CROSSBAR3_TO_PANEL_COMP_OUT_CROSSBAR2,
	       disp + PQ_OUT_CROSSBAR4_MOUT_EN);
	writel(PQ_OUT_CROSSBAR2_TO_COMP_OUT_CB4,
	       disp + PANEL_COMP_OUT_CROSSBAR2_MOUT_EN);

	if (dpu->dp_dual) {
		void __iomem *ovlsys1 = dpu->ovlsys[1];
		void __iomem *disp1 = dpu->dispsys[1];
		void __iomem *merge = dpu->dp_merge;
		u32 half_size = stripe | (mode->vdisplay << 16);
		u32 full_size = mode->hdisplay | (mode->vdisplay << 16);

		/* Pipe 1 (right half): OVL6 -> DLO_ASYNC12 -> DLI_ASYNC8 -> DLO_ASYNC3 */
		dpu_ovl_restore_defaults(dpu, dpu->ovl6);
		dpu_ovl_config(dpu->ovl6, stripe, mode->vdisplay);

		writel(OVLSYS_BYPASS_MUX_SHADOW_ALL,
		       ovlsys1 + OVLSYS_BYPASS_MUX_SHADOW);
		ovl_con = readl(ovlsys1 + OVLSYS_OVL_CON) |
			  OVL2_TO_BLEND_CROSSBAR2;
		writel(ovl_con, ovlsys1 + OVLSYS_OVL_CON);
		writel(0, ovlsys1 + OVL_BG_CROSSBAR2_MOUT_EN);
		writel(OVL2_TO_DLO_RELAY5,
		       ovlsys1 + OVL_BLEND_CROSSBAR2_MOUT_EN);

		writel(DISP_BYPASS_MUX_SHADOW_ALL,
		       disp1 + DISP_BYPASS_MUX_SHADOW);
		writel(DLI_RELAY2_TO_PQ_OUT_CROSSBAR4,
		       disp1 + PQ_IN_CROSSBAR2_MOUT_EN);
		writel(PQ_IN_CROSSBAR3_TO_PANEL_COMP_OUT_CROSSBAR2,
		       disp1 + PQ_OUT_CROSSBAR4_MOUT_EN);
		writel(PQ_OUT_CROSSBAR2_TO_COMP_OUT_CB4,
		       disp1 + PANEL_COMP_OUT_CROSSBAR2_MOUT_EN);
		writel(PANEL_COMP_OUT_CB4_TO_MERGE_OUT_CB1,
		       disp1 + COMP_OUT_CROSSBAR4_MOUT_EN);
		writel(COMP_OUT_CROSSBAR1_TO_DLO_RELAY1,
		       disp1 + MERGE_OUT_CROSSBAR1_MOUT_EN);

		/* Pipe 0 + MERGE0 -> DP_INTF0 */
		writel(PANEL_COMP_OUT_CB4_TO_MERGE0_0,
		       disp + COMP_OUT_CROSSBAR4_MOUT_EN);
		writel(DLI_RELAY5_TO_MERGE0_1,
		       disp + COMP_OUT_CROSSBAR6_MOUT_EN);
		writel(0, disp + MERGE_OUT_CROSSBAR1_MOUT_EN);
		writel(MERGE0_0_TO_DP_INTF0,
		       disp + MERGE_OUT_CROSSBAR4_MOUT_EN);

		/* Configure and enable DISP_MERGE0 (1PI_2PO 2-in-1 merge). */
		writel(half_size, merge + VPP_MERGE_CFG_0);
		writel(half_size, merge + VPP_MERGE_CFG_1);
		writel(full_size, merge + VPP_MERGE_CFG_4);
		writel(0x12, merge + VPP_MERGE_CFG_12);
		writel(half_size, merge + VPP_MERGE_CFG_24);
		writel(half_size, merge + VPP_MERGE_CFG_25);
		writel(half_size, merge + VPP_MERGE_CFG_26);
		writel(half_size, merge + VPP_MERGE_CFG_27);
		writel(1, merge + VPP_MERGE_ENABLE);

		writel(OVLSYS_MOD_OVL2 | OVLSYS_MOD_DLO_ASYNC5,
		       ovlsys + MUTEX1_MOD0);
		writel(0, ovlsys + MUTEX1_MOD1);
		writel(MUTEX_SOF_LINK(3), ovlsys + MUTEX1_SOF);
		writel(1, ovlsys + MUTEX1_EN);

		writel(OVLSYS_MOD_OVL2 | OVLSYS_MOD_DLO_ASYNC5,
		       ovlsys1 + MUTEX1_MOD0);
		writel(0, ovlsys1 + MUTEX1_MOD1);
		writel(MUTEX_SOF_LINK(3), ovlsys1 + MUTEX1_SOF);
		writel(1, ovlsys1 + MUTEX1_EN);

		writel(DISP_MOD_DLI_ASYNC2 | DISP_MOD_DLO_ASYNC1,
		       disp1 + MUTEX1_MOD0);
		writel(0, disp1 + MUTEX1_MOD1);
		writel(MUTEX_SOF_LINK(4), disp1 + MUTEX1_SOF);
		writel(1, disp1 + MUTEX1_EN);

		writel(DISP_MOD_DLI_ASYNC2 | DISP_MOD_DLI_ASYNC5 |
		       DISP_MOD_MERGE0 | DISP_MOD_DP_INTF0,
		       disp + MUTEX1_MOD0);
		writel(0, disp + MUTEX1_MOD1);
		writel(MUTEX_SOF_LINK(2), disp + MUTEX1_SOF);
		writel(1, disp + MUTEX1_EN);
		return;
	}

	writel(PANEL_COMP_OUT_CB4_TO_MERGE_OUT_CB1,
	       disp + COMP_OUT_CROSSBAR4_MOUT_EN);
	writel(0, disp + COMP_OUT_CROSSBAR6_MOUT_EN);
	writel(0, disp + MERGE_OUT_CROSSBAR4_MOUT_EN);
	writel(COMP_OUT_CROSSBAR1_TO_DP_INTF0,
	       disp + MERGE_OUT_CROSSBAR1_MOUT_EN);

	writel(OVLSYS_MOD_OVL2 | OVLSYS_MOD_DLO_ASYNC5, ovlsys + MUTEX1_MOD0);
	writel(0, ovlsys + MUTEX1_MOD1);
	writel(MUTEX_SOF_LINK(3), ovlsys + MUTEX1_SOF);
	writel(1, ovlsys + MUTEX1_EN);

	writel(DISP_MOD_DLI_ASYNC2 | DISP_MOD_DP_INTF0, disp + MUTEX1_MOD0);
	writel(0, disp + MUTEX1_MOD1);
	writel(MUTEX_SOF_LINK(2), disp + MUTEX1_SOF);
	writel(1, disp + MUTEX1_EN);
}

void dpu_route_dp_disable(struct dpu *dpu)
{
	void __iomem *ovlsys = dpu->ovlsys[0];
	void __iomem *disp = dpu->dispsys[0];

	writel(0, disp + MUTEX1_EN);
	writel(0, ovlsys + MUTEX1_EN);

	if (dpu->dp_dual) {
		void __iomem *ovlsys1 = dpu->ovlsys[1];
		void __iomem *disp1 = dpu->dispsys[1];

		writel(0, disp1 + MUTEX1_EN);
		writel(0, ovlsys1 + MUTEX1_EN);
		writel(0, dpu->dp_merge + VPP_MERGE_ENABLE);

		writel(0, disp + MERGE_OUT_CROSSBAR4_MOUT_EN);
		writel(0, disp + COMP_OUT_CROSSBAR6_MOUT_EN);
		writel(0, disp1 + MERGE_OUT_CROSSBAR1_MOUT_EN);
		writel(0, disp1 + COMP_OUT_CROSSBAR4_MOUT_EN);
		writel(0, disp1 + PANEL_COMP_OUT_CROSSBAR2_MOUT_EN);
		writel(0, disp1 + PQ_OUT_CROSSBAR4_MOUT_EN);
		writel(0, disp1 + PQ_IN_CROSSBAR2_MOUT_EN);

		writel(0, ovlsys1 + OVL_BLEND_CROSSBAR2_MOUT_EN);
		writel(readl(ovlsys1 + OVLSYS_OVL_CON) &
		       ~OVL2_TO_BLEND_CROSSBAR2,
		       ovlsys1 + OVLSYS_OVL_CON);
	}

	writel(0, disp + MERGE_OUT_CROSSBAR1_MOUT_EN);
	writel(0, disp + COMP_OUT_CROSSBAR4_MOUT_EN);
	writel(0, disp + PANEL_COMP_OUT_CROSSBAR2_MOUT_EN);
	writel(0, disp + PQ_OUT_CROSSBAR4_MOUT_EN);
	writel(0, disp + PQ_IN_CROSSBAR2_MOUT_EN);

	writel(0, ovlsys + OVL_BLEND_CROSSBAR2_MOUT_EN);
	writel(readl(ovlsys + OVLSYS_OVL_CON) & ~OVL2_TO_BLEND_CROSSBAR2,
	       ovlsys + OVLSYS_OVL_CON);
}
