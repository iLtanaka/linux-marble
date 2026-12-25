/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef __IRIS_PLATFORM_ELIZA_H__
#define __IRIS_PLATFORM_ELIZA_H__

/*
 * Eliza's video core is a two-pipe VPU 3.3, and its video clock controller
 * sits on CX and MX: Eliza has no MMCX or MXC.
 */
static const char * const eliza_opp_pd_table[] = { "cx", "mx" };

static struct platform_inst_caps platform_inst_cap_eliza = {
	.min_frame_width = 96,
	.max_frame_width = 4096,
	.min_frame_height = 96,
	.max_frame_height = 4096,
	.max_mbpf = (4096 * 2176) / 256,
	.mb_cycles_vpp = 200,
	.mb_cycles_fw = 326389,
	.mb_cycles_fw_vpp = 44156,
	.max_frame_rate = MAXIMUM_FPS,
	.max_operating_rate = MAXIMUM_FPS,
};

#endif
