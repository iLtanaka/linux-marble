/* SPDX-License-Identifier: GPL-2.0 */
/*
 * MediaTek MT6897 AFE common definitions
 */

#ifndef _MT6897_AFE_COMMON_H_
#define _MT6897_AFE_COMMON_H_

#include <linux/mutex.h>
#include <linux/pinctrl/consumer.h>
#include <linux/regmap.h>
#include "../common/mtk-base-afe.h"

enum {
	MT6897_MEMIF_DL0,
	MT6897_MEMIF_VUL0,
	MT6897_MEMIF_NUM,
	MT6897_DAI_I2S_OUT4 = MT6897_MEMIF_NUM,
	MT6897_DAI_ADDA,
	MT6897_DAI_NUM,
};

enum {
	MT6897_IRQ_0,
	MT6897_IRQ_13,
	MT6897_IRQ_NUM,
};

struct mt6897_afe_private {
	struct regmap *topckgen;
	struct regmap *apmixedsys;
	struct regmap *pericfg_ao;

	struct pinctrl *pinctrl;
	struct pinctrl_state *pinctrl_off;
	struct pinctrl_state *pinctrl_i2s4;
	struct pinctrl_state *pinctrl_mtkaif;
	struct pinctrl_state *pinctrl_all;
	struct mutex pinctrl_lock;
	bool i2s4_pinctrl_on;
	bool mtkaif_pinctrl_on;

	struct mutex dram_lock;
	int dram_resource_counter;

	int mtkaif_protocol;
	int mtkaif_chosen_phase[3];
	int mtkaif_phase_cycle[3];

	unsigned int etdm_out4_fmt;
	unsigned int etdm_out4_ch_num;
};

int mt6897_afe_set_mtkaif_pinctrl(struct mtk_base_afe *afe, bool on);

#endif
