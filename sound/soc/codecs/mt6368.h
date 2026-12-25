/* SPDX-License-Identifier: GPL-2.0 */
/*
 * MediaTek MT6368 PMIC audio codec interface
 */

#ifndef _MT6368_H_
#define _MT6368_H_

struct snd_soc_component;

#define MT6368_MTKAIF_PROTOCOL_1		0
#define MT6368_MTKAIF_PROTOCOL_2		1
#define MT6368_MTKAIF_PROTOCOL_2_CLK_P2		2

int mt6368_set_mtkaif_protocol(struct snd_soc_component *cmpnt,
			       int mtkaif_protocol);
void mt6368_mtkaif_calibration_enable(struct snd_soc_component *cmpnt);
void mt6368_mtkaif_calibration_disable(struct snd_soc_component *cmpnt);
void mt6368_set_mtkaif_calibration_phase(struct snd_soc_component *cmpnt,
					 int phase_1, int phase_2, int phase_3);

#endif
