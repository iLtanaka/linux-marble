/* SPDX-License-Identifier: GPL-2.0 */
/*
 * MediaTek MT6897 AFE register definitions
 */

#ifndef _MT6897_REG_H_
#define _MT6897_REG_H_

/* AFE top clock gates (0 = ungated, 1 = gated) */
#define AUDIO_TOP_CON0				0x0000
#define AUDIO_TOP_CON1				0x0004
#define AUDIO_TOP_CON2				0x0008
#define AUDIO_TOP_CON3				0x000c
#define AUDIO_TOP_CON4				0x0010
#define AUDIO_ENGEN_CON0			0x0014
#define AFE_APLL1_TUNER_CFG			0x0030
#define AFE_APLL2_TUNER_CFG			0x0038
#define AUDIO_ENGEN_CON0_MON			0x007c

#define AUDIO_26M_EN_ON				BIT(0)
#define AUDIO_APLL1_EN_ON			BIT(2)
#define AUDIO_APLL2_EN_ON			BIT(3)

/* IRQ control */
#define AFE_IRQ_MCU_EN				0x0100
#define AFE_IRQ_MCU_STATUS			0x0120
#define AFE_IRQ_MCU_CLR				0x0128
#define AFE_CUSTOM_IRQ_MCU_CLR			0x0130
#define AFE_IRQ0_MCU_CFG0			0x0140
#define AFE_IRQ0_MCU_CFG1			0x0144
#define AFE_IRQ1_MCU_CFG0			0x0148
#define AFE_IRQ1_MCU_CFG1			0x014c
#define AFE_IRQ13_MCU_CFG0			0x01a8
#define AFE_IRQ13_MCU_CFG1			0x01ac

#define AFE_IRQ_MCU_ON_SFT			0
#define AFE_IRQ_MCU_FS_SFT			4
#define AFE_IRQ_MCU_FS_MASK			0x1f
#define AFE_IRQ_CNT_SFT				0
#define AFE_IRQ_CNT_MASK			0xffffff

/* ADDA UL0 & MTKAIF0 */
#define AFE_ADDA_UL0_SRC_CON0			0x0bd0
#define AFE_ADDA_UL0_SRC_CON1			0x0bd4
#define AFE_ADDA_UL0_IIR_COEF_02_01		0x0bec
#define AFE_ADDA_UL0_IIR_COEF_04_03		0x0bf0
#define AFE_ADDA_UL0_IIR_COEF_06_05		0x0bf4
#define AFE_ADDA_UL0_IIR_COEF_08_07		0x0bf8
#define AFE_ADDA_UL0_IIR_COEF_10_09		0x0bfc

#define UL_SRC_ON_TMP_CTL			BIT(0)
#define UL_IIRMODE_CTL_SFT			7
#define UL_IIR_ON_TMP_CTL			BIT(10)
#define UL_VOICE_MODE_SFT			17

#define AFE_MTKAIF0_CFG0			0x1190
#define AFE_MTKAIF0_TX_CFG0			0x1194
#define AFE_MTKAIF0_RX_CFG0			0x1198
#define AFE_MTKAIF0_RX_CFG1			0x119c
#define AFE_MTKAIF0_RX_CFG2			0x11a0
#define AFE_AUD_PAD_TOP_CFG0			0x1204

#define RG_MTKAIF0_RXIF_PROTOCOL2		BIT(16)
#define RG_MTKAIF0_RXIF_CLKINV			BIT(31)
#define RG_MTKAIF0_RXIF_DELAY_DATA_SFT		8
#define RG_MTKAIF0_RXIF_DELAY_DATA_MASK		(0x1 << 8)
#define RG_MTKAIF0_RXIF_DELAY_CYCLE_SFT		12
#define RG_MTKAIF0_RXIF_DELAY_CYCLE_MASK	(0xf << 12)

/* ETDM IN4 / OUT4 */
#define ETDM_IN4_CON0				0x13c0
#define ETDM_IN4_CON1				0x13c4
#define ETDM_IN4_CON2				0x13c8
#define ETDM_IN4_CON3				0x13cc
#define ETDM_IN4_CON4				0x13d0
#define ETDM_IN4_CON8				0x13e0
#define ETDM_IN4_CON9				0x13e4

#define ETDM_OUT4_CON0				0x1540
#define ETDM_OUT4_CON1				0x1544
#define ETDM_OUT4_CON4				0x1550
#define ETDM_4_7_COWORK_CON0			0x15e0

#define ETDM_IN_EN				BIT(0)
#define ETDM_IN_SYNC_MODE_SFT			1
#define ETDM_IN_SYNC_MODE_MASK			(0x1 << 1)
#define ETDM_IN_FMT_SFT				6
#define ETDM_IN_FMT_MASK			(0x7 << 6)
#define ETDM_IN_BIT_LEN_SFT			11
#define ETDM_IN_BIT_LEN_MASK			(0x1f << 11)
#define ETDM_IN_WORD_LEN_SFT			16
#define ETDM_IN_WORD_LEN_MASK			(0x1f << 16)
#define ETDM_IN_CH_NUM_SFT			23
#define ETDM_IN_CH_NUM_MASK			(0x1f << 23)
#define ETDM_IN_RELATCH_DOM_SFT			28
#define ETDM_IN_RELATCH_DOM_MASK		(0x7 << 28)

#define ETDM_IN_INIT_CNT_SFT			0
#define ETDM_IN_INIT_CNT_MASK			(0x1f << 0)
#define ETDM_IN_INIT_PT_SFT			5
#define ETDM_IN_INIT_PT_MASK			(0x1f << 5)
#define ETDM_IN_LRCK_RST			BIT(15)

#define ETDM_IN_CLK_SRC_SFT			10
#define ETDM_IN_CLK_SRC_MASK			(0x7 << 10)
#define ETDM_IN_CK_EN_AUTO			BIT(14)
#define ETDM_IN_MULTI_IP_MODE			BIT(31)

#define ETDM_IN_FS_TIMING_SFT			26
#define ETDM_IN_FS_TIMING_MASK			(0x1f << 26)
#define ETDM_IN_RELATCH_1X_SFT			20
#define ETDM_IN_RELATCH_1X_MASK			(0x1f << 20)

#define ETDM_IN_AFIFO_MODE_MASK			0x1f
#define ETDM_IN_USE_AFIFO			BIT(8)
#define ETDM_IN_OUT2LATCH_SFT			10
#define ETDM_IN_OUT2LATCH_MASK			(0x1f << 10)

#define ETDM_OUT_EN				BIT(0)
#define ETDM_OUT_SYNC_MODE_SFT			1
#define ETDM_OUT_SYNC_MODE_MASK			(0x1 << 1)
#define ETDM_OUT_FMT_SFT			6
#define ETDM_OUT_FMT_MASK			(0x7 << 6)
#define ETDM_OUT_BIT_LEN_SFT			11
#define ETDM_OUT_BIT_LEN_MASK			(0x1f << 11)
#define ETDM_OUT_WORD_LEN_SFT			16
#define ETDM_OUT_WORD_LEN_MASK			(0x1f << 16)
#define ETDM_OUT_CH_NUM_SFT			23
#define ETDM_OUT_CH_NUM_MASK			(0x1f << 23)
#define ETDM_OUT_RELATCH_DOM_SFT		28
#define ETDM_OUT_RELATCH_DOM_MASK		(0x7 << 28)

#define ETDM_OUT_INIT_CNT_SFT			0
#define ETDM_OUT_INIT_CNT_MASK			(0x1f << 0)
#define ETDM_OUT_INIT_PT_SFT			5
#define ETDM_OUT_INIT_PT_MASK			(0x1f << 5)
#define ETDM_OUT_LRCK_RST			BIT(15)

#define ETDM_OUT_FS_TIMING_SFT			0
#define ETDM_OUT_FS_TIMING_MASK			(0x1f << 0)
#define ETDM_OUT_CLK_SRC_SFT			6
#define ETDM_OUT_CLK_SRC_MASK			(0x7 << 6)
#define ETDM_OUT_RELATCH_EN_SFT			24
#define ETDM_OUT_RELATCH_EN_MASK		(0x1f << 24)

#define ETDM_OUT4_SLAVE_SEL_SFT			8
#define ETDM_OUT4_SLAVE_SEL_MASK		(0xf << 8)
#define ETDM_IN4_SLAVE_SEL_SFT			24
#define ETDM_IN4_SLAVE_SEL_MASK			(0xf << 24)

/* Interconnection crossbar */
#define AFE_CONN018_0				0x22c0
#define AFE_CONN019_0				0x22e0
#define AFE_CONN116_1				0x2f04
#define AFE_CONN117_1				0x2f24
#define AFE_CONN118_1				0x2f44
#define AFE_CONN119_1				0x2f64

#define I_ADDA_UL_CH1				16
#define I_ADDA_UL_CH2				17
#define I_DL0_CH1				0
#define I_DL0_CH2				1

#define AFE_CONN_24BIT_0			0x4100
#define AFE_CONN_24BIT_1			0x4104
#define AFE_CONN_24BIT_2			0x4108
#define AFE_CONN_24BIT_3			0x410c

#define AFE_CBIP_CFG0				0x4380
#define AFE_MEMIF_CON0				0x4400
#define CPU_HD_ALIGN_MASK			BIT(1)

/* MEMIF DL0 */
#define AFE_DL0_BASE_MSB			0x4440
#define AFE_DL0_BASE				0x4444
#define AFE_DL0_CUR_MSB				0x4448
#define AFE_DL0_CUR				0x444c
#define AFE_DL0_END_MSB				0x4450
#define AFE_DL0_END				0x4454
#define AFE_DL0_CON0				0x4460

#define DL0_HD_MODE_SFT				0
#define DL0_HALIGN_SFT				2
#define DL0_MONO_SFT				4
#define DL0_PBUF_SIZE_SFT			5
#define DL0_PBUF_SIZE_MASK			0x3
#define DL0_SEL_FS_SFT				8
#define DL0_SEL_FS_MASK				0x1f
#define DL0_MINLEN_SFT				20
#define DL0_MINLEN_MASK				0xf
#define DL0_ON_SFT				28

/* MEMIF VUL0 */
#define AFE_VUL0_BASE_MSB			0x4d60
#define AFE_VUL0_BASE				0x4d64
#define AFE_VUL0_CUR_MSB			0x4d68
#define AFE_VUL0_CUR				0x4d6c
#define AFE_VUL0_END_MSB			0x4d70
#define AFE_VUL0_END				0x4d74
#define AFE_VUL0_CON0				0x4d80

#define VUL0_HD_MODE_SFT			0
#define VUL0_HALIGN_SFT				2
#define VUL0_MONO_SFT				4
#define VUL0_SEL_FS_SFT				8
#define VUL0_SEL_FS_MASK			0x1f
#define VUL0_ON_SFT				28

/* External syscon clock registers */
#define PERICFG_AO_PERAO2_CLR			0x0038
#define PERICFG_AO_AUDIO_CLKS_MASK		0x0007

#define TOPCKGEN_CKSYS_AUD_TOP_CFG		0x032c
#define TOPCKGEN_CKSYS_AUD_TOP_MON		0x0330

#define APMIXED_APLL1_CON0			0x0328
#define APMIXED_APLL1_CON1			0x032c
#define APMIXED_APLL1_CON2			0x0330
#define APMIXED_APLL1_CON3			0x0334
#define APMIXED_APLL1_CON4			0x0338
#define APMIXED_APLL2_CON0			0x033c
#define APMIXED_APLL2_CON1			0x0340
#define APMIXED_APLL2_CON2			0x0344
#define APMIXED_APLL2_CON3			0x0348
#define APMIXED_APLL2_CON4			0x034c

#endif
