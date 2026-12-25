/* SPDX-License-Identifier: GPL-2.0 */

#ifndef __AUDIOREACH_H__
#define __AUDIOREACH_H__
#include <linux/sizes.h>
#include <linux/types.h>
#include <linux/soc/qcom/apr.h>
#include <uapi/sound/snd_ar_tokens.h>
#include <sound/soc.h>
struct q6apm;
struct q6apm_graph;

/* Module IDs */
#define MODULE_ID_WR_SHARED_MEM_EP	0x07001000
#define MODULE_ID_RD_SHARED_MEM_EP	0x07001001
#define MODULE_ID_GAIN			0x07001002
#define MODULE_ID_PCM_CNV		0x07001003
#define MODULE_ID_PCM_ENC		0x07001004
#define MODULE_ID_PCM_DEC		0x07001005
#define MODULE_ID_SH_MEM_PULL_MODE	0x07001006
#define MODULE_ID_SH_MEM_PUSH_MODE	0x07001007
#define MODULE_ID_PLACEHOLDER_ENCODER	0x07001008
#define MODULE_ID_PLACEHOLDER_DECODER	0x07001009
#define MODULE_ID_I2S_SINK		0x0700100A
#define MODULE_ID_I2S_SOURCE		0x0700100B
#define MODULE_ID_TDM_SINK		0x0700100E
#define MODULE_ID_TDM_SOURCE		0x0700100F
#define MODULE_ID_SAL			0x07001010
#define MODULE_ID_SPLITTER		0x07001011
#define MODULE_ID_MFC			0x07001015
#define MODULE_ID_RESAMPLER		0x07001018
#define MODULE_ID_DATA_LOGGING		0x0700101A
#define MODULE_ID_AAC_DEC		0x0700101F
#define MODULE_ID_AUDIO_DAM_BUFFER	0x07001020
#define MODULE_ID_CODEC_DMA_SINK	0x07001023
#define MODULE_ID_CODEC_DMA_SOURCE	0x07001024
#define MODULE_ID_FLAC_DEC		0x0700102F
#define MODULE_ID_SMECNS_V2		0x07001031
#define MODULE_ID_MP3_DECODE		0x0700103B
#define MODULE_ID_GAPLESS		0x0700104D
#define MODULE_ID_DISPLAY_PORT_SINK	0x07001069
#define MODULE_ID_ACD			0x070010CC
#define MODULE_ID_STAGE1_PDK		0x070010D2
#define MODULE_ID_HWAAD			0x070010E1
#define MODULE_ID_SPEAKER_PROTECTION	0x070010E2
#define MODULE_ID_SPEAKER_PROTECTION_VI	0x070010E3
#define MODULE_ID_OPUS_DEC		0x07001174
#define MODULE_ID_AUDIO_IF_SINK		0x0700117C
#define MODULE_ID_AUDIO_IF_SOURCE	0x0700117D

#define APM_CMD_GET_SPF_STATE		0x01001021
#define APM_CMD_RSP_GET_SPF_STATE	0x02001007

/* Audio Module Data Base (AMDB) service, at AMDB_MODULE_INSTANCE_ID */
#define AMDB_CMD_REGISTER_MODULES	0x0100101E
#define AMDB_MODULE_REG_STRUCT_V1	1
#define AMDB_INTERFACE_TYPE_CAPI	2
#define AMDB_INTERFACE_VERSION_CAPI_V3	3

/**
 * struct amdb_module_registration - AMDB_CMD_REGISTER_MODULES payload header
 * @proc_domain: processor domain the modules run in (APM_PROC_DOMAIN_ID_*)
 * @num_modules: number of struct amdb_module_reg_info records that follow
 * @struct_version: AMDB_MODULE_REG_STRUCT_V1
 */
struct amdb_module_registration {
	u32 proc_domain;
	u32 num_modules;
	u32 struct_version;
} __packed;

/**
 * struct amdb_module_reg_info - one CAPI v3 module of AMDB_CMD_REGISTER_MODULES
 * @interface_type: AMDB_INTERFACE_TYPE_CAPI
 * @interface_version: AMDB_INTERFACE_VERSION_CAPI_V3
 * @module_type: AMDB module type (2: generic)
 * @module_id: module ID the graphs name
 * @file_name_len: bytes of shared object file name that follow
 * @tag_len: bytes of entry point tag that follow the file name
 * @error_code: written by the DSP for out-of-band payloads only
 *
 * Followed by the file name, the tag and padding to 4 bytes.
 */
struct amdb_module_reg_info {
	u16 interface_type;
	u16 interface_version;
	u32 module_type;
	u32 module_id;
	u16 file_name_len;
	u16 tag_len;
	u32 error_code;
} __packed;

#define APM_MODULE_INSTANCE_ID		0x00000001
#define PRM_MODULE_INSTANCE_ID		0x00000002
#define AMDB_MODULE_INSTANCE_ID		0x00000003
#define VCPM_MODULE_INSTANCE_ID		0x00000004
#define AR_MODULE_INSTANCE_ID_START	0x00006000
#define AR_MODULE_INSTANCE_ID_END	0x00007000
#define AR_MODULE_DYNAMIC_INSTANCE_ID_START	0x00007000
#define AR_MODULE_DYNAMIC_INSTANCE_ID_END	0x00008000
#define AR_CONT_INSTANCE_ID_START	0x00005000
#define AR_CONT_INSTANCE_ID_END		0x00006000
#define AR_SG_INSTANCE_ID_START		0x00004000

#define APM_CMD_GRAPH_OPEN			0x01001000
#define APM_CMD_GRAPH_PREPARE			0x01001001
#define APM_CMD_GRAPH_START			0x01001002
#define APM_CMD_GRAPH_STOP			0x01001003
#define APM_CMD_GRAPH_CLOSE			0x01001004
#define APM_CMD_GRAPH_FLUSH			0x01001005
#define APM_CMD_SET_CFG				0x01001006
#define APM_CMD_GET_CFG				0x01001007
#define APM_CMD_REGISTER_CFG			0x01001008
#define APM_CMD_DEREGISTER_CFG			0x01001009
#define APM_CMD_SHARED_MEM_MAP_REGIONS		0x0100100C
#define APM_CMD_SHARED_MEM_UNMAP_REGIONS	0x0100100D
#define APM_CMD_REGISTER_MODULE_EVENTS		0x0100100E
#define APM_EVENT_MODULE_TO_CLIENT              0x03001000
#define APM_CMD_RSP_SHARED_MEM_MAP_REGIONS	0x02001001
#define APM_MMAP_TOKEN_GID_MASK			GENMASK(15, 0)
#define APM_MMAP_TOKEN_MAP_TYPE_POS_BUF		BIT(16)
#define APM_MMAP_TOKEN_MAP_TYPE_SHIFT		16
#define APM_CMD_RSP_GET_CFG			0x02001000
#define APM_CMD_CLOSE_ALL			0x01001013
#define APM_CMD_REGISTER_SHARED_CFG		0x0100100A
#define EVENT_ID_SH_MEM_PULL_PUSH_MODE_WATERMARK	0x0800101C
#define PARAM_ID_DETECTION_ENGINE_CONFIG		0x08001049
#define PARAM_ID_DETECTION_ENGINE_SOUND_MODEL		0x0800104C
#define PARAM_ID_AUDIO_DAM_INPUT_PORTS_CFG		0x08001058
#define PARAM_ID_AUDIO_DAM_OUTPUT_PORTS_CFG		0x08001059
#define PARAM_ID_AUDIO_DAM_DOWNSTREAM_SETUP_DURATION	0x0800105A
#define PARAM_ID_AUDIO_DAM_CTRL_TO_DATA_PORT_MAP	0x0800105B
#define PARAM_ID_MLA_ENABLE				0x080011DF
#define PARAM_ID_DETECTION_ENGINE_REGISTER_MULTI_SOUND_MODEL	0x0800124E
#define PARAM_ID_ACD_STATIC_CFG				0x0800133B
#define PARAM_ID_ACD_AMBIENCE_DYNAMIC_CFG		0x0800133C
#define EVENT_ID_ACD_DETECTION_EVENT			0x0800133D
#define PARAM_ID_SILENCE_DETECTION			0x08001AC2
#define EVENT_ID_SILENCE_DETECTION			0x08001AC3

struct param_id_silence_detection_t {
	u32 enable_detection;
	u32 detection_duration_ms;
} __packed;

struct event_cfg_silence_detection_status_t {
	u32 status_ch_mask;
} __packed;

struct event_cfg_silence_detection_t {
	u32 num_32_channel_group;
	struct event_cfg_silence_detection_status_t detections[];
} __packed;

/**
 * struct event_cfg_sh_mem_pull_push_mode_watermark_t - Watermark config
 * @num_water_mark_levels: Number of watermark levels.
 * @level: Watermark levels.
 *
 * If @num_water_mark_levels is zero, no watermark levels are specified
 * and watermark events are not supported.
 */
struct event_cfg_sh_mem_pull_push_mode_watermark_t {
	uint32_t num_water_mark_levels;
	uint32_t level[];
} __packed;

/**
 * struct apm_module_register_events - Register or unregister module events
 * @module_instance_id: Module instance identifier.
 * @event_id: Module event identifier.
 * @is_register: 1 to register the event, 0 to unregister it.
 * @error_code: Error code for out-of-band command mode.
 * @event_config_payload_size: Event configuration payload size in bytes.
 * @reserved: Reserved for alignment; must be zero.
 */
struct apm_module_register_events {
	uint32_t module_instance_id;
	uint32_t event_id;
	uint32_t is_register;
	uint32_t error_code;
	uint32_t event_config_payload_size;
	uint32_t reserved;
} __packed;

/**
 * struct apm_module_event - Module event descriptor
 * @event_id: Module event identifier.
 * @event_payload_size: Event payload size in bytes.
 */
struct apm_module_event {
	uint32_t event_id;
	uint32_t event_payload_size;
} __packed;

#define APM_MEMORY_MAP_SHMEM8_4K_POOL		3

struct apm_cmd_shared_mem_map_regions {
	uint16_t mem_pool_id;
	uint16_t num_regions;
	uint32_t property_flag;
} __packed;

struct apm_shared_map_region_payload {
	uint32_t shm_addr_lsw;
	uint32_t shm_addr_msw;
	uint32_t mem_size_bytes;
} __packed;

struct apm_cmd_shared_mem_unmap_regions {
	uint32_t mem_map_handle;
} __packed;

struct apm_cmd_rsp_shared_mem_map_regions {
	uint32_t mem_map_handle;
} __packed;

/* APM module */
#define APM_PARAM_ID_SUB_GRAPH_LIST		0x08001005

#define APM_PARAM_ID_MODULE_LIST		0x08001002

struct apm_param_id_modules_list {
	uint32_t num_modules_list;
} __packed;

#define APM_PARAM_ID_MODULE_PROP		0x08001003

struct apm_param_id_module_prop {
	uint32_t num_modules_prop_cfg;
} __packed;

struct apm_module_prop_cfg {
	uint32_t instance_id;
	uint32_t num_props;
} __packed;

#define APM_PARAM_ID_MODULE_CONN		0x08001004
#define APM_PARAM_ID_MODULE_CTRL_LINK_CFG	0x08001061
#define APM_MODULE_PROP_ID_CTRL_LINK_INTENT_LIST	0x08001062

struct apm_param_id_module_conn {
	uint32_t num_connections;
} __packed;

struct apm_module_conn_obj {
	uint32_t src_mod_inst_id;
	uint32_t src_mod_op_port_id;
	uint32_t dst_mod_inst_id;
	uint32_t dst_mod_ip_port_id;
} __packed;

#define APM_PARAM_ID_GAIN			0x08001006

struct param_id_gain_cfg {
	uint16_t gain;
	uint16_t reserved;
} __packed;

#define PARAM_ID_PCM_OUTPUT_FORMAT_CFG		0x08001008

struct param_id_pcm_output_format_cfg {
	uint32_t data_format;
	uint32_t fmt_id;
	uint32_t payload_size;
} __packed;

struct payload_pcm_output_format_cfg {
	uint16_t bit_width;
	uint16_t alignment;
	uint16_t bits_per_sample;
	uint16_t q_factor;
	uint16_t endianness;
	uint16_t interleaved;
	uint16_t reserved;
	uint16_t num_channels;
	uint8_t channel_mapping[];
} __packed;

#define PARAM_ID_ENC_BITRATE			0x08001052

struct param_id_enc_bitrate_param {
	uint32_t bitrate;
} __packed;

#define DATA_FORMAT_FIXED_POINT		1
#define DATA_FORMAT_GENERIC_COMPRESSED	5
#define DATA_FORMAT_RAW_COMPRESSED	6
#define PCM_LSB_ALIGNED			1
#define PCM_MSB_ALIGNED			2
#define PCM_LITTLE_ENDIAN		1
#define PCM_BIT_ENDIAN			2

#define MEDIA_FMT_ID_PCM	0x09001000
#define MEDIA_FMT_ID_MP3	0x09001009
#define SAMPLE_RATE_48K		48000
#define BIT_WIDTH_16		16

#define APM_PARAM_ID_PROP_PORT_INFO		0x08001015

struct apm_modules_prop_info {
	uint32_t max_ip_port;
	uint32_t max_op_port;
} __packed;

/* Shared memory module */
#define DATA_CMD_WR_SH_MEM_EP_DATA_BUFFER	0x04001000
#define WR_SH_MEM_EP_TIMESTAMP_VALID_FLAG	BIT(31)
#define WR_SH_MEM_EP_LAST_BUFFER_FLAG		BIT(30)
#define WR_SH_MEM_EP_TS_CONTINUE_FLAG		BIT(29)
#define WR_SH_MEM_EP_EOF_FLAG			BIT(4)

struct apm_data_cmd_wr_sh_mem_ep_data_buffer {
	uint32_t buf_addr_lsw;
	uint32_t buf_addr_msw;
	uint32_t mem_map_handle;
	uint32_t buf_size;
	uint32_t timestamp_lsw;
	uint32_t timestamp_msw;
	uint32_t flags;
} __packed;

#define DATA_CMD_WR_SH_MEM_EP_DATA_BUFFER_V2	0x0400100A

struct apm_data_cmd_wr_sh_mem_ep_data_buffer_v2 {
	uint32_t buf_addr_lsw;
	uint32_t buf_addr_msw;
	uint32_t mem_map_handle;
	uint32_t buf_size;
	uint32_t timestamp_lsw;
	uint32_t timestamp_msw;
	uint32_t flags;
	uint32_t md_addr_lsw;
	uint32_t md_addr_msw;
	uint32_t md_map_handle;
	uint32_t md_buf_size;
} __packed;

#define DATA_CMD_RSP_WR_SH_MEM_EP_DATA_BUFFER_DONE	0x05001000

struct data_cmd_rsp_wr_sh_mem_ep_data_buffer_done {
	uint32_t buf_addr_lsw;
	uint32_t buf_addr_msw;
	uint32_t mem_map_handle;
	uint32_t status;

} __packed;

#define DATA_CMD_RSP_WR_SH_MEM_EP_DATA_BUFFER_DONE_V2	0x05001004

struct data_cmd_rsp_wr_sh_mem_ep_data_buffer_done_v2 {
	uint32_t buf_addr_lsw;
	uint32_t buf_addr_msw;
	uint32_t mem_map_handle;
	uint32_t status;
	uint32_t md_buf_addr_lsw;
	uint32_t md_buf_addr_msw;
	uint32_t md_mem_map_handle;
	uint32_t md_status;
} __packed;

#define PARAM_ID_MEDIA_FORMAT				0x0800100C
#define DATA_CMD_WR_SH_MEM_EP_MEDIA_FORMAT		0x04001001

struct apm_media_format {
	uint32_t data_format;
	uint32_t fmt_id;
	uint32_t payload_size;
} __packed;

#define MEDIA_FMT_ID_FLAC	0x09001004

struct payload_media_fmt_flac_t {
	uint16_t num_channels;
	uint16_t sample_size;
	uint16_t min_blk_size;
	uint16_t max_blk_size;
	uint32_t sample_rate;
	uint32_t min_frame_size;
	uint32_t max_frame_size;
} __packed;

#define MEDIA_FMT_ID_AAC	0x09001001

struct payload_media_fmt_aac_t {
	uint16_t aac_fmt_flag;
	uint16_t audio_obj_type;
	uint16_t num_channels;
	uint16_t total_size_of_PCE_bits;
	uint32_t sample_rate;
} __packed;

#define MEDIA_FMT_ID_OPUS	0x09001039
struct payload_media_fmt_opus_t {
	uint16_t bitstream_format;
	uint16_t payload_type;
	uint8_t version;
	uint8_t num_channels;
	uint16_t pre_skip;
	uint32_t sample_rate;
	uint16_t output_gain;
	uint8_t mapping_family;
	uint8_t stream_count;
	uint8_t coupled_count;
	uint8_t channel_mapping[8];
	uint8_t reserved[3];
} __packed;

#define DATA_CMD_WR_SH_MEM_EP_EOS			0x04001002
#define WR_SH_MEM_EP_EOS_POLICY_LAST	1
#define WR_SH_MEM_EP_EOS_POLICY_EACH	2

struct data_cmd_wr_sh_mem_ep_eos {
	uint32_t policy;

} __packed;

#define DATA_CMD_RD_SH_MEM_EP_DATA_BUFFER		0x04001003

struct data_cmd_rd_sh_mem_ep_data_buffer {
	uint32_t buf_addr_lsw;
	uint32_t buf_addr_msw;
	uint32_t mem_map_handle;
	uint32_t buf_size;
} __packed;

#define DATA_CMD_RSP_RD_SH_MEM_EP_DATA_BUFFER		0x05001002

struct data_cmd_rsp_rd_sh_mem_ep_data_buffer_done {
	uint32_t status;
	uint32_t buf_addr_lsw;
	uint32_t buf_addr_msw;
	uint32_t mem_map_handle;
	uint32_t data_size;
	uint32_t offset;
	uint32_t timestamp_lsw;
	uint32_t timestamp_msw;
	uint32_t flags;
	uint32_t num_frames;
} __packed;

#define DATA_CMD_RD_SH_MEM_EP_DATA_BUFFER_V2		0x0400100B

struct data_cmd_rd_sh_mem_ep_data_buffer_v2 {
	uint32_t buf_addr_lsw;
	uint32_t buf_addr_msw;
	uint32_t mem_map_handle;
	uint32_t buf_size;
	uint32_t md_buf_addr_lsw;
	uint32_t md_buf_addr_msw;
	uint32_t md_mem_map_handle;
	uint32_t md_buf_size;
} __packed;

#define DATA_CMD_RSP_RD_SH_MEM_EP_DATA_BUFFER_V2	0x05001005

struct data_cmd_rsp_rd_sh_mem_ep_data_buffer_done_v2 {
	uint32_t status;
	uint32_t buf_addr_lsw;
	uint32_t buf_addr_msw;
	uint32_t mem_map_handle;
	uint32_t data_size;
	uint32_t offset;
	uint32_t timestamp_lsw;
	uint32_t timestamp_msw;
	uint32_t flags;
	uint32_t num_frames;
	uint32_t md_buf_addr_lsw;
	uint32_t md_buf_addr_msw;
	uint32_t md_mem_map_handle;
	uint32_t md_status;
} __packed;

#define PARAM_ID_RD_SH_MEM_CFG				0x08001007

struct param_id_rd_sh_mem_cfg {
	uint32_t num_frames_per_buffer;
	uint32_t metadata_control_flags;

} __packed;

#define DATA_CMD_WR_SH_MEM_EP_EOS_RENDERED		0x05001001

struct data_cmd_wr_sh_mem_ep_eos_rendered {
	uint32_t module_instance_id;
	uint32_t render_status;
} __packed;

#define MODULE_ID_WR_SHARED_MEM_EP			0x07001000

struct apm_cmd_header {
	uint32_t payload_address_lsw;
	uint32_t payload_address_msw;
	uint32_t mem_map_handle;
	uint32_t payload_size;
} __packed;

#define APM_CMD_HDR_SIZE sizeof(struct apm_cmd_header)

struct apm_module_param_data  {
	uint32_t module_instance_id;
	uint32_t param_id;
	uint32_t param_size;
	uint32_t error_code;
} __packed;

#define APM_MODULE_PARAM_DATA_SIZE	sizeof(struct apm_module_param_data)

/*
 * Largest GPR packet sent in-band, headers included. The DSP receives GPR
 * packets into fixed pools (512 and 4096 bytes in the AudioReach engine's
 * example configuration) and the GLINK transmit path does not wait for a
 * larger intent, so a longer parameter list is split between packets.
 */
#define AR_INBAND_PKT_MAX_SIZE		4096

struct apm_module_param_shared_data  {
	uint32_t param_id;
	uint32_t param_size;
} __packed;

struct apm_prop_data {
	uint32_t prop_id;
	uint32_t prop_size;
} __packed;

/* Sub-Graph Properties */
#define APM_PARAM_ID_SUB_GRAPH_CONFIG	0x08001001

struct apm_param_id_sub_graph_cfg {
	uint32_t num_sub_graphs;
} __packed;

struct apm_sub_graph_cfg {
	uint32_t sub_graph_id;
	uint32_t num_sub_graph_prop;
} __packed;

#define APM_SUB_GRAPH_PROP_ID_PERF_MODE		0x0800100E

struct apm_sg_prop_id_perf_mode {
	uint32_t perf_mode;
} __packed;

#define APM_SG_PROP_ID_PERF_MODE_SIZE	4

#define APM_SUB_GRAPH_PROP_ID_DIRECTION	0x0800100F

struct apm_sg_prop_id_direction {
	uint32_t direction;
} __packed;

#define APM_SG_PROP_ID_DIR_SIZE		4

#define APM_SUB_GRAPH_PROP_ID_SCENARIO_ID	0x08001010
#define APM_SUB_GRAPH_SID_AUDIO_PLAYBACK	0x1
#define APM_SUB_GRAPH_SID_AUDIO_RECORD		0x2
#define APM_SUB_GRAPH_SID_AUDIO_VOICE_CALL	0x3
#define APM_SUB_GRAPH_PROP_ID_VSID		0x080010CC
#define APM_SUB_GRAPH_VSID_DONT_CARE		0xFFFFFFFF
#define VCPM_PARAM_ID_VSID			0x080011BC
#define VCPM_PARAM_ID_VOICE_CONFIG		0x08001162
#define VCPM_PROPERTY_ID_TAG_INFO			0x080011B2
#define VCPM_PARAM_ID_TX_DEV_PP_CHANNEL_INFO	0x08001310
#define VCPM_PARAM_ID_CAL_KEYS			0x0800116B
#define VCPM_CAL_KEY_ID_VOLUME_LEVEL		0x08001166
#define VCPM_CAL_KEY_ID_VOL_BOOST			0x080011B6
#define VCPM_CAL_KEY_ID_BWE			0x08001167

struct apm_sg_prop_id_scenario_id {
	uint32_t scenario_id;
} __packed;

#define APM_SG_PROP_ID_SID_SIZE			4
/* container api */
#define APM_PARAM_ID_CONTAINER_CONFIG		0x08001000

struct apm_param_id_container_cfg {
	uint32_t num_containers;
} __packed;

struct apm_container_cfg {
	uint32_t container_id;
	uint32_t num_prop;
} __packed;

struct apm_cont_capability  {
	uint32_t capability_id;
} __packed;

#define APM_CONTAINER_PROP_ID_CAPABILITY_LIST	0x08001011
#define APM_CONTAINER_PROP_ID_CAPABILITY_SIZE	8

#define APM_PROP_ID_INVALID			0x0
#define APM_CONTAINER_CAP_ID_PP			0x1
#define APM_CONTAINER_CAP_ID_PP			0x1

struct apm_cont_prop_id_cap_list  {
	uint32_t num_capability_id;
} __packed;

#define APM_CONTAINER_PROP_ID_GRAPH_POS		0x08001012

struct apm_cont_prop_id_graph_pos  {
	uint32_t graph_pos;
} __packed;

#define APM_CONTAINER_PROP_ID_STACK_SIZE	0x08001013

struct apm_cont_prop_id_stack_size  {
	uint32_t stack_size;
} __packed;

#define APM_CONTAINER_PROP_ID_PROC_DOMAIN	0x08001014

struct apm_cont_prop_id_domain  {
	uint32_t proc_domain;
} __packed;

#define CONFIG_I2S_WS_SRC_EXTERNAL		0x0
#define CONFIG_I2S_WS_SRC_INTERNAL		0x1

#define PARAM_ID_I2S_INTF_CFG			0x08001019
struct param_id_i2s_intf_cfg {
	uint32_t lpaif_type;
	uint32_t intf_idx;
	uint16_t sd_line_idx;
	uint16_t ws_src;
} __packed;

#define I2S_INTF_TYPE_PRIMARY		0
#define I2S_INTF_TYPE_SECONDARY		1
#define I2S_INTF_TYPE_TERTIARY		2
#define I2S_INTF_TYPE_QUATERNARY	3
#define I2S_INTF_TYPE_QUINARY		4
#define I2S_SD0				1
#define I2S_SD1				2
#define I2S_SD2				3
#define I2S_SD3				4

#define PARAM_ID_TDM_INTF_CFG			0x0800101B
struct param_id_tdm_intf_cfg {
	uint32_t lpaif_type;
	uint32_t intf_idx;
	uint16_t sync_src;
	uint16_t ctrl_data_out_enable;
	uint32_t slot_mask;
	uint16_t nslots_per_frame;
	uint16_t slot_width;
	uint16_t sync_mode;
	uint16_t ctrl_invert_sync_pulse;
	uint16_t ctrl_sync_data_delay;
	uint16_t reserved;
} __packed;

#define TDM_SYNC_SRC_EXTERNAL		0x0
#define TDM_SYNC_SRC_INTERNAL		0x1

#define PARAM_ID_TDM_LANE_CFG			0x0800106A
struct param_id_tdm_lane_cfg {
	uint16_t lane_mask;
	uint16_t reserved;
} __packed;

#define PARAM_ID_HW_INTF_CLK_CFG		0x0800113C
struct param_id_hw_intf_clk_cfg {
	uint32_t clock_id;
	uint32_t clock_freq;
	uint32_t clock_attri;
	uint32_t clock_root;
} __packed;

#define PORT_ID_I2S_INPUT		2
#define PORT_ID_I2S_OUPUT		1
#define I2S_STACK_SIZE			2048

#define PARAM_ID_AUDIO_IF_INTF_CFG	0x08001B11

/*
 * struct param_id_audio_if_intf_cfg - Audio interface configuration
 * @qaif_type: Audio interface type (e.g. QAIF, QAIF_VA)
 * @intf_idx: Interface instance index
 * @intf_mode: Interface operating mode (TDM/PCM/I2S)
 * @ctrl_data_out_enable: Enable sharing of data-out signal with other masters
 * @active_slot_mask: Bitmask indicating active slots
 * @nslots_per_frame: Number of slots per audio frame
 * @slot_width: Width of each slot in bits
 * @active_lane_mask: Bitmask of active data lanes
 * @frame_sync_rate: Frame sync rate in Hz
 * @frame_sync_src: Frame sync source selection
 * @frame_sync_mode: Frame sync mode configuration
 * @invert_frame_sync_pulse: Invert frame sync polarity when set
 * @frame_sync_data_delay: Data delay from frame sync in bit clocks
 * @bit_clk_type: Bit clock type (internal / external)
 * @inv_int_bit_clk: Invert internal bit clock when set
 * @inv_ext_bit_clk: Invert external bit clock when set
 *
 * This structure defines configuration parameters for the Qualcomm
 * Audio Interface (QAIF) block. It is used to program interface
 * characteristics such as slot configuration, clocking and frame
 * synchronization behaviour.
 */
struct param_id_audio_if_intf_cfg {
	uint16_t qaif_type;
	uint16_t intf_idx;
	uint16_t intf_mode;
	uint16_t ctrl_data_out_enable;
	uint32_t active_slot_mask;
	uint16_t nslots_per_frame;
	uint16_t slot_width;
	uint32_t active_lane_mask;
	uint32_t frame_sync_rate;
	uint16_t frame_sync_src;
	uint16_t frame_sync_mode;
	uint16_t invert_frame_sync_pulse;
	uint16_t frame_sync_data_delay;
	uint16_t bit_clk_type;
	uint8_t inv_int_bit_clk;
	uint8_t inv_ext_bit_clk;
} __packed;

#define PARAM_ID_HW_EP_FRAME_DURATION	0x08001B2F
#define AUDIO_IF_FRAME_DURATION_US			1000
#define AUDIO_IF_FRAME_DURATION_NORMALIZATION_ENABLE	1
#define AUDIO_IF_FRAME_DURATION_MIN_US			1
#define AUDIO_IF_FRAME_DURATION_MAX_US			100000

/**
 * struct param_id_hw_ep_frame_duration - Hardware endpoint frame duration
 * @frame_duration_in_us: Frame duration in microseconds.
 * @allow_frame_duration_normalization: Permit SPF to normalize frame duration.
 * @min_normalized_frame_dur_us: Minimum normalized frame duration in microseconds.
 * @max_normalized_frame_dur_us: Maximum normalized frame duration in microseconds.
 *
 * This structure configures the frame duration for the Audio IF hardware
 * endpoint and, when enabled, the allowed normalization range.
 */
struct param_id_hw_ep_frame_duration {
	uint32_t frame_duration_in_us;
	uint32_t allow_frame_duration_normalization;
	uint32_t min_normalized_frame_dur_us;
	uint32_t max_normalized_frame_dur_us;
} __packed;

#define PARAM_ID_DISPLAY_PORT_INTF_CFG		0x08001154

struct param_id_display_port_intf_cfg {
	uint32_t channel_allocation;
	/* Multi-Steam Transport index */
	uint32_t mst_idx;
	uint32_t dptx_idx;
} __packed;

#define PARAM_ID_HW_EP_MF_CFG			0x08001017
struct param_id_hw_ep_mf {
	uint32_t sample_rate;
	uint16_t bit_width;
	uint16_t num_channels;
	uint32_t data_format;
} __packed;

#define PARAM_ID_HW_EP_FRAME_SIZE_FACTOR	0x08001018

struct param_id_fram_size_factor {
	uint32_t frame_size_factor;
} __packed;

#define APM_CONTAINER_PROP_ID_PARENT_CONTAINER_ID	0x080010CB

struct apm_cont_prop_id_parent_container  {
	uint32_t parent_container_id;
} __packed;

#define APM_CONTAINER_PROP_ID_HEAP_ID			0x08001174
#define APM_CONTAINER_PROP_ID_PEER_HEAP_ID		0x0800124D
#define APM_CONT_HEAP_DEFAULT				0x1
#define APM_CONT_HEAP_LOW_POWER				0x2

struct apm_cont_prop_id_headp_id  {
	uint32_t heap_id;
} __packed;

struct apm_modules_list {
	uint32_t sub_graph_id;
	uint32_t container_id;
	uint32_t num_modules;
} __packed;

struct apm_module_obj {
	uint32_t module_id;
	uint32_t instance_id;
} __packed;

#define APM_MODULE_PROP_ID_PORT_INFO		0x08001015
#define APM_MODULE_PROP_ID_PORT_INFO_SZ		8
struct apm_module_prop_id_port_info {
	uint32_t max_ip_port;
	uint32_t max_op_port;
} __packed;

#define DATA_LOGGING_MAX_INPUT_PORTS		0x1
#define DATA_LOGGING_MAX_OUTPUT_PORTS		0x1
#define DATA_LOGGING_STACK_SIZE			2048
#define PARAM_ID_DATA_LOGGING_CONFIG		0x08001031

struct data_logging_config {
	uint32_t log_code;
	uint32_t log_tap_point_id;
	uint32_t mode;
} __packed;

/* Speaker Protection */
#define PARAM_ID_SP_OP_MODE			0x080011e9
#define PARAM_ID_SP_OP_MODE_NORMAL		0
#define PARAM_ID_SP_OP_MODE_CALIBRATION		1
#define PARAM_ID_SP_OP_MODE_FACTORY_TEST	2
#define PARAM_ID_SP_OP_MODE_VALIDATION		3

struct param_id_sp_op_mode {
	uint32_t operation_mode;
} __packed;

/* Speaker Protection VI */

#define PARAM_ID_SP_VI_OP_MODE_CFG		0x080011f4
#define PARAM_ID_SP_VI_OP_MODE_NORMAL		0
#define PARAM_ID_SP_VI_OP_MODE_CALIBRATION	1
#define PARAM_ID_SP_VI_OP_MODE_FACTORY_TEST	2
#define PARAM_ID_SP_VI_OP_MODE_VALIDATION	3
struct param_id_sp_vi_op_mode_cfg {
	uint32_t num_channels;
	uint32_t operation_mode;
	uint32_t quick_calibration;
	uint32_t r0_t0_selection[];
} __packed;

#define PARAM_ID_SP_VI_EX_MODE_CFG		0x080011ff
struct param_id_sp_vi_ex_mode_cfg {
	uint32_t factory_mode;
} __packed;

#define PARAM_ID_SP_VI_CHANNEL_MAP_CFG		0x08001203
struct param_id_sp_vi_channel_map_cfg {
	uint32_t num_channels;
	/* [ Vsense of ch 1, Isense of ch 1, Vsense of ch 2, Isense of ch 2, ... ] */
	uint32_t channel_mapping[];
} __packed;

#define PARAM_ID_SAL_OUTPUT_CFG			0x08001016
struct param_id_sal_output_config {
	uint32_t bits_per_sample;
} __packed;

#define PARAM_ID_SAL_LIMITER_ENABLE		0x0800101E
struct param_id_sal_limiter_enable {
	uint32_t enable_lim;
} __packed;

#define PARAM_ID_MFC_OUTPUT_MEDIA_FORMAT	0x08001024
#define PARAM_ID_EARLY_EOS_DELAY		0x0800114C
#define EARLY_EOS_DELAY_MS			150

struct param_id_mfc_media_format {
	uint32_t sample_rate;
	uint16_t bit_width;
	uint16_t num_channels;
	uint16_t channel_mapping[];
} __packed;

struct param_id_gapless_early_eos_delay_t {
	uint32_t early_eos_delay_ms;
} __packed;

struct media_format {
	uint32_t data_format;
	uint32_t fmt_id;
	uint32_t payload_size;
} __packed;

struct payload_media_fmt_pcm {
	uint32_t sample_rate;
	uint16_t bit_width;
	uint16_t alignment;
	uint16_t bits_per_sample;
	uint16_t q_factor;
	uint16_t endianness;
	uint16_t num_channels;
	uint8_t channel_mapping[];
} __packed;

#define PARAM_ID_MODULE_ENABLE			0x08001026
struct param_id_module_enable {
	uint32_t enable;
} __packed;

#define PARAM_ID_CODEC_DMA_INTF_CFG		0x08001063

struct param_id_codec_dma_intf_cfg {
	/* 1 - RXTX
	 * 2 - WSA
	 * 3 - VA
	 * 4 - AXI
	 */
	uint32_t lpaif_type;
	/*
	 *  RX0 | TX0 = 1
	 *  RX1 | TX1 = 2
	 *  RX2 | TX2 = 3... so on
	 */
	uint32_t intf_index;
	uint32_t active_channels_mask;
} __packed;

struct audio_hw_clk_cfg {
	uint32_t clock_id;
	uint32_t clock_freq;
	uint32_t clock_attri;
	uint32_t clock_root;
} __packed;

struct audio_hw_clk_rel_cfg {
	uint32_t clock_id;
} __packed;

#define PARAM_ID_HW_EP_POWER_MODE_CFG	0x8001176
#define AR_HW_EP_POWER_MODE_0	0 /* default */
#define AR_HW_EP_POWER_MODE_1	1 /* XO Shutdown allowed */
#define AR_HW_EP_POWER_MODE_2	2 /* XO Shutdown not allowed */

struct param_id_hw_ep_power_mode_cfg {
	uint32_t power_mode;
} __packed;

#define PARAM_ID_HW_EP_DMA_DATA_ALIGN	0x08001233
#define AR_HW_EP_DMA_DATA_ALIGN_MSB	0
#define AR_HW_EP_DMA_DATA_ALIGN_LSB	1
#define AR_PCM_MAX_NUM_CHANNEL		8

struct param_id_hw_ep_dma_data_align {
	uint32_t dma_data_align;
} __packed;

#define PARAM_ID_VOL_CTRL_MASTER_GAIN	0x08001035
#define VOL_CTRL_DEFAULT_GAIN		0x2000

struct param_id_vol_ctrl_master_gain {
	uint16_t master_gain;
	uint16_t reserved;
} __packed;


#define PARAM_ID_REMOVE_INITIAL_SILENCE		0x0800114B
#define PARAM_ID_REMOVE_TRAILING_SILENCE	0x0800115D

#define PARAM_ID_REAL_MODULE_ID	0x0800100B

struct param_id_placeholder_real_module_id {
	uint32_t real_module_id;
} __packed;


#define PARAM_ID_SH_MEM_PULL_PUSH_MODE_CFG	0x0800100A

/**
 * struct param_id_sh_mem_pull_push_mode_cfg - Shared memory push/pull config
 * @shared_circ_buf_addr_lsw: Lower 32 bits of the circular buffer address.
 * @shared_circ_buf_addr_msw: Upper 32 bits of the circular buffer address.
 * @shared_circ_buf_size: Circular buffer size in bytes.
 * @circ_buf_mem_map_handle: Circular buffer memory map handle.
 * @shared_pos_buf_addr_lsw: Lower 32 bits of the position buffer address.
 * @shared_pos_buf_addr_msw: Upper 32 bits of the position buffer address.
 * @pos_buf_mem_map_handle: Position buffer memory map handle.
 */
struct param_id_sh_mem_pull_push_mode_cfg {
	uint32_t shared_circ_buf_addr_lsw;
	uint32_t shared_circ_buf_addr_msw;
	uint32_t shared_circ_buf_size;
	uint32_t circ_buf_mem_map_handle;
	uint32_t shared_pos_buf_addr_lsw;
	uint32_t shared_pos_buf_addr_msw;
	uint32_t pos_buf_mem_map_handle;
} __packed;

/**
 * struct sh_mem_pull_push_mode_position_buffer - Shared position buffer
 * @frame_counter: Synchronization counter.
 * @index: Current read/write index in bytes.
 * @timestamp_us_lsw: Lower 32 bits of the timestamp in microseconds.
 * @timestamp_us_msw: Upper 32 bits of the timestamp in microseconds.
 *
 * The frame counter should be read before and after the other fields to
 * ensure the DSP did not update them while they were being read.
 */
struct sh_mem_pull_push_mode_position_buffer {
	uint32_t frame_counter;
	uint32_t index;
	uint32_t timestamp_us_lsw;
	uint32_t timestamp_us_msw;
} __packed;

/* Graph */
struct audioreach_voice_tag {
	u32 tag_id;
	u32 module_instance_id;
};

struct audioreach_control_link {
	u32 peer1_instance_id;
	u32 peer1_port_id;
	u32 peer2_instance_id;
	u32 peer2_port_id;
	u32 num_intents;
	const u32 *intents;
};

struct audioreach_connection {
	/* Connections */
	uint32_t src_mod_inst_id;
	uint32_t src_mod_op_port_id;
	uint32_t dst_mod_inst_id;
	uint32_t dst_mod_ip_port_id;
	struct list_head node;
};

struct audioreach_graph_info {
	int id;
	uint32_t mem_map_handle;
	uint32_t pos_buf_mem_map_handle;
	uint32_t num_sub_graphs;
	struct list_head sg_list;
	bool is_push_pull_mode;
	/* DPCM connection from FE Graph to BE graph */
	uint32_t src_mod_inst_id;
	uint32_t src_mod_op_port_id;
	uint32_t dst_mod_inst_id;
	uint32_t dst_mod_ip_port_id;
	/* Descriptor storage must remain valid until GRAPH_OPEN is serialized. */
	u32 num_connections;
	const struct apm_module_conn_obj *connections;
	u32 num_control_links;
	const struct audioreach_control_link *control_links;
};

struct audioreach_sub_graph {
	uint32_t sub_graph_id;
	uint32_t perf_mode;
	uint32_t direction;
	uint32_t scenario_id;
	struct list_head node;

	struct audioreach_graph_info *info;
	uint32_t num_containers;
	struct list_head container_list;
	u32 num_voice_tags;
	const struct audioreach_voice_tag *voice_tags;
};

struct audioreach_container {
	/* One module-list group per subgraph; shared firmware IDs use separate objects. */
	uint32_t container_id;
	uint32_t capability_id;
	uint32_t graph_pos;
	uint32_t stack_size;
	uint32_t proc_domain;
	struct list_head node;

	uint32_t num_modules;
	struct list_head modules_list;
	struct audioreach_sub_graph *sub_graph;
};

#define AR_MAX_MOD_LINKS	8

struct audioreach_module {
	uint32_t module_id;
	uint32_t instance_id;

	uint32_t max_ip_port;
	uint32_t max_op_port;

	uint32_t num_connections;
	/* Connections */
	uint32_t src_mod_inst_id;
	uint32_t src_mod_op_port_id[AR_MAX_MOD_LINKS];
	uint32_t dst_mod_inst_id[AR_MAX_MOD_LINKS];
	uint32_t dst_mod_ip_port_id[AR_MAX_MOD_LINKS];

	/* Format specifics */
	uint32_t ch_fmt;
	uint32_t rate;
	uint32_t bit_depth;
	uint32_t bits_per_sample;
	uint32_t q_factor;

	/* I2S module */
	uint32_t hw_interface_idx;
	uint32_t sd_line_idx;
	uint32_t ws_src;
	uint32_t frame_size_factor;
	uint32_t data_format;
	uint32_t hw_interface_type;

	/* Audio IF module (TDM/PCM/I2S) */
	u32 slot_mask;
	u32 active_lane_mask;
	u32 hw_intf_clk_attri;
	u32 frame_sync_rate;
	u16 qaif_type;
	u16 sync_src;
	u16 ctrl_data_out_enable;
	u16 nslots_per_frame;
	u16 slot_width;
	u16 intf_mode;
	u16 sync_mode;
	u16 ctrl_invert_sync_pulse;
	u16 ctrl_sync_data_delay;
	u16 bit_clk_type;
	u8 inv_int_bit_clk;
	u8 inv_ext_bit_clk;

	/* PCM module specific */
	uint32_t interleave_type;

	/* GAIN/Vol Control Module */
	uint16_t gain;

	/* Logging */
	uint32_t log_code;
	uint32_t log_tap_point_id;
	uint32_t log_mode;

	/* bookkeeping */
	struct list_head node;
	struct audioreach_container *container;
	struct snd_soc_dapm_widget *widget;
	struct audioreach_module_priv_data *data;
	/* Non-zero when the topology data of the module was rejected: no graph holding it opens */
	int tplg_error;
	/*
	 * Parameters a module parameter control set, sent after the topology's
	 * configuration whenever a graph holding the module opens. Under the
	 * APM's lock.
	 */
	struct audioreach_kept_params *kept;
};

/* A parameter list of one module instance, each parameter padded to 8 bytes */
struct audioreach_kept_params {
	size_t len;
	u8 data[] __aligned(8);
};

/* The most parameter bytes kept for one module */
#define AR_KEPT_PARAMS_MAX	SZ_64K

struct audioreach_module_config {
	int	direction;
	u32	sample_rate;
	u16	bit_width;
	u16	bits_per_sample;

	u16	data_format;
	u16	num_channels;
	u16	dp_idx;
	u32	channel_allocation;
	u32	sd_line_mask;
	int	fmt;
	u32	slot_mask;
	u16	nslots_per_frame;
	u16	slot_width;
	struct snd_codec codec;
	u8 channel_map[AR_PCM_MAX_NUM_CHANNEL];
};

/* Packet Allocation routines */
void *audioreach_alloc_apm_cmd_pkt(int pkt_size, uint32_t opcode, uint32_t
				    token);
void audioreach_set_default_channel_mapping(u8 *ch_map, int num_channels);
void *audioreach_alloc_cmd_pkt(int payload_size, uint32_t opcode,
			       uint32_t token, uint32_t src_port,
			       uint32_t dest_port);
void *audioreach_alloc_apm_pkt(int pkt_size, uint32_t opcode, uint32_t token,
				uint32_t src_port);
void *audioreach_alloc_pkt(int payload_size, uint32_t opcode,
			   uint32_t token, uint32_t src_port,
			   uint32_t dest_port);
void *audioreach_alloc_graph_pkt(struct q6apm *apm,
				 const struct audioreach_graph_info *info);
/* Topology specific */
int audioreach_tplg_init(struct snd_soc_component *component);

/* Module specific */
void audioreach_graph_free_buf(struct q6apm_graph *graph);
int audioreach_send_cmd_sync(struct device *dev, gpr_device_t *gdev, struct gpr_ibasic_rsp_result_t *result,
			     struct mutex *cmd_lock, gpr_port_t *port, wait_queue_head_t *cmd_wait,
			     const struct gpr_pkt *pkt, uint32_t rsp_opcode);
int audioreach_send_cmd_sync_status(struct device *dev, gpr_device_t *gdev,
				    struct gpr_ibasic_rsp_result_t *result, struct mutex *cmd_lock,
				    gpr_port_t *port, wait_queue_head_t *cmd_wait,
				    const struct gpr_pkt *pkt, u32 rsp_opcode, u32 *dsp_status);
int audioreach_graph_send_cmd_sync(struct q6apm_graph *graph, const struct gpr_pkt *pkt,
				   uint32_t rsp_opcode);
int audioreach_voice_set_vsid(struct q6apm_graph *graph, u32 vsid);
int audioreach_voice_set_tx_channels(struct q6apm_graph *graph, u32 vsid, u32 channels);
int audioreach_voice_set_cal_keys(struct q6apm_graph *graph, u32 vsid, u32 volume,
				  bool volume_boost, bool bwe);
int audioreach_set_media_format(struct q6apm_graph *graph,
				const struct audioreach_module *module,
				const struct audioreach_module_config *cfg);
int audioreach_shared_memory_send_eos(struct q6apm_graph *graph);
int audioreach_gain_set_vol_ctrl(struct q6apm *apm,
				 const struct audioreach_module *module, int vol);
int audioreach_check_param_list(const void *buf, size_t len, u32 iid);
struct audioreach_kept_params *audioreach_merge_params(const struct audioreach_kept_params *kept,
						       const void *params, size_t len);
int audioreach_send_u32_param(struct q6apm_graph *graph,
			      const struct audioreach_module *module,
			      uint32_t param_id, uint32_t param_val);
int audioreach_compr_set_param(struct q6apm_graph *graph,
			       const struct audioreach_module_config *mcfg);
int audioreach_setup_push_pull(struct q6apm_graph *graph, phys_addr_t bphys,
				phys_addr_t pphys, uint32_t mem_map_handle,
				uint32_t pos_buf_mem_map_handle, uint32_t size);
int audioreach_map_memory_position_buffer(struct q6apm_graph *graph, unsigned int dir);

int audioreach_shmem_register_event(struct q6apm_graph *graph, int bytes, int num_levels);
int audioreach_register_module_event(struct q6apm_graph *graph, u32 module_iid,
				     u32 event_id, bool is_register,
				     const void *cfg, size_t cfg_size);
int audioreach_set_silence_detection(struct q6apm_graph *graph, u32 module_iid,
				     bool enable, u32 duration_ms);
#endif /* __AUDIOREACH_H__ */
