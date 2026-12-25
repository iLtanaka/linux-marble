/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _Q6_CVP_H
#define _Q6_CVP_H

#include "q6voice.h"

struct apr_driver;
struct q6voice_session;

extern struct apr_driver q6cvp_driver;

struct q6voice_session *q6cvp_session_create(enum q6voice_path_type path, bool v3,
					     const struct q6voice_port *tx,
					     const struct q6voice_port *rx,
					     u32 tx_topology, u32 rx_topology);
int q6cvp_set_dev_channels(struct q6voice_session *cvp, u16 tx_channels);
int q6cvp_set_channel_info(struct q6voice_session *cvp, const struct q6voice_port *tx,
			   const struct q6voice_port *rx);
int q6cvp_set_media_format(struct q6voice_session *cvp, const struct q6voice_port *tx,
			   const struct q6voice_port *rx);
int q6cvp_set_rx_mfc(struct q6voice_session *cvp, const struct q6voice_port *rx, u16 gain);
int q6cvp_set_rx_gain(struct q6voice_session *cvp, const struct q6voice_port *rx, u16 gain);
int q6cvp_topology_commit(struct q6voice_session *cvp);
int q6cvp_enable(struct q6voice_session *cvp, bool enable);

#endif /* _Q6_CVP_H */
