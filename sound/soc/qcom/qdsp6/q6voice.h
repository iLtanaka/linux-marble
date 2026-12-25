/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _Q6_VOICE_H
#define _Q6_VOICE_H

#include <linux/types.h>

enum q6voice_path_type {
	Q6VOICE_PATH_VOICE,
	Q6VOICE_PATH_VOICEMMODE1,
	Q6VOICE_PATH_COUNT
};

/* AFE port (and its current format) at one end of a voice path */
struct q6voice_port {
	u16 port_id;
	u16 channels;
	u16 bits;
	u32 rate;
};

struct q6voice;

struct q6voice *q6voice_create(struct device *dev);
int q6voice_start(struct q6voice *v, enum q6voice_path_type path, bool capture,
		  const struct q6voice_port *port);
void q6voice_stop(struct q6voice *v, enum q6voice_path_type path, bool capture);

bool q6voice_get_mute(struct q6voice *v, enum q6voice_path_type path, bool capture);
int q6voice_set_mute(struct q6voice *v, enum q6voice_path_type path, bool capture,
		     bool mute);

#define Q6VOICE_VOLUME_MAX	7

unsigned int q6voice_get_volume(struct q6voice *v, enum q6voice_path_type path);
int q6voice_set_volume(struct q6voice *v, enum q6voice_path_type path,
		       unsigned int volume);

u32 q6voice_get_topology(struct q6voice *v, enum q6voice_path_type path, bool capture);
void q6voice_set_topology(struct q6voice *v, enum q6voice_path_type path, bool capture,
			  u32 topology);

#endif /* _Q6_VOICE_H */
