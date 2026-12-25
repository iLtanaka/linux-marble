/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Google gs101/gs201 MIPI DSI host helpers for DECON refresh switching.
 */

#ifndef _GS101_DRM_DSI_H_
#define _GS101_DRM_DSI_H_

#include <linux/types.h>

struct drm_display_mode;
struct drm_encoder;

bool gs101_dsi_can_set_refresh(struct drm_encoder *encoder,
			       const struct drm_display_mode *old,
			       const struct drm_display_mode *new);
int gs101_dsi_set_refresh(struct drm_encoder *encoder,
			  const struct drm_display_mode *mode);

#endif
