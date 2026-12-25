/* SPDX-License-Identifier: GPL-2.0 */
#ifndef __Q6APM_LPI_H__
#define __Q6APM_LPI_H__

struct snd_soc_component;
struct q6apm_lpi;

struct q6apm_lpi *q6apm_lpi_create(struct snd_soc_component *component);
void q6apm_lpi_free(struct q6apm_lpi *lpi);
bool q6apm_lpi_backend_allowed(struct q6apm_lpi *lpi);

#endif
