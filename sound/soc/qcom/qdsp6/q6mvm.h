/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _Q6_MVM_H
#define _Q6_MVM_H

#include "q6voice.h"

struct apr_driver;
struct q6voice_session;

extern struct apr_driver q6mvm_driver;

struct q6voice_session *q6mvm_session_create(enum q6voice_path_type path);
int q6mvm_attach(struct q6voice_session *mvm, struct q6voice_session *cvp, bool attach);
int q6mvm_start(struct q6voice_session *mvm, bool start);

#endif /* _Q6_MVM_H */
