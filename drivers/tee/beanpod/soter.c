// SPDX-License-Identifier: GPL-2.0-only
/*
 * Microtrust Beanpod Soter GlobalPlatform TEE backend on Linux's TEE subsystem.
 */
#include <linux/io.h>
#include <linux/list.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/overflow.h>
#include <linux/slab.h>
#include <linux/tee_core.h>

#include "beanpod.h"

#define SOTER_MIN_POOL_ALLOC_ORDER	6

struct soter_session {
	struct list_head list_node;
	u32 session_id;
};

struct soter_context_data {
	struct list_head sess_list;
	struct mutex mutex;
};

static struct tee_shm *soter_get_msg_arg(struct tee_context *ctx,
					 size_t num_params,
					 struct soter_msg_arg **msg_arg,
					 phys_addr_t *msg_parg)
{
	struct tee_shm *shm;
	struct soter_msg_arg *ma;
	int rc;

	shm = tee_shm_alloc_priv_buf(ctx, SOTER_MSG_GET_ARG_SIZE(num_params));
	if (IS_ERR(shm))
		return shm;

	ma = tee_shm_get_va(shm, 0);
	if (IS_ERR(ma)) {
		rc = PTR_ERR(ma);
		goto err;
	}

	rc = tee_shm_get_pa(shm, 0, msg_parg);
	if (rc)
		goto err;

	memset(ma, 0, SOTER_MSG_GET_ARG_SIZE(num_params));
	ma->num_params = num_params;
	*msg_arg = ma;
	return shm;

err:
	tee_shm_free(shm);
	return ERR_PTR(rc);
}

static struct soter_session *soter_find_session(struct soter_context_data *cd,
						u32 session_id)
{
	struct soter_session *sess;

	list_for_each_entry(sess, &cd->sess_list, list_node)
		if (sess->session_id == session_id)
			return sess;
	return NULL;
}

static int soter_to_msg_param(struct soter_msg_param *msg_params,
			      size_t num_params,
			      const struct tee_param *params)
{
	size_t n;
	phys_addr_t pa;
	int rc;

	for (n = 0; n < num_params; n++) {
		const struct tee_param *p = params + n;
		struct soter_msg_param *mp = msg_params + n;

		switch (p->attr) {
		case TEE_IOCTL_PARAM_ATTR_TYPE_NONE:
			mp->attr = SOTER_MSG_ATTR_TYPE_NONE;
			memset(&mp->u, 0, sizeof(mp->u));
			break;
		case TEE_IOCTL_PARAM_ATTR_TYPE_VALUE_INPUT:
		case TEE_IOCTL_PARAM_ATTR_TYPE_VALUE_OUTPUT:
		case TEE_IOCTL_PARAM_ATTR_TYPE_VALUE_INOUT:
			mp->attr = SOTER_MSG_ATTR_TYPE_VALUE_INPUT + p->attr -
				   TEE_IOCTL_PARAM_ATTR_TYPE_VALUE_INPUT;
			mp->u.value.a = p->u.value.a;
			mp->u.value.b = p->u.value.b;
			mp->u.value.c = p->u.value.c;
			break;
		case TEE_IOCTL_PARAM_ATTR_TYPE_MEMREF_INPUT:
		case TEE_IOCTL_PARAM_ATTR_TYPE_MEMREF_OUTPUT:
		case TEE_IOCTL_PARAM_ATTR_TYPE_MEMREF_INOUT:
			mp->attr = SOTER_MSG_ATTR_TYPE_TMEM_INPUT + p->attr -
				   TEE_IOCTL_PARAM_ATTR_TYPE_MEMREF_INPUT;
			mp->u.tmem.shm_ref = (unsigned long)p->u.memref.shm;
			mp->u.tmem.size = p->u.memref.size;
			if (!p->u.memref.shm) {
				mp->u.tmem.buf_ptr = 0;
				break;
			}
			rc = tee_shm_get_pa(p->u.memref.shm,
					    p->u.memref.shm_offs, &pa);
			if (rc)
				return rc;
			mp->u.tmem.buf_ptr = pa;
			mp->attr |= SOTER_MSG_ATTR_CACHE_PREDEFINED <<
				    SOTER_MSG_ATTR_CACHE_SHIFT;
			break;
		default:
			return -EINVAL;
		}
	}
	return 0;
}

static int soter_from_msg_param(struct tee_param *params, size_t num_params,
				const struct soter_msg_param *msg_params)
{
	size_t n;
	struct tee_shm *shm;
	phys_addr_t pa;
	int rc;

	for (n = 0; n < num_params; n++) {
		struct tee_param *p = params + n;
		const struct soter_msg_param *mp = msg_params + n;
		u32 attr = mp->attr & SOTER_MSG_ATTR_TYPE_MASK;

		switch (attr) {
		case SOTER_MSG_ATTR_TYPE_NONE:
			p->attr = TEE_IOCTL_PARAM_ATTR_TYPE_NONE;
			memset(&p->u, 0, sizeof(p->u));
			break;
		case SOTER_MSG_ATTR_TYPE_VALUE_INPUT:
		case SOTER_MSG_ATTR_TYPE_VALUE_OUTPUT:
		case SOTER_MSG_ATTR_TYPE_VALUE_INOUT:
			p->attr = TEE_IOCTL_PARAM_ATTR_TYPE_VALUE_INPUT + attr -
				  SOTER_MSG_ATTR_TYPE_VALUE_INPUT;
			p->u.value.a = mp->u.value.a;
			p->u.value.b = mp->u.value.b;
			p->u.value.c = mp->u.value.c;
			break;
		case SOTER_MSG_ATTR_TYPE_TMEM_INPUT:
		case SOTER_MSG_ATTR_TYPE_TMEM_OUTPUT:
		case SOTER_MSG_ATTR_TYPE_TMEM_INOUT:
			p->attr = TEE_IOCTL_PARAM_ATTR_TYPE_MEMREF_INPUT + attr -
				  SOTER_MSG_ATTR_TYPE_TMEM_INPUT;
			p->u.memref.size = mp->u.tmem.size;
			shm = (struct tee_shm *)(unsigned long)mp->u.tmem.shm_ref;
			if (!shm) {
				p->u.memref.shm_offs = 0;
				p->u.memref.shm = NULL;
				break;
			}
			rc = tee_shm_get_pa(shm, 0, &pa);
			if (rc)
				return rc;
			if (mp->u.tmem.buf_ptr < pa)
				return -EINVAL;
			p->u.memref.shm_offs = mp->u.tmem.buf_ptr - pa;
			p->u.memref.shm = shm;
			if (p->u.memref.size) {
				size_t o;

				if (check_add_overflow(p->u.memref.shm_offs,
						       p->u.memref.size - 1, &o))
					return -EINVAL;
				rc = tee_shm_get_pa(shm, o, NULL);
				if (rc)
					return rc;
			}
			break;
		default:
			return -EINVAL;
		}
	}
	return 0;
}

static int soter_do_call(struct tee_context *ctx, phys_addr_t parg)
{
	struct beanpod_priv *bp = tee_get_drvdata(ctx->teedev);

	return beanpod_forward_call(bp, NQ_CMD_CLIENT_API_REQUEST,
				    parg, sizeof(struct soter_msg_arg));
}

static void soter_get_version(struct tee_device *teedev,
			      struct tee_ioctl_version_data *vers)
{
	*vers = (struct tee_ioctl_version_data){
		.impl_id = 0,
		.impl_caps = 0,
		.gen_caps = TEE_GEN_CAP_GP,
	};
}

static int soter_open(struct tee_context *ctx)
{
	struct beanpod_priv *bp = tee_get_drvdata(ctx->teedev);
	struct soter_context_data *cd;
	int ret;

	if (!atomic_read(&bp->capi_ready)) {
		ret = wait_for_completion_interruptible(&bp->shm_ready);
		if (ret)
			return ret;
		if (!atomic_read(&bp->capi_ready))
			return -ENODEV;
	}

	cd = kzalloc(sizeof(*cd), GFP_KERNEL);
	if (!cd)
		return -ENOMEM;

	mutex_init(&cd->mutex);
	INIT_LIST_HEAD(&cd->sess_list);
	ctx->data = cd;
	return 0;
}

static void soter_release(struct tee_context *ctx)
{
	struct soter_context_data *cd = ctx->data;
	struct tee_shm *shm;
	struct soter_msg_arg *arg = NULL;
	phys_addr_t parg = 0;
	struct soter_session *sess, *tmp;

	if (!cd)
		return;

	shm = soter_get_msg_arg(ctx, 0, &arg, &parg);
	list_for_each_entry_safe(sess, tmp, &cd->sess_list, list_node) {
		list_del(&sess->list_node);
		if (!IS_ERR(shm)) {
			memset(arg, 0, sizeof(*arg));
			arg->cmd = SOTER_MSG_CMD_CLOSE_SESSION;
			arg->session = sess->session_id;
			soter_do_call(ctx, parg);
		}
		kfree(sess);
	}
	if (!IS_ERR(shm))
		tee_shm_free(shm);
	kfree(cd);
	ctx->data = NULL;
}

static int soter_close_session(struct tee_context *ctx, u32 session)
{
	struct soter_context_data *cd = ctx->data;
	struct soter_session *sess;
	struct tee_shm *shm;
	struct soter_msg_arg *arg;
	phys_addr_t parg;

	mutex_lock(&cd->mutex);
	sess = soter_find_session(cd, session);
	if (sess)
		list_del(&sess->list_node);
	mutex_unlock(&cd->mutex);
	if (!sess)
		return -EINVAL;
	kfree(sess);

	shm = soter_get_msg_arg(ctx, 0, &arg, &parg);
	if (IS_ERR(shm))
		return PTR_ERR(shm);

	arg->cmd = SOTER_MSG_CMD_CLOSE_SESSION;
	arg->session = session;
	soter_do_call(ctx, parg);
	tee_shm_free(shm);
	return 0;
}

static int soter_open_session(struct tee_context *ctx,
			      struct tee_ioctl_open_session_arg *arg,
			      struct tee_param *param)
{
	struct soter_context_data *cd = ctx->data;
	struct tee_shm *shm;
	struct soter_msg_arg *msg_arg;
	phys_addr_t msg_parg;
	struct soter_session *sess;
	int rc;

	shm = soter_get_msg_arg(ctx, arg->num_params + 2, &msg_arg, &msg_parg);
	if (IS_ERR(shm))
		return PTR_ERR(shm);

	msg_arg->cmd = SOTER_MSG_CMD_OPEN_SESSION;
	msg_arg->cancel_id = arg->cancel_id;
	msg_arg->params[0].attr = SOTER_MSG_ATTR_TYPE_VALUE_INPUT |
				  SOTER_MSG_ATTR_META;
	msg_arg->params[1].attr = SOTER_MSG_ATTR_TYPE_VALUE_INPUT |
				  SOTER_MSG_ATTR_META;
	memcpy(&msg_arg->params[0].u.value, arg->uuid, sizeof(arg->uuid));
	memcpy(&msg_arg->params[1].u.value, arg->clnt_uuid,
	       sizeof(arg->clnt_uuid));
	msg_arg->params[1].u.value.c = arg->clnt_login;

	rc = soter_to_msg_param(msg_arg->params + 2, arg->num_params, param);
	if (rc)
		goto out;

	sess = kzalloc(sizeof(*sess), GFP_KERNEL);
	if (!sess) {
		rc = -ENOMEM;
		goto out;
	}

	if (soter_do_call(ctx, msg_parg)) {
		msg_arg->ret = SOTER_TEEC_ERROR_COMMUNICATION;
		msg_arg->ret_origin = SOTER_TEEC_ORIGIN_COMMS;
	}

	if (msg_arg->ret == SOTER_TEEC_SUCCESS) {
		sess->session_id = msg_arg->session;
		mutex_lock(&cd->mutex);
		list_add(&sess->list_node, &cd->sess_list);
		mutex_unlock(&cd->mutex);
	} else {
		kfree(sess);
	}

	if (soter_from_msg_param(param, arg->num_params, msg_arg->params + 2)) {
		arg->ret = SOTER_TEEC_ERROR_COMMUNICATION;
		arg->ret_origin = SOTER_TEEC_ORIGIN_COMMS;
		soter_close_session(ctx, msg_arg->session);
	} else {
		arg->session = msg_arg->session;
		arg->ret = msg_arg->ret;
		arg->ret_origin = msg_arg->ret_origin;
	}
out:
	tee_shm_free(shm);
	return rc;
}

static int soter_invoke_func(struct tee_context *ctx,
			     struct tee_ioctl_invoke_arg *arg,
			     struct tee_param *param)
{
	struct soter_context_data *cd = ctx->data;
	struct soter_session *sess;
	struct tee_shm *shm;
	struct soter_msg_arg *msg_arg;
	phys_addr_t msg_parg;
	int rc;

	mutex_lock(&cd->mutex);
	sess = soter_find_session(cd, arg->session);
	mutex_unlock(&cd->mutex);
	if (!sess)
		return -EINVAL;

	shm = soter_get_msg_arg(ctx, arg->num_params, &msg_arg, &msg_parg);
	if (IS_ERR(shm))
		return PTR_ERR(shm);

	msg_arg->cmd = SOTER_MSG_CMD_INVOKE_COMMAND;
	msg_arg->func = arg->func;
	msg_arg->session = arg->session;
	msg_arg->cancel_id = arg->cancel_id;

	rc = soter_to_msg_param(msg_arg->params, arg->num_params, param);
	if (rc)
		goto out;

	if (soter_do_call(ctx, msg_parg)) {
		msg_arg->ret = SOTER_TEEC_ERROR_COMMUNICATION;
		msg_arg->ret_origin = SOTER_TEEC_ORIGIN_COMMS;
	}

	if (soter_from_msg_param(param, arg->num_params, msg_arg->params)) {
		msg_arg->ret = SOTER_TEEC_ERROR_COMMUNICATION;
		msg_arg->ret_origin = SOTER_TEEC_ORIGIN_COMMS;
	}

	arg->ret = msg_arg->ret;
	arg->ret_origin = msg_arg->ret_origin;
out:
	tee_shm_free(shm);
	return rc;
}

static const struct tee_driver_ops soter_ops = {
	.get_version = soter_get_version,
	.open = soter_open,
	.release = soter_release,
	.open_session = soter_open_session,
	.close_session = soter_close_session,
	.invoke_func = soter_invoke_func,
};

static const struct tee_desc soter_desc = {
	.name = "beanpod-soter",
	.ops = &soter_ops,
	.owner = THIS_MODULE,
};

int beanpod_soter_register_shm(struct beanpod_priv *bp)
{
	int ret;

	if (bp->ffa_dev) {
		ret = beanpod_ffa_share(bp,
					pfn_to_page(__phys_to_pfn(bp->shm_pa)),
					bp->shm_size, &bp->shm_handle);
		if (ret)
			return ret;

		ret = beanpod_forward_call(bp, NQ_CMD_REGISTER_SHM_POOL,
					   bp->shm_handle,
					   bp->shm_handle >> 32);
	} else {
		ret = beanpod_forward_call(bp, NQ_CMD_REGISTER_SHM_POOL,
					   bp->shm_pa, bp->shm_size);
	}
	if (!ret) {
		atomic_set(&bp->capi_ready, 1);
		complete_all(&bp->shm_ready);
	}
	return ret;
}

int beanpod_soter_init(struct beanpod_priv *bp)
{
	struct tee_shm_pool *pool;
	struct tee_device *teedev;
	void *va;
	int rc;

	if (bp->shm_size < 2 * PAGE_SIZE)
		return -EINVAL;

	va = memremap(bp->shm_pa, bp->shm_size, MEMREMAP_WB);
	if (!va)
		return -ENOMEM;

	pool = tee_shm_pool_alloc_res_mem((unsigned long)va, bp->shm_pa,
					  bp->shm_size,
					  SOTER_MIN_POOL_ALLOC_ORDER);
	if (IS_ERR(pool)) {
		memunmap(va);
		return PTR_ERR(pool);
	}

	teedev = tee_device_alloc(&soter_desc, bp->dev, pool, bp);
	if (IS_ERR(teedev)) {
		rc = PTR_ERR(teedev);
		tee_shm_pool_free(pool);
		memunmap(va);
		return rc;
	}

	rc = tee_device_register(teedev);
	if (rc) {
		tee_device_unregister(teedev);
		tee_shm_pool_free(pool);
		memunmap(va);
		return rc;
	}

	bp->shm_va = va;
	bp->pool = pool;
	bp->teedev = teedev;
	return 0;
}

void beanpod_soter_exit(struct beanpod_priv *bp)
{
	if (bp->teedev) {
		tee_device_unregister(bp->teedev);
		bp->teedev = NULL;
	}
	if (bp->pool) {
		tee_shm_pool_free(bp->pool);
		bp->pool = NULL;
	}
	if (bp->shm_va) {
		memunmap(bp->shm_va);
		bp->shm_va = NULL;
	}
}
