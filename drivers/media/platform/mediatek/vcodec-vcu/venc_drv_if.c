// SPDX-License-Identifier: GPL-2.0
#include <linux/interrupt.h>
#include <linux/semaphore.h>
#include "mtk_vcodec_pm.h"
#include "mtk_vcu.h"
#include "venc_drv_base.h"
#include "venc_drv_if.h"

int venc_if_init(struct mtk_vcodec_ctx *ctx, unsigned int fourcc)
{
	int ret;

	ctx->enc_if = get_enc_common_if();
	ret = ctx->enc_if->init(ctx, &ctx->drv_handle);
	if (ret)
		ctx->drv_handle = 0;
	return ret;
}

int venc_if_deinit(struct mtk_vcodec_ctx *ctx)
{
	int ret = 0;

	if (!ctx->drv_handle || !ctx->enc_if)
		return 0;
	ret = ctx->enc_if->deinit(ctx->drv_handle);
	ctx->drv_handle = 0;
	return ret;
}

int venc_if_encode(struct mtk_vcodec_ctx *ctx, enum venc_start_opt opt,
		   struct venc_frm_buf *frm_buf, struct mtk_vcodec_mem *bs_buf,
		   struct venc_done_result *result)
{
	if (!ctx->drv_handle || !ctx->enc_if)
		return -EINVAL;
	return ctx->enc_if->encode(ctx->drv_handle, opt, frm_buf, bs_buf, result);
}

int venc_if_get_param(struct mtk_vcodec_ctx *ctx, enum venc_get_param_type type,
		      void *out)
{
	const struct venc_common_if *enc_if = ctx->enc_if;

	if (!enc_if)
		enc_if = get_enc_common_if();
	return enc_if->get_param(ctx->drv_handle, type, out);
}

int venc_if_set_param(struct mtk_vcodec_ctx *ctx, enum venc_set_param_type type,
		      struct venc_enc_param *in)
{
	if (!ctx->drv_handle || !ctx->enc_if)
		return -EINVAL;
	return ctx->enc_if->set_param(ctx->drv_handle, type, in);
}

int mtk_vcu_venc_lock(void *ctx_ptr, int core_id, bool sec)
{
	struct mtk_vcodec_ctx *ctx = ctx_ptr;
	struct mtk_vcodec_dev *dev;

	if (!ctx)
		return 0;
	dev = ctx->dev;
	if (down_trylock(&dev->enc_sem[0]))
		return -EBUSY;
	dev->enc_hw_locked[0] = sec ? VENC_LOCK_SEC : VENC_LOCK_NORMAL;
	return 0;
}

void mtk_vcu_venc_unlock(void *ctx_ptr, int core_id)
{
	struct mtk_vcodec_ctx *ctx = ctx_ptr;
	struct mtk_vcodec_dev *dev;

	if (!ctx)
		return;
	dev = ctx->dev;
	if (dev->enc_hw_locked[0] != VENC_LOCK_NONE) {
		dev->enc_hw_locked[0] = VENC_LOCK_NONE;
		up(&dev->enc_sem[0]);
	}
}

void mtk_vcu_venc_encode_prepare(void *ctx_ptr, unsigned int core_id,
				 unsigned long *flags)
{
	struct mtk_vcodec_ctx *ctx = ctx_ptr;
	struct mtk_vcodec_dev *dev;
	unsigned long irq_flags;

	if (!ctx)
		return;
	dev = ctx->dev;
	spin_lock_irqsave(&dev->irqlock, irq_flags);
	dev->curr_enc_ctx[0] = ctx;
	spin_unlock_irqrestore(&dev->irqlock, irq_flags);
	mtk_vcodec_enc_clock_on(&dev->pm, 0);
	enable_irq(dev->enc_irq);
}

void mtk_vcu_venc_encode_unprepare(void *ctx_ptr, unsigned int core_id,
				   unsigned long *flags)
{
	struct mtk_vcodec_ctx *ctx = ctx_ptr;
	struct mtk_vcodec_dev *dev;
	unsigned long irq_flags;

	if (!ctx)
		return;
	dev = ctx->dev;
	disable_irq(dev->enc_irq);
	mtk_vcodec_enc_clock_off(&dev->pm, 0);
	spin_lock_irqsave(&dev->irqlock, irq_flags);
	dev->curr_enc_ctx[0] = NULL;
	spin_unlock_irqrestore(&dev->irqlock, irq_flags);
}
