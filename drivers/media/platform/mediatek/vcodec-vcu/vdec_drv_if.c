// SPDX-License-Identifier: GPL-2.0
#include <linux/interrupt.h>
#include <linux/semaphore.h>
#include "mtk_vcodec_pm.h"
#include "mtk_vcu.h"
#include "vdec_drv_base.h"
#include "vdec_drv_if.h"

int vdec_if_init(struct mtk_vcodec_ctx *ctx, unsigned int fourcc)
{
	int ret;

	ctx->dec_if = get_dec_common_if();
	ret = ctx->dec_if->init(ctx, &ctx->drv_handle);
	if (ret)
		ctx->drv_handle = 0;
	return ret;
}

void vdec_if_deinit(struct mtk_vcodec_ctx *ctx)
{
	if (!ctx->drv_handle || !ctx->dec_if)
		return;
	ctx->dec_if->deinit(ctx->drv_handle);
	ctx->drv_handle = 0;
}

int vdec_if_decode(struct mtk_vcodec_ctx *ctx, struct mtk_vcodec_mem *bs,
		   struct vdec_fb *fb, unsigned int *src_chg)
{
	if (!ctx->drv_handle || !ctx->dec_if)
		return -EINVAL;
	return ctx->dec_if->decode(ctx->drv_handle, bs, fb, src_chg);
}

int vdec_if_get_param(struct mtk_vcodec_ctx *ctx, enum vdec_get_param_type type,
		      void *out)
{
	const struct vdec_common_if *dec_if = ctx->dec_if;

	if (!dec_if)
		dec_if = get_dec_common_if();
	return dec_if->get_param(ctx->drv_handle, type, out);
}

int vdec_if_set_param(struct mtk_vcodec_ctx *ctx, enum vdec_set_param_type type,
		      void *in)
{
	if (!ctx->drv_handle || !ctx->dec_if)
		return -EINVAL;
	return ctx->dec_if->set_param(ctx->drv_handle, type, in);
}

void vdec_decode_prepare(struct mtk_vcodec_ctx *ctx, unsigned int hw_id)
{
	struct mtk_vcodec_dev *dev;

	if (!ctx)
		return;
	hw_id = 0;
	dev = ctx->dev;
	mutex_lock(&ctx->hw_status);
	down(&dev->dec_sem[hw_id]);
	ctx->hw_locked[hw_id] = 1;
	mtk_vcodec_set_curr_ctx(dev, ctx, hw_id);
	mtk_vcodec_dec_clock_on(&dev->pm, hw_id);
	enable_irq(dev->dec_irq[hw_id]);
	mutex_unlock(&ctx->hw_status);
}

void vdec_decode_unprepare(struct mtk_vcodec_ctx *ctx, unsigned int hw_id)
{
	struct mtk_vcodec_dev *dev;

	if (!ctx)
		return;
	hw_id = 0;
	dev = ctx->dev;
	mutex_lock(&ctx->hw_status);
	if (ctx->hw_locked[hw_id]) {
		disable_irq(dev->dec_irq[hw_id]);
		mtk_vcodec_dec_clock_off(&dev->pm, hw_id);
		mtk_vcodec_set_curr_ctx(dev, NULL, hw_id);
		ctx->hw_locked[hw_id] = 0;
		up(&dev->dec_sem[hw_id]);
	}
	mutex_unlock(&ctx->hw_status);
}

void mtk_vcu_vdec_check_release_lock(void *ctx_ptr)
{
	struct mtk_vcodec_ctx *ctx = ctx_ptr;

	if (ctx)
		vdec_decode_unprepare(ctx, MTK_VDEC_CORE);
}
