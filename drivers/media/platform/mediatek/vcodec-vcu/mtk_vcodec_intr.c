// SPDX-License-Identifier: GPL-2.0
#include <linux/errno.h>
#include <linux/io.h>
#include <linux/wait.h>
#include "mtk_vcodec_intr.h"

int mtk_vcodec_wait_for_done_ctx(struct mtk_vcodec_ctx *ctx, int core_id,
				 int command, unsigned int timeout_ms)
{
	long ret;

	core_id = 0;
	ret = wait_event_interruptible_timeout(ctx->queue[core_id],
					       ctx->int_cond[core_id],
					       msecs_to_jiffies(timeout_ms));
	ctx->int_cond[core_id] = 0;
	ctx->int_type = 0;
	if (ret <= 0) {
		mtk_v4l2_err("[%d] wait irq timeout/interrupted ret=%ld",
			     ctx->id, ret);
		return -1;
	}
	return 0;
}

static irqreturn_t mtk_vcodec_dec_irq_handler(int irq, void *priv)
{
	struct mtk_vcodec_dev *dev = priv;
	struct mtk_vcodec_ctx *ctx;
	void __iomem *misc_irq;
	u32 cg_status, dec_done;

	ctx = mtk_vcodec_get_curr_ctx(dev, 0);
	if (!ctx)
		return IRQ_NONE;

	cg_status = readl(dev->dec_reg_base[VDEC_SYS]);
	if ((cg_status & MTK_VDEC_HW_ACTIVE) != 0)
		return IRQ_HANDLED;

	misc_irq = dev->dec_reg_base[VDEC_MISC] + MTK_VDEC_IRQ_CFG_REG;
	dec_done = readl(misc_irq);
	ctx->irq_status = dec_done;
	if ((dec_done & MTK_VDEC_IRQ_STATUS_DEC_SUCCESS) !=
	    MTK_VDEC_IRQ_STATUS_DEC_SUCCESS)
		return IRQ_HANDLED;

	writel(readl(misc_irq) | MTK_VDEC_IRQ_CFG, misc_irq);
	writel(readl(misc_irq) & ~MTK_VDEC_IRQ_CLR, misc_irq);

	ctx->int_cond[0] = 1;
	wake_up_interruptible(&ctx->queue[0]);
	return IRQ_HANDLED;
}

static irqreturn_t mtk_vcodec_enc_irq_handler(int irq, void *priv)
{
	struct mtk_vcodec_dev *dev = priv;
	struct mtk_vcodec_ctx *ctx;
	unsigned long flags;
	void __iomem *ack;
	u32 st;

	spin_lock_irqsave(&dev->irqlock, flags);
	ctx = dev->curr_enc_ctx[0];
	spin_unlock_irqrestore(&dev->irqlock, flags);
	if (!ctx)
		return IRQ_HANDLED;

	st = readl(dev->enc_reg_base[VENC_SYS] + MTK_VENC_IRQ_STATUS_OFFSET);
	ctx->irq_status = st;
	ack = dev->enc_reg_base[VENC_SYS] + MTK_VENC_IRQ_ACK_OFFSET;
	if (st)
		writel(st & (MTK_VENC_IRQ_STATUS_PAUSE | MTK_VENC_IRQ_STATUS_SWITCH |
			     MTK_VENC_IRQ_STATUS_DRAM | MTK_VENC_IRQ_STATUS_SPS |
			     MTK_VENC_IRQ_STATUS_PPS | MTK_VENC_IRQ_STATUS_FRM |
			     MTK_VENC_IRQ_STATUS_VPS), ack);

	ctx->int_cond[0] = 1;
	ctx->int_type = MTK_INST_IRQ_RECEIVED;
	wake_up_interruptible(&ctx->queue[0]);
	return IRQ_HANDLED;
}

int mtk_vcodec_dec_irq_setup(struct platform_device *pdev,
			     struct mtk_vcodec_dev *dev)
{
	int ret;

	dev->dec_irq[0] = platform_get_irq(pdev, 0);
	if (dev->dec_irq[0] < 0)
		return dev->dec_irq[0];
	ret = devm_request_irq(&pdev->dev, dev->dec_irq[0],
			       mtk_vcodec_dec_irq_handler,
			       IRQF_NO_THREAD, pdev->name, dev);
	if (ret)
		return ret;
	disable_irq(dev->dec_irq[0]);
	return 0;
}

int mtk_vcodec_enc_irq_setup(struct platform_device *pdev,
			     struct mtk_vcodec_dev *dev)
{
	int ret;

	dev->enc_irq = platform_get_irq(pdev, 0);
	if (dev->enc_irq < 0)
		return dev->enc_irq;
	ret = devm_request_irq(&pdev->dev, dev->enc_irq,
			       mtk_vcodec_enc_irq_handler,
			       0, pdev->name, dev);
	if (ret)
		return ret;
	disable_irq(dev->enc_irq);
	return 0;
}
