// SPDX-License-Identifier: GPL-2.0
#include <linux/dma-mapping.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/pm_runtime.h>
#include <linux/slab.h>
#include <media/v4l2-event.h>
#include <media/v4l2-mem2mem.h>
#include "mtk_vcodec_drv.h"
#include "mtk_vcodec_enc.h"
#include "mtk_vcodec_pm.h"
#include "mtk_vcodec_intr.h"
#include "mtk_vcu.h"

static int fops_venc_open(struct file *file)
{
	struct mtk_vcodec_dev *dev = video_drvdata(file);
	struct mtk_vcodec_ctx *ctx;
	int ret;

	ctx = kzalloc_obj(*ctx, GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;

	mutex_lock(&dev->dev_mutex);
	v4l2_fh_init(&ctx->fh, video_devdata(file));
	file->private_data = &ctx->fh;
	v4l2_fh_add(&ctx->fh, file);
	INIT_LIST_HEAD(&ctx->list);
	ctx->dev = dev;
	ctx->type = MTK_INST_ENCODER;
	ctx->id = dev->id_counter++;
	mutex_init(&ctx->buf_lock);
	mutex_init(&ctx->worker_lock);
	mutex_init(&ctx->hw_status);
	init_waitqueue_head(&ctx->queue[0]);

	mtk_vcodec_enc_set_default_params(ctx);
	ret = mtk_vcodec_enc_ctrls_setup(ctx);
	if (ret)
		goto err_fh;
	ctx->fh.ctrl_handler = &ctx->ctrl_hdl;

	ctx->m2m_ctx = v4l2_m2m_ctx_init(dev->m2m_dev_enc, ctx,
					 mtk_vcodec_enc_queue_init);
	if (IS_ERR(ctx->m2m_ctx)) {
		ret = PTR_ERR(ctx->m2m_ctx);
		goto err_ctrl;
	}
	ctx->fh.m2m_ctx = ctx->m2m_ctx;
	list_add(&ctx->list, &dev->ctx_list);
	dev->enc_cnt++;
	mutex_unlock(&dev->dev_mutex);
	return 0;

err_ctrl:
	v4l2_ctrl_handler_free(&ctx->ctrl_hdl);
err_fh:
	v4l2_fh_del(&ctx->fh, file);
	v4l2_fh_exit(&ctx->fh);
	kfree(ctx);
	mutex_unlock(&dev->dev_mutex);
	return ret;
}

static int fops_venc_release(struct file *file)
{
	struct mtk_vcodec_dev *dev = video_drvdata(file);
	struct mtk_vcodec_ctx *ctx = fh_to_ctx(file->private_data);

	mutex_lock(&dev->dev_mutex);
	mtk_vcodec_enc_empty_queues(file, ctx);
	v4l2_m2m_ctx_release(ctx->m2m_ctx);
	flush_work(&ctx->encode_work);
	mtk_vcodec_enc_release(ctx);
	v4l2_fh_del(&ctx->fh, file);
	v4l2_fh_exit(&ctx->fh);
	v4l2_ctrl_handler_free(&ctx->ctrl_hdl);
	list_del_init(&ctx->list);
	kfree(ctx);
	if (dev->enc_cnt > 0)
		dev->enc_cnt--;
	mutex_unlock(&dev->dev_mutex);
	return 0;
}

static const struct v4l2_file_operations mtk_vcodec_enc_fops = {
	.owner = THIS_MODULE,
	.open = fops_venc_open,
	.release = fops_venc_release,
	.poll = v4l2_m2m_fop_poll,
	.unlocked_ioctl = video_ioctl2,
	.mmap = v4l2_m2m_fop_mmap,
};

static int mtk_vcodec_enc_probe(struct platform_device *pdev)
{
	struct mtk_vcodec_dev *dev;
	struct video_device *vfd;
	int ret;

	dev = devm_kzalloc(&pdev->dev, sizeof(*dev), GFP_KERNEL);
	if (!dev)
		return -ENOMEM;

	INIT_LIST_HEAD(&dev->ctx_list);
	dev->plat_dev = pdev;
	dev->vcu_plat_dev = vcu_get_plat_device(pdev);
	if (!dev->vcu_plat_dev)
		return -EPROBE_DEFER;

	ret = dma_set_mask_and_coherent(&pdev->dev, DMA_BIT_MASK(34));
	if (ret) {
		ret = dma_set_mask_and_coherent(&pdev->dev, DMA_BIT_MASK(32));
		if (ret)
			return ret;
	}

	ret = mtk_vcodec_init_enc_pm(dev);
	if (ret)
		return ret;

	dev->enc_reg_base[VENC_SYS] = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(dev->enc_reg_base[VENC_SYS])) {
		ret = PTR_ERR(dev->enc_reg_base[VENC_SYS]);
		goto err_pm;
	}

	ret = mtk_vcodec_enc_irq_setup(pdev, dev);
	if (ret)
		goto err_pm;

	sema_init(&dev->enc_sem[0], 1);
	mutex_init(&dev->dev_mutex);
	spin_lock_init(&dev->irqlock);

	ret = v4l2_device_register(&pdev->dev, &dev->v4l2_dev);
	if (ret)
		goto err_pm;

	vfd = video_device_alloc();
	if (!vfd) {
		ret = -ENOMEM;
		goto err_v4l2;
	}
	vfd->fops = &mtk_vcodec_enc_fops;
	vfd->ioctl_ops = &mtk_venc_ioctl_ops;
	vfd->release = video_device_release;
	vfd->lock = &dev->dev_mutex;
	vfd->v4l2_dev = &dev->v4l2_dev;
	vfd->vfl_dir = VFL_DIR_M2M;
	vfd->device_caps = V4L2_CAP_VIDEO_M2M_MPLANE | V4L2_CAP_STREAMING;
	strscpy(vfd->name, MTK_VCODEC_ENC_NAME, sizeof(vfd->name));
	video_set_drvdata(vfd, dev);
	dev->vfd_enc = vfd;
	platform_set_drvdata(pdev, dev);

	dev->m2m_dev_enc = v4l2_m2m_init(&mtk_venc_m2m_ops);
	if (IS_ERR(dev->m2m_dev_enc)) {
		ret = PTR_ERR(dev->m2m_dev_enc);
		goto err_vfd;
	}

	dev->encode_workqueue = alloc_ordered_workqueue(MTK_VCODEC_ENC_NAME,
							WQ_MEM_RECLAIM | WQ_FREEZABLE);
	if (!dev->encode_workqueue) {
		ret = -ENOMEM;
		goto err_m2m;
	}

	ret = video_register_device(vfd, VFL_TYPE_VIDEO, -1);
	if (ret)
		goto err_wq;

	dev_info(&pdev->dev, "MT6853 VENC registered as /dev/video%d\n", vfd->num);
	return 0;

err_wq:
	destroy_workqueue(dev->encode_workqueue);
err_m2m:
	v4l2_m2m_release(dev->m2m_dev_enc);
err_vfd:
	video_device_release(vfd);
err_v4l2:
	v4l2_device_unregister(&dev->v4l2_dev);
err_pm:
	pm_runtime_disable(&pdev->dev);
	return ret;
}

static void mtk_vcodec_enc_remove(struct platform_device *pdev)
{
	struct mtk_vcodec_dev *dev = platform_get_drvdata(pdev);

	video_unregister_device(dev->vfd_enc);
	destroy_workqueue(dev->encode_workqueue);
	v4l2_m2m_release(dev->m2m_dev_enc);
	v4l2_device_unregister(&dev->v4l2_dev);
	pm_runtime_disable(&pdev->dev);
}

static const struct of_device_id mtk_vcodec_enc_match[] = {
	{ .compatible = "mediatek,mt6853-vcodec-enc" },
	{ }
};
MODULE_DEVICE_TABLE(of, mtk_vcodec_enc_match);

static struct platform_driver mtk_vcodec_enc_driver = {
	.probe = mtk_vcodec_enc_probe,
	.remove = mtk_vcodec_enc_remove,
	.driver = {
		.name = MTK_VCODEC_ENC_NAME,
		.of_match_table = mtk_vcodec_enc_match,
	},
};
module_platform_driver(mtk_vcodec_enc_driver);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("MediaTek MT6853 VCU Video Encoder Driver");
