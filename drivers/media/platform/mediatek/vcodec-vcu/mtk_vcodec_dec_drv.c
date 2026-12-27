// SPDX-License-Identifier: GPL-2.0
#include <linux/dma-mapping.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/pm_runtime.h>
#include <linux/slab.h>
#include <media/v4l2-event.h>
#include <media/v4l2-mem2mem.h>
#include "mtk_vcodec_dec.h"
#include "mtk_vcodec_pm.h"
#include "mtk_vcodec_drv.h"
#include "mtk_vcodec_intr.h"
#include "mtk_vcu.h"

static int fops_vcodec_open(struct file *file)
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
	ctx->type = MTK_INST_DECODER;
	ctx->id = dev->id_counter++;
	mutex_init(&ctx->buf_lock);
	mutex_init(&ctx->worker_lock);
	mutex_init(&ctx->hw_status);
	init_waitqueue_head(&ctx->queue[0]);
	init_waitqueue_head(&ctx->fm_wq);

	ctx->dec_flush_buf = kzalloc_obj(*ctx->dec_flush_buf, GFP_KERNEL);
	if (!ctx->dec_flush_buf) {
		ret = -ENOMEM;
		goto err_fh;
	}
	mtk_vcodec_dec_set_default_params(ctx);
	ret = mtk_vcodec_dec_ctrls_setup(ctx);
	if (ret)
		goto err_buf;
	ctx->fh.ctrl_handler = &ctx->ctrl_hdl;

	ctx->m2m_ctx = v4l2_m2m_ctx_init(dev->m2m_dev_dec, ctx,
					 mtk_vcodec_dec_queue_init);
	if (IS_ERR(ctx->m2m_ctx)) {
		ret = PTR_ERR(ctx->m2m_ctx);
		goto err_ctrl;
	}
	ctx->fh.m2m_ctx = ctx->m2m_ctx;
	ctx->dec_flush_buf->vb.vb2_buf.vb2_queue =
		v4l2_m2m_get_vq(ctx->m2m_ctx, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE);
	ctx->dec_flush_buf->vb.vb2_buf.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	list_add(&ctx->list, &dev->ctx_list);
	dev->dec_cnt++;
	mutex_unlock(&dev->dev_mutex);
	return 0;

err_ctrl:
	v4l2_ctrl_handler_free(&ctx->ctrl_hdl);
err_buf:
	kfree(ctx->dec_flush_buf);
err_fh:
	v4l2_fh_del(&ctx->fh, file);
	v4l2_fh_exit(&ctx->fh);
	kfree(ctx);
	mutex_unlock(&dev->dev_mutex);
	return ret;
}

static int fops_vcodec_release(struct file *file)
{
	struct mtk_vcodec_dev *dev = video_drvdata(file);
	struct mtk_vcodec_ctx *ctx = fh_to_ctx(file->private_data);

	mutex_lock(&dev->dev_mutex);
	mtk_vcodec_dec_empty_queues(file, ctx);
	v4l2_m2m_ctx_release(ctx->m2m_ctx);
	flush_work(&ctx->decode_work);
	mtk_vcodec_dec_release(ctx);
	v4l2_fh_del(&ctx->fh, file);
	v4l2_fh_exit(&ctx->fh);
	v4l2_ctrl_handler_free(&ctx->ctrl_hdl);
	list_del_init(&ctx->list);
	kfree(ctx->dec_flush_buf);
	kfree(ctx);
	if (dev->dec_cnt > 0)
		dev->dec_cnt--;
	mutex_unlock(&dev->dev_mutex);
	return 0;
}

static __poll_t fops_vcodec_poll(struct file *file,
				 struct poll_table_struct *wait)
{
	struct mtk_vcodec_ctx *ctx = fh_to_ctx(file->private_data);
	__poll_t res = v4l2_m2m_fop_poll(file, wait);

	/* Avoid spurious POLLERR before CAPTURE queue has buffers (FFmpeg 5.1) */
	if ((ctx->state < MTK_STATE_HEADER || ctx->res_chg_pending) &&
	    !v4l2_event_pending(&ctx->fh))
		res &= ~EPOLLERR;
	return res;
}

static const struct v4l2_file_operations mtk_vcodec_dec_fops = {
	.owner = THIS_MODULE,
	.open = fops_vcodec_open,
	.release = fops_vcodec_release,
	.poll = fops_vcodec_poll,
	.unlocked_ioctl = video_ioctl2,
	.mmap = v4l2_m2m_fop_mmap,
};

static int mtk_vcodec_dec_probe(struct platform_device *pdev)
{
	struct mtk_vcodec_dev *dev;
	struct video_device *vfd;
	struct resource *res;
	int i, ret;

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

	ret = mtk_vcodec_init_dec_pm(dev);
	if (ret)
		return ret;

	for (i = VDEC_SYS; i < NUM_MAX_VDEC_REG_BASE; i++) {
		res = platform_get_resource(pdev, IORESOURCE_MEM, i);
		if (!res) {
			ret = -ENXIO;
			goto err_pm;
		}
		if (i == VDEC_SYS)
			/* Overlaps vdecsys clock-controller@1602f000 */
			dev->dec_reg_base[i] = devm_ioremap(&pdev->dev, res->start,
							    resource_size(res));
		else
			dev->dec_reg_base[i] = devm_ioremap_resource(&pdev->dev, res);
		if (IS_ERR_OR_NULL(dev->dec_reg_base[i])) {
			ret = dev->dec_reg_base[i] ?
			      PTR_ERR(dev->dec_reg_base[i]) : -ENOMEM;
			goto err_pm;
		}
	}

	ret = mtk_vcodec_dec_irq_setup(pdev, dev);
	if (ret)
		goto err_pm;

	sema_init(&dev->dec_sem[0], 1);
	spin_lock_init(&dev->dec_power_lock[0]);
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
	vfd->fops = &mtk_vcodec_dec_fops;
	vfd->ioctl_ops = &mtk_vdec_ioctl_ops;
	vfd->release = video_device_release;
	vfd->lock = &dev->dev_mutex;
	vfd->v4l2_dev = &dev->v4l2_dev;
	vfd->vfl_dir = VFL_DIR_M2M;
	vfd->device_caps = V4L2_CAP_VIDEO_M2M_MPLANE | V4L2_CAP_STREAMING;
	strscpy(vfd->name, MTK_VCODEC_DEC_NAME, sizeof(vfd->name));
	video_set_drvdata(vfd, dev);
	dev->vfd_dec = vfd;
	platform_set_drvdata(pdev, dev);

	dev->m2m_dev_dec = v4l2_m2m_init(&mtk_vdec_m2m_ops);
	if (IS_ERR(dev->m2m_dev_dec)) {
		ret = PTR_ERR(dev->m2m_dev_dec);
		goto err_vfd;
	}

	dev->decode_workqueue = alloc_ordered_workqueue(MTK_VCODEC_DEC_NAME,
							WQ_MEM_RECLAIM | WQ_FREEZABLE);
	if (!dev->decode_workqueue) {
		ret = -ENOMEM;
		goto err_m2m;
	}

	ret = video_register_device(vfd, VFL_TYPE_VIDEO, -1);
	if (ret)
		goto err_wq;

	dev_info(&pdev->dev, "MT6853 VDEC registered as /dev/video%d\n", vfd->num);
	return 0;

err_wq:
	destroy_workqueue(dev->decode_workqueue);
err_m2m:
	v4l2_m2m_release(dev->m2m_dev_dec);
err_vfd:
	video_device_release(vfd);
err_v4l2:
	v4l2_device_unregister(&dev->v4l2_dev);
err_pm:
	pm_runtime_disable(&pdev->dev);
	return ret;
}

static void mtk_vcodec_dec_remove(struct platform_device *pdev)
{
	struct mtk_vcodec_dev *dev = platform_get_drvdata(pdev);

	video_unregister_device(dev->vfd_dec);
	destroy_workqueue(dev->decode_workqueue);
	v4l2_m2m_release(dev->m2m_dev_dec);
	v4l2_device_unregister(&dev->v4l2_dev);
	pm_runtime_disable(&pdev->dev);
}

static const struct of_device_id mtk_vcodec_dec_match[] = {
	{ .compatible = "mediatek,mt6853-vcodec-dec" },
	{ }
};
MODULE_DEVICE_TABLE(of, mtk_vcodec_dec_match);

static struct platform_driver mtk_vcodec_dec_driver = {
	.probe = mtk_vcodec_dec_probe,
	.remove = mtk_vcodec_dec_remove,
	.driver = {
		.name = MTK_VCODEC_DEC_NAME,
		.of_match_table = mtk_vcodec_dec_match,
	},
};
module_platform_driver(mtk_vcodec_dec_driver);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("MediaTek MT6853 VCU Video Decoder Driver");
