// SPDX-License-Identifier: GPL-2.0
#include <linux/dma-buf.h>
#include <linux/dma-mapping.h>
#include <linux/module.h>
#include <linux/slab.h>
#include "mtk_vcodec_drv.h"
#include "mtk_vcodec_util.h"

int mtk_v4l2_dbg_level;
module_param(mtk_v4l2_dbg_level, int, 0644);
bool mtk_vcodec_dbg;
module_param(mtk_vcodec_dbg, bool, 0644);

void __iomem *mtk_vcodec_get_dec_reg_addr(struct mtk_vcodec_ctx *ctx,
					  unsigned int reg_idx)
{
	if (!ctx || reg_idx >= NUM_MAX_VDEC_REG_BASE)
		return NULL;
	return ctx->dev->dec_reg_base[reg_idx];
}

void __iomem *mtk_vcodec_get_enc_reg_addr(struct mtk_vcodec_ctx *ctx,
					  unsigned int reg_idx)
{
	if (!ctx || reg_idx >= NUM_MAX_VENC_REG_BASE)
		return NULL;
	return ctx->dev->enc_reg_base[reg_idx];
}

void mtk_vcodec_set_curr_ctx(struct mtk_vcodec_dev *dev,
			     struct mtk_vcodec_ctx *ctx, unsigned int hw_id)
{
	unsigned long flags;

	if (hw_id >= MTK_VDEC_HW_NUM)
		return;
	spin_lock_irqsave(&dev->irqlock, flags);
	dev->curr_dec_ctx[hw_id] = ctx;
	spin_unlock_irqrestore(&dev->irqlock, flags);
}

struct mtk_vcodec_ctx *mtk_vcodec_get_curr_ctx(struct mtk_vcodec_dev *dev,
					       unsigned int hw_id)
{
	struct mtk_vcodec_ctx *ctx;
	unsigned long flags;

	if (hw_id >= MTK_VDEC_HW_NUM)
		return NULL;
	spin_lock_irqsave(&dev->irqlock, flags);
	ctx = dev->curr_dec_ctx[hw_id];
	spin_unlock_irqrestore(&dev->irqlock, flags);
	return ctx;
}

void v4l2_m2m_buf_queue_check(struct v4l2_m2m_ctx *m2m_ctx,
			      struct vb2_v4l2_buffer *vbuf)
{
	v4l2_m2m_buf_queue(m2m_ctx, vbuf);
}

/* Lightweight dma_buf wrapper for non-coherent/coherent HW DPB buffers */
struct mtk_wrap_buf {
	struct device *dev;
	void *va;
	dma_addr_t iova;
	size_t size;
	bool noncoherent;
};

static struct sg_table *mtk_wrap_map(struct dma_buf_attachment *attach,
				     enum dma_data_direction dir)
{
	struct mtk_wrap_buf *wb = attach->dmabuf->priv;
	struct sg_table *sgt;
	int ret;

	sgt = kzalloc_obj(*sgt, GFP_KERNEL);
	if (!sgt)
		return ERR_PTR(-ENOMEM);
	if (wb->noncoherent) {
		struct page *page = virt_to_page(wb->va);

		ret = sg_alloc_table(sgt, 1, GFP_KERNEL);
		if (!ret)
			sg_set_page(sgt->sgl, page, wb->size,
				    offset_in_page(wb->va));
	} else {
		ret = dma_get_sgtable(wb->dev, sgt, wb->va, wb->iova, wb->size);
	}
	if (ret < 0) {
		kfree(sgt);
		return ERR_PTR(ret);
	}
	sg_dma_address(sgt->sgl) = wb->iova;
	sg_dma_len(sgt->sgl) = wb->size;
	return sgt;
}

static void mtk_wrap_unmap(struct dma_buf_attachment *attach,
			   struct sg_table *sgt, enum dma_data_direction dir)
{
	sg_free_table(sgt);
	kfree(sgt);
}

static void mtk_wrap_release(struct dma_buf *dbuf)
{
	kfree(dbuf->priv);
}

static int mtk_wrap_mmap(struct dma_buf *dbuf, struct vm_area_struct *vma)
{
	struct mtk_wrap_buf *wb = dbuf->priv;

	if (wb->noncoherent)
		return dma_mmap_pages(wb->dev, vma, wb->size,
				      virt_to_page(wb->va));
	return dma_mmap_coherent(wb->dev, vma, wb->va, wb->iova, wb->size);
}

static const struct dma_buf_ops mtk_wrap_dmabuf_ops = {
	.map_dma_buf = mtk_wrap_map,
	.unmap_dma_buf = mtk_wrap_unmap,
	.release = mtk_wrap_release,
	.mmap = mtk_wrap_mmap,
};

struct dma_buf *mtk_vcodec_wrap_dma_buf(struct device *dev, void *va,
					dma_addr_t iova, size_t size,
					bool noncoherent)
{
	DEFINE_DMA_BUF_EXPORT_INFO(exp_info);
	struct mtk_wrap_buf *wb;
	struct dma_buf *dbuf;

	wb = kzalloc_obj(*wb, GFP_KERNEL);
	if (!wb)
		return ERR_PTR(-ENOMEM);
	wb->dev = dev;
	wb->va = va;
	wb->iova = iova;
	wb->size = size;
	wb->noncoherent = noncoherent;

	exp_info.ops = &mtk_wrap_dmabuf_ops;
	exp_info.size = size;
	exp_info.flags = O_RDWR | O_CLOEXEC;
	exp_info.priv = wb;
	dbuf = dma_buf_export(&exp_info);
	if (IS_ERR(dbuf)) {
		kfree(wb);
		return dbuf;
	}
	return dbuf;
}
