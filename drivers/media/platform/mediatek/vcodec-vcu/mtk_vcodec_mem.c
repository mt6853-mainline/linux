// SPDX-License-Identifier: GPL-2.0
/*
 * MT6853 VCU coherent/dma-buf memory queue for Linux 7.3.
 */
#include <linux/dma-mapping.h>
#include <linux/slab.h>
#include <linux/file.h>
#include <media/videobuf2-dma-contig.h>
#include "mtk_vcodec_mem.h"

struct mtk_vcu_queue *mtk_vcu_mem_init(struct device *dev,
				       struct device *cmdq_dev)
{
	struct mtk_vcu_queue *q;

	q = kzalloc_obj(*q, GFP_KERNEL);
	if (!q)
		return NULL;
	INIT_LIST_HEAD(&q->pa_pages);
	q->dev = dev;
	q->cmdq_dev = cmdq_dev;
	mutex_init(&q->mmap_lock);
	return q;
}

void mtk_vcu_mem_release(struct mtk_vcu_queue *q)
{
	struct mtk_vcu_mem *buf;
	struct vcu_pa_pages *tmp, *next;
	unsigned int i;

	mutex_lock(&q->mmap_lock);
	for (i = 0; i < q->num_buffers; i++) {
		buf = &q->bufs[i];
		if (buf->dbuf)
			dma_buf_put(buf->dbuf);
		else if (buf->va)
			dma_free_coherent(q->dev, buf->size, buf->va, buf->iova);
		buf->va = NULL;
		buf->dbuf = NULL;
	}
	q->num_buffers = 0;

	list_for_each_entry_safe(tmp, next, &q->pa_pages, list) {
		dma_free_coherent(q->cmdq_dev, tmp->size, tmp->kva, tmp->pa);
		list_del(&tmp->list);
		kfree(tmp);
	}
	mutex_unlock(&q->mmap_lock);
	kfree(q);
}

void *mtk_vcu_set_buffer(struct mtk_vcu_queue *q,
			 struct mem_obj *mem_buff_data,
			 struct vb2_buffer *src_vb,
			 struct vb2_buffer *dst_vb)
{
	struct mtk_vcu_mem *buf;
	unsigned int i, plane;
	struct dma_buf *dbuf = NULL;
	dma_addr_t match_addr = 0;
	size_t match_sz = 0;

	if (!mem_buff_data->len || mem_buff_data->len > CODEC_ALLOCATE_MAX_BUFFER_SIZE)
		return ERR_PTR(-EINVAL);

	mutex_lock(&q->mmap_lock);
	for (i = 0; i < q->num_buffers; i++) {
		if ((u64)q->bufs[i].iova == mem_buff_data->iova) {
			atomic_inc(&q->bufs[i].ref_cnt);
			mutex_unlock(&q->mmap_lock);
			return q->bufs[i].va ? q->bufs[i].va : q->bufs[i].dbuf;
		}
	}

	if (q->num_buffers >= CODEC_MAX_BUFFER) {
		mutex_unlock(&q->mmap_lock);
		return ERR_PTR(-ENOMEM);
	}

	if (src_vb) {
		for (plane = 0; plane < src_vb->num_planes; plane++) {
			dma_addr_t da = vb2_dma_contig_plane_dma_addr(src_vb, plane);

			if (da == (dma_addr_t)mem_buff_data->iova) {
				dbuf = src_vb->planes[plane].dbuf;
				match_addr = da;
				match_sz = src_vb->planes[plane].length;
				break;
			}
		}
	}
	if (!dbuf && dst_vb) {
		for (plane = 0; plane < dst_vb->num_planes; plane++) {
			dma_addr_t da = vb2_dma_contig_plane_dma_addr(dst_vb, plane);

			if (da == (dma_addr_t)mem_buff_data->iova) {
				dbuf = dst_vb->planes[plane].dbuf;
				match_addr = da;
				match_sz = dst_vb->planes[plane].length;
				break;
			}
		}
	}

	if (!dbuf) {
		mutex_unlock(&q->mmap_lock);
		return ERR_PTR(-ENOENT);
	}

	buf = &q->bufs[q->num_buffers++];
	buf->dbuf = dbuf;
	buf->va = NULL;
	buf->iova = match_addr;
	buf->size = match_sz;
	get_dma_buf(dbuf);
	atomic_set(&buf->ref_cnt, 1);
	mutex_unlock(&q->mmap_lock);
	return buf->dbuf;
}

void *mtk_vcu_get_buffer(struct mtk_vcu_queue *q,
			 struct mem_obj *mem_buff_data)
{
	struct mtk_vcu_mem *buf;
	dma_addr_t dma_addr = 0;
	size_t size = PAGE_ALIGN(mem_buff_data->len);
	void *va;

	if (!mem_buff_data->len || mem_buff_data->len > CODEC_ALLOCATE_MAX_BUFFER_SIZE)
		return ERR_PTR(-EINVAL);

	mutex_lock(&q->mmap_lock);
	if (q->num_buffers >= CODEC_MAX_BUFFER) {
		mutex_unlock(&q->mmap_lock);
		return ERR_PTR(-ENOMEM);
	}

	va = dma_alloc_coherent(q->dev, size, &dma_addr, GFP_KERNEL);
	if (!va) {
		mutex_unlock(&q->mmap_lock);
		return ERR_PTR(-ENOMEM);
	}

	buf = &q->bufs[q->num_buffers++];
	buf->va = va;
	buf->iova = dma_addr;
	buf->size = size;
	buf->dbuf = NULL;
	atomic_set(&buf->ref_cnt, 1);

	mem_buff_data->iova = dma_addr;
	mem_buff_data->va = CODEC_MSK(va);
	mem_buff_data->pa = 0;
	mem_buff_data->len = size;
	mutex_unlock(&q->mmap_lock);
	return va;
}

void *mtk_vcu_get_page(struct mtk_vcu_queue *q, struct mem_obj *mem_buff_data)
{
	dma_addr_t pa = 0;
	size_t size = mem_buff_data->len ? PAGE_ALIGN(mem_buff_data->len) : PAGE_SIZE;
	struct vcu_pa_pages *tmp;
	void *va;

	va = dma_alloc_coherent(q->cmdq_dev, size, &pa, GFP_KERNEL | GFP_DMA32);
	if (!va)
		return ERR_PTR(-ENOMEM);

	tmp = kzalloc_obj(*tmp, GFP_KERNEL);
	if (!tmp) {
		dma_free_coherent(q->cmdq_dev, size, va, pa);
		return ERR_PTR(-ENOMEM);
	}

	mutex_lock(&q->mmap_lock);
	tmp->pa = pa;
	tmp->kva = va;
	tmp->size = size;
	atomic_set(&tmp->ref_cnt, 1);
	list_add_tail(&tmp->list, &q->pa_pages);
	mem_buff_data->pa = pa;
	mem_buff_data->va = CODEC_MSK(va);
	mem_buff_data->iova = 0;
	mem_buff_data->len = size;
	mutex_unlock(&q->mmap_lock);
	return va;
}

int mtk_vcu_free_buffer(struct mtk_vcu_queue *q, struct mem_obj *mem_buff_data)
{
	struct mtk_vcu_mem *buf;
	unsigned int i, last;
	int ret = -EINVAL;

	mutex_lock(&q->mmap_lock);
	for (i = 0; i < q->num_buffers; i++) {
		buf = &q->bufs[i];
		if (buf->dbuf)
			continue;
		if (mem_buff_data->va == CODEC_MSK(buf->va) &&
		    mem_buff_data->iova == (u64)buf->iova) {
			dma_free_coherent(q->dev, buf->size, buf->va, buf->iova);
			last = q->num_buffers - 1;
			if (last != i)
				q->bufs[i] = q->bufs[last];
			memset(&q->bufs[last], 0, sizeof(q->bufs[last]));
			q->num_buffers--;
			ret = 0;
			break;
		}
	}
	mutex_unlock(&q->mmap_lock);
	return ret;
}

int mtk_vcu_free_page(struct mtk_vcu_queue *q, struct mem_obj *mem_buff_data)
{
	struct vcu_pa_pages *tmp, *next;
	int ret = -EINVAL;

	mutex_lock(&q->mmap_lock);
	list_for_each_entry_safe(tmp, next, &q->pa_pages, list) {
		if ((u64)tmp->pa == mem_buff_data->pa ||
		    (u32)tmp->pa == (u32)mem_buff_data->pa) {
			dma_free_coherent(q->cmdq_dev, tmp->size, tmp->kva, tmp->pa);
			list_del(&tmp->list);
			kfree(tmp);
			ret = 0;
			break;
		}
	}
	mutex_unlock(&q->mmap_lock);
	return ret;
}

void mtk_vcu_buffer_ref_dec(struct mtk_vcu_queue *q, void *handle)
{
	unsigned int i;

	mutex_lock(&q->mmap_lock);
	for (i = 0; i < q->num_buffers; i++) {
		if (q->bufs[i].va == handle || q->bufs[i].dbuf == handle) {
			if (atomic_read(&q->bufs[i].ref_cnt) > 0)
				atomic_dec(&q->bufs[i].ref_cnt);
			break;
		}
	}
	mutex_unlock(&q->mmap_lock);
}

int vcu_buffer_flush_all(struct device *dev, struct mtk_vcu_queue *q)
{
	unsigned int i;

	mutex_lock(&q->mmap_lock);
	for (i = 0; i < q->num_buffers; i++) {
		if (q->bufs[i].dbuf) {
			dma_buf_begin_cpu_access(q->bufs[i].dbuf, DMA_TO_DEVICE);
			dma_buf_end_cpu_access(q->bufs[i].dbuf, DMA_TO_DEVICE);
		}
	}
	mutex_unlock(&q->mmap_lock);
	return 0;
}

int vcu_buffer_cache_sync(struct device *dev, struct mtk_vcu_queue *q,
			  dma_addr_t dma_addr, size_t size, int op)
{
	unsigned int i;

	mutex_lock(&q->mmap_lock);
	for (i = 0; i < q->num_buffers; i++) {
		struct mtk_vcu_mem *buf = &q->bufs[i];

		if (dma_addr >= buf->iova &&
		    dma_addr + size <= buf->iova + buf->size) {
			if (buf->dbuf) {
				dma_buf_begin_cpu_access(buf->dbuf, op);
				dma_buf_end_cpu_access(buf->dbuf, op);
			}
			mutex_unlock(&q->mmap_lock);
			return 0;
		}
	}
	mutex_unlock(&q->mmap_lock);
	return 0;
}
