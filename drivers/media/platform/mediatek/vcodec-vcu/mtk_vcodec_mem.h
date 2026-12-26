/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _MTK_VCODEC_MEM_H_
#define _MTK_VCODEC_MEM_H_

#include <linux/dma-buf.h>
#include <linux/list.h>
#include <linux/mutex.h>
#include <linux/types.h>
#include <linux/atomic.h>
#include <media/videobuf2-core.h>
#include "mtk_vcu_controls.h"

#define CODEC_MAX_BUFFER		(128U)
#define CODEC_ALLOCATE_MAX_BUFFER_SIZE	0x10000000UL
#define CODEC_MSK(x)			((u64)(uintptr_t)(x))

struct mtk_vcu_mem {
	void *va;
	dma_addr_t iova;
	size_t size;
	struct dma_buf *dbuf;
	atomic_t ref_cnt;
};

struct vcu_pa_pages {
	struct list_head list;
	void *kva;
	dma_addr_t pa;
	size_t size;
	atomic_t ref_cnt;
};

struct mtk_vcu_queue {
	void *vcu;
	struct device *dev;
	struct device *cmdq_dev;
	struct mtk_vcu_mem bufs[CODEC_MAX_BUFFER];
	struct list_head pa_pages;
	unsigned int num_buffers;
	unsigned long map_buf_pa;
	struct mutex mmap_lock;
};

struct mtk_vcu_queue *mtk_vcu_mem_init(struct device *dev,
				       struct device *cmdq_dev);
void mtk_vcu_mem_release(struct mtk_vcu_queue *vcu_queue);
void *mtk_vcu_set_buffer(struct mtk_vcu_queue *vcu_queue,
			 struct mem_obj *mem_buff_data,
			 struct vb2_buffer *src_vb,
			 struct vb2_buffer *dst_vb);
void *mtk_vcu_get_buffer(struct mtk_vcu_queue *vcu_queue,
			 struct mem_obj *mem_buff_data);
void *mtk_vcu_get_page(struct mtk_vcu_queue *vcu_queue,
		       struct mem_obj *mem_buff_data);
int mtk_vcu_free_buffer(struct mtk_vcu_queue *vcu_queue,
			struct mem_obj *mem_buff_data);
int mtk_vcu_free_page(struct mtk_vcu_queue *vcu_queue,
		      struct mem_obj *mem_buff_data);
void mtk_vcu_buffer_ref_dec(struct mtk_vcu_queue *vcu_queue, void *va);
int vcu_buffer_flush_all(struct device *dev, struct mtk_vcu_queue *vcu_queue);
int vcu_buffer_cache_sync(struct device *dev, struct mtk_vcu_queue *vcu_queue,
			  dma_addr_t dma_addr, size_t size, int op);

#endif /* _MTK_VCODEC_MEM_H_ */
