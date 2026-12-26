/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _MTK_VCODEC_UTIL_H_
#define _MTK_VCODEC_UTIL_H_

#include <linux/types.h>
#include <linux/dma-buf.h>
#include <linux/dma-direction.h>
#include <media/v4l2-mem2mem.h>

struct mtk_vcodec_mem {
	size_t length;
	size_t size;
	size_t data_offset;
	void *va;
	dma_addr_t dma_addr;
	struct dma_buf *dmabuf;
	__u32 flags;
	__u32 index;
	__s64 buf_fd;
};

enum mtk_vcodec_flags {
	NO_CAHCE_CLEAN		= 1,
	NO_CAHCE_INVALIDATE	= 1 << 1,
	CROP_CHANGED		= 1 << 2,
	REF_FREED		= 1 << 3
};

struct mtk_vcodec_ctx;
struct mtk_vcodec_dev;
struct vdec_fb;

extern int mtk_v4l2_dbg_level;
extern bool mtk_vcodec_dbg;

#define mtk_v4l2_debug(level, fmt, args...)				\
	do {								\
		if ((mtk_v4l2_dbg_level & (level)) == (level))		\
			pr_info("[MTK_V4L2] %s():%d: " fmt "\n",	\
				__func__, __LINE__, ##args);		\
	} while (0)

#define mtk_v4l2_err(fmt, args...)					\
	pr_err("[MTK_V4L2][ERROR] %s:%d: " fmt "\n", __func__, __LINE__, ##args)

#define mtk_v4l2_debug_enter()	mtk_v4l2_debug(8, "+")
#define mtk_v4l2_debug_leave()	mtk_v4l2_debug(8, "-")

#define mtk_vcodec_debug(h, fmt, args...)				\
	do {								\
		if (mtk_vcodec_dbg)					\
			pr_info("[MTK_VCODEC][%d]: %s() " fmt "\n",	\
				(h)->ctx->id, __func__, ##args);	\
	} while (0)

#define mtk_vcodec_err(h, fmt, args...)					\
	pr_err("[MTK_VCODEC][ERROR][%d]: %s() " fmt "\n",		\
	       (h)->ctx->id, __func__, ##args)

#define mtk_vcodec_debug_enter(h)	mtk_vcodec_debug(h, "+")
#define mtk_vcodec_debug_leave(h)	mtk_vcodec_debug(h, "-")

void __iomem *mtk_vcodec_get_dec_reg_addr(struct mtk_vcodec_ctx *ctx,
					  unsigned int reg_idx);
void __iomem *mtk_vcodec_get_enc_reg_addr(struct mtk_vcodec_ctx *ctx,
					  unsigned int reg_idx);
void mtk_vcodec_set_curr_ctx(struct mtk_vcodec_dev *dev,
			     struct mtk_vcodec_ctx *ctx, unsigned int hw_id);
struct mtk_vcodec_ctx *mtk_vcodec_get_curr_ctx(struct mtk_vcodec_dev *dev,
					       unsigned int hw_id);
struct vdec_fb *mtk_vcodec_get_fb(struct mtk_vcodec_ctx *ctx);
int mtk_vdec_put_fb(struct mtk_vcodec_ctx *ctx, int type);
void mtk_enc_put_buf(struct mtk_vcodec_ctx *ctx);
void v4l2_m2m_buf_queue_check(struct v4l2_m2m_ctx *m2m_ctx,
			      struct vb2_v4l2_buffer *vbuf);

/* Minimal dma_buf wrapper for kernel-owned coherent/noncoherent buffers */
struct dma_buf *mtk_vcodec_wrap_dma_buf(struct device *dev, void *va,
					dma_addr_t iova, size_t size,
					bool noncoherent);

#endif /* _MTK_VCODEC_UTIL_H_ */
