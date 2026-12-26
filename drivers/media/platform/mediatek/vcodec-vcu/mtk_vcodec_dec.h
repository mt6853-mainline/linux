/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _MTK_VCODEC_DEC_H_
#define _MTK_VCODEC_DEC_H_

#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-core.h>
#include <media/videobuf2-v4l2.h>
#include "vdec_drv_if.h"

#define VCODEC_DEC_ALIGNED_64	64
#define VCODEC_CAPABILITY_4K_DISABLED	0x10

enum eos_types {
	NON_EOS = 0,
	EOS_WITH_DATA = 1,
	EOS = 2,
};

struct mtk_video_dec_buf {
	union {
		struct v4l2_m2m_buffer m2m_buf;
		struct vb2_v4l2_buffer vb;
	};
	bool used;
	bool ready_to_display;
	bool queued_in_vb2;
	bool queued_in_v4l2;
	enum eos_types lastframe;
	struct mtk_vcodec_mem bs_buffer;
	struct vdec_fb frame_buffer;
	int flags;

	/* Lazily exported dma_bufs for MMAP vb2 buffers */
	struct dma_buf *exp_dmabuf[MTK_VCODEC_MAX_PLANES];

	/* Paired CPU-cached non-coherent HW DPB buffer for native NV12 detile */
	void *hw_va;
	dma_addr_t hw_dma;
	size_t hw_size;
	struct dma_buf *hw_dmabuf;
};

extern const struct v4l2_ioctl_ops mtk_vdec_ioctl_ops;
extern const struct v4l2_m2m_ops mtk_vdec_m2m_ops;

void mtk_vcodec_dec_set_default_params(struct mtk_vcodec_ctx *ctx);
int mtk_vcodec_dec_ctrls_setup(struct mtk_vcodec_ctx *ctx);
int mtk_vcodec_dec_queue_init(void *priv, struct vb2_queue *src_vq,
			      struct vb2_queue *dst_vq);
void mtk_vcodec_dec_release(struct mtk_vcodec_ctx *ctx);
void mtk_vcodec_dec_empty_queues(struct file *file, struct mtk_vcodec_ctx *ctx);

#endif
