/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _MTK_VCODEC_ENC_H_
#define _MTK_VCODEC_ENC_H_

#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-core.h>
#include <media/videobuf2-v4l2.h>
#include "venc_drv_if.h"

struct mtk_video_enc_buf {
	union {
		struct v4l2_m2m_buffer m2m_buf;
		struct vb2_v4l2_buffer vb;
	};
	bool lastframe;
	struct venc_frm_buf frm_buf;
	struct mtk_vcodec_mem bs_buf;
	struct dma_buf *exp_dmabuf[MTK_VCODEC_MAX_PLANES];
};

extern const struct v4l2_ioctl_ops mtk_venc_ioctl_ops;
extern const struct v4l2_m2m_ops mtk_venc_m2m_ops;

void mtk_vcodec_enc_set_default_params(struct mtk_vcodec_ctx *ctx);
int mtk_vcodec_enc_ctrls_setup(struct mtk_vcodec_ctx *ctx);
int mtk_vcodec_enc_queue_init(void *priv, struct vb2_queue *src_vq,
			      struct vb2_queue *dst_vq);
void mtk_vcodec_enc_release(struct mtk_vcodec_ctx *ctx);
void mtk_vcodec_enc_empty_queues(struct file *file, struct mtk_vcodec_ctx *ctx);

#endif
