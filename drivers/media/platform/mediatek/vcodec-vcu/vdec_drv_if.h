/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _VDEC_DRV_IF_H_
#define _VDEC_DRV_IF_H_

#include "mtk_vcodec_drv.h"
#include "vdec_ipi_msg.h"

#define FB_ST_NORMAL		0
#define FB_ST_DISPLAY		(1 << 0)
#define FB_ST_FREE		(1 << 1)

struct vdec_fb {
	struct mtk_vcodec_mem fb_base[VIDEO_MAX_PLANES];
	unsigned int num_planes;
	unsigned int index;
	unsigned int status;
	u64 timestamp;
	int general_buf_fd;
	struct dma_buf *dma_general_buf;
	dma_addr_t dma_general_addr;
};

int vdec_if_init(struct mtk_vcodec_ctx *ctx, unsigned int fourcc);
void vdec_if_deinit(struct mtk_vcodec_ctx *ctx);
int vdec_if_decode(struct mtk_vcodec_ctx *ctx, struct mtk_vcodec_mem *bs,
		   struct vdec_fb *fb, unsigned int *src_chg);
int vdec_if_get_param(struct mtk_vcodec_ctx *ctx, enum vdec_get_param_type type,
		      void *out);
int vdec_if_set_param(struct mtk_vcodec_ctx *ctx, enum vdec_set_param_type type,
		      void *in);
void vdec_decode_prepare(struct mtk_vcodec_ctx *ctx, unsigned int hw_id);
void vdec_decode_unprepare(struct mtk_vcodec_ctx *ctx, unsigned int hw_id);

const struct vdec_common_if *get_dec_common_if(void);

#endif
