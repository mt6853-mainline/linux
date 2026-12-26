/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _VENC_DRV_IF_H_
#define _VENC_DRV_IF_H_

#include "mtk_vcodec_drv.h"
#include "venc_ipi_msg.h"

enum venc_start_opt {
	VENC_START_OPT_ENCODE_SEQUENCE_HEADER = 0,
	VENC_START_OPT_ENCODE_FRAME,
	VENC_START_OPT_ENCODE_FRAME_FINAL,
};

struct venc_done_result {
	unsigned long bs_va;
	unsigned long frm_va;
	unsigned int bs_size;
	bool is_key_frm;
};

int venc_if_init(struct mtk_vcodec_ctx *ctx, unsigned int fourcc);
int venc_if_encode(struct mtk_vcodec_ctx *ctx, enum venc_start_opt opt,
		   struct venc_frm_buf *frm_buf, struct mtk_vcodec_mem *bs_buf,
		   struct venc_done_result *result);
int venc_if_get_param(struct mtk_vcodec_ctx *ctx, enum venc_get_param_type type,
		      void *out);
int venc_if_set_param(struct mtk_vcodec_ctx *ctx, enum venc_set_param_type type,
		      struct venc_enc_param *in);
int venc_if_deinit(struct mtk_vcodec_ctx *ctx);
const struct venc_common_if *get_enc_common_if(void);

#endif
