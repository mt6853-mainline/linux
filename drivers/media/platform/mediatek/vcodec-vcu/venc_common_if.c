// SPDX-License-Identifier: GPL-2.0
#include <linux/slab.h>
#include "mtk_vcodec_drv.h"
#include "venc_drv_base.h"
#include "venc_vcu_if.h"

struct venc_inst {
	struct mtk_vcodec_ctx *ctx;
	struct venc_vcu_inst vcu_inst;
	struct venc_vsi *vsi;
};

static unsigned int venc_h265_get_profile(unsigned int profile)
{
	switch (profile) {
	case V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN:
		return 2;
	case V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN_10:
		return 4;
	case V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN_STILL_PICTURE:
		return 8;
	default:
		return 2;
	}
}

static unsigned int venc_h265_get_level(unsigned int level, unsigned int tier)
{
	switch (level) {
	case V4L2_MPEG_VIDEO_HEVC_LEVEL_1:   return tier ? 1 : 0;
	case V4L2_MPEG_VIDEO_HEVC_LEVEL_2:   return tier ? 3 : 2;
	case V4L2_MPEG_VIDEO_HEVC_LEVEL_2_1: return tier ? 5 : 4;
	case V4L2_MPEG_VIDEO_HEVC_LEVEL_3:   return tier ? 7 : 6;
	case V4L2_MPEG_VIDEO_HEVC_LEVEL_3_1: return tier ? 9 : 8;
	case V4L2_MPEG_VIDEO_HEVC_LEVEL_4:   return tier ? 11 : 10;
	case V4L2_MPEG_VIDEO_HEVC_LEVEL_4_1: return tier ? 13 : 12;
	case V4L2_MPEG_VIDEO_HEVC_LEVEL_5:   return tier ? 15 : 14;
	default:                             return 12;
	}
}

static int venc_init(struct mtk_vcodec_ctx *ctx, unsigned long *handle)
{
	struct venc_inst *inst;
	u32 fourcc = ctx->q_data[MTK_Q_DATA_DST].fmt->fourcc;
	int ret;

	inst = kzalloc_obj(*inst, GFP_KERNEL);
	if (!inst)
		return -ENOMEM;
	inst->ctx = ctx;
	inst->vcu_inst.ctx = ctx;
	inst->vcu_inst.dev = ctx->dev->vcu_plat_dev;
	inst->vcu_inst.handler = vcu_enc_ipi_handler;

	switch (fourcc) {
	case V4L2_PIX_FMT_H264:
		inst->vcu_inst.id = IPI_VENC_H264;
		break;
	case V4L2_PIX_FMT_HEVC:
	case MTK_PIX_FMT_H265:
		inst->vcu_inst.id = IPI_VENC_H265;
		break;
	case V4L2_PIX_FMT_VP8:
		inst->vcu_inst.id = IPI_VENC_VP8;
		break;
	case V4L2_PIX_FMT_MPEG4:
		inst->vcu_inst.id = IPI_VENC_MPEG4;
		break;
	case V4L2_PIX_FMT_H263:
		inst->vcu_inst.id = IPI_VENC_H263;
		break;
	default:
		kfree(inst);
		return -EINVAL;
	}

	ret = vcu_enc_init(&inst->vcu_inst);
	if (ret || !inst->vcu_inst.vsi) {
		kfree(inst);
		*handle = 0;
		return ret ? ret : -EIO;
	}
	inst->vsi = inst->vcu_inst.vsi;
	*handle = (unsigned long)inst;
	return 0;
}

static int venc_encode(unsigned long handle, enum venc_start_opt opt,
		       struct venc_frm_buf *frm_buf,
		       struct mtk_vcodec_mem *bs_buf,
		       struct venc_done_result *result)
{
	struct venc_inst *inst = (struct venc_inst *)handle;
	unsigned int mode;
	int ret;

	if (!inst || !inst->vsi)
		return -EINVAL;

	inst->vsi->venc.venc_bs_va = bs_buf ? (u64)(uintptr_t)bs_buf : 0;
	inst->vsi->venc.venc_fb_va = frm_buf ? (u64)(uintptr_t)frm_buf : 0;
	if (frm_buf)
		inst->vsi->venc.timestamp = frm_buf->timestamp;

	switch (opt) {
	case VENC_START_OPT_ENCODE_SEQUENCE_HEADER:
		mode = VENC_BS_MODE_SEQ_HDR;
		break;
	case VENC_START_OPT_ENCODE_FRAME:
		mode = VENC_BS_MODE_FRAME;
		break;
	case VENC_START_OPT_ENCODE_FRAME_FINAL:
		mode = VENC_BS_MODE_FRAME_FINAL;
		break;
	default:
		return -EINVAL;
	}

	ret = vcu_enc_encode(&inst->vcu_inst, mode, frm_buf, bs_buf, &result->bs_size);
	if (ret)
		return ret;
	result->bs_size = inst->vcu_inst.bs_size;
	result->is_key_frm = inst->vcu_inst.is_key_frm;
	return 0;
}

static int venc_get_param(unsigned long handle, enum venc_get_param_type type,
			  void *out)
{
	struct venc_inst *inst = (struct venc_inst *)handle;

	if (!inst)
		return -EINVAL;
	inst->vcu_inst.ctx = inst->ctx;

	switch (type) {
	case VENC_GET_PARAM_CAPABILITY_FRAME_SIZES:
	case VENC_GET_PARAM_CAPABILITY_SUPPORTED_FORMATS:
		return vcu_enc_query_cap(&inst->vcu_inst, type, out);
	case VENC_GET_PARAM_FREE_BUFFERS: {
		struct ring_input_list *list = &inst->vsi->list_free;
		struct venc_done_result *res = out;

		if (!list->count) {
			memset(res, 0, sizeof(*res));
			return 0;
		}
		res->bs_size = list->bs_size[list->read_idx];
		res->is_key_frm = list->is_key_frm[list->read_idx];
		res->bs_va = list->venc_bs_va_list[list->read_idx];
		res->frm_va = list->venc_fb_va_list[list->read_idx];
		list->read_idx = (list->read_idx + 1) % VENC_MAX_FB_NUM;
		list->count--;
		return 0;
	}
	default:
		return -EINVAL;
	}
}

static int venc_set_param(unsigned long handle, enum venc_set_param_type type,
			  struct venc_enc_param *p)
{
	struct venc_inst *inst = (struct venc_inst *)handle;
	int i, ret;

	if (!inst || !inst->vsi)
		return -EINVAL;

	if (type == VENC_SET_PARAM_ENC) {
		struct venc_vcu_config *c = &inst->vsi->config;

		c->input_fourcc = p->input_yuv_fmt;
		c->bitrate = p->bitrate;
		c->pic_w = p->width;
		c->pic_h = p->height;
		c->buf_w = p->buf_width;
		c->buf_h = p->buf_height;
		c->gop_size = p->gop_size;
		c->framerate = p->frm_rate;
		c->intra_period = p->intra_period;
		c->prependheader = p->prependheader;
		c->bitratemode = p->bitratemode;
		c->num_b_frame = p->num_b_frame;
		c->wfd = 0;

		if (inst->vcu_inst.id == IPI_VENC_H264) {
			c->profile = p->profile;
			c->level = p->level;
		} else if (inst->vcu_inst.id == IPI_VENC_H265) {
			c->profile = venc_h265_get_profile(p->profile);
			c->level = venc_h265_get_level(p->level, p->tier);
		}
		ret = vcu_enc_set_param(&inst->vcu_inst, type, p);
		if (ret)
			return ret;
		for (i = 0; i < MTK_VCODEC_MAX_PLANES; i++)
			p->sizeimage[i] = inst->vsi->sizeimage[i];
		inst->ctx->async_mode = !inst->vsi->sync_mode;
		return 0;
	}

	ret = vcu_enc_set_param(&inst->vcu_inst, type, p);
	inst->ctx->async_mode = !inst->vsi->sync_mode;
	return ret;
}

static int venc_deinit(unsigned long handle)
{
	struct venc_inst *inst = (struct venc_inst *)handle;
	int ret;

	if (!inst)
		return 0;
	ret = vcu_enc_deinit(&inst->vcu_inst);
	kfree(inst);
	return ret;
}

static const struct venc_common_if venc_if = {
	.init = venc_init,
	.encode = venc_encode,
	.get_param = venc_get_param,
	.set_param = venc_set_param,
	.deinit = venc_deinit,
};

const struct venc_common_if *get_enc_common_if(void)
{
	return &venc_if;
}
