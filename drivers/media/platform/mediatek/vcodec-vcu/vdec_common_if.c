// SPDX-License-Identifier: GPL-2.0
#include <linux/slab.h>
#include "mtk_vcodec_drv.h"
#include "vdec_drv_base.h"
#include "vdec_vcu_if.h"

struct vdec_inst {
	unsigned int num_nalu;
	struct mtk_vcodec_ctx *ctx;
	struct vdec_vcu_inst vcu;
	struct vdec_vsi *vsi;
};

static int vdec_init(struct mtk_vcodec_ctx *ctx, unsigned long *h_vdec)
{
	struct vdec_inst *inst;
	u32 fourcc = ctx->q_data[MTK_Q_DATA_SRC].fmt->fourcc;
	int err;

	inst = kzalloc_obj(*inst, GFP_KERNEL);
	if (!inst)
		return -ENOMEM;
	inst->ctx = ctx;

	switch (fourcc) {
	case V4L2_PIX_FMT_H264:
		inst->vcu.id = IPI_VDEC_H264;
		break;
	case V4L2_PIX_FMT_HEVC:
	case MTK_PIX_FMT_H265:
		inst->vcu.id = IPI_VDEC_H265;
		break;
	case V4L2_PIX_FMT_VP8:
		inst->vcu.id = IPI_VDEC_VP8;
		break;
	case V4L2_PIX_FMT_VP9:
		inst->vcu.id = IPI_VDEC_VP9;
		break;
	case V4L2_PIX_FMT_MPEG4:
		inst->vcu.id = IPI_VDEC_MPEG4;
		break;
	case V4L2_PIX_FMT_H263:
		inst->vcu.id = IPI_VDEC_H263;
		break;
	case V4L2_PIX_FMT_MPEG1:
	case V4L2_PIX_FMT_MPEG2:
		inst->vcu.id = IPI_VDEC_MPEG12;
		break;
	default:
		kfree(inst);
		return -EINVAL;
	}

	inst->vcu.dev = vcu_get_plat_device(ctx->dev->plat_dev);
	if (!inst->vcu.dev) {
		kfree(inst);
		return -ENODEV;
	}
	inst->vcu.ctx = ctx;
	inst->vcu.handler = vcu_dec_ipi_handler;

	err = vcu_dec_init(&inst->vcu);
	if (err) {
		kfree(inst);
		*h_vdec = 0;
		return err;
	}
	inst->vsi = inst->vcu.vsi;
	if (!inst->vsi) {
		kfree(inst);
		*h_vdec = 0;
		return -EIO;
	}
	ctx->input_driven = inst->vsi->input_driven;
	*h_vdec = (unsigned long)inst;
	return 0;
}

static void vdec_deinit(unsigned long h_vdec)
{
	struct vdec_inst *inst = (struct vdec_inst *)h_vdec;

	if (!inst)
		return;
	vcu_dec_deinit(&inst->vcu);
	kfree(inst);
}

static void put_fb_to_free(struct vdec_inst *inst, struct vdec_fb *fb)
{
	struct ring_fb_list *list = &inst->vsi->list_free;

	if (!fb || list->count >= DEC_MAX_FB_NUM)
		return;
	list->fb_list[list->write_idx].vdec_fb_va = (u64)(uintptr_t)fb;
	list->write_idx = (list->write_idx + 1U) % DEC_MAX_FB_NUM;
	list->count++;
}

static int vdec_decode(unsigned long h_vdec, struct mtk_vcodec_mem *bs,
		       struct vdec_fb *fb, unsigned int *src_chg)
{
	struct vdec_inst *inst = (struct vdec_inst *)h_vdec;
	struct vdec_vsi *vsi = inst->vsi;
	u32 data[3], num_planes;
	int i, ret, bs_tok = -1;
	int fb_tok[VIDEO_MAX_PLANES] = { -1, -1, -1, -1, -1, -1, -1, -1 };

	if (!bs)
		return vcu_dec_reset(&inst->vcu);

	num_planes = fb ? vsi->dec.fb_num_planes : 0;
	if (num_planes > VIDEO_MAX_PLANES)
		num_planes = VIDEO_MAX_PLANES;

	vsi->dec.vdec_bs_va = (u64)(uintptr_t)bs;
	vsi->dec.bs_dma = bs->dma_addr;
	bs_tok = vcu_map_dmabuf_token(bs->dmabuf, bs->dma_addr, bs->length);
	vsi->dec.bs_fd = (u64)bs_tok;

	vsi->dec.vdec_fb_va = 0;
	if (fb) {
		vsi->dec.vdec_fb_va = (u64)(uintptr_t)fb;
		vsi->dec.index = fb->index;
		for (i = 0; i < num_planes; i++) {
			vsi->dec.fb_dma[i] = fb->fb_base[i].dma_addr;
			fb_tok[i] = vcu_map_dmabuf_token(fb->fb_base[i].dmabuf,
							 fb->fb_base[i].dma_addr,
							 fb->fb_base[i].length);
			vsi->dec.fb_fd[i] = (u64)fb_tok[i];
			fb->fb_base[i].buf_fd = fb_tok[i];
		}
		fb->general_buf_fd = -1;
		vsi->general_buf_fd = -1;
		vsi->general_buf_size = 0;
	} else if (!inst->ctx->input_driven) {
		vsi->dec.index = 0xFF;
	}

	vsi->dec.queued_frame_buf_count = inst->ctx->dec_params.queued_frame_buf_count;
	vsi->dec.timestamp = inst->ctx->dec_params.timestamp;

	data[0] = (u32)bs->size;
	data[1] = (u32)bs->length;
	data[2] = bs->flags;

	ret = vcu_dec_start(&inst->vcu, data, 3, bs, fb);

	*src_chg = vsi->dec.vdec_changed_info;
	inst->ctx->errormap_info[bs->index % VB2_MAX_FRAME] = vsi->dec.error_map;
	if (ret)
		mtk_vcodec_err(&inst->vcu,
			       "decode fail ret=%d src_chg=0x%x bs_dma=0x%llx bs_sz=%zu bs_tok=%d fb=%p",
			       ret, *src_chg, (u64)bs->dma_addr, bs->size,
			       bs_tok, fb);
	if (ret == -EIO)
		*src_chg = VDEC_HW_NOT_SUPPORT;

	vcu_unmap_dmabuf_token(bs_tok);
	for (i = 0; i < num_planes; i++) {
		vcu_unmap_dmabuf_token(fb_tok[i]);
		if (fb)
			fb->fb_base[i].buf_fd = -1;
	}

	if (ret < 0 || (*src_chg & (VDEC_HW_NOT_SUPPORT | VDEC_NEED_SEQ_HEADER))) {
		put_fb_to_free(inst, fb);
		return ret;
	}
	inst->ctx->input_driven = vsi->input_driven;
	inst->num_nalu++;
	return ret;
}

static void vdec_get_bs(struct ring_bs_list *list, struct mtk_vcodec_mem **out_bs)
{
	if (!list->count) {
		*out_bs = NULL;
		return;
	}
	*out_bs = (struct mtk_vcodec_mem *)(uintptr_t)list->vdec_bs_va_list[list->read_idx];
	list->read_idx = (list->read_idx + 1U) % DEC_MAX_BS_NUM;
	list->count--;
}

static void vdec_get_fb(struct ring_fb_list *list, bool disp_list,
			struct vdec_fb **out_fb)
{
	struct vdec_fb *fb;

	if (!list->count) {
		*out_fb = NULL;
		return;
	}
	fb = (struct vdec_fb *)(uintptr_t)list->fb_list[list->read_idx].vdec_fb_va;
	if (fb) {
		fb->timestamp = list->fb_list[list->read_idx].timestamp;
		fb->status |= disp_list ? FB_ST_DISPLAY : FB_ST_FREE;
	}
	*out_fb = fb;
	list->read_idx = (list->read_idx + 1U) % DEC_MAX_FB_NUM;
	list->count--;
}

static int vdec_get_param(unsigned long h_vdec, enum vdec_get_param_type type,
			  void *out)
{
	struct vdec_inst *inst = (struct vdec_inst *)h_vdec;

	if (!inst) {
		/* Static capability query before stream init */
		if (type == GET_PARAM_CAPABILITY_SUPPORTED_FORMATS ||
		    type == GET_PARAM_CAPABILITY_FRAME_SIZES) {
			return -EINVAL;
		}
		return -EINVAL;
	}

	switch (type) {
	case GET_PARAM_FREE_BITSTREAM_BUFFER:
		vdec_get_bs(&inst->vsi->list_free_bs, out);
		break;
	case GET_PARAM_DISP_FRAME_BUFFER:
		vdec_get_fb(&inst->vsi->list_disp, true, out);
		break;
	case GET_PARAM_FREE_FRAME_BUFFER:
	{
		struct vdec_fb *pfb = NULL;
		int i;

		vdec_get_fb(&inst->vsi->list_free, false, &pfb);
		*(struct vdec_fb **)out = pfb;
		if (pfb) {
			for (i = 0; i < pfb->num_planes; i++) {
				if (pfb->fb_base[i].buf_fd >= 0) {
					vcu_unmap_dmabuf_token((int)pfb->fb_base[i].buf_fd);
					pfb->fb_base[i].buf_fd = -1;
				}
			}
		}
		break;
	}
	case GET_PARAM_PIC_INFO:
		memcpy(out, &inst->vsi->pic, sizeof(struct vdec_pic_info));
		break;
	case GET_PARAM_DPB_SIZE:
		*(unsigned int *)out = inst->vsi->dec.dpb_sz + 1U;
		break;
	case GET_PARAM_CROP_INFO:
		memcpy(out, &inst->vsi->crop, sizeof(struct v4l2_rect));
		break;
	case GET_PARAM_CAPABILITY_SUPPORTED_FORMATS:
	case GET_PARAM_CAPABILITY_FRAME_SIZES:
		return vcu_dec_query_cap(&inst->vcu, type, out);
	case GET_PARAM_INPUT_DRIVEN:
		*(unsigned int *)out = inst->vsi->input_driven;
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static int vdec_set_param(unsigned long h_vdec, enum vdec_set_param_type type,
			  void *in)
{
	struct vdec_inst *inst = (struct vdec_inst *)h_vdec;

	if (!inst)
		return -EINVAL;
	switch (type) {
	case SET_PARAM_FRAME_SIZE:
	case SET_PARAM_SET_FIXED_MAX_OUTPUT_BUFFER:
		return vcu_dec_set_param(&inst->vcu, type, in, 2);
	case SET_PARAM_DECODE_MODE:
	case SET_PARAM_NAL_SIZE_LENGTH:
	case SET_PARAM_WAIT_KEY_FRAME:
	case SET_PARAM_OPERATING_RATE:
	case SET_PARAM_TOTAL_FRAME_BUFQ_COUNT:
		return vcu_dec_set_param(&inst->vcu, type, in, 1);
	case SET_PARAM_FB_NUM_PLANES:
		inst->vsi->dec.fb_num_planes = *(unsigned int *)in;
		return 0;
	default:
		return 0;
	}
}

static const struct vdec_common_if vdec_if = {
	.init = vdec_init,
	.decode = vdec_decode,
	.get_param = vdec_get_param,
	.set_param = vdec_set_param,
	.deinit = vdec_deinit,
};

const struct vdec_common_if *get_dec_common_if(void)
{
	return &vdec_if;
}
