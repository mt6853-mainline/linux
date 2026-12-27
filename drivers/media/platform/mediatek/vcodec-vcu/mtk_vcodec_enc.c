// SPDX-License-Identifier: GPL-2.0
/*
 * MT6853 V4L2 M2M stateful video encoder for Linux 7.3 (VCU/vpud backend).
 *
 * Exposes standard Linux formats (H264, HEVC, VP8, MPEG4, H263) and NV12/
 * YUV420/YVU420/NV21 inputs natively for FFmpeg/GStreamer without LD_PRELOAD.
 */
#include <media/v4l2-event.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>

#include "mtk_vcodec_drv.h"
#include "mtk_vcodec_enc.h"
#include "mtk_vcodec_pm.h"
#include "venc_drv_if.h"

#define MTK_VENC_MIN_W		160U
#define MTK_VENC_MIN_H		128U
#define MTK_VENC_MAX_W		1920U
#define MTK_VENC_MAX_H		1088U
#define DFT_CFG_WIDTH		1280U
#define DFT_CFG_HEIGHT		720U

static const struct mtk_video_fmt mtk_enc_out_fmts[] = {
	{ .fourcc = V4L2_PIX_FMT_NV12,  .type = MTK_FMT_FRAME, .num_planes = 1 },
	{ .fourcc = V4L2_PIX_FMT_NV21,  .type = MTK_FMT_FRAME, .num_planes = 1 },
	{ .fourcc = V4L2_PIX_FMT_YUV420,.type = MTK_FMT_FRAME, .num_planes = 1 },
	{ .fourcc = V4L2_PIX_FMT_YVU420,.type = MTK_FMT_FRAME, .num_planes = 1 },
};

static const struct mtk_video_fmt mtk_enc_cap_fmts[] = {
	{ .fourcc = V4L2_PIX_FMT_H264,  .type = MTK_FMT_ENC, .num_planes = 1 },
	{ .fourcc = V4L2_PIX_FMT_HEVC,  .type = MTK_FMT_ENC, .num_planes = 1 },
	{ .fourcc = V4L2_PIX_FMT_VP8,   .type = MTK_FMT_ENC, .num_planes = 1 },
	{ .fourcc = V4L2_PIX_FMT_MPEG4, .type = MTK_FMT_ENC, .num_planes = 1 },
	{ .fourcc = V4L2_PIX_FMT_H263,  .type = MTK_FMT_ENC, .num_planes = 1 },
};

static struct mtk_video_fmt *find_enc_fmt(u32 fourcc, u32 type)
{
	size_t i;

	if (type == MTK_FMT_FRAME) {
		for (i = 0; i < ARRAY_SIZE(mtk_enc_out_fmts); i++)
			if (mtk_enc_out_fmts[i].fourcc == fourcc)
				return (struct mtk_video_fmt *)&mtk_enc_out_fmts[i];
	} else {
		for (i = 0; i < ARRAY_SIZE(mtk_enc_cap_fmts); i++)
			if (mtk_enc_cap_fmts[i].fourcc == fourcc)
				return (struct mtk_video_fmt *)&mtk_enc_cap_fmts[i];
	}
	return NULL;
}

static enum venc_yuv_fmt to_venc_yuv_fmt(u32 fourcc)
{
	switch (fourcc) {
	case V4L2_PIX_FMT_NV21:   return VENC_YUV_FORMAT_NV21;
	case V4L2_PIX_FMT_YUV420: return VENC_YUV_FORMAT_I420;
	case V4L2_PIX_FMT_YVU420: return VENC_YUV_FORMAT_YV12;
	case V4L2_PIX_FMT_NV12:
	default:                  return VENC_YUV_FORMAT_NV12;
	}
}

static struct mtk_q_data *get_q_data(struct mtk_vcodec_ctx *ctx,
				     enum v4l2_buf_type type)
{
	return V4L2_TYPE_IS_OUTPUT(type) ?
	       &ctx->q_data[MTK_Q_DATA_SRC] : &ctx->q_data[MTK_Q_DATA_DST];
}

static struct dma_buf *ensure_enc_dmabuf(struct vb2_buffer *vb,
					 struct mtk_video_enc_buf *buf,
					 unsigned int plane)
{
	if (vb->planes[plane].dbuf)
		return vb->planes[plane].dbuf;
	if (!buf->exp_dmabuf[plane]) {
		buf->exp_dmabuf[plane] = vb2_dma_contig_memops.get_dmabuf(
			vb, vb->planes[plane].mem_priv, O_RDWR);
		if (IS_ERR(buf->exp_dmabuf[plane])) {
			buf->exp_dmabuf[plane] = NULL;
			return NULL;
		}
	}
	return buf->exp_dmabuf[plane];
}

static void free_enc_buf_resources(struct mtk_video_enc_buf *buf)
{
	int p;

	for (p = 0; p < MTK_VCODEC_MAX_PLANES; p++) {
		if (buf->exp_dmabuf[p]) {
			dma_buf_put(buf->exp_dmabuf[p]);
			buf->exp_dmabuf[p] = NULL;
		}
	}
}

static void fill_enc_param(struct mtk_vcodec_ctx *ctx, struct venc_enc_param *prm)
{
	struct mtk_q_data *src = &ctx->q_data[MTK_Q_DATA_SRC];

	memset(prm, 0, sizeof(*prm));
	prm->input_yuv_fmt = to_venc_yuv_fmt(src->fmt->fourcc);
	prm->profile = ctx->enc_params.profile;
	prm->level = ctx->enc_params.level;
	prm->tier = ctx->enc_params.tier;
	prm->width = src->visible_width;
	prm->height = src->visible_height;
	prm->buf_width = src->coded_width;
	prm->buf_height = src->coded_height;
	prm->frm_rate = ctx->enc_params.framerate_num /
			max(1U, ctx->enc_params.framerate_denom);
	prm->intra_period = ctx->enc_params.intra_period;
	prm->bitrate = ctx->enc_params.bitrate;
	prm->gop_size = ctx->enc_params.gop_size;
	prm->prependheader = ctx->enc_params.prependheader;
	prm->bitratemode = ctx->enc_params.bitratemode;
	prm->num_b_frame = ctx->enc_params.num_b_frame;
}

void mtk_enc_put_buf(struct mtk_vcodec_ctx *ctx)
{
	struct venc_done_result res;
	struct mtk_video_enc_buf *bs_info, *frm_info;
	struct vb2_v4l2_buffer *dst_vb, *src_vb;

	mutex_lock(&ctx->buf_lock);
	do {
		memset(&res, 0, sizeof(res));
		venc_if_get_param(ctx, VENC_GET_PARAM_FREE_BUFFERS, &res);
		dst_vb = NULL;
		src_vb = NULL;
		if (res.bs_va && virt_addr_valid((void *)(uintptr_t)res.bs_va)) {
			bs_info = container_of((struct mtk_vcodec_mem *)res.bs_va,
					       struct mtk_video_enc_buf, bs_buf);
			dst_vb = &bs_info->vb;
		}
		if (res.frm_va && virt_addr_valid((void *)(uintptr_t)res.frm_va)) {
			frm_info = container_of((struct venc_frm_buf *)res.frm_va,
						struct mtk_video_enc_buf, frm_buf);
			src_vb = &frm_info->vb;
		}
		if (src_vb && dst_vb) {
			if (res.is_key_frm)
				dst_vb->flags |= V4L2_BUF_FLAG_KEYFRAME;
			if (ctx->enc_seq_hdr_sz &&
			    (!ctx->enc_seq_hdr_sent ||
			     (res.is_key_frm && ctx->enc_params.prependheader))) {
				u8 *va = vb2_plane_vaddr(&dst_vb->vb2_buf, 0);
				size_t cap = vb2_plane_size(&dst_vb->vb2_buf, 0);

				if (va && res.bs_size + ctx->enc_seq_hdr_sz <= cap) {
					memmove(va + ctx->enc_seq_hdr_sz, va,
						res.bs_size);
					memcpy(va, ctx->enc_seq_hdr,
					       ctx->enc_seq_hdr_sz);
					res.bs_size += ctx->enc_seq_hdr_sz;
				}
				ctx->enc_seq_hdr_sent = 1;
			}
			dst_vb->vb2_buf.timestamp = src_vb->vb2_buf.timestamp;
			dst_vb->timecode = src_vb->timecode;
			dst_vb->sequence = src_vb->sequence;
			dst_vb->vb2_buf.planes[0].bytesused = res.bs_size;
			v4l2_m2m_buf_done(src_vb, VB2_BUF_STATE_DONE);
			v4l2_m2m_buf_done(dst_vb, VB2_BUF_STATE_DONE);
		} else if (dst_vb) {
			dst_vb->vb2_buf.planes[0].bytesused = res.bs_size;
			v4l2_m2m_buf_done(dst_vb, VB2_BUF_STATE_DONE);
		}
	} while (res.bs_va || res.frm_va);
	mutex_unlock(&ctx->buf_lock);
}

static void mtk_venc_worker(struct work_struct *work)
{
	struct mtk_vcodec_ctx *ctx = container_of(work, struct mtk_vcodec_ctx, encode_work);
	struct mtk_vcodec_dev *dev = ctx->dev;
	struct vb2_v4l2_buffer *src_vb, *dst_vb;
	struct mtk_video_enc_buf *src_info, *dst_info;
	struct venc_done_result res;
	struct venc_enc_param prm;
	int ret;

	mutex_lock(&ctx->worker_lock);
	if ((ctx->state != MTK_STATE_HEADER && ctx->state != MTK_STATE_INIT) ||
	    ctx->aborting) {
		v4l2_m2m_job_finish(dev->m2m_dev_enc, ctx->m2m_ctx);
		mutex_unlock(&ctx->worker_lock);
		return;
	}

	dst_vb = v4l2_m2m_next_dst_buf(ctx->m2m_ctx);
	src_vb = v4l2_m2m_next_src_buf(ctx->m2m_ctx);
	if (!dst_vb || !src_vb) {
		v4l2_m2m_job_finish(dev->m2m_dev_enc, ctx->m2m_ctx);
		mutex_unlock(&ctx->worker_lock);
		return;
	}
	src_info = container_of(src_vb, struct mtk_video_enc_buf, vb);
	dst_info = container_of(dst_vb, struct mtk_video_enc_buf, vb);

	if (ctx->param_change) {
		fill_enc_param(ctx, &prm);
		if (ctx->param_change & MTK_ENCODE_PARAM_BITRATE)
			venc_if_set_param(ctx, VENC_SET_PARAM_ADJUST_BITRATE, &prm);
		if (ctx->param_change & MTK_ENCODE_PARAM_FRAMERATE)
			venc_if_set_param(ctx, VENC_SET_PARAM_ADJUST_FRAMERATE, &prm);
		if (ctx->param_change & MTK_ENCODE_PARAM_GOP_SIZE)
			venc_if_set_param(ctx, VENC_SET_PARAM_GOP_SIZE, &prm);
		if (ctx->param_change & MTK_ENCODE_PARAM_INTRA_PERIOD)
			venc_if_set_param(ctx, VENC_SET_PARAM_INTRA_PERIOD, &prm);
		if (ctx->param_change & MTK_ENCODE_PARAM_FORCE_INTRA)
			venc_if_set_param(ctx, VENC_SET_PARAM_FORCE_INTRA, &prm);
		ctx->param_change = MTK_ENCODE_PARAM_NONE;
	}

	memset(&dst_info->bs_buf, 0, sizeof(dst_info->bs_buf));
	dst_info->bs_buf.va = vb2_plane_vaddr(&dst_vb->vb2_buf, 0);
	dst_info->bs_buf.dma_addr = vb2_dma_contig_plane_dma_addr(&dst_vb->vb2_buf, 0);
	dst_info->bs_buf.size = vb2_plane_size(&dst_vb->vb2_buf, 0);
	dst_info->bs_buf.length = dst_vb->vb2_buf.planes[0].length;
	dst_info->bs_buf.dmabuf = ensure_enc_dmabuf(&dst_vb->vb2_buf, dst_info, 0);

	/* Encode SPS/PPS sequence header on the first frame if requested */
	if (ctx->state == MTK_STATE_INIT) {
		u32 cap_fmt = ctx->q_data[MTK_Q_DATA_DST].fmt->fourcc;

		if (cap_fmt == V4L2_PIX_FMT_HEVC &&
		    ctx->enc_params.seq_hdr_mode ==
			V4L2_MPEG_VIDEO_HEADER_MODE_JOINED_WITH_1ST_FRAME) {
			memset(&res, 0, sizeof(res));
			ret = venc_if_encode(ctx, VENC_START_OPT_ENCODE_SEQUENCE_HEADER,
					     NULL, &dst_info->bs_buf, &res);
			venc_if_get_param(ctx, VENC_GET_PARAM_FREE_BUFFERS, &res);
			if (!ret && res.bs_size > 0 &&
			    res.bs_size <= sizeof(ctx->enc_seq_hdr) &&
			    dst_info->bs_buf.va) {
				memcpy(ctx->enc_seq_hdr, dst_info->bs_buf.va,
				       res.bs_size);
				ctx->enc_seq_hdr_sz = res.bs_size;
				ctx->state = MTK_STATE_HEADER;
			} else {
				v4l2_m2m_dst_buf_remove(ctx->m2m_ctx);
				mtk_v4l2_err("[%d] seq hdr encode failed ret=%d bs_va=0x%lx sz=%u",
					     ctx->id, ret, res.bs_va, res.bs_size);
				ctx->state = MTK_STATE_ABORT;
				{
					static const struct v4l2_event ev = { .type = V4L2_EVENT_EOS };

					v4l2_event_queue_fh(&ctx->fh, &ev);
				}
				dst_vb->vb2_buf.planes[0].bytesused = 0;
				v4l2_m2m_buf_done(dst_vb, VB2_BUF_STATE_ERROR);
				v4l2_m2m_job_finish(dev->m2m_dev_enc, ctx->m2m_ctx);
				mutex_unlock(&ctx->worker_lock);
				return;
			}
		} else if (cap_fmt == V4L2_PIX_FMT_VP8 ||
			   cap_fmt == V4L2_PIX_FMT_H263 ||
			   ctx->enc_params.seq_hdr_mode ==
				V4L2_MPEG_VIDEO_HEADER_MODE_JOINED_WITH_1ST_FRAME) {
			ctx->state = MTK_STATE_HEADER;
		} else {
			memset(&res, 0, sizeof(res));
			ret = venc_if_encode(ctx, VENC_START_OPT_ENCODE_SEQUENCE_HEADER,
					     NULL, &dst_info->bs_buf, &res);
			venc_if_get_param(ctx, VENC_GET_PARAM_FREE_BUFFERS, &res);
			v4l2_m2m_dst_buf_remove(ctx->m2m_ctx);
			if (ret || !res.bs_va) {
				mtk_v4l2_err("[%d] seq hdr encode failed ret=%d bs_va=0x%lx sz=%u",
					     ctx->id, ret, res.bs_va, res.bs_size);
				ctx->state = MTK_STATE_ABORT;
				{
					static const struct v4l2_event ev = { .type = V4L2_EVENT_EOS };

					v4l2_event_queue_fh(&ctx->fh, &ev);
				}
				dst_vb->vb2_buf.planes[0].bytesused = 0;
				v4l2_m2m_buf_done(dst_vb, VB2_BUF_STATE_ERROR);
			} else {
				dst_vb->vb2_buf.timestamp = src_vb->vb2_buf.timestamp;
				dst_vb->timecode = src_vb->timecode;
				ctx->state = MTK_STATE_HEADER;
				dst_vb->vb2_buf.planes[0].bytesused = res.bs_size;
				dst_vb->flags |= V4L2_BUF_FLAG_KEYFRAME;
				v4l2_m2m_buf_done(dst_vb, VB2_BUF_STATE_DONE);
			}
			v4l2_m2m_job_finish(dev->m2m_dev_enc, ctx->m2m_ctx);
			mutex_unlock(&ctx->worker_lock);
			return;
		}
	}

	v4l2_m2m_src_buf_remove(ctx->m2m_ctx);
	v4l2_m2m_dst_buf_remove(ctx->m2m_ctx);

	memset(&src_info->frm_buf, 0, sizeof(src_info->frm_buf));
	src_info->frm_buf.num_planes = src_vb->vb2_buf.num_planes;
	src_info->frm_buf.timestamp = src_vb->vb2_buf.timestamp;
	src_info->frm_buf.fb_addr[0].va = vb2_plane_vaddr(&src_vb->vb2_buf, 0);
	src_info->frm_buf.fb_addr[0].dma_addr = vb2_dma_contig_plane_dma_addr(&src_vb->vb2_buf, 0);
	src_info->frm_buf.fb_addr[0].size = src_vb->vb2_buf.planes[0].bytesused;
	src_info->frm_buf.fb_addr[0].length = src_vb->vb2_buf.planes[0].length;
	src_info->frm_buf.fb_addr[0].dmabuf = ensure_enc_dmabuf(&src_vb->vb2_buf, src_info, 0);

	memset(&res, 0, sizeof(res));
	ret = venc_if_encode(ctx,
			     src_info->lastframe ?
			     VENC_START_OPT_ENCODE_FRAME_FINAL :
			     VENC_START_OPT_ENCODE_FRAME,
			     &src_info->frm_buf, &dst_info->bs_buf, &res);

	if (ret) {
		mtk_v4l2_err("[%d] venc_if_encode failed ret=%d", ctx->id, ret);
		dst_vb->vb2_buf.planes[0].bytesused = 0;
		v4l2_m2m_buf_done(src_vb, VB2_BUF_STATE_ERROR);
		v4l2_m2m_buf_done(dst_vb, VB2_BUF_STATE_ERROR);
		if (ret == -EIO) {
			static const struct v4l2_event ev = { .type = V4L2_EVENT_EOS };

			ctx->state = MTK_STATE_ABORT;
			v4l2_event_queue_fh(&ctx->fh, &ev);
		}
	} else if (!ctx->async_mode) {
		mtk_enc_put_buf(ctx);
	}

	v4l2_m2m_job_finish(dev->m2m_dev_enc, ctx->m2m_ctx);
	mutex_unlock(&ctx->worker_lock);
}

static void m2mops_venc_device_run(void *priv)
{
	struct mtk_vcodec_ctx *ctx = priv;

	queue_work(ctx->dev->encode_workqueue, &ctx->encode_work);
}

static int m2mops_venc_job_ready(void *m2m_priv)
{
	struct mtk_vcodec_ctx *ctx = m2m_priv;

	if ((ctx->state != MTK_STATE_INIT && ctx->state != MTK_STATE_HEADER) ||
	    ctx->aborting)
		return 0;
	if (!v4l2_m2m_num_src_bufs_ready(ctx->m2m_ctx) ||
	    !v4l2_m2m_num_dst_bufs_ready(ctx->m2m_ctx))
		return 0;
	return 1;
}

static void m2mops_venc_job_abort(void *priv)
{
	struct mtk_vcodec_ctx *ctx = priv;

	ctx->aborting = true;
}

const struct v4l2_m2m_ops mtk_venc_m2m_ops = {
	.device_run = m2mops_venc_device_run,
	.job_ready = m2mops_venc_job_ready,
	.job_abort = m2mops_venc_job_abort,
};

/* ---------- V4L2 IOCTLs ---------- */

static int vidioc_venc_querycap(struct file *file, void *priv,
				struct v4l2_capability *cap)
{
	strscpy(cap->driver, MTK_VCODEC_ENC_NAME, sizeof(cap->driver));
	strscpy(cap->card, MTK_VCODEC_ENC_NAME, sizeof(cap->card));
	strscpy(cap->bus_info, "platform:mt6853-venc", sizeof(cap->bus_info));
	return 0;
}

static int vidioc_venc_enum_fmt_out(struct file *file, void *priv,
				    struct v4l2_fmtdesc *f)
{
	if (f->index >= ARRAY_SIZE(mtk_enc_out_fmts))
		return -EINVAL;
	f->pixelformat = mtk_enc_out_fmts[f->index].fourcc;
	return 0;
}

static int vidioc_venc_enum_fmt_cap(struct file *file, void *priv,
				    struct v4l2_fmtdesc *f)
{
	if (f->index >= ARRAY_SIZE(mtk_enc_cap_fmts))
		return -EINVAL;
	f->pixelformat = mtk_enc_cap_fmts[f->index].fourcc;
	f->flags = V4L2_FMT_FLAG_COMPRESSED;
	return 0;
}

static int vidioc_venc_enum_framesizes(struct file *file, void *priv,
				       struct v4l2_frmsizeenum *fsize)
{
	if (fsize->index != 0)
		return -EINVAL;
	if (!find_enc_fmt(fsize->pixel_format, MTK_FMT_ENC))
		return -EINVAL;
	fsize->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	fsize->stepwise.min_width = MTK_VENC_MIN_W;
	fsize->stepwise.max_width = MTK_VENC_MAX_W;
	fsize->stepwise.step_width = 16;
	fsize->stepwise.min_height = MTK_VENC_MIN_H;
	fsize->stepwise.max_height = MTK_VENC_MAX_H;
	fsize->stepwise.step_height = 16;
	return 0;
}

static int try_enc_fmt(struct v4l2_format *f, const struct mtk_video_fmt *fmt)
{
	struct v4l2_pix_format_mplane *pix = &f->fmt.pix_mp;

	pix->field = V4L2_FIELD_NONE;
	pix->pixelformat = fmt->fourcc;
	pix->num_planes = fmt->num_planes;
	pix->width = clamp(ALIGN(pix->width, 2), MTK_VENC_MIN_W, MTK_VENC_MAX_W);
	pix->height = clamp(ALIGN(pix->height, 2), MTK_VENC_MIN_H, MTK_VENC_MAX_H);
	if (fmt->type == MTK_FMT_FRAME) {
		pix->plane_fmt[0].bytesperline = pix->width;
		pix->plane_fmt[0].sizeimage = pix->width * pix->height * 3 / 2;
	} else {
		pix->plane_fmt[0].bytesperline = 0;
		if (!pix->plane_fmt[0].sizeimage)
			pix->plane_fmt[0].sizeimage = 1024 * 1024;
	}
	return 0;
}

static int vidioc_venc_g_fmt(struct file *file, void *priv,
			     struct v4l2_format *f)
{
	struct mtk_vcodec_ctx *ctx = fh_to_ctx(file->private_data);
	struct mtk_q_data *q = get_q_data(ctx, f->type);
	struct v4l2_pix_format_mplane *pix = &f->fmt.pix_mp;

	pix->width = q->visible_width;
	pix->height = q->visible_height;
	pix->field = V4L2_FIELD_NONE;
	pix->pixelformat = q->fmt->fourcc;
	pix->num_planes = q->fmt->num_planes;
	pix->colorspace = ctx->colorspace;
	pix->ycbcr_enc = ctx->ycbcr_enc;
	pix->quantization = ctx->quantization;
	pix->xfer_func = ctx->xfer_func;
	pix->plane_fmt[0].bytesperline = q->bytesperline[0];
	pix->plane_fmt[0].sizeimage = q->sizeimage[0];
	return 0;
}

static int vidioc_venc_try_fmt_out(struct file *file, void *priv,
				   struct v4l2_format *f)
{
	struct mtk_video_fmt *fmt = find_enc_fmt(f->fmt.pix_mp.pixelformat, MTK_FMT_FRAME);

	if (!fmt)
		fmt = (struct mtk_video_fmt *)&mtk_enc_out_fmts[0];
	return try_enc_fmt(f, fmt);
}

static int vidioc_venc_try_fmt_cap(struct file *file, void *priv,
				   struct v4l2_format *f)
{
	struct mtk_video_fmt *fmt = find_enc_fmt(f->fmt.pix_mp.pixelformat, MTK_FMT_ENC);

	if (!fmt)
		fmt = (struct mtk_video_fmt *)&mtk_enc_cap_fmts[0];
	return try_enc_fmt(f, fmt);
}

static int vidioc_venc_s_fmt(struct file *file, void *priv,
			     struct v4l2_format *f)
{
	struct mtk_vcodec_ctx *ctx = fh_to_ctx(file->private_data);
	struct vb2_queue *vq = v4l2_m2m_get_vq(ctx->m2m_ctx, f->type);
	struct mtk_q_data *q = get_q_data(ctx, f->type);
	struct v4l2_pix_format_mplane *pix = &f->fmt.pix_mp;
	struct mtk_video_fmt *fmt;

	if (vq && vb2_is_busy(vq))
		return -EBUSY;

	if (V4L2_TYPE_IS_OUTPUT(f->type)) {
		fmt = find_enc_fmt(pix->pixelformat, MTK_FMT_FRAME);
		if (!fmt)
			fmt = (struct mtk_video_fmt *)&mtk_enc_out_fmts[0];
		try_enc_fmt(f, fmt);
		ctx->colorspace = pix->colorspace;
		ctx->ycbcr_enc = pix->ycbcr_enc;
		ctx->quantization = pix->quantization;
		ctx->xfer_func = pix->xfer_func;
	} else {
		fmt = find_enc_fmt(pix->pixelformat, MTK_FMT_ENC);
		if (!fmt)
			fmt = (struct mtk_video_fmt *)&mtk_enc_cap_fmts[0];
		try_enc_fmt(f, fmt);
	}
	q->fmt = fmt;
	q->visible_width = pix->width;
	q->visible_height = pix->height;
	q->coded_width = pix->width;
	q->coded_height = pix->height;
	q->bytesperline[0] = pix->plane_fmt[0].bytesperline;
	q->sizeimage[0] = pix->plane_fmt[0].sizeimage;
	return 0;
}

static int vidioc_venc_s_parm(struct file *file, void *priv,
			      struct v4l2_streamparm *a)
{
	struct mtk_vcodec_ctx *ctx = fh_to_ctx(file->private_data);

	if (a->type != V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE)
		return -EINVAL;
	if (a->parm.output.timeperframe.numerator &&
	    a->parm.output.timeperframe.denominator) {
		ctx->enc_params.framerate_num = a->parm.output.timeperframe.denominator;
		ctx->enc_params.framerate_denom = a->parm.output.timeperframe.numerator;
		ctx->param_change |= MTK_ENCODE_PARAM_FRAMERATE;
	}
	return 0;
}

static int vidioc_venc_g_parm(struct file *file, void *priv,
			      struct v4l2_streamparm *a)
{
	struct mtk_vcodec_ctx *ctx = fh_to_ctx(file->private_data);

	if (a->type != V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE)
		return -EINVAL;
	a->parm.output.capability = V4L2_CAP_TIMEPERFRAME;
	a->parm.output.timeperframe.numerator = ctx->enc_params.framerate_denom;
	a->parm.output.timeperframe.denominator = ctx->enc_params.framerate_num;
	return 0;
}

static int vidioc_venc_subscribe_evt(struct v4l2_fh *fh,
				     const struct v4l2_event_subscription *sub)
{
	if (sub->type == V4L2_EVENT_EOS)
		return v4l2_event_subscribe(fh, sub, 2, NULL);
	return v4l2_ctrl_subscribe_event(fh, sub);
}

static int vidioc_venc_encoder_cmd(struct file *file, void *priv,
				   struct v4l2_encoder_cmd *cmd)
{
	struct mtk_vcodec_ctx *ctx = fh_to_ctx(file->private_data);

	if (cmd->cmd == V4L2_ENC_CMD_STOP) {
		static const struct v4l2_event ev = { .type = V4L2_EVENT_EOS };

		if (ctx->state == MTK_STATE_HEADER) {
			struct venc_done_result res;
			struct vb2_v4l2_buffer *dst_vb;

			memset(&res, 0, sizeof(res));
			if (!venc_if_encode(ctx, VENC_START_OPT_ENCODE_FRAME_FINAL,
					    NULL, NULL, &res) &&
			    !ctx->async_mode)
				mtk_enc_put_buf(ctx);
			dst_vb = v4l2_m2m_dst_buf_remove(ctx->m2m_ctx);
			if (dst_vb) {
				dst_vb->flags |= V4L2_BUF_FLAG_LAST;
				dst_vb->vb2_buf.planes[0].bytesused = 0;
				v4l2_m2m_buf_done(dst_vb, VB2_BUF_STATE_DONE);
			}
		}
		v4l2_event_queue_fh(&ctx->fh, &ev);
		return 0;
	}
	return -EINVAL;
}

const struct v4l2_ioctl_ops mtk_venc_ioctl_ops = {
	.vidioc_querycap = vidioc_venc_querycap,
	.vidioc_enum_fmt_vid_out = vidioc_venc_enum_fmt_out,
	.vidioc_enum_fmt_vid_cap = vidioc_venc_enum_fmt_cap,
	.vidioc_g_fmt_vid_out_mplane = vidioc_venc_g_fmt,
	.vidioc_g_fmt_vid_cap_mplane = vidioc_venc_g_fmt,
	.vidioc_try_fmt_vid_out_mplane = vidioc_venc_try_fmt_out,
	.vidioc_try_fmt_vid_cap_mplane = vidioc_venc_try_fmt_cap,
	.vidioc_s_fmt_vid_out_mplane = vidioc_venc_s_fmt,
	.vidioc_s_fmt_vid_cap_mplane = vidioc_venc_s_fmt,
	.vidioc_enum_framesizes = vidioc_venc_enum_framesizes,
	.vidioc_s_parm = vidioc_venc_s_parm,
	.vidioc_g_parm = vidioc_venc_g_parm,
	.vidioc_reqbufs = v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf = v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf = v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf = v4l2_m2m_ioctl_dqbuf,
	.vidioc_expbuf = v4l2_m2m_ioctl_expbuf,
	.vidioc_streamon = v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff = v4l2_m2m_ioctl_streamoff,
	.vidioc_subscribe_event = vidioc_venc_subscribe_evt,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
	.vidioc_encoder_cmd = vidioc_venc_encoder_cmd,
};

/* ---------- VB2 ops ---------- */

static int vb2ops_venc_queue_setup(struct vb2_queue *vq, unsigned int *nbuffers,
				   unsigned int *nplanes, unsigned int sizes[],
				   struct device *alloc_devs[])
{
	struct mtk_vcodec_ctx *ctx = vb2_get_drv_priv(vq);
	struct mtk_q_data *q = get_q_data(ctx, vq->type);

	if (*nplanes)
		return (sizes[0] < q->sizeimage[0]) ? -EINVAL : 0;
	*nplanes = 1;
	sizes[0] = q->sizeimage[0];
	return 0;
}

static int vb2ops_venc_buf_prepare(struct vb2_buffer *vb)
{
	struct mtk_vcodec_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct mtk_q_data *q = get_q_data(ctx, vb->vb2_queue->type);

	if (vb2_plane_size(vb, 0) < q->sizeimage[0])
		return -EINVAL;
	return 0;
}

static void vb2ops_venc_buf_queue(struct vb2_buffer *vb)
{
	struct mtk_vcodec_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	v4l2_m2m_buf_queue(ctx->m2m_ctx, to_vb2_v4l2_buffer(vb));
}

static void vb2ops_venc_buf_cleanup(struct vb2_buffer *vb)
{
	struct mtk_video_enc_buf *buf = container_of(to_vb2_v4l2_buffer(vb),
						     struct mtk_video_enc_buf, vb);

	free_enc_buf_resources(buf);
}

static int vb2ops_venc_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct mtk_vcodec_ctx *ctx = vb2_get_drv_priv(q);
	struct venc_enc_param prm;
	int ret;

	ctx->aborting = false;
	ctx->enc_seq_hdr_sent = 0;
	if (V4L2_TYPE_IS_OUTPUT(q->type) && ctx->state == MTK_STATE_FREE) {
		ret = venc_if_init(ctx, ctx->q_data[MTK_Q_DATA_DST].fmt->fourcc);
		if (ret) {
			mtk_v4l2_err("[%d] venc_if_init failed %d", ctx->id, ret);
			return ret;
		}
		fill_enc_param(ctx, &prm);
		ret = venc_if_set_param(ctx, VENC_SET_PARAM_ENC, &prm);
		if (ret) {
			venc_if_deinit(ctx);
			return ret;
		}
		ctx->state = MTK_STATE_INIT;
	}
	return 0;
}

static void vb2ops_venc_stop_streaming(struct vb2_queue *q)
{
	struct mtk_vcodec_ctx *ctx = vb2_get_drv_priv(q);
	struct vb2_v4l2_buffer *vb;
	struct vb2_buffer *b;
	unsigned int i;

	if (V4L2_TYPE_IS_OUTPUT(q->type)) {
		while ((vb = v4l2_m2m_src_buf_remove(ctx->m2m_ctx))) {
			if (vb->vb2_buf.state == VB2_BUF_STATE_ACTIVE)
				v4l2_m2m_buf_done(vb, VB2_BUF_STATE_ERROR);
		}
	} else {
		while ((vb = v4l2_m2m_dst_buf_remove(ctx->m2m_ctx))) {
			if (vb->vb2_buf.state == VB2_BUF_STATE_ACTIVE)
				v4l2_m2m_buf_done(vb, VB2_BUF_STATE_ERROR);
		}
	}

	for (i = 0; i < q->max_num_buffers; i++) {
		b = vb2_get_buffer(q, i);
		if (!b || b->state != VB2_BUF_STATE_ACTIVE)
			continue;
		vb = to_vb2_v4l2_buffer(b);
		v4l2_m2m_buf_done(vb, VB2_BUF_STATE_ERROR);
	}
}

static const struct vb2_ops mtk_venc_vb2_ops = {
	.queue_setup = vb2ops_venc_queue_setup,
	.buf_prepare = vb2ops_venc_buf_prepare,
	.buf_queue = vb2ops_venc_buf_queue,
	.buf_cleanup = vb2ops_venc_buf_cleanup,
	.start_streaming = vb2ops_venc_start_streaming,
	.stop_streaming = vb2ops_venc_stop_streaming,
};

/* ---------- Controls ---------- */

static int vidioc_venc_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct mtk_vcodec_ctx *ctx = ctrl_to_ctx(ctrl);
	struct mtk_enc_params *p = &ctx->enc_params;

	switch (ctrl->id) {
	case V4L2_CID_MPEG_VIDEO_BITRATE:
		p->bitrate = ctrl->val;
		ctx->param_change |= MTK_ENCODE_PARAM_BITRATE;
		break;
	case V4L2_CID_MPEG_VIDEO_GOP_SIZE:
		p->gop_size = ctrl->val;
		ctx->param_change |= MTK_ENCODE_PARAM_GOP_SIZE;
		break;
	case V4L2_CID_MPEG_VIDEO_H264_I_PERIOD:
		p->intra_period = ctrl->val;
		ctx->param_change |= MTK_ENCODE_PARAM_INTRA_PERIOD;
		break;
	case V4L2_CID_MPEG_VIDEO_FORCE_KEY_FRAME:
		p->force_intra = 1;
		ctx->param_change |= MTK_ENCODE_PARAM_FORCE_INTRA;
		break;
	case V4L2_CID_MPEG_VIDEO_BITRATE_MODE:
		p->bitratemode = ctrl->val;
		ctx->param_change |= MTK_ENCODE_PARAM_BITRATE_MODE;
		break;
	case V4L2_CID_MPEG_VIDEO_HEADER_MODE:
		p->seq_hdr_mode = ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_PREPEND_SPSPPS_TO_IDR:
		p->prependheader = ctrl->val;
		ctx->param_change |= MTK_ENCODE_PARAM_PREPEND_SPSPPS_TO_IDR;
		break;
	case V4L2_CID_MPEG_VIDEO_H264_PROFILE:
	case V4L2_CID_MPEG_VIDEO_HEVC_PROFILE:
		p->profile = ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_H264_LEVEL:
	case V4L2_CID_MPEG_VIDEO_HEVC_LEVEL:
		p->level = ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_HEVC_TIER:
		p->tier = ctrl->val;
		break;
	default:
		break;
	}
	return 0;
}

static const struct v4l2_ctrl_ops mtk_vcodec_enc_ctrl_ops = {
	.s_ctrl = vidioc_venc_s_ctrl,
};

int mtk_vcodec_enc_ctrls_setup(struct mtk_vcodec_ctx *ctx)
{
	struct v4l2_ctrl_handler *h = &ctx->ctrl_hdl;

	v4l2_ctrl_handler_init(h, 12);
	v4l2_ctrl_new_std(h, &mtk_vcodec_enc_ctrl_ops,
			  V4L2_CID_MPEG_VIDEO_BITRATE, 64000, 40000000, 1, 4000000);
	v4l2_ctrl_new_std(h, &mtk_vcodec_enc_ctrl_ops,
			  V4L2_CID_MPEG_VIDEO_GOP_SIZE, 0, 300, 1, 30);
	v4l2_ctrl_new_std(h, &mtk_vcodec_enc_ctrl_ops,
			  V4L2_CID_MPEG_VIDEO_H264_I_PERIOD, 0, 300, 1, 30);
	v4l2_ctrl_new_std(h, &mtk_vcodec_enc_ctrl_ops,
			  V4L2_CID_MPEG_VIDEO_FORCE_KEY_FRAME, 0, 0, 0, 0);
	v4l2_ctrl_new_std(h, &mtk_vcodec_enc_ctrl_ops,
			  V4L2_CID_MPEG_VIDEO_PREPEND_SPSPPS_TO_IDR, 0, 1, 1, 1);
	v4l2_ctrl_new_std_menu(h, &mtk_vcodec_enc_ctrl_ops,
			       V4L2_CID_MPEG_VIDEO_BITRATE_MODE,
			       V4L2_MPEG_VIDEO_BITRATE_MODE_CBR, 0,
			       V4L2_MPEG_VIDEO_BITRATE_MODE_VBR);
	v4l2_ctrl_new_std_menu(h, &mtk_vcodec_enc_ctrl_ops,
			       V4L2_CID_MPEG_VIDEO_HEADER_MODE,
			       V4L2_MPEG_VIDEO_HEADER_MODE_JOINED_WITH_1ST_FRAME,
			       BIT(V4L2_MPEG_VIDEO_HEADER_MODE_SEPARATE),
			       V4L2_MPEG_VIDEO_HEADER_MODE_JOINED_WITH_1ST_FRAME);
	v4l2_ctrl_new_std_menu(h, &mtk_vcodec_enc_ctrl_ops,
			       V4L2_CID_MPEG_VIDEO_H264_PROFILE,
			       V4L2_MPEG_VIDEO_H264_PROFILE_HIGH, 0,
			       V4L2_MPEG_VIDEO_H264_PROFILE_MAIN);
	v4l2_ctrl_new_std_menu(h, &mtk_vcodec_enc_ctrl_ops,
			       V4L2_CID_MPEG_VIDEO_H264_LEVEL,
			       V4L2_MPEG_VIDEO_H264_LEVEL_5_1, 0,
			       V4L2_MPEG_VIDEO_H264_LEVEL_4_0);
	v4l2_ctrl_new_std_menu(h, &mtk_vcodec_enc_ctrl_ops,
			       V4L2_CID_MPEG_VIDEO_HEVC_PROFILE,
			       V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN, 0,
			       V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN);
	v4l2_ctrl_new_std_menu(h, &mtk_vcodec_enc_ctrl_ops,
			       V4L2_CID_MPEG_VIDEO_HEVC_LEVEL,
			       V4L2_MPEG_VIDEO_HEVC_LEVEL_5, 0,
			       V4L2_MPEG_VIDEO_HEVC_LEVEL_4);
	v4l2_ctrl_new_std_menu(h, &mtk_vcodec_enc_ctrl_ops,
			       V4L2_CID_MPEG_VIDEO_HEVC_TIER,
			       V4L2_MPEG_VIDEO_HEVC_TIER_HIGH, 0,
			       V4L2_MPEG_VIDEO_HEVC_TIER_MAIN);
	return h->error;
}

void mtk_vcodec_enc_set_default_params(struct mtk_vcodec_ctx *ctx)
{
	struct mtk_q_data *q;

	ctx->colorspace = V4L2_COLORSPACE_REC709;
	ctx->enc_params.bitrate = 4000000;
	ctx->enc_params.gop_size = 30;
	ctx->enc_params.intra_period = 30;
	ctx->enc_params.framerate_num = 30;
	ctx->enc_params.framerate_denom = 1;
	ctx->enc_params.prependheader = 1;
	ctx->enc_params.seq_hdr_mode = V4L2_MPEG_VIDEO_HEADER_MODE_JOINED_WITH_1ST_FRAME;
	ctx->enc_params.profile = V4L2_MPEG_VIDEO_H264_PROFILE_MAIN;
	ctx->enc_params.level = V4L2_MPEG_VIDEO_H264_LEVEL_4_0;

	q = &ctx->q_data[MTK_Q_DATA_SRC];
	q->fmt = (struct mtk_video_fmt *)&mtk_enc_out_fmts[0];
	q->visible_width = DFT_CFG_WIDTH;
	q->visible_height = DFT_CFG_HEIGHT;
	q->coded_width = DFT_CFG_WIDTH;
	q->coded_height = DFT_CFG_HEIGHT;
	q->bytesperline[0] = DFT_CFG_WIDTH;
	q->sizeimage[0] = DFT_CFG_WIDTH * DFT_CFG_HEIGHT * 3 / 2;

	q = &ctx->q_data[MTK_Q_DATA_DST];
	q->fmt = (struct mtk_video_fmt *)&mtk_enc_cap_fmts[0];
	q->visible_width = DFT_CFG_WIDTH;
	q->visible_height = DFT_CFG_HEIGHT;
	q->coded_width = DFT_CFG_WIDTH;
	q->coded_height = DFT_CFG_HEIGHT;
	q->sizeimage[0] = 1024 * 1024;

	INIT_WORK(&ctx->encode_work, mtk_venc_worker);
}

int mtk_vcodec_enc_queue_init(void *priv, struct vb2_queue *src_vq,
			      struct vb2_queue *dst_vq)
{
	struct mtk_vcodec_ctx *ctx = priv;
	int ret;

	src_vq->type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	src_vq->io_modes = VB2_DMABUF | VB2_MMAP;
	src_vq->drv_priv = ctx;
	src_vq->buf_struct_size = sizeof(struct mtk_video_enc_buf);
	src_vq->ops = &mtk_venc_vb2_ops;
	src_vq->mem_ops = &vb2_dma_contig_memops;
	src_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	src_vq->lock = &ctx->dev->dev_mutex;
	src_vq->dev = &ctx->dev->plat_dev->dev;
	ret = vb2_queue_init(src_vq);
	if (ret)
		return ret;

	dst_vq->type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	dst_vq->io_modes = VB2_DMABUF | VB2_MMAP;
	dst_vq->drv_priv = ctx;
	dst_vq->buf_struct_size = sizeof(struct mtk_video_enc_buf);
	dst_vq->ops = &mtk_venc_vb2_ops;
	dst_vq->mem_ops = &vb2_dma_contig_memops;
	dst_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	dst_vq->lock = &ctx->dev->dev_mutex;
	dst_vq->dev = &ctx->dev->plat_dev->dev;
	return vb2_queue_init(dst_vq);
}

void mtk_vcodec_enc_empty_queues(struct file *file, struct mtk_vcodec_ctx *ctx)
{
	ctx->aborting = true;
	ctx->state = MTK_STATE_ABORT;
	flush_work(&ctx->encode_work);
	v4l2_m2m_streamoff(file, ctx->m2m_ctx, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE);
	v4l2_m2m_streamoff(file, ctx->m2m_ctx, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);
}

void mtk_vcodec_enc_release(struct mtk_vcodec_ctx *ctx)
{
	venc_if_deinit(ctx);
}
