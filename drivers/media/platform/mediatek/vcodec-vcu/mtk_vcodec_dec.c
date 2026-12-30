// SPDX-License-Identifier: GPL-2.0
/*
 * MT6853 V4L2 M2M stateful video decoder for Linux 7.3 (VCU/vpud backend).
 *
 * Exposes standard Linux formats (HEVC, H264, VP8, VP9, MPEG4, MPEG2, H263)
 * and native linear NV12 output (auto-detiling 16x32 MTK M21S/MM21 DPB frames
 * from a paired CPU-cached non-coherent buffer), so Debian FFmpeg/mpv work
 * natively with zero userspace LD_PRELOAD shims.
 */
#include <linux/dma-mapping.h>
#include <linux/string.h>
#include <media/v4l2-event.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>

#include "mtk_vcodec_dec.h"
#include "mtk_vcodec_pm.h"
#include "mtk_vcodec_drv.h"
#include "vdec_drv_if.h"
#include "vdec_vcu_if.h"

#define MTK_VDEC_MIN_W	64U
#define MTK_VDEC_MIN_H	64U
#define MTK_VDEC_MAX_W	4096U
#define MTK_VDEC_MAX_H	2176U
#define DFT_CFG_WIDTH	1280U
#define DFT_CFG_HEIGHT	720U

static const struct mtk_video_fmt mtk_dec_out_fmts[] = {
	{ .fourcc = V4L2_PIX_FMT_H264,  .type = MTK_FMT_DEC, .num_planes = 1 },
	{ .fourcc = V4L2_PIX_FMT_HEVC,  .type = MTK_FMT_DEC, .num_planes = 1 },
	{ .fourcc = V4L2_PIX_FMT_VP8,   .type = MTK_FMT_DEC, .num_planes = 1 },
	{ .fourcc = V4L2_PIX_FMT_VP9,   .type = MTK_FMT_DEC, .num_planes = 1 },
	{ .fourcc = V4L2_PIX_FMT_MPEG4, .type = MTK_FMT_DEC, .num_planes = 1 },
	{ .fourcc = V4L2_PIX_FMT_MPEG2, .type = MTK_FMT_DEC, .num_planes = 1 },
	{ .fourcc = V4L2_PIX_FMT_H263,  .type = MTK_FMT_DEC, .num_planes = 1 },
};

static const struct mtk_video_fmt mtk_dec_cap_fmts[] = {
	{ .fourcc = V4L2_PIX_FMT_NV12, .type = MTK_FMT_FRAME, .num_planes = 1 },
	{ .fourcc = V4L2_PIX_FMT_MM21, .type = MTK_FMT_FRAME, .num_planes = 2 },
};

static inline bool is_mtk_block_fmt(u32 f)
{
	u8 c0 = f & 0xFF;
	u8 c1 = (f >> 8) & 0xFF;

	return (c0 == 'M' && (c1 == '2' || c1 == 'M' || c1 == 'T' || c1 == 'C')) ||
	       (f == V4L2_PIX_FMT_MM21 || f == MTK_PIX_FMT_M21S);
}

static struct mtk_video_fmt *find_dec_fmt(u32 fourcc, u32 type)
{
	size_t i;

	if (type == MTK_FMT_DEC) {
		for (i = 0; i < ARRAY_SIZE(mtk_dec_out_fmts); i++)
			if (mtk_dec_out_fmts[i].fourcc == fourcc)
				return (struct mtk_video_fmt *)&mtk_dec_out_fmts[i];
	} else {
		for (i = 0; i < ARRAY_SIZE(mtk_dec_cap_fmts); i++)
			if (mtk_dec_cap_fmts[i].fourcc == fourcc)
				return (struct mtk_video_fmt *)&mtk_dec_cap_fmts[i];
	}
	return NULL;
}

static struct mtk_q_data *get_q_data(struct mtk_vcodec_ctx *ctx,
				     enum v4l2_buf_type type)
{
	return V4L2_TYPE_IS_OUTPUT(type) ?
	       &ctx->q_data[MTK_Q_DATA_SRC] : &ctx->q_data[MTK_Q_DATA_DST];
}

/*
 * Fast 16x32 Y + 16x16 UV block-tiled (MTK M21S/MM21) -> linear NV12 detiler.
 *
 * Iterate scanline-major (r outside, tx inside) so writes to the DMA-coherent
 * (write-combining) destination buffer stream strictly sequentially without
 * flushing partial write-combining lines, while reads come from CPU-cached
 * non-coherent hw_va. Use 16-byte paired 64-bit loads/stores to avoid
 * per-block memcpy() overhead.
 */
static void detile_m21s_to_nv12(const u8 *src, u8 *dst,
				u32 w, u32 h, size_t max_bytes)
{
	u32 y_bytes = w * h;
	u32 uv_h = h / 2;
	u32 uv_bytes = w * uv_h;
	u32 tiles_x, y_tiles_y, uv_tiles_y, ty, tx, r;

	if (!w || !h || (w & 15U) || (size_t)(y_bytes + uv_bytes) > max_bytes) {
		size_t cp = min_t(size_t, y_bytes + uv_bytes, max_bytes);

		memcpy(dst, src, cp);
		return;
	}

	tiles_x = w >> 4;
	y_tiles_y = (h + 31U) >> 5;
	for (ty = 0; ty < y_tiles_y; ty++) {
		u32 y0 = ty << 5;
		u32 rows = min_t(u32, 32U, h - y0);
		const u8 *trow = src + ((size_t)ty * tiles_x * 512U);
		u8 *drow = dst + ((size_t)y0 * w);

		for (r = 0; r < rows; r++) {
			const u64 *tsrc = (const u64 *)(trow + ((size_t)r << 4));
			u64 *ddst = (u64 *)(drow + ((size_t)r * w));

			for (tx = 0; tx < tiles_x; tx++) {
				u64 v0 = tsrc[0];
				u64 v1 = tsrc[1];

				ddst[0] = v0;
				ddst[1] = v1;
				tsrc += 64; /* 512 bytes = 64 u64s per 16x32 Y tile */
				ddst += 2;
			}
		}
	}

	src += y_bytes;
	dst += y_bytes;
	uv_tiles_y = (uv_h + 15U) >> 4;
	for (ty = 0; ty < uv_tiles_y; ty++) {
		u32 y0 = ty << 4;
		u32 rows = min_t(u32, 16U, uv_h - y0);
		const u8 *trow = src + ((size_t)ty * tiles_x * 256U);
		u8 *drow = dst + ((size_t)y0 * w);

		for (r = 0; r < rows; r++) {
			const u64 *tsrc = (const u64 *)(trow + ((size_t)r << 4));
			u64 *ddst = (u64 *)(drow + ((size_t)r * w));

			for (tx = 0; tx < tiles_x; tx++) {
				u64 v0 = tsrc[0];
				u64 v1 = tsrc[1];

				ddst[0] = v0;
				ddst[1] = v1;
				tsrc += 32; /* 256 bytes = 32 u64s per 16x16 UV tile */
				ddst += 2;
			}
		}
	}
}

static struct dma_buf *ensure_plane_dmabuf(struct vb2_buffer *vb,
					   struct mtk_video_dec_buf *buf,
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

static int ensure_hw_dpb_buf(struct mtk_vcodec_ctx *ctx,
			     struct mtk_video_dec_buf *buf)
{
	struct device *dev = &ctx->dev->plat_dev->dev;
	size_t need = PAGE_ALIGN(max_t(size_t, ctx->picinfo.fb_sz[0] + ctx->picinfo.fb_sz[1],
				       ctx->q_data[MTK_Q_DATA_DST].sizeimage[0]));

	if (buf->hw_va && buf->hw_size >= need)
		return 0;
	if (buf->hw_dmabuf) {
		dma_buf_put(buf->hw_dmabuf);
		buf->hw_dmabuf = NULL;
	}
	if (buf->hw_va) {
		dma_free_noncoherent(dev, buf->hw_size, buf->hw_va,
				     buf->hw_dma, DMA_FROM_DEVICE);
		buf->hw_va = NULL;
	}
	buf->hw_va = dma_alloc_noncoherent(dev, need, &buf->hw_dma,
					   DMA_FROM_DEVICE, GFP_KERNEL);
	if (!buf->hw_va)
		return -ENOMEM;
	buf->hw_size = need;
	buf->hw_dmabuf = mtk_vcodec_wrap_dma_buf(dev, buf->hw_va, buf->hw_dma,
						 need, true);
	if (IS_ERR(buf->hw_dmabuf)) {
		buf->hw_dmabuf = NULL;
		dma_free_noncoherent(dev, buf->hw_size, buf->hw_va,
				     buf->hw_dma, DMA_FROM_DEVICE);
		buf->hw_va = NULL;
		return -ENOMEM;
	}
	dma_sync_single_for_device(dev, buf->hw_dma, buf->hw_size,
				   DMA_BIDIRECTIONAL);
	return 0;
}

static void free_dec_buf_resources(struct mtk_vcodec_ctx *ctx,
				   struct mtk_video_dec_buf *buf)
{
	struct device *dev = &ctx->dev->plat_dev->dev;
	int p;

	for (p = 0; p < MTK_VCODEC_MAX_PLANES; p++) {
		if (buf->exp_dmabuf[p]) {
			dma_buf_put(buf->exp_dmabuf[p]);
			buf->exp_dmabuf[p] = NULL;
		}
	}
	if (buf->hw_dmabuf) {
		dma_buf_put(buf->hw_dmabuf);
		buf->hw_dmabuf = NULL;
	}
	if (buf->hw_va) {
		dma_free_noncoherent(dev, buf->hw_size, buf->hw_va,
				     buf->hw_dma, DMA_FROM_DEVICE);
		buf->hw_va = NULL;
		buf->hw_size = 0;
	}
}

static void queue_res_chg_event(struct mtk_vcodec_ctx *ctx)
{
	static const struct v4l2_event ev = {
		.type = V4L2_EVENT_SOURCE_CHANGE,
		.u.src_change.changes = V4L2_EVENT_SRC_CH_RESOLUTION,
	};

	v4l2_event_queue_fh(&ctx->fh, &ev);
}

static void queue_eos_event(struct mtk_vcodec_ctx *ctx)
{
	static const struct v4l2_event ev = {
		.type = V4L2_EVENT_EOS,
	};

	v4l2_event_queue_fh(&ctx->fh, &ev);
}

static void queue_error_event(struct mtk_vcodec_ctx *ctx)
{
	static const struct v4l2_event ev = {
		.type = V4L2_EVENT_EOS,
	};

	v4l2_event_queue_fh(&ctx->fh, &ev);
}

static struct vb2_buffer *get_display_buffer(struct mtk_vcodec_ctx *ctx,
					     bool got_early_eos)
{
	struct vdec_fb *disp = NULL;
	struct mtk_video_dec_buf *dstbuf;
	unsigned int i, num_planes;

	mutex_lock(&ctx->buf_lock);
	if (vdec_if_get_param(ctx, GET_PARAM_DISP_FRAME_BUFFER, &disp)) {
		mutex_unlock(&ctx->buf_lock);
		return NULL;
	}
	mutex_unlock(&ctx->buf_lock);

	if (!disp || !virt_addr_valid(disp))
		return NULL;

	dstbuf = container_of(disp, struct mtk_video_dec_buf, frame_buffer);
	num_planes = dstbuf->vb.vb2_buf.num_planes;

	mutex_lock(&ctx->buf_lock);
	if (dstbuf->used && !dstbuf->ready_to_display &&
	    dstbuf->vb.vb2_buf.state == VB2_BUF_STATE_ACTIVE) {
		if (ctx->detile_to_nv12 && dstbuf->hw_va) {
			struct device *dev = &ctx->dev->plat_dev->dev;
			u8 *user_dst = vb2_plane_vaddr(&dstbuf->vb.vb2_buf, 0);
			u32 w = ctx->picinfo.buf_w;
			u32 h = ctx->picinfo.buf_h;
			size_t out_sz = vb2_plane_size(&dstbuf->vb.vb2_buf, 0);

			dma_sync_single_for_cpu(dev, dstbuf->hw_dma,
						dstbuf->hw_size, DMA_FROM_DEVICE);
			if (user_dst) {
				if (is_mtk_block_fmt(ctx->hw_cap_fourcc))
					detile_m21s_to_nv12(dstbuf->hw_va, user_dst,
							    w, h, out_sz);
				else
					memcpy(user_dst, dstbuf->hw_va,
					       min_t(size_t, out_sz, dstbuf->hw_size));
			}
			vb2_set_plane_payload(&dstbuf->vb.vb2_buf, 0,
					      min_t(size_t, (size_t)w * h * 3 / 2, out_sz));
		} else {
			for (i = 0; i < num_planes; i++)
				vb2_set_plane_payload(&dstbuf->vb.vb2_buf, i,
						      ctx->picinfo.fb_sz[i]);
		}

		dstbuf->ready_to_display = true;
		dstbuf->queued_in_v4l2 = false;
		dstbuf->vb.vb2_buf.timestamp = disp->timestamp;
		if (got_early_eos && disp->timestamp == ctx->input_max_ts)
			dstbuf->vb.flags |= V4L2_BUF_FLAG_LAST;
		v4l2_m2m_buf_done(&dstbuf->vb, VB2_BUF_STATE_DONE);
		ctx->decoded_frame_cnt++;
	}
	mutex_unlock(&ctx->buf_lock);
	return &dstbuf->vb.vb2_buf;
}

static struct vb2_buffer *get_free_buffer(struct mtk_vcodec_ctx *ctx)
{
	struct vdec_fb *free_fb = NULL;
	struct mtk_video_dec_buf *dstbuf;

	mutex_lock(&ctx->buf_lock);
	if (vdec_if_get_param(ctx, GET_PARAM_FREE_FRAME_BUFFER, &free_fb)) {
		mutex_unlock(&ctx->buf_lock);
		return NULL;
	}
	mutex_unlock(&ctx->buf_lock);

	if (!free_fb || !virt_addr_valid(free_fb))
		return NULL;

	dstbuf = container_of(free_fb, struct mtk_video_dec_buf, frame_buffer);
	dstbuf->flags |= REF_FREED;

	mutex_lock(&ctx->buf_lock);
	if (dstbuf->used) {
		dstbuf->used = false;
		if (dstbuf->queued_in_v4l2 && !dstbuf->queued_in_vb2 &&
		    dstbuf->vb.vb2_buf.state == VB2_BUF_STATE_ACTIVE) {
			v4l2_m2m_buf_queue_check(ctx->m2m_ctx, &dstbuf->vb);
			dstbuf->queued_in_vb2 = true;
			mutex_unlock(&ctx->buf_lock);
			wake_up_interruptible(&ctx->fm_wq);
			return &dstbuf->vb.vb2_buf;
		}
	}
	mutex_unlock(&ctx->buf_lock);
	return &dstbuf->vb.vb2_buf;
}

static void clean_free_bs_buffer(struct mtk_vcodec_ctx *ctx,
				 struct mtk_vcodec_mem *current_bs)
{
	struct mtk_vcodec_mem *free_bs = NULL;
	struct mtk_video_dec_buf *srcbuf;

	do {
		if (vdec_if_get_param(ctx, GET_PARAM_FREE_BITSTREAM_BUFFER, &free_bs))
			break;
		if (!free_bs || !virt_addr_valid(free_bs))
			break;
		srcbuf = container_of(free_bs, struct mtk_video_dec_buf, bs_buffer);
		if (srcbuf->used) {
			srcbuf->used = false;
			if (srcbuf->vb.vb2_buf.state == VB2_BUF_STATE_ACTIVE)
				v4l2_m2m_buf_done(&srcbuf->vb, VB2_BUF_STATE_DONE);
		}
	} while (free_bs);

	if (current_bs) {
		srcbuf = container_of(current_bs, struct mtk_video_dec_buf, bs_buffer);
		if (srcbuf->used) {
			srcbuf->used = false;
			if (srcbuf->vb.vb2_buf.state == VB2_BUF_STATE_ACTIVE)
				v4l2_m2m_buf_done(&srcbuf->vb, VB2_BUF_STATE_DONE);
		}
	}
}

struct vdec_fb *mtk_vcodec_get_fb(struct mtk_vcodec_ctx *ctx)
{
	struct vb2_v4l2_buffer *vb2_v4l2 = v4l2_m2m_dst_buf_remove(ctx->m2m_ctx);
	struct vb2_buffer *dst_buf;
	struct mtk_video_dec_buf *buf;
	struct vdec_fb *pfb;
	unsigned int i;

	if (!vb2_v4l2)
		return NULL;
	dst_buf = &vb2_v4l2->vb2_buf;
	buf = container_of(vb2_v4l2, struct mtk_video_dec_buf, vb);
	pfb = &buf->frame_buffer;
	pfb->index = dst_buf->index;
	pfb->status = 0;

	if (ctx->detile_to_nv12) {
		if (ensure_hw_dpb_buf(ctx, buf)) {
			v4l2_m2m_buf_queue(ctx->m2m_ctx, vb2_v4l2);
			return NULL;
		}
		dma_sync_single_for_device(&ctx->dev->plat_dev->dev,
					   buf->hw_dma, buf->hw_size,
					   DMA_FROM_DEVICE);
		pfb->num_planes = 1;
		pfb->fb_base[0].va = buf->hw_va;
		pfb->fb_base[0].dma_addr = buf->hw_dma;
		pfb->fb_base[0].size = buf->hw_size;
		pfb->fb_base[0].length = buf->hw_size;
		pfb->fb_base[0].dmabuf = buf->hw_dmabuf;
		pfb->fb_base[0].buf_fd = -1;
	} else {
		pfb->num_planes = dst_buf->num_planes;
		for (i = 0; i < pfb->num_planes; i++) {
			pfb->fb_base[i].va = vb2_plane_vaddr(dst_buf, i);
			pfb->fb_base[i].dma_addr = vb2_dma_contig_plane_dma_addr(dst_buf, i);
			pfb->fb_base[i].size = ctx->picinfo.fb_sz[i];
			pfb->fb_base[i].length = dst_buf->planes[i].length;
			pfb->fb_base[i].dmabuf = ensure_plane_dmabuf(dst_buf, buf, i);
			pfb->fb_base[i].buf_fd = -1;
		}
	}
	pfb->general_buf_fd = -1;
	pfb->dma_general_buf = NULL;
	mutex_lock(&ctx->buf_lock);
	buf->used = true;
	buf->queued_in_vb2 = false;
	mutex_unlock(&ctx->buf_lock);
	return pfb;
}

int mtk_vdec_put_fb(struct mtk_vcodec_ctx *ctx, int type)
{
	while (get_display_buffer(ctx, false))
		;
	while (get_free_buffer(ctx))
		;
	return 0;
}

static void mtk_vdec_worker(struct work_struct *work)
{
	struct mtk_vcodec_ctx *ctx = container_of(work, struct mtk_vcodec_ctx, decode_work);
	struct mtk_vcodec_dev *dev = ctx->dev;
	struct vb2_v4l2_buffer *src_vb, *dst_vb = NULL;
	struct mtk_video_dec_buf *src_info, *dst_info = NULL;
	struct mtk_vcodec_mem *bs;
	struct vdec_fb *pfb = NULL;
	unsigned int src_chg = 0;
	int ret, i;

	mutex_lock(&ctx->worker_lock);
	if (ctx->state != MTK_STATE_HEADER || ctx->aborting || ctx->res_chg_pending) {
		v4l2_m2m_job_finish(dev->m2m_dev_dec, ctx->m2m_ctx);
		mutex_unlock(&ctx->worker_lock);
		return;
	}

	src_vb = v4l2_m2m_next_src_buf(ctx->m2m_ctx);
	if (!src_vb) {
		v4l2_m2m_job_finish(dev->m2m_dev_dec, ctx->m2m_ctx);
		mutex_unlock(&ctx->worker_lock);
		return;
	}
	src_info = container_of(src_vb, struct mtk_video_dec_buf, vb);

	if (src_info->lastframe == EOS) {
		vdec_if_decode(ctx, NULL, NULL, &src_chg);
		mtk_vdec_put_fb(ctx, -1);
		v4l2_m2m_src_buf_remove(ctx->m2m_ctx);
		src_info->lastframe = NON_EOS;
		clean_free_bs_buffer(ctx, NULL);
		dst_vb = v4l2_m2m_dst_buf_remove(ctx->m2m_ctx);
		if (dst_vb) {
			dst_info = container_of(dst_vb, struct mtk_video_dec_buf, vb);
			mutex_lock(&ctx->buf_lock);
			dst_info->used = false;
			dst_info->queued_in_vb2 = false;
			mutex_unlock(&ctx->buf_lock);
			dst_vb->vb2_buf.timestamp = 0;
			memset(&dst_vb->timecode, 0, sizeof(dst_vb->timecode));
			for (i = 0; i < dst_vb->vb2_buf.num_planes; i++)
				vb2_set_plane_payload(&dst_vb->vb2_buf, i, 0);
			dst_vb->flags |= V4L2_BUF_FLAG_LAST;
			if (dst_vb->vb2_buf.state == VB2_BUF_STATE_ACTIVE)
				v4l2_m2m_buf_done(dst_vb, VB2_BUF_STATE_DONE);
		}
		ctx->state = MTK_STATE_FLUSH;
		queue_eos_event(ctx);
		v4l2_m2m_job_finish(dev->m2m_dev_dec, ctx->m2m_ctx);
		mutex_unlock(&ctx->worker_lock);
		return;
	}

	if (!ctx->input_driven) {
		dst_vb = v4l2_m2m_next_dst_buf(ctx->m2m_ctx);
		if (!dst_vb) {
			v4l2_m2m_job_finish(dev->m2m_dev_dec, ctx->m2m_ctx);
			mutex_unlock(&ctx->worker_lock);
			return;
		}
		dst_info = container_of(dst_vb, struct mtk_video_dec_buf, vb);
		pfb = &dst_info->frame_buffer;
		pfb->index = dst_vb->vb2_buf.index;
		pfb->status = 0;
		pfb->general_buf_fd = -1;
		pfb->dma_general_buf = NULL;

		if (ctx->detile_to_nv12) {
			if (ensure_hw_dpb_buf(ctx, dst_info)) {
				v4l2_m2m_job_finish(dev->m2m_dev_dec, ctx->m2m_ctx);
				mutex_unlock(&ctx->worker_lock);
				return;
			}
			dma_sync_single_for_device(&ctx->dev->plat_dev->dev,
						   dst_info->hw_dma, dst_info->hw_size,
						   DMA_FROM_DEVICE);
			pfb->num_planes = 1;
			pfb->fb_base[0].va = dst_info->hw_va;
			pfb->fb_base[0].dma_addr = dst_info->hw_dma;
			pfb->fb_base[0].size = dst_info->hw_size;
			pfb->fb_base[0].length = dst_info->hw_size;
			pfb->fb_base[0].dmabuf = dst_info->hw_dmabuf;
			pfb->fb_base[0].buf_fd = -1;
		} else {
			pfb->num_planes = dst_vb->vb2_buf.num_planes;
			for (i = 0; i < pfb->num_planes; i++) {
				pfb->fb_base[i].va = vb2_plane_vaddr(&dst_vb->vb2_buf, i);
				pfb->fb_base[i].dma_addr =
					vb2_dma_contig_plane_dma_addr(&dst_vb->vb2_buf, i);
				pfb->fb_base[i].size = ctx->picinfo.fb_sz[i];
				pfb->fb_base[i].length = dst_vb->vb2_buf.planes[i].length;
				pfb->fb_base[i].dmabuf =
					ensure_plane_dmabuf(&dst_vb->vb2_buf, dst_info, i);
				pfb->fb_base[i].buf_fd = -1;
			}
		}
		mutex_lock(&ctx->buf_lock);
		dst_info->used = true;
		dst_vb->vb2_buf.timestamp = src_vb->vb2_buf.timestamp;
		dst_vb->timecode = src_vb->timecode;
		mutex_unlock(&ctx->buf_lock);
	}

	bs = &src_info->bs_buffer;
	bs->va = vb2_plane_vaddr(&src_vb->vb2_buf, 0);
	bs->dma_addr = vb2_dma_contig_plane_dma_addr(&src_vb->vb2_buf, 0);
	bs->size = src_vb->vb2_buf.planes[0].bytesused;
	bs->length = src_vb->vb2_buf.planes[0].length;
	bs->dmabuf = ensure_plane_dmabuf(&src_vb->vb2_buf, src_info, 0);
	bs->flags = src_vb->flags;
	bs->index = src_vb->vb2_buf.index;

	ctx->dec_params.timestamp = src_vb->vb2_buf.timestamp;
	src_info->used = true;

	ret = vdec_if_decode(ctx, bs, pfb, &src_chg);
	if (!ctx->input_driven && dst_vb) {
		v4l2_m2m_dst_buf_remove(ctx->m2m_ctx);
		mutex_lock(&ctx->buf_lock);
		dst_info->queued_in_vb2 = false;
		mutex_unlock(&ctx->buf_lock);
	}
	if (!ctx->input_driven)
		mtk_vdec_put_fb(ctx, -1);

	if (ret < 0 || (src_chg & VDEC_HW_NOT_SUPPORT)) {
		mtk_v4l2_err("[%d] decode failed ret=%d src_chg=0x%x sz=%zu",
			     ctx->id, ret, src_chg, bs->size);
		v4l2_m2m_src_buf_remove(ctx->m2m_ctx);
		clean_free_bs_buffer(ctx, NULL);
		if (src_info->used) {
			src_info->used = false;
			if (ret == -EIO) {
				ctx->state = MTK_STATE_ABORT;
				queue_error_event(ctx);
				if (src_vb->vb2_buf.state == VB2_BUF_STATE_ACTIVE)
					v4l2_m2m_buf_done(src_vb, VB2_BUF_STATE_ERROR);
			} else if (src_chg & VDEC_HW_NOT_SUPPORT) {
				ctx->state = MTK_STATE_FLUSH;
				queue_error_event(ctx);
				if (src_vb->vb2_buf.state == VB2_BUF_STATE_ACTIVE)
					v4l2_m2m_buf_done(src_vb, VB2_BUF_STATE_DONE);
			} else {
				if (src_vb->vb2_buf.state == VB2_BUF_STATE_ACTIVE)
					v4l2_m2m_buf_done(src_vb, VB2_BUF_STATE_DONE);
			}
		} else if (ret == -EIO) {
			ctx->state = MTK_STATE_ABORT;
			queue_error_event(ctx);
		} else if (src_chg & VDEC_HW_NOT_SUPPORT) {
			ctx->state = MTK_STATE_FLUSH;
			queue_error_event(ctx);
		}
		v4l2_m2m_job_finish(dev->m2m_dev_dec, ctx->m2m_ctx);
		mutex_unlock(&ctx->worker_lock);
		return;
	}

	if (src_chg & VDEC_RES_CHANGE) {
		u32 old_w = ctx->picinfo.buf_w;
		u32 old_h = ctx->picinfo.buf_h;
		int old_dpb = ctx->dpb_size;

		vdec_if_get_param(ctx, GET_PARAM_PIC_INFO, &ctx->picinfo);
		vdec_if_get_param(ctx, GET_PARAM_CROP_INFO, &ctx->crop_rect);
		vdec_if_get_param(ctx, GET_PARAM_DPB_SIZE, &ctx->dpb_size);
		ctx->hw_cap_fourcc = ctx->picinfo.fourcc;
		ctx->q_data[MTK_Q_DATA_DST].coded_width = ctx->picinfo.buf_w;
		ctx->q_data[MTK_Q_DATA_DST].coded_height = ctx->picinfo.buf_h;
		ctx->q_data[MTK_Q_DATA_DST].visible_width = ctx->picinfo.pic_w;
		ctx->q_data[MTK_Q_DATA_DST].visible_height = ctx->picinfo.pic_h;
		if (ctx->detile_to_nv12) {
			ctx->q_data[MTK_Q_DATA_DST].sizeimage[0] =
				ctx->picinfo.buf_w * ctx->picinfo.buf_h * 3 / 2;
		} else {
			ctx->q_data[MTK_Q_DATA_DST].sizeimage[0] = ctx->picinfo.fb_sz[0];
			ctx->q_data[MTK_Q_DATA_DST].sizeimage[1] = ctx->picinfo.fb_sz[1];
		}
		if (ctx->picinfo.buf_w != old_w ||
		    ctx->picinfo.buf_h != old_h ||
		    ctx->dpb_size > old_dpb) {
			ctx->res_chg_pending = true;
			queue_res_chg_event(ctx);
		}
	} else if (src_chg & VDEC_CROP_CHANGED) {
		vdec_if_get_param(ctx, GET_PARAM_CROP_INFO, &ctx->crop_rect);
		queue_res_chg_event(ctx);
	}

	if (!(src_chg & VDEC_NEED_MORE_OUTPUT_BUF)) {
		v4l2_m2m_src_buf_remove(ctx->m2m_ctx);
		clean_free_bs_buffer(ctx, bs);
	}

	v4l2_m2m_job_finish(dev->m2m_dev_dec, ctx->m2m_ctx);
	mutex_unlock(&ctx->worker_lock);
}

static void m2mops_vdec_device_run(void *priv)
{
	struct mtk_vcodec_ctx *ctx = priv;

	queue_work(ctx->dev->decode_workqueue, &ctx->decode_work);
}

static int m2mops_vdec_job_ready(void *m2m_priv)
{
	struct mtk_vcodec_ctx *ctx = m2m_priv;

	if (ctx->state != MTK_STATE_HEADER || ctx->aborting || ctx->res_chg_pending)
		return 0;
	if (!v4l2_m2m_num_src_bufs_ready(ctx->m2m_ctx))
		return 0;
	if (!ctx->input_driven && !v4l2_m2m_num_dst_bufs_ready(ctx->m2m_ctx))
		return 0;
	return 1;
}

static void m2mops_vdec_job_abort(void *priv)
{
	struct mtk_vcodec_ctx *ctx = priv;

	ctx->aborting = true;
	wake_up_interruptible(&ctx->fm_wq);
}

const struct v4l2_m2m_ops mtk_vdec_m2m_ops = {
	.device_run = m2mops_vdec_device_run,
	.job_ready = m2mops_vdec_job_ready,
	.job_abort = m2mops_vdec_job_abort,
};

/* ---------- V4L2 IOCTLs ---------- */

static int vidioc_vdec_querycap(struct file *file, void *priv,
				struct v4l2_capability *cap)
{
	strscpy(cap->driver, MTK_VCODEC_DEC_NAME, sizeof(cap->driver));
	strscpy(cap->card, MTK_VCODEC_DEC_NAME, sizeof(cap->card));
	strscpy(cap->bus_info, "platform:mt6853-vdec", sizeof(cap->bus_info));
	return 0;
}

static int vidioc_vdec_enum_fmt_out(struct file *file, void *priv,
				    struct v4l2_fmtdesc *f)
{
	if (f->index >= ARRAY_SIZE(mtk_dec_out_fmts))
		return -EINVAL;
	f->pixelformat = mtk_dec_out_fmts[f->index].fourcc;
	f->flags = V4L2_FMT_FLAG_COMPRESSED | V4L2_FMT_FLAG_DYN_RESOLUTION;
	return 0;
}

static int vidioc_vdec_enum_fmt_cap(struct file *file, void *priv,
				    struct v4l2_fmtdesc *f)
{
	if (f->index >= ARRAY_SIZE(mtk_dec_cap_fmts))
		return -EINVAL;
	f->pixelformat = mtk_dec_cap_fmts[f->index].fourcc;
	return 0;
}

static int vidioc_vdec_enum_framesizes(struct file *file, void *priv,
				       struct v4l2_frmsizeenum *fsize)
{
	if (fsize->index != 0)
		return -EINVAL;
	if (!find_dec_fmt(fsize->pixel_format, MTK_FMT_DEC))
		return -EINVAL;
	fsize->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	fsize->stepwise.min_width = MTK_VDEC_MIN_W;
	fsize->stepwise.max_width = MTK_VDEC_MAX_W;
	fsize->stepwise.step_width = 16;
	fsize->stepwise.min_height = MTK_VDEC_MIN_H;
	fsize->stepwise.max_height = MTK_VDEC_MAX_H;
	fsize->stepwise.step_height = 16;
	return 0;
}

static int vidioc_vdec_g_fmt(struct file *file, void *priv,
			     struct v4l2_format *f)
{
	struct mtk_vcodec_ctx *ctx = fh_to_ctx(file->private_data);
	struct v4l2_pix_format_mplane *pix = &f->fmt.pix_mp;
	struct mtk_q_data *q_data = get_q_data(ctx, f->type);
	unsigned int i;

	pix->field = V4L2_FIELD_NONE;
	pix->colorspace = ctx->colorspace;
	pix->ycbcr_enc = ctx->ycbcr_enc;
	pix->quantization = ctx->quantization;
	pix->xfer_func = ctx->xfer_func;
	pix->pixelformat = q_data->fmt->fourcc;
	pix->num_planes = q_data->fmt->num_planes;

	if (V4L2_TYPE_IS_OUTPUT(f->type)) {
		pix->width = q_data->visible_width;
		pix->height = q_data->visible_height;
		pix->plane_fmt[0].bytesperline = 0;
		pix->plane_fmt[0].sizeimage = q_data->sizeimage[0];
	} else {
		pix->width = ctx->picinfo.buf_w ? ctx->picinfo.buf_w : q_data->coded_width;
		pix->height = ctx->picinfo.buf_h ? ctx->picinfo.buf_h : q_data->coded_height;
		if (ctx->detile_to_nv12) {
			pix->num_planes = 1;
			pix->plane_fmt[0].bytesperline = pix->width;
			pix->plane_fmt[0].sizeimage = pix->width * pix->height * 3 / 2;
		} else {
			for (i = 0; i < pix->num_planes; i++) {
				pix->plane_fmt[i].bytesperline = pix->width;
				pix->plane_fmt[i].sizeimage =
					ctx->picinfo.fb_sz[i] ? ctx->picinfo.fb_sz[i] :
					q_data->sizeimage[i];
			}
		}
	}
	return 0;
}

static int try_dec_fmt(struct v4l2_format *f, const struct mtk_video_fmt *fmt)
{
	struct v4l2_pix_format_mplane *pix = &f->fmt.pix_mp;

	pix->field = V4L2_FIELD_NONE;
	pix->pixelformat = fmt->fourcc;
	pix->num_planes = fmt->num_planes;
	pix->width = clamp(ALIGN(pix->width, 16), MTK_VDEC_MIN_W, MTK_VDEC_MAX_W);
	pix->height = clamp(ALIGN(pix->height, 16), MTK_VDEC_MIN_H, MTK_VDEC_MAX_H);

	if (fmt->type == MTK_FMT_DEC) {
		pix->plane_fmt[0].bytesperline = 0;
		if (!pix->plane_fmt[0].sizeimage)
			pix->plane_fmt[0].sizeimage = 1024 * 1024;
	} else if (fmt->fourcc == V4L2_PIX_FMT_NV12) {
		pix->plane_fmt[0].bytesperline = pix->width;
		pix->plane_fmt[0].sizeimage = pix->width * pix->height * 3 / 2;
	} else {
		pix->plane_fmt[0].bytesperline = pix->width;
		pix->plane_fmt[0].sizeimage = pix->width * ALIGN(pix->height, 32);
		pix->plane_fmt[1].bytesperline = pix->width;
		pix->plane_fmt[1].sizeimage = pix->width * ALIGN(pix->height / 2, 16);
	}
	return 0;
}

static int vidioc_vdec_try_fmt_out(struct file *file, void *priv,
				   struct v4l2_format *f)
{
	struct mtk_video_fmt *fmt = find_dec_fmt(f->fmt.pix_mp.pixelformat, MTK_FMT_DEC);

	if (!fmt)
		fmt = (struct mtk_video_fmt *)&mtk_dec_out_fmts[0];
	return try_dec_fmt(f, fmt);
}

static int vidioc_vdec_try_fmt_cap(struct file *file, void *priv,
				   struct v4l2_format *f)
{
	struct mtk_video_fmt *fmt = find_dec_fmt(f->fmt.pix_mp.pixelformat, MTK_FMT_FRAME);

	if (!fmt)
		fmt = (struct mtk_video_fmt *)&mtk_dec_cap_fmts[0];
	return try_dec_fmt(f, fmt);
}

static int vidioc_vdec_s_fmt(struct file *file, void *priv,
			     struct v4l2_format *f)
{
	struct mtk_vcodec_ctx *ctx = fh_to_ctx(file->private_data);
	struct v4l2_pix_format_mplane *pix = &f->fmt.pix_mp;
	struct mtk_q_data *q_data = get_q_data(ctx, f->type);
	struct mtk_video_fmt *fmt;
	struct vb2_queue *vq = v4l2_m2m_get_vq(ctx->m2m_ctx, f->type);
	int ret;

	if (vq && vb2_is_busy(vq))
		return -EBUSY;

	if (V4L2_TYPE_IS_OUTPUT(f->type)) {
		fmt = find_dec_fmt(pix->pixelformat, MTK_FMT_DEC);
		if (!fmt)
			fmt = (struct mtk_video_fmt *)&mtk_dec_out_fmts[0];
		try_dec_fmt(f, fmt);
		q_data->fmt = fmt;
		q_data->visible_width = pix->width;
		q_data->visible_height = pix->height;
		q_data->sizeimage[0] = pix->plane_fmt[0].sizeimage;
		ctx->colorspace = pix->colorspace;
		ctx->ycbcr_enc = pix->ycbcr_enc;
		ctx->quantization = pix->quantization;
		ctx->xfer_func = pix->xfer_func;

		if (ctx->state == MTK_STATE_FREE) {
			ret = vdec_if_init(ctx, fmt->fourcc);
			if (ret) {
				mtk_v4l2_err("[%d] vdec_if_init failed %d", ctx->id, ret);
				return ret;
			}
			ctx->state = MTK_STATE_INIT;
		}
	} else {
		fmt = find_dec_fmt(pix->pixelformat, MTK_FMT_FRAME);
		if (!fmt)
			fmt = (struct mtk_video_fmt *)&mtk_dec_cap_fmts[0];
		try_dec_fmt(f, fmt);
		q_data->fmt = fmt;
		q_data->coded_width = pix->width;
		q_data->coded_height = pix->height;
		q_data->sizeimage[0] = pix->plane_fmt[0].sizeimage;
		q_data->sizeimage[1] = pix->plane_fmt[1].sizeimage;
		ctx->detile_to_nv12 = (fmt->fourcc == V4L2_PIX_FMT_NV12);
	}
	return 0;
}

static int vidioc_vdec_g_selection(struct file *file, void *priv,
				   struct v4l2_selection *s)
{
	struct mtk_vcodec_ctx *ctx = fh_to_ctx(file->private_data);
	struct mtk_q_data *q_data = &ctx->q_data[MTK_Q_DATA_DST];

	if (s->type != V4L2_BUF_TYPE_VIDEO_CAPTURE)
		return -EINVAL;

	switch (s->target) {
	case V4L2_SEL_TGT_COMPOSE:
	case V4L2_SEL_TGT_COMPOSE_DEFAULT:
	case V4L2_SEL_TGT_CROP:
	case V4L2_SEL_TGT_CROP_DEFAULT:
		if (ctx->state >= MTK_STATE_HEADER && ctx->crop_rect.width) {
			s->r = ctx->crop_rect;
		} else if (ctx->picinfo.pic_w) {
			s->r.left = 0;
			s->r.top = 0;
			s->r.width = ctx->picinfo.pic_w;
			s->r.height = ctx->picinfo.pic_h;
		} else {
			s->r.left = 0;
			s->r.top = 0;
			s->r.width = q_data->visible_width;
			s->r.height = q_data->visible_height;
		}
		return 0;
	case V4L2_SEL_TGT_COMPOSE_BOUNDS:
	case V4L2_SEL_TGT_CROP_BOUNDS:
		s->r.left = 0;
		s->r.top = 0;
		s->r.width = ctx->picinfo.buf_w ? ctx->picinfo.buf_w : q_data->coded_width;
		s->r.height = ctx->picinfo.buf_h ? ctx->picinfo.buf_h : q_data->coded_height;
		return 0;
	default:
		return -EINVAL;
	}
}

static int vidioc_vdec_s_selection(struct file *file, void *priv,
				   struct v4l2_selection *s)
{
	if (s->type != V4L2_BUF_TYPE_VIDEO_CAPTURE)
		return -EINVAL;
	return vidioc_vdec_g_selection(file, priv, s);
}

static int vidioc_vdec_subscribe_evt(struct v4l2_fh *fh,
				     const struct v4l2_event_subscription *sub)
{
	switch (sub->type) {
	case V4L2_EVENT_EOS:
		return v4l2_event_subscribe(fh, sub, 2, NULL);
	case V4L2_EVENT_SOURCE_CHANGE:
		return v4l2_src_change_event_subscribe(fh, sub);
	default:
		return v4l2_ctrl_subscribe_event(fh, sub);
	}
}

static int vidioc_vdec_decoder_cmd(struct file *file, void *priv,
				   struct v4l2_decoder_cmd *cmd)
{
	struct mtk_vcodec_ctx *ctx = fh_to_ctx(file->private_data);

	switch (cmd->cmd) {
	case V4L2_DEC_CMD_STOP:
		if (ctx->state == MTK_STATE_HEADER &&
		    ctx->dec_flush_buf->lastframe == NON_EOS) {
			ctx->dec_flush_buf->vb.vb2_buf.vb2_queue =
				v4l2_m2m_get_vq(ctx->m2m_ctx,
						V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE);
			ctx->dec_flush_buf->vb.vb2_buf.type =
				V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
			ctx->dec_flush_buf->lastframe = EOS;
			ctx->dec_flush_buf->vb.vb2_buf.planes[0].bytesused = 0;
			v4l2_m2m_buf_queue(ctx->m2m_ctx, &ctx->dec_flush_buf->vb);
			v4l2_m2m_try_schedule(ctx->m2m_ctx);
		}
		return 0;
	case V4L2_DEC_CMD_START:
		if (ctx->state == MTK_STATE_FLUSH)
			ctx->state = MTK_STATE_HEADER;
		return 0;
	default:
		return -EINVAL;
	}
}

const struct v4l2_ioctl_ops mtk_vdec_ioctl_ops = {
	.vidioc_querycap = vidioc_vdec_querycap,
	.vidioc_enum_fmt_vid_out = vidioc_vdec_enum_fmt_out,
	.vidioc_enum_fmt_vid_cap = vidioc_vdec_enum_fmt_cap,
	.vidioc_g_fmt_vid_out_mplane = vidioc_vdec_g_fmt,
	.vidioc_g_fmt_vid_cap_mplane = vidioc_vdec_g_fmt,
	.vidioc_try_fmt_vid_out_mplane = vidioc_vdec_try_fmt_out,
	.vidioc_try_fmt_vid_cap_mplane = vidioc_vdec_try_fmt_cap,
	.vidioc_s_fmt_vid_out_mplane = vidioc_vdec_s_fmt,
	.vidioc_s_fmt_vid_cap_mplane = vidioc_vdec_s_fmt,
	.vidioc_enum_framesizes = vidioc_vdec_enum_framesizes,
	.vidioc_g_selection = vidioc_vdec_g_selection,
	.vidioc_s_selection = vidioc_vdec_s_selection,
	.vidioc_reqbufs = v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf = v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf = v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf = v4l2_m2m_ioctl_dqbuf,
	.vidioc_expbuf = v4l2_m2m_ioctl_expbuf,
	.vidioc_create_bufs = v4l2_m2m_ioctl_create_bufs,
	.vidioc_prepare_buf = v4l2_m2m_ioctl_prepare_buf,
	.vidioc_streamon = v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff = v4l2_m2m_ioctl_streamoff,
	.vidioc_subscribe_event = vidioc_vdec_subscribe_evt,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
	.vidioc_decoder_cmd = vidioc_vdec_decoder_cmd,
	.vidioc_try_decoder_cmd = v4l2_m2m_ioctl_try_decoder_cmd,
};

/* ---------- VB2 ops ---------- */

static int vb2ops_vdec_queue_setup(struct vb2_queue *vq, unsigned int *nbuffers,
				   unsigned int *nplanes, unsigned int sizes[],
				   struct device *alloc_devs[])
{
	struct mtk_vcodec_ctx *ctx = vb2_get_drv_priv(vq);
	struct mtk_q_data *q_data = get_q_data(ctx, vq->type);
	unsigned int i;

	if (*nplanes) {
		for (i = 0; i < *nplanes; i++)
			if (sizes[i] < q_data->sizeimage[i])
				return -EINVAL;
		return 0;
	}

	if (V4L2_TYPE_IS_OUTPUT(vq->type)) {
		*nplanes = 1;
		sizes[0] = q_data->sizeimage[0];
	} else if (ctx->detile_to_nv12) {
		*nplanes = 1;
		sizes[0] = max_t(unsigned int, q_data->sizeimage[0],
				 ctx->picinfo.buf_w * ctx->picinfo.buf_h * 3 / 2);
		if (*nbuffers < (unsigned int)(ctx->dpb_size + 4))
			*nbuffers = ctx->dpb_size + 4;
	} else {
		*nplanes = q_data->fmt->num_planes;
		for (i = 0; i < *nplanes; i++)
			sizes[i] = max_t(unsigned int, q_data->sizeimage[i],
					 ctx->picinfo.fb_sz[i]);
		if (*nbuffers < (unsigned int)(ctx->dpb_size + 4))
			*nbuffers = ctx->dpb_size + 4;
	}
	return 0;
}

static int vb2ops_vdec_buf_prepare(struct vb2_buffer *vb)
{
	struct mtk_vcodec_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct mtk_q_data *q_data = get_q_data(ctx, vb->vb2_queue->type);
	unsigned int i;

	for (i = 0; i < vb->num_planes; i++) {
		if (vb2_plane_size(vb, i) < q_data->sizeimage[i])
			return -EINVAL;
	}
	return 0;
}

static void vb2ops_vdec_buf_queue(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vb2_v4l2 = to_vb2_v4l2_buffer(vb);
	struct mtk_video_dec_buf *buf = container_of(vb2_v4l2,
						     struct mtk_video_dec_buf, vb);
	struct mtk_vcodec_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct mtk_vcodec_mem *src_mem;
	unsigned int frame_size[2];
	unsigned int src_chg = 0;
	int ret;

	if (!V4L2_TYPE_IS_OUTPUT(vb->vb2_queue->type)) {
		mutex_lock(&ctx->buf_lock);
		if (!buf->used) {
			v4l2_m2m_buf_queue_check(ctx->m2m_ctx, vb2_v4l2);
			buf->queued_in_vb2 = true;
		} else {
			buf->queued_in_vb2 = false;
		}
		buf->queued_in_v4l2 = true;
		buf->ready_to_display = false;
		mutex_unlock(&ctx->buf_lock);
		wake_up_interruptible(&ctx->fm_wq);
		return;
	}

	v4l2_m2m_buf_queue_check(ctx->m2m_ctx, vb2_v4l2);

	if (ctx->state != MTK_STATE_INIT)
		return;

	src_mem = &buf->bs_buffer;
	memset(src_mem, 0, sizeof(*src_mem));
	src_mem->va = vb2_plane_vaddr(vb, 0);
	src_mem->dma_addr = vb2_dma_contig_plane_dma_addr(vb, 0);
	src_mem->size = vb->planes[0].bytesused;
	src_mem->length = vb->planes[0].length;
	src_mem->dmabuf = ensure_plane_dmabuf(vb, buf, 0);
	src_mem->flags = vb2_v4l2->flags;
	src_mem->index = vb->index;

	frame_size[0] = ctx->q_data[MTK_Q_DATA_SRC].visible_width;
	frame_size[1] = ctx->q_data[MTK_Q_DATA_SRC].visible_height;
	vdec_if_set_param(ctx, SET_PARAM_FRAME_SIZE, frame_size);

	ret = vdec_if_decode(ctx, src_mem, NULL, &src_chg);
	if (ret || !(src_chg & VDEC_RES_CHANGE) ||
	    (src_chg & (VDEC_HW_NOT_SUPPORT | VDEC_NEED_SEQ_HEADER))) {
		if ((src_chg & VDEC_NEED_SEQ_HEADER) &&
		    ret != -EIO && !(src_chg & VDEC_HW_NOT_SUPPORT))
			pr_debug("[MTK_VDEC][%d] need seq header ret=%d src_chg=0x%x sz=%zu\n",
				 ctx->id, ret, src_chg, src_mem->size);
		else
			mtk_v4l2_err("[%d] header parse ret=%d src_chg=0x%x sz=%zu",
				     ctx->id, ret, src_chg, src_mem->size);
		v4l2_m2m_src_buf_remove(ctx->m2m_ctx);
		if (vb2_v4l2->vb2_buf.state == VB2_BUF_STATE_ACTIVE)
			v4l2_m2m_buf_done(vb2_v4l2, VB2_BUF_STATE_DONE);
		if (ret == -EIO || (src_chg & VDEC_HW_NOT_SUPPORT)) {
			ctx->state = MTK_STATE_ABORT;
			queue_error_event(ctx);
		}
		return;
	}

	{
		u32 num_p = 1;
		u32 fcc;
		struct vb2_queue *dst_vq;

		vdec_if_get_param(ctx, GET_PARAM_PIC_INFO, &ctx->picinfo);
		vdec_if_get_param(ctx, GET_PARAM_CROP_INFO, &ctx->crop_rect);
		vdec_if_get_param(ctx, GET_PARAM_DPB_SIZE, &ctx->dpb_size);
		ctx->hw_cap_fourcc = ctx->picinfo.fourcc;
		fcc = ctx->picinfo.fourcc;
		pr_info("[MTK_VDEC][%d] header OK pic=%ux%u buf=%ux%u fourcc=%c%c%c%c fb_sz=%u/%u dpb=%d input_driven=%u\n",
			ctx->id, ctx->picinfo.pic_w, ctx->picinfo.pic_h,
			ctx->picinfo.buf_w, ctx->picinfo.buf_h,
			fcc & 0xff, (fcc >> 8) & 0xff,
			(fcc >> 16) & 0xff, (fcc >> 24) & 0xff,
			ctx->picinfo.fb_sz[0], ctx->picinfo.fb_sz[1],
			ctx->dpb_size, ctx->input_driven);

		dst_vq = v4l2_m2m_get_vq(ctx->m2m_ctx,
					 V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);
		if (dst_vq && vb2_is_streaming(dst_vq)) {
			size_t need_sz = ctx->detile_to_nv12 ?
				(size_t)ctx->picinfo.buf_w * ctx->picinfo.buf_h * 3 / 2 :
				ctx->picinfo.fb_sz[0];

			if (ctx->q_data[MTK_Q_DATA_DST].coded_width != ctx->picinfo.buf_w ||
			    ctx->q_data[MTK_Q_DATA_DST].coded_height != ctx->picinfo.buf_h ||
			    ctx->q_data[MTK_Q_DATA_DST].sizeimage[0] < need_sz)
				ctx->res_chg_pending = true;
		}

		ctx->q_data[MTK_Q_DATA_DST].coded_width = ctx->picinfo.buf_w;
		ctx->q_data[MTK_Q_DATA_DST].coded_height = ctx->picinfo.buf_h;
		ctx->q_data[MTK_Q_DATA_DST].visible_width = ctx->picinfo.pic_w;
		ctx->q_data[MTK_Q_DATA_DST].visible_height = ctx->picinfo.pic_h;
		if (ctx->detile_to_nv12) {
			ctx->q_data[MTK_Q_DATA_DST].sizeimage[0] =
				ctx->picinfo.buf_w * ctx->picinfo.buf_h * 3 / 2;
		} else {
			ctx->q_data[MTK_Q_DATA_DST].sizeimage[0] = ctx->picinfo.fb_sz[0];
			ctx->q_data[MTK_Q_DATA_DST].sizeimage[1] = ctx->picinfo.fb_sz[1];
		}
		if (!ctx->detile_to_nv12)
			num_p = ctx->q_data[MTK_Q_DATA_DST].fmt->num_planes;
		vdec_if_set_param(ctx, SET_PARAM_FB_NUM_PLANES, &num_p);
		ctx->state = MTK_STATE_HEADER;
		queue_res_chg_event(ctx);
	}
}

static void vb2ops_vdec_buf_finish(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vb2_v4l2 = to_vb2_v4l2_buffer(vb);
	struct mtk_video_dec_buf *buf = container_of(vb2_v4l2,
						     struct mtk_video_dec_buf, vb);
	struct mtk_vcodec_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	if (V4L2_TYPE_IS_OUTPUT(vb->vb2_queue->type))
		return;
	mutex_lock(&ctx->buf_lock);
	buf->queued_in_v4l2 = false;
	buf->queued_in_vb2 = false;
	mutex_unlock(&ctx->buf_lock);
}

static void vb2ops_vdec_buf_cleanup(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vb2_v4l2 = to_vb2_v4l2_buffer(vb);
	struct mtk_video_dec_buf *buf = container_of(vb2_v4l2,
						     struct mtk_video_dec_buf, vb);
	struct mtk_vcodec_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	free_dec_buf_resources(ctx, buf);
}

static int vb2ops_vdec_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct mtk_vcodec_ctx *ctx = vb2_get_drv_priv(q);

	ctx->aborting = false;
	if (ctx->state == MTK_STATE_FLUSH)
		ctx->state = MTK_STATE_HEADER;
	return 0;
}

static void vb2ops_vdec_stop_streaming(struct vb2_queue *q)
{
	struct mtk_vcodec_ctx *ctx = vb2_get_drv_priv(q);
	struct vb2_v4l2_buffer *vb;
	struct vb2_buffer *b;
	struct mtk_video_dec_buf *buf;
	unsigned int i;

	if (V4L2_TYPE_IS_OUTPUT(q->type)) {
		ctx->dec_flush_buf->lastframe = NON_EOS;
		while ((vb = v4l2_m2m_src_buf_remove(ctx->m2m_ctx))) {
			if (vb != &ctx->dec_flush_buf->vb) {
				buf = container_of(vb, struct mtk_video_dec_buf, vb);
				buf->used = false;
				if (vb->vb2_buf.state == VB2_BUF_STATE_ACTIVE)
					v4l2_m2m_buf_done(vb, VB2_BUF_STATE_ERROR);
			} else {
				ctx->dec_flush_buf->lastframe = NON_EOS;
			}
		}
	} else {
		ctx->res_chg_pending = false;
		if (ctx->state >= MTK_STATE_HEADER && ctx->decoded_frame_cnt > 0) {
			unsigned int src_chg = 0;

			vdec_if_decode(ctx, NULL, NULL, &src_chg);
			mtk_vdec_put_fb(ctx, -1);
		}
		while ((vb = v4l2_m2m_dst_buf_remove(ctx->m2m_ctx))) {
			buf = container_of(vb, struct mtk_video_dec_buf, vb);
			mutex_lock(&ctx->buf_lock);
			buf->used = false;
			buf->queued_in_vb2 = false;
			buf->queued_in_v4l2 = false;
			buf->ready_to_display = false;
			mutex_unlock(&ctx->buf_lock);
			if (vb->vb2_buf.state == VB2_BUF_STATE_ACTIVE)
				v4l2_m2m_buf_done(vb, VB2_BUF_STATE_ERROR);
		}
		wake_up_interruptible(&ctx->fm_wq);
	}

	for (i = 0; i < q->max_num_buffers; i++) {
		b = vb2_get_buffer(q, i);
		if (!b || b->state != VB2_BUF_STATE_ACTIVE)
			continue;
		vb = to_vb2_v4l2_buffer(b);
		if (vb == &ctx->dec_flush_buf->vb)
			continue;
		buf = container_of(vb, struct mtk_video_dec_buf, vb);
		mutex_lock(&ctx->buf_lock);
		buf->used = false;
		buf->queued_in_vb2 = false;
		buf->queued_in_v4l2 = false;
		buf->ready_to_display = false;
		mutex_unlock(&ctx->buf_lock);
		if (b->state == VB2_BUF_STATE_ACTIVE)
			v4l2_m2m_buf_done(vb, VB2_BUF_STATE_ERROR);
	}
}

static const struct vb2_ops mtk_vdec_vb2_ops = {
	.queue_setup = vb2ops_vdec_queue_setup,
	.buf_prepare = vb2ops_vdec_buf_prepare,
	.buf_queue = vb2ops_vdec_buf_queue,
	.buf_finish = vb2ops_vdec_buf_finish,
	.buf_cleanup = vb2ops_vdec_buf_cleanup,
	.start_streaming = vb2ops_vdec_start_streaming,
	.stop_streaming = vb2ops_vdec_stop_streaming,
};

static int vidioc_vdec_g_ctrl(struct v4l2_ctrl *ctrl)
{
	struct mtk_vcodec_ctx *ctx = ctrl_to_ctx(ctrl);

	if (ctrl->id == V4L2_CID_MIN_BUFFERS_FOR_CAPTURE) {
		ctrl->val = ctx->dpb_size ? (ctx->dpb_size + 4) : 8;
		return 0;
	}
	return -EINVAL;
}

static const struct v4l2_ctrl_ops mtk_vcodec_dec_ctrl_ops = {
	.g_volatile_ctrl = vidioc_vdec_g_ctrl,
};

int mtk_vcodec_dec_ctrls_setup(struct mtk_vcodec_ctx *ctx)
{
	struct v4l2_ctrl *ctrl;

	v4l2_ctrl_handler_init(&ctx->ctrl_hdl, 1);
	ctrl = v4l2_ctrl_new_std(&ctx->ctrl_hdl, &mtk_vcodec_dec_ctrl_ops,
				 V4L2_CID_MIN_BUFFERS_FOR_CAPTURE,
				 1, 32, 1, 8);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_VOLATILE;
	return ctx->ctrl_hdl.error;
}

void mtk_vcodec_dec_set_default_params(struct mtk_vcodec_ctx *ctx)
{
	struct mtk_q_data *q;

	ctx->colorspace = V4L2_COLORSPACE_DEFAULT;
	ctx->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	ctx->quantization = V4L2_QUANTIZATION_DEFAULT;
	ctx->xfer_func = V4L2_XFER_FUNC_DEFAULT;

	q = &ctx->q_data[MTK_Q_DATA_SRC];
	q->fmt = (struct mtk_video_fmt *)&mtk_dec_out_fmts[0];
	q->visible_width = DFT_CFG_WIDTH;
	q->visible_height = DFT_CFG_HEIGHT;
	q->sizeimage[0] = 1024 * 1024;

	q = &ctx->q_data[MTK_Q_DATA_DST];
	q->fmt = (struct mtk_video_fmt *)&mtk_dec_cap_fmts[0];
	q->coded_width = DFT_CFG_WIDTH;
	q->coded_height = DFT_CFG_HEIGHT;
	q->visible_width = DFT_CFG_WIDTH;
	q->visible_height = DFT_CFG_HEIGHT;
	q->sizeimage[0] = DFT_CFG_WIDTH * DFT_CFG_HEIGHT * 3 / 2;
	ctx->detile_to_nv12 = true;
	ctx->dpb_size = 4;

	INIT_WORK(&ctx->decode_work, mtk_vdec_worker);
}

int mtk_vcodec_dec_queue_init(void *priv, struct vb2_queue *src_vq,
			      struct vb2_queue *dst_vq)
{
	struct mtk_vcodec_ctx *ctx = priv;
	int ret;

	src_vq->type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	src_vq->io_modes = VB2_DMABUF | VB2_MMAP;
	src_vq->drv_priv = ctx;
	src_vq->buf_struct_size = sizeof(struct mtk_video_dec_buf);
	src_vq->ops = &mtk_vdec_vb2_ops;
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
	dst_vq->buf_struct_size = sizeof(struct mtk_video_dec_buf);
	dst_vq->ops = &mtk_vdec_vb2_ops;
	dst_vq->mem_ops = &vb2_dma_contig_memops;
	dst_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	dst_vq->lock = &ctx->dev->dev_mutex;
	dst_vq->dev = &ctx->dev->plat_dev->dev;
	return vb2_queue_init(dst_vq);
}

void mtk_vcodec_dec_empty_queues(struct file *file, struct mtk_vcodec_ctx *ctx)
{
	ctx->aborting = true;
	ctx->state = MTK_STATE_FLUSH;
	wake_up_interruptible(&ctx->fm_wq);
	flush_work(&ctx->decode_work);
	v4l2_m2m_streamoff(file, ctx->m2m_ctx, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE);
	v4l2_m2m_streamoff(file, ctx->m2m_ctx, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);
}

void mtk_vcodec_dec_release(struct mtk_vcodec_ctx *ctx)
{
	if (ctx->hw_locked[0])
		vdec_decode_unprepare(ctx, MTK_VDEC_CORE);
	vdec_if_deinit(ctx);
}
