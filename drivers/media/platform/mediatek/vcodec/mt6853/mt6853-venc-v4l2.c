#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/delay.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <linux/unaligned.h>

#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-vmalloc.h>

#include "mt6853-h264.h"
#include "mt6853-formats.h"

#define MAX_STREAM (SZ_4M + 64)
#define VENC_IDLE_RATE 249600000
#define VENC_VIDEO_RATE 364000000

struct venc_dev {
	struct video_device video;
	struct v4l2_device v4l2;
	struct v4l2_ctrl_handler controls;
	struct v4l2_m2m_dev *m2m;
	struct mutex lock;
	struct mutex drain;
	struct work_struct work;
	struct clk_bulk_data clocks[3];
	struct clk *selector;
	struct clk *idle;
	struct clk *video_parent;
	struct regulator *vcore;
	struct delayed_work restore;
	bool boosted;
	bool restoring;
	struct mt6853_enc hw;
	struct venc_ctx *active;
	bool removed;
};

struct venc_ctx {
	struct venc_dev *venc;
	struct v4l2_fh fh;
	struct v4l2_ctrl_handler controls;
	struct v4l2_ctrl *qp;
	struct v4l2_ctrl *p_qp;
	struct v4l2_ctrl *gop;
	atomic_t force_idr;
	u32 gop_pos;
	bool idr_id;
	const struct mt6853_format *fmt;
	struct mt6853_color color;
	u32 sequence;
};

static struct venc_ctx *get_ctx(struct file *file)
{
	return container_of(file_to_v4l2_fh(file), struct venc_ctx, fh);
}

static unsigned int payload(const struct mt6853_format *fmt, enum v4l2_buf_type type)
{
	return V4L2_TYPE_IS_OUTPUT(type) ? fmt->width * fmt->height * 3 / 2 : MAX_STREAM;
}

static int querycap(struct file *file, void *priv, struct v4l2_capability *cap)
{
	strscpy(cap->driver, "mt6853-venc");
	strscpy(cap->card, "MT6853 H.264 encoder");
	snprintf(cap->bus_info, sizeof(cap->bus_info), "platform:%s",
		 dev_name(get_ctx(file)->venc->hw.dev));
	return 0;
}

static int enum_fmt(struct file *file, void *priv, struct v4l2_fmtdesc *desc)
{
	if (desc->index)
		return -EINVAL;
	desc->pixelformat = V4L2_TYPE_IS_OUTPUT(desc->type) ? V4L2_PIX_FMT_NV12 : V4L2_PIX_FMT_H264;
	return 0;
}

static int enum_size(struct file *file, void *priv, struct v4l2_frmsizeenum *size)
{
	if (size->index >= ARRAY_SIZE(formats) ||
	    (size->pixel_format != V4L2_PIX_FMT_H264 && size->pixel_format != V4L2_PIX_FMT_NV12))
		return -EINVAL;
	size->type = V4L2_FRMSIZE_TYPE_DISCRETE;
	size->discrete.width = formats[size->index].width;
	size->discrete.height = formats[size->index].height;
	return 0;
}

static const struct mt6853_format *nearest(struct v4l2_format *fmt)
{
	return v4l2_find_nearest_size(formats, ARRAY_SIZE(formats), width, height,
				      fmt->fmt.pix.width, fmt->fmt.pix.height);
}

static int fill_fmt(struct v4l2_format *fmt, const struct mt6853_format *mode,
		    struct mt6853_color color)
{
	bool output = V4L2_TYPE_IS_OUTPUT(fmt->type);

	fmt->fmt.pix = (struct v4l2_pix_format) {
		.width = mode->width,
		.height = mode->height,
		.field = V4L2_FIELD_NONE,
		.pixelformat = output ? V4L2_PIX_FMT_NV12 : V4L2_PIX_FMT_H264,
		.bytesperline = output ? mode->width : 0,
		.sizeimage = payload(mode, fmt->type),
		.colorspace = color.space,
		.ycbcr_enc = color.matrix,
		.quantization = color.range,
		.xfer_func = color.transfer,
	};
	return 0;
}

static int get_fmt(struct file *file, void *priv, struct v4l2_format *fmt)
{
	struct venc_ctx *ctx = get_ctx(file);

	return fill_fmt(fmt, ctx->fmt, ctx->color);
}

static int try_fmt(struct file *file, void *priv, struct v4l2_format *fmt)
{
	struct mt6853_color color = get_ctx(file)->color;

	if (V4L2_TYPE_IS_OUTPUT(fmt->type))
		color = select_color(&fmt->fmt.pix);
	return fill_fmt(fmt, nearest(fmt), color);
}

static int set_fmt(struct file *file, void *priv, struct v4l2_format *fmt)
{
	struct venc_ctx *ctx = get_ctx(file);
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;

	if (vb2_is_busy(v4l2_m2m_get_src_vq(m2m)) || vb2_is_busy(v4l2_m2m_get_dst_vq(m2m)))
		return -EBUSY;
	ctx->fmt = nearest(fmt);
	if (V4L2_TYPE_IS_OUTPUT(fmt->type))
		ctx->color = select_color(&fmt->fmt.pix);
	return fill_fmt(fmt, ctx->fmt, ctx->color);
}

static const struct v4l2_event eos = {
	.type = V4L2_EVENT_EOS,
};

static int subscribe(struct v4l2_fh *fh, const struct v4l2_event_subscription *sub)
{
	if (sub->type == V4L2_EVENT_EOS)
		return v4l2_event_subscribe(fh, sub, 0, NULL);
	return v4l2_ctrl_subscribe_event(fh, sub);
}

static int encoder_cmd(struct file *file, void *priv, struct v4l2_encoder_cmd *cmd)
{
	struct venc_ctx *ctx = get_ctx(file);
	int ret;

	ret = v4l2_m2m_ioctl_try_encoder_cmd(file, priv, cmd);
	if (ret)
		return ret;
	if (!vb2_is_streaming(v4l2_m2m_get_src_vq(ctx->fh.m2m_ctx)) ||
	    !vb2_is_streaming(v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx)))
		return 0;
	mutex_lock(&ctx->venc->drain);
	ret = v4l2_m2m_ioctl_encoder_cmd(file, priv, cmd);
	if (!ret && cmd->cmd == V4L2_ENC_CMD_STOP &&
	    v4l2_m2m_has_stopped(ctx->fh.m2m_ctx))
		v4l2_event_queue_fh(&ctx->fh, &eos);
	if (!ret && cmd->cmd == V4L2_ENC_CMD_START) {
		atomic_set(&ctx->force_idr, 1);
		vb2_clear_last_buffer_dequeued(v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx));
		v4l2_m2m_try_schedule(ctx->fh.m2m_ctx);
	}
	mutex_unlock(&ctx->venc->drain);
	return ret;
}

static const struct v4l2_ioctl_ops ioctls = {
	.vidioc_querycap = querycap,
	.vidioc_enum_fmt_vid_out = enum_fmt,
	.vidioc_enum_fmt_vid_cap = enum_fmt,
	.vidioc_enum_framesizes = enum_size,
	.vidioc_g_fmt_vid_out = get_fmt,
	.vidioc_g_fmt_vid_cap = get_fmt,
	.vidioc_try_fmt_vid_out = try_fmt,
	.vidioc_try_fmt_vid_cap = try_fmt,
	.vidioc_s_fmt_vid_out = set_fmt,
	.vidioc_s_fmt_vid_cap = set_fmt,
	.vidioc_reqbufs = v4l2_m2m_ioctl_reqbufs,
	.vidioc_create_bufs = v4l2_m2m_ioctl_create_bufs,
	.vidioc_prepare_buf = v4l2_m2m_ioctl_prepare_buf,
	.vidioc_querybuf = v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf = v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf = v4l2_m2m_ioctl_dqbuf,
	.vidioc_streamon = v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff = v4l2_m2m_ioctl_streamoff,
	.vidioc_try_encoder_cmd = v4l2_m2m_ioctl_try_encoder_cmd,
	.vidioc_encoder_cmd = encoder_cmd,
	.vidioc_subscribe_event = subscribe,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
};

static int setup_queue(struct vb2_queue *queue, unsigned int *count, unsigned int *planes,
		       unsigned int sizes[], struct device *devices[])
{
	struct venc_ctx *ctx = vb2_get_drv_priv(queue);
	unsigned int size = payload(ctx->fmt, queue->type);

	if (*planes) {
		if (*planes != 1 || sizes[0] < size || sizes[0] > 2 * MAX_STREAM)
			return -EINVAL;
	} else {
		*planes = 1;
		sizes[0] = size;
	}
	if (vb2_get_num_buffers(queue) >= 8)
		return -ENOBUFS;
	*count = min(*count, 8U - vb2_get_num_buffers(queue));
	return 0;
}

static int prepare_buffer(struct vb2_buffer *buf)
{
	struct venc_ctx *ctx = vb2_get_drv_priv(buf->vb2_queue);
	unsigned int required = payload(ctx->fmt, buf->type);

	if (vb2_plane_size(buf, 0) < required)
		return -EINVAL;
	if (V4L2_TYPE_IS_OUTPUT(buf->type)) {
		if (vb2_get_plane_payload(buf, 0) < required)
			return -EINVAL;
		to_vb2_v4l2_buffer(buf)->field = V4L2_FIELD_NONE;
	} else {
		vb2_set_plane_payload(buf, 0, 0);
	}
	return 0;
}

static void queue_buffer(struct vb2_buffer *buf)
{
	struct venc_ctx *ctx = vb2_get_drv_priv(buf->vb2_queue);
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	struct vb2_v4l2_buffer *frame = to_vb2_v4l2_buffer(buf);

	if (!V4L2_TYPE_IS_OUTPUT(buf->type) && v4l2_m2m_dst_buf_is_last(m2m)) {
		v4l2_m2m_last_buffer_done(m2m, frame);
		v4l2_event_queue_fh(&ctx->fh, &eos);
	} else {
		v4l2_m2m_buf_queue(m2m, frame);
	}
}

static void return_buffers(struct vb2_queue *queue, enum vb2_buffer_state state)
{
	struct venc_ctx *ctx = vb2_get_drv_priv(queue);
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	struct vb2_v4l2_buffer *buf;

	for (;;) {
		buf = V4L2_TYPE_IS_OUTPUT(queue->type) ?
		      v4l2_m2m_src_buf_remove(m2m) : v4l2_m2m_dst_buf_remove(m2m);
		if (!buf)
			return;
		v4l2_m2m_buf_done(buf, state);
	}
}

static bool venc_voltage_ok(struct venc_dev *venc)
{
	return regulator_is_enabled(venc->vcore) == 1 &&
	       regulator_get_voltage(venc->vcore) == 725000;
}

static bool venc_at_rate(struct venc_dev *venc, struct clk *parent, unsigned long rate)
{
	return clk_is_match(clk_get_parent(venc->selector), parent) &&
	       clk_get_rate(venc->selector) == rate;
}

static int venc_restore_rate(struct venc_dev *venc)
{
	int ret;

	if (!venc->boosted)
		return 0;

	ret = __clk_is_enabled(venc->selector) ? -EBUSY :
	      clk_set_parent(venc->selector, venc->idle);
	if (!ret && !venc_at_rate(venc, venc->idle, VENC_IDLE_RATE))
		ret = -EIO;
	if (ret == -EBUSY && !venc->removed) {
		venc->restoring = true;
		schedule_delayed_work(&venc->restore, msecs_to_jiffies(20));
		return ret;
	}
	if (ret)
		dev_err(venc->hw.dev, "failed to restore shared clock: %d\n", ret);
	clk_rate_exclusive_put(venc->selector);
	venc->boosted = false;
	venc->restoring = false;
	return ret;
}

static void venc_retry_restore(struct work_struct *work)
{
	struct venc_dev *venc = container_of(to_delayed_work(work), struct venc_dev, restore);

	mutex_lock(&venc->lock);
	if (venc->restoring)
		venc_restore_rate(venc);
	mutex_unlock(&venc->lock);
}

static void venc_select_rate(struct venc_dev *venc)
{
	struct v4l2_m2m_ctx *m2m = venc->active->fh.m2m_ctx;

	if (!venc->vcore || venc->active->fmt->width != 1920 ||
	    !vb2_start_streaming_called(v4l2_m2m_get_src_vq(m2m)) ||
	    !vb2_start_streaming_called(v4l2_m2m_get_dst_vq(m2m)) ||
	    !venc_voltage_ok(venc))
		return;
	if (venc->boosted) {
		venc->restoring = false;
		return;
	}
	if (clk_rate_exclusive_get(venc->selector))
		return;
	if (__clk_is_enabled(venc->selector) ||
	    !venc_at_rate(venc, venc->idle, VENC_IDLE_RATE) ||
	    clk_get_rate(venc->video_parent) != VENC_VIDEO_RATE ||
	    clk_set_parent(venc->selector, venc->video_parent)) {
		clk_rate_exclusive_put(venc->selector);
		return;
	}
	venc->boosted = true;
	if (!venc_at_rate(venc, venc->video_parent, VENC_VIDEO_RATE) || !venc_voltage_ok(venc))
		venc_restore_rate(venc);
}

static int start_queue(struct vb2_queue *queue, unsigned int count)
{
	struct venc_ctx *ctx = vb2_get_drv_priv(queue);
	int ret;

	if (V4L2_TYPE_IS_OUTPUT(queue->type)) {
		if (ctx->venc->removed)
			ret = -ENODEV;
		else if (ctx->venc->active)
			ret = -EBUSY;
		else
			ret = mt6853_alloc(&ctx->venc->hw, ctx->fmt->width);
		if (ret) {
			return_buffers(queue, VB2_BUF_STATE_QUEUED);
			return ret;
		}
		ctx->venc->active = ctx;
		ctx->sequence = 0;
		ctx->idr_id = false;
	}
	if (ctx->venc->active == ctx)
		venc_select_rate(ctx->venc);
	ctx->gop_pos = 0;
	v4l2_m2m_update_start_streaming_state(ctx->fh.m2m_ctx, queue);
	return 0;
}

static void stop_queue(struct vb2_queue *queue)
{
	struct venc_ctx *ctx = vb2_get_drv_priv(queue);

	v4l2_m2m_update_stop_streaming_state(ctx->fh.m2m_ctx, queue);
	return_buffers(queue, VB2_BUF_STATE_ERROR);
	if (ctx->venc->active != ctx)
		return;
	venc_restore_rate(ctx->venc);
	if (V4L2_TYPE_IS_OUTPUT(queue->type)) {
		mt6853_free(&ctx->venc->hw);
		ctx->venc->active = NULL;
	}
}

static const struct vb2_ops queue_ops = {
	.queue_setup = setup_queue,
	.buf_prepare = prepare_buffer,
	.buf_queue = queue_buffer,
	.start_streaming = start_queue,
	.stop_streaming = stop_queue,
};

static int init_queues(void *priv, struct vb2_queue *src, struct vb2_queue *dst)
{
	struct venc_ctx *ctx = priv;
	struct vb2_queue *queues[] = { src, dst };
	unsigned int index;
	int ret;

	for (index = 0; index < ARRAY_SIZE(queues); index++) {
		struct vb2_queue *queue = queues[index];

		queue->type = index ? V4L2_BUF_TYPE_VIDEO_CAPTURE : V4L2_BUF_TYPE_VIDEO_OUTPUT;
		queue->io_modes = VB2_MMAP;
		queue->drv_priv = priv;
		queue->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
		queue->ops = &queue_ops;
		queue->mem_ops = &vb2_vmalloc_memops;
		queue->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
		queue->lock = &ctx->venc->lock;
		queue->dev = ctx->venc->hw.dev;
		ret = vb2_queue_init(queue);
		if (ret)
			return ret;
	}
	return 0;
}

static int run_encoder(struct venc_dev *venc)
{
	struct device *dev = venc->hw.dev;
	unsigned long rate;
	int ret;

	ret = pm_runtime_resume_and_get(dev);
	if (ret < 0)
		return ret;
	ret = clk_bulk_prepare_enable(ARRAY_SIZE(venc->clocks), venc->clocks);
	if (!ret) {
		rate = clk_get_rate(venc->clocks[2].clk);
		if (rate != VENC_IDLE_RATE &&
		    (rate != VENC_VIDEO_RATE || !venc->vcore || !venc_voltage_ok(venc)))
			ret = -EINVAL;
		else
			ret = mt6853_frame(&venc->hw);
		clk_bulk_disable_unprepare(ARRAY_SIZE(venc->clocks), venc->clocks);
	}
	pm_runtime_put_sync_suspend(dev);
	return ret;
}

static int encode(struct venc_ctx *ctx, const u8 *input, u8 *output)
{
	struct mt6853_enc *hw = &ctx->venc->hw;
	const struct mt6853_format *mode = ctx->fmt;
	const u8 *stream = hw->planes[STREAM].cpu;
	unsigned int header = ctx->gop_pos ? 0 : mode->length;
	unsigned int pixels = mode->width * mode->height;
	unsigned int index;
	int ret;

	if (hw->unsafe || !input || !output || hw->width != mode->width)
		return -EIO;
	for (index = 0; index < 2; index++) {
		struct mt6853_surface *plane = &hw->planes[index ? CHROMA : LUMA];
		unsigned int bytes = pixels >> index;

		memcpy(plane->cpu, input, bytes);
		while (bytes < plane->size) {
			memcpy(plane->cpu + bytes, input + (pixels >> index) - mode->width,
			       mode->width);
			bytes += mode->width;
		}
		input += pixels >> index;
	}
	hw->qp = v4l2_ctrl_g_ctrl(ctx->gop_pos ? ctx->p_qp : ctx->qp);
	hw->gop_pos = ctx->gop_pos;
	hw->idr_id = ctx->idr_id;
	ret = run_encoder(ctx->venc);
	if (ret)
		return ret;
	if (hw->bytes < 5 || hw->bytes > MAX_STREAM - header ||
	    memcmp(stream, "\0\0\0\1", 4) || !(stream[4] & 0x60) ||
	    (stream[4] & 0x9f) != (ctx->gop_pos ? 1 : 5))
		return -EPROTO;
	if (header) {
		mt6853_write_headers(mode, &ctx->color, output);
		ctx->idr_id = !ctx->idr_id;
	}
	memcpy(output + header, stream, hw->bytes);
	swap(hw->planes[REC], hw->planes[REF]);
	swap(hw->planes[REC_AUX], hw->planes[REF_AUX]);
	swap(hw->planes[MV_OUT], hw->planes[MV_IN]);
	return header + hw->bytes;
}

static void encode_job(struct work_struct *work)
{
	struct venc_dev *venc = container_of(work, struct venc_dev, work);
	struct venc_ctx *ctx = v4l2_m2m_get_curr_priv(venc->m2m);
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	struct vb2_v4l2_buffer *src = v4l2_m2m_next_src_buf(m2m);
	struct vb2_v4l2_buffer *dst = v4l2_m2m_next_dst_buf(m2m);
	enum vb2_buffer_state state = VB2_BUF_STATE_DONE;
	int bytes;

	if (atomic_xchg(&ctx->force_idr, 0) || ctx->gop_pos >= v4l2_ctrl_g_ctrl(ctx->gop))
		ctx->gop_pos = 0;
	bytes = encode(ctx, vb2_plane_vaddr(&src->vb2_buf, 0), vb2_plane_vaddr(&dst->vb2_buf, 0));
	v4l2_m2m_buf_copy_metadata(src, dst);
	src->sequence = ctx->sequence++;
	dst->sequence = src->sequence;
	dst->field = V4L2_FIELD_NONE;
	dst->flags &= ~(V4L2_BUF_FLAG_KEYFRAME | V4L2_BUF_FLAG_PFRAME |
			V4L2_BUF_FLAG_BFRAME | V4L2_BUF_FLAG_LAST);
	if (bytes < 0) {
		dev_err_ratelimited(venc->hw.dev, "venc: frame failed %d\n", bytes);
		ctx->gop_pos = 0;
		state = VB2_BUF_STATE_ERROR;
	} else {
		dst->flags |= ctx->gop_pos ? V4L2_BUF_FLAG_PFRAME : V4L2_BUF_FLAG_KEYFRAME;
		ctx->gop_pos++;
	}
	vb2_set_plane_payload(&dst->vb2_buf, 0, max(bytes, 0));
	mutex_lock(&venc->drain);
	if (v4l2_m2m_is_last_draining_src_buf(m2m, src)) {
		dst->flags |= V4L2_BUF_FLAG_LAST;
		v4l2_m2m_mark_stopped(m2m);
		v4l2_event_queue_fh(&ctx->fh, &eos);
	}
	v4l2_m2m_buf_done_and_job_finish(venc->m2m, m2m, state);
	mutex_unlock(&venc->drain);
}

static void run_job(void *priv)
{
	struct venc_ctx *ctx = priv;

	schedule_work(&ctx->venc->work);
}

static int job_ready(void *priv)
{
	struct venc_ctx *ctx = priv;

	return !v4l2_m2m_has_stopped(ctx->fh.m2m_ctx);
}

static const struct v4l2_m2m_ops m2m_ops = {
	.device_run = run_job,
	.job_ready = job_ready,
};

static int set_control(struct v4l2_ctrl *ctrl)
{
	struct venc_ctx *ctx = container_of(ctrl->handler, struct venc_ctx, controls);

	atomic_set(&ctx->force_idr, 1);
	return 0;
}

static const struct v4l2_ctrl_ops force_idr_ops = {
	.s_ctrl = set_control,
};

static int venc_open(struct file *file)
{
	struct venc_dev *venc = video_drvdata(file);
	struct venc_ctx *ctx;
	int ret;

	if (!capable(CAP_SYS_ADMIN))
		return -EPERM;
	mutex_lock(&venc->lock);
	if (venc->removed) {
		ret = -ENODEV;
		goto unlock;
	}
	ctx = kzalloc_obj(*ctx);
	if (!ctx) {
		ret = -ENOMEM;
		goto unlock;
	}
	ctx->venc = venc;
	v4l2_fh_init(&ctx->fh, &venc->video);
	v4l2_ctrl_handler_init(&ctx->controls, 5);
	v4l2_ctrl_add_handler(&ctx->controls, &venc->controls, NULL, false);
	ctx->qp = v4l2_ctrl_new_std(&ctx->controls, NULL, V4L2_CID_MPEG_VIDEO_H264_I_FRAME_QP,
				    18, 38, 1, 26);
	ctx->p_qp = v4l2_ctrl_new_std(&ctx->controls, NULL, V4L2_CID_MPEG_VIDEO_H264_P_FRAME_QP,
				      18, 38, 1, 26);
	ctx->gop = v4l2_ctrl_new_std(&ctx->controls, NULL, V4L2_CID_MPEG_VIDEO_GOP_SIZE,
				     1, 30, 1, 1);
	v4l2_ctrl_new_std(&ctx->controls, &force_idr_ops, V4L2_CID_MPEG_VIDEO_FORCE_KEY_FRAME,
			  0, 0, 0, 0);
	if (ctx->controls.error) {
		ret = ctx->controls.error;
		goto free_ctx;
	}
	ctx->fh.ctrl_handler = &ctx->controls;
	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(venc->m2m, ctx, init_queues);
	if (IS_ERR(ctx->fh.m2m_ctx)) {
		ret = PTR_ERR(ctx->fh.m2m_ctx);
		goto free_ctx;
	}
	ctx->fmt = &formats[0];
	ctx->color = colors[0];
	v4l2_fh_add(&ctx->fh, file);
	ret = 0;
	goto unlock;
free_ctx:
	v4l2_fh_exit(&ctx->fh);
	v4l2_ctrl_handler_free(&ctx->controls);
	kfree(ctx);
unlock:
	mutex_unlock(&venc->lock);
	return ret;
}

static int venc_release(struct file *file)
{
	struct venc_ctx *ctx = get_ctx(file);
	struct venc_dev *venc = ctx->venc;

	mutex_lock(&venc->lock);
	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
	v4l2_fh_del(&ctx->fh, file);
	v4l2_fh_exit(&ctx->fh);
	v4l2_ctrl_handler_free(&ctx->controls);
	kfree(ctx);
	mutex_unlock(&venc->lock);
	return 0;
}

static const struct v4l2_file_operations venc_fops = {
	.owner = THIS_MODULE,
	.open = venc_open,
	.release = venc_release,
	.poll = v4l2_m2m_fop_poll,
	.unlocked_ioctl = video_ioctl2,
	.mmap = v4l2_m2m_fop_mmap,
};

static void venc_destroy(struct v4l2_device *v4l2)
{
	struct venc_dev *venc = container_of(v4l2, struct venc_dev, v4l2);

	cancel_work_sync(&venc->work);
	v4l2_m2m_release(venc->m2m);
	v4l2_ctrl_handler_free(&venc->controls);
	kfree(venc);
}

static int venc_register(struct venc_dev *venc)
{
	struct video_device *video = &venc->video;
	int ret;

	INIT_WORK(&venc->work, encode_job);
	INIT_DELAYED_WORK(&venc->restore, venc_retry_restore);
	mutex_init(&venc->lock);
	mutex_init(&venc->drain);
	init_completion(&venc->hw.done);
	strscpy(venc->v4l2.name, "mt6853-venc");
	ret = v4l2_device_register(venc->hw.dev, &venc->v4l2);
	if (ret)
		return ret;
	venc->m2m = v4l2_m2m_init(&m2m_ops);
	if (IS_ERR(venc->m2m)) {
		ret = PTR_ERR(venc->m2m);
		goto unregister;
	}
	v4l2_ctrl_handler_init(&venc->controls, 1);
	v4l2_ctrl_new_std(&venc->controls, NULL, V4L2_CID_MIN_BUFFERS_FOR_OUTPUT,
			  1, 1, 1, 1);
	if (venc->controls.error) {
		ret = venc->controls.error;
		goto free_controls;
	}
	video->ctrl_handler = &venc->controls;
	venc->v4l2.release = venc_destroy;
	video->v4l2_dev = &venc->v4l2;
	video->fops = &venc_fops;
	video->ioctl_ops = &ioctls;
	video->release = video_device_release_empty;
	video->lock = &venc->lock;
	video->vfl_dir = VFL_DIR_M2M;
	video->device_caps = V4L2_CAP_VIDEO_M2M | V4L2_CAP_STREAMING;
	strscpy(video->name, "mt6853-venc");
	video_set_drvdata(video, venc);
	ret = video_register_device(video, VFL_TYPE_VIDEO, -1);
	if (!ret)
		return 0;
free_controls:
	v4l2_ctrl_handler_free(&venc->controls);
	v4l2_m2m_release(venc->m2m);
unregister:
	v4l2_device_unregister(&venc->v4l2);
	return ret;
}

static void venc_unregister(struct venc_dev *venc)
{
	struct v4l2_fh *fh;
	unsigned int retry;

	mutex_lock(&venc->lock);
	v4l2_m2m_suspend(venc->m2m);
	for (retry = 0; retry < 50 && venc_restore_rate(venc); retry++)
		usleep_range(2000, 3000);
	venc->removed = true;
	venc_restore_rate(venc);
	list_for_each_entry(fh, &venc->video.fh_list, list) {
		vb2_queue_error(v4l2_m2m_get_src_vq(fh->m2m_ctx));
		vb2_queue_error(v4l2_m2m_get_dst_vq(fh->m2m_ctx));
	}
	if (venc->active) {
		mt6853_free(&venc->hw);
		venc->active = NULL;
	}
	mutex_unlock(&venc->lock);
	cancel_delayed_work_sync(&venc->restore);
	free_irq(venc->hw.irq, &venc->hw);
	clk_bulk_put(ARRAY_SIZE(venc->clocks), venc->clocks);
	video_unregister_device(&venc->video);
	v4l2_device_unregister(&venc->v4l2);
	v4l2_device_put(&venc->v4l2);
}

static int venc_rate_resources(struct venc_dev *venc)
{
	struct device *dev = venc->hw.dev;

	venc->selector = devm_clk_get_optional(dev, "selector");
	if (IS_ERR_OR_NULL(venc->selector))
		return PTR_ERR_OR_ZERO(venc->selector);
	venc->idle = devm_clk_get(dev, "idle");
	if (IS_ERR(venc->idle))
		return PTR_ERR(venc->idle);
	venc->video_parent = devm_clk_get(dev, "video");
	if (IS_ERR(venc->video_parent))
		return PTR_ERR(venc->video_parent);
	venc->vcore = devm_regulator_get_optional(dev, "vcore");
	if (IS_ERR(venc->vcore)) {
		if (PTR_ERR(venc->vcore) != -ENODEV)
			return PTR_ERR(venc->vcore);
		venc->vcore = NULL;
	}
	return 0;
}

static int venc_resources(struct platform_device *pdev, struct venc_dev *venc)
{
	struct device *dev = &pdev->dev;
	struct mt6853_enc *hw = &venc->hw;
	int ret;

	if (!dev->pm_domain)
		return -ENODEV;
	hw->dev = dev;
	hw->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(hw->regs))
		return PTR_ERR(hw->regs);
	hw->larb = syscon_regmap_lookup_by_phandle(dev->of_node, "mediatek,larb7");
	if (IS_ERR(hw->larb))
		return PTR_ERR(hw->larb);
	hw->irq = platform_get_irq(pdev, 0);
	if (hw->irq < 0)
		return hw->irq;
	venc->clocks[0].id = "larb";
	venc->clocks[1].id = "gals";
	venc->clocks[2].id = "venc";
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	ret = of_reserved_mem_region_to_resource(dev->of_node, 0, &hw->pool);
	if (ret)
		return ret;
	ret = devm_of_reserved_mem_device_init(dev);
	if (ret)
		return ret;
	ret = venc_rate_resources(venc);
	if (ret)
		return ret;
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;
	return clk_bulk_get(dev, ARRAY_SIZE(venc->clocks), venc->clocks);
}

static int venc_probe(struct platform_device *pdev)
{
	struct venc_dev *venc;
	int ret;

	venc = kzalloc_obj(*venc);
	if (!venc)
		return -ENOMEM;
	ret = venc_resources(pdev, venc);
	if (ret)
		goto free_dev;
	ret = request_irq(venc->hw.irq, mt6853_isr, IRQF_NO_AUTOEN,
			  dev_name(&pdev->dev), &venc->hw);
	if (ret)
		goto put_clocks;
	platform_set_drvdata(pdev, venc);
	ret = venc_register(venc);
	if (!ret)
		return 0;
	platform_set_drvdata(pdev, NULL);
	free_irq(venc->hw.irq, &venc->hw);
put_clocks:
	clk_bulk_put(ARRAY_SIZE(venc->clocks), venc->clocks);
free_dev:
	kfree(venc);
	return dev_err_probe(&pdev->dev, ret, "failed to register H.264 encoder\n");
}

static void venc_remove(struct platform_device *pdev)
{
	struct venc_dev *venc = platform_get_drvdata(pdev);

	platform_set_drvdata(pdev, NULL);
	venc_unregister(venc);
}

static int venc_suspend(struct device *dev)
{
	struct venc_dev *venc = dev_get_drvdata(dev);
	int ret;

	mutex_lock(&venc->lock);
	v4l2_m2m_suspend(venc->m2m);
	ret = venc_restore_rate(venc);
	if (ret) {
		if (venc->active)
			venc_select_rate(venc);
		v4l2_m2m_resume(venc->m2m);
	}
	mutex_unlock(&venc->lock);
	return ret;
}

static int venc_resume(struct device *dev)
{
	struct venc_dev *venc = dev_get_drvdata(dev);

	mutex_lock(&venc->lock);
	if (venc->active)
		venc_select_rate(venc);
	v4l2_m2m_resume(venc->m2m);
	mutex_unlock(&venc->lock);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(venc_pm_ops, venc_suspend, venc_resume);

static const struct of_device_id venc_match[] = {
	{ .compatible = "mediatek,mt6853-vcodec-enc" },
	{}
};
MODULE_DEVICE_TABLE(of, venc_match);

static struct platform_driver venc_driver = {
	.probe = venc_probe,
	.remove = venc_remove,
	.driver = {
		.name = "mt6853-venc",
		.of_match_table = venc_match,
		.pm = pm_sleep_ptr(&venc_pm_ops),
	},
};
module_platform_driver(venc_driver);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("MediaTek MT6853 H.264 encoder");
