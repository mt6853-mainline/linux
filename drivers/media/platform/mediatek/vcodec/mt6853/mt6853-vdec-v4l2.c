#include <linux/module.h>
#include <linux/security.h>

#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-vmalloc.h>

#include "mt6853-formats.h"
#include "mt6853-vdec.h"

struct vdec_dev {
	struct video_device video;
	struct v4l2_device v4l2;
	struct v4l2_ctrl_handler controls;
	struct v4l2_m2m_dev *m2m;
	struct mutex lock;
	struct mutex drain;
	struct work_struct work;
	struct mt6853_dec hw;
	struct vdec_ctx *active;
	bool removed;
};

struct vdec_ctx {
	struct vdec_dev *vdec;
	struct v4l2_fh fh;
	const struct mt6853_format *fmt;
	struct mt6853_color color;
	u32 sequence;
	atomic_t reset;
	bool announced;
};

static struct vdec_ctx *get_ctx(struct file *file)
{
	return container_of(file_to_v4l2_fh(file), struct vdec_ctx, fh);
}

static unsigned int payload(const struct mt6853_format *fmt, enum v4l2_buf_type type)
{
	return V4L2_TYPE_IS_OUTPUT(type) ? MT6853_VDEC_PAYLOAD : fmt->width * fmt->height * 3 / 2;
}

static int querycap(struct file *file, void *priv, struct v4l2_capability *cap)
{
	strscpy(cap->driver, "mt6853-vdec");
	strscpy(cap->card, "MT6853 H.264 decoder");
	snprintf(cap->bus_info, sizeof(cap->bus_info), "platform:%s",
		 dev_name(get_ctx(file)->vdec->hw.dev));
	return 0;
}

static int enum_fmt(struct file *file, void *priv, struct v4l2_fmtdesc *desc)
{
	if (desc->index)
		return -EINVAL;
	desc->pixelformat = V4L2_TYPE_IS_OUTPUT(desc->type) ? V4L2_PIX_FMT_H264 : V4L2_PIX_FMT_NV12;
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
		.pixelformat = output ? V4L2_PIX_FMT_H264 : V4L2_PIX_FMT_NV12,
		.bytesperline = output ? 0 : mode->width,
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
	struct vdec_ctx *ctx = get_ctx(file);

	return fill_fmt(fmt, ctx->fmt, ctx->color);
}

static int try_fmt(struct file *file, void *priv, struct v4l2_format *fmt)
{
	struct mt6853_color color = get_ctx(file)->color;

	if (V4L2_TYPE_IS_OUTPUT(fmt->type))
		color = select_color(&fmt->fmt.pix);
	return fill_fmt(fmt, V4L2_TYPE_IS_OUTPUT(fmt->type) ? nearest(fmt) : get_ctx(file)->fmt,
			color);
}

static int set_fmt(struct file *file, void *priv, struct v4l2_format *fmt)
{
	struct vdec_ctx *ctx = get_ctx(file);
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;

	if (vb2_is_busy(v4l2_m2m_get_dst_vq(m2m)))
		return -EBUSY;
	if (V4L2_TYPE_IS_OUTPUT(fmt->type)) {
		if (vb2_is_busy(v4l2_m2m_get_src_vq(m2m)))
			return -EBUSY;
		ctx->fmt = nearest(fmt);
		ctx->color = select_color(&fmt->fmt.pix);
	}
	return fill_fmt(fmt, ctx->fmt, ctx->color);
}

static const struct v4l2_event eos = {
	.type = V4L2_EVENT_EOS,
};

static int subscribe(struct v4l2_fh *fh, const struct v4l2_event_subscription *sub)
{
	if (sub->type == V4L2_EVENT_SOURCE_CHANGE)
		return v4l2_src_change_event_subscribe(fh, sub);
	if (sub->type == V4L2_EVENT_EOS)
		return v4l2_event_subscribe(fh, sub, 0, NULL);
	return v4l2_ctrl_subscribe_event(fh, sub);
}

static int decoder_cmd(struct file *file, void *priv, struct v4l2_decoder_cmd *cmd)
{
	struct vdec_ctx *ctx = get_ctx(file);
	int ret;

	ret = v4l2_m2m_ioctl_try_decoder_cmd(file, priv, cmd);
	if (ret)
		return ret;
	if (!vb2_is_streaming(v4l2_m2m_get_src_vq(ctx->fh.m2m_ctx)) ||
	    !vb2_is_streaming(v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx)))
		return 0;
	mutex_lock(&ctx->vdec->drain);
	ret = v4l2_m2m_ioctl_decoder_cmd(file, priv, cmd);
	if (!ret && cmd->cmd == V4L2_DEC_CMD_STOP &&
	    v4l2_m2m_has_stopped(ctx->fh.m2m_ctx))
		v4l2_event_queue_fh(&ctx->fh, &eos);
	if (!ret && cmd->cmd == V4L2_DEC_CMD_START) {
		atomic_set(&ctx->reset, 1);
		vb2_clear_last_buffer_dequeued(v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx));
		v4l2_m2m_try_schedule(ctx->fh.m2m_ctx);
	}
	mutex_unlock(&ctx->vdec->drain);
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
	.vidioc_try_decoder_cmd = v4l2_m2m_ioctl_try_decoder_cmd,
	.vidioc_decoder_cmd = decoder_cmd,
	.vidioc_subscribe_event = subscribe,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
};

static int setup_queue(struct vb2_queue *queue, unsigned int *count, unsigned int *planes,
		       unsigned int sizes[], struct device *devices[])
{
	struct vdec_ctx *ctx = vb2_get_drv_priv(queue);
	unsigned int size = payload(ctx->fmt, queue->type);

	if (*planes) {
		if (*planes != 1 || sizes[0] < size || sizes[0] > 2 * MT6853_VDEC_PAYLOAD)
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
	struct vdec_ctx *ctx = vb2_get_drv_priv(buf->vb2_queue);
	unsigned int required = payload(ctx->fmt, buf->type);

	if (vb2_plane_size(buf, 0) < required)
		return -EINVAL;
	if (V4L2_TYPE_IS_OUTPUT(buf->type)) {
		if (!vb2_get_plane_payload(buf, 0) || vb2_get_plane_payload(buf, 0) > required)
			return -EINVAL;
		to_vb2_v4l2_buffer(buf)->field = V4L2_FIELD_NONE;
	} else {
		vb2_set_plane_payload(buf, 0, 0);
	}
	return 0;
}

static void announce_source(struct vdec_ctx *ctx, struct vb2_v4l2_buffer *frame)
{
	const struct v4l2_event event = {
		.type = V4L2_EVENT_SOURCE_CHANGE,
		.u.src_change.changes = V4L2_EVENT_SRC_CH_RESOLUTION,
	};
	struct mt6853_dec *hw = &ctx->vdec->hw;
	const u8 *data;

	if (ctx->announced || ctx->vdec->active != ctx || !frame ||
	    vb2_get_plane_payload(&frame->vb2_buf, 0) < hw->header_size + 13)
		return;
	data = vb2_plane_vaddr(&frame->vb2_buf, 0);
	if (!data || memcmp(data, hw->headers, hw->header_size))
		return;
	ctx->announced = true;
	v4l2_event_queue_fh(&ctx->fh, &event);
}

static void queue_buffer(struct vb2_buffer *buf)
{
	struct vdec_ctx *ctx = vb2_get_drv_priv(buf->vb2_queue);
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	struct vb2_v4l2_buffer *frame = to_vb2_v4l2_buffer(buf);

	if (V4L2_TYPE_IS_OUTPUT(buf->type))
		announce_source(ctx, frame);
	if (!V4L2_TYPE_IS_OUTPUT(buf->type) && v4l2_m2m_dst_buf_is_last(m2m)) {
		v4l2_m2m_last_buffer_done(m2m, frame);
		v4l2_event_queue_fh(&ctx->fh, &eos);
	} else {
		v4l2_m2m_buf_queue(m2m, frame);
	}
}

static void return_buffers(struct vb2_queue *queue, enum vb2_buffer_state state)
{
	struct vdec_ctx *ctx = vb2_get_drv_priv(queue);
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

static int start_queue(struct vb2_queue *queue, unsigned int count)
{
	struct vdec_ctx *ctx = vb2_get_drv_priv(queue);
	int ret;

	if (V4L2_TYPE_IS_OUTPUT(queue->type)) {
		if (ctx->vdec->removed)
			ret = -ENODEV;
		else if (ctx->vdec->active)
			ret = -EBUSY;
		else
			ret = mt6853_dec_alloc(&ctx->vdec->hw, ctx->fmt->width, ctx->fmt->height);
		if (ret) {
			return_buffers(queue, VB2_BUF_STATE_QUEUED);
			return ret;
		}
		ctx->vdec->active = ctx;
		ctx->sequence = 0;
		ctx->vdec->hw.header_size = ctx->fmt->length;
		mt6853_write_headers(ctx->fmt, &ctx->color, ctx->vdec->hw.headers);
		ctx->announced = false;
		announce_source(ctx, v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx));
	}
	atomic_set(&ctx->reset, 1);
	v4l2_m2m_update_start_streaming_state(ctx->fh.m2m_ctx, queue);
	return 0;
}

static void stop_queue(struct vb2_queue *queue)
{
	struct vdec_ctx *ctx = vb2_get_drv_priv(queue);

	v4l2_m2m_update_stop_streaming_state(ctx->fh.m2m_ctx, queue);
	return_buffers(queue, VB2_BUF_STATE_ERROR);
	if (V4L2_TYPE_IS_OUTPUT(queue->type) && ctx->vdec->active == ctx) {
		mt6853_dec_free(&ctx->vdec->hw);
		ctx->vdec->active = NULL;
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
	struct vdec_ctx *ctx = priv;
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
		queue->lock = &ctx->vdec->lock;
		queue->dev = ctx->vdec->hw.dev;
		ret = vb2_queue_init(queue);
		if (ret)
			return ret;
	}
	return 0;
}

static void decode_job(struct work_struct *work)
{
	struct vdec_dev *vdec = container_of(work, struct vdec_dev, work);
	struct vdec_ctx *ctx = v4l2_m2m_get_curr_priv(vdec->m2m);
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	struct vb2_v4l2_buffer *src = v4l2_m2m_next_src_buf(m2m);
	struct vb2_v4l2_buffer *dst = v4l2_m2m_next_dst_buf(m2m);
	enum vb2_buffer_state state = VB2_BUF_STATE_DONE;
	int ret;

	if (atomic_xchg(&ctx->reset, 0))
		vdec->hw.next_num = 0;
	ret = mt6853_decode(&vdec->hw, vb2_plane_vaddr(&src->vb2_buf, 0),
			    vb2_get_plane_payload(&src->vb2_buf, 0),
			    vb2_plane_vaddr(&dst->vb2_buf, 0));
	v4l2_m2m_buf_copy_metadata(src, dst);
	src->sequence = ctx->sequence++;
	dst->sequence = src->sequence;
	dst->field = V4L2_FIELD_NONE;
	dst->flags &= ~(V4L2_BUF_FLAG_KEYFRAME | V4L2_BUF_FLAG_PFRAME |
			V4L2_BUF_FLAG_BFRAME | V4L2_BUF_FLAG_LAST);
	if (ret) {
		vdec->hw.next_num = 0;
		state = VB2_BUF_STATE_ERROR;
		dev_dbg(vdec->hw.dev, "decode failed %d\n", ret);
	} else {
		dst->flags |= vdec->hw.number ? V4L2_BUF_FLAG_PFRAME : V4L2_BUF_FLAG_KEYFRAME;
	}
	vb2_set_plane_payload(&dst->vb2_buf, 0, ret ? 0 : payload(ctx->fmt, dst->vb2_buf.type));
	mutex_lock(&vdec->drain);
	if (v4l2_m2m_is_last_draining_src_buf(m2m, src)) {
		dst->flags |= V4L2_BUF_FLAG_LAST;
		v4l2_m2m_mark_stopped(m2m);
		v4l2_event_queue_fh(&ctx->fh, &eos);
	}
	v4l2_m2m_buf_done_and_job_finish(vdec->m2m, m2m, state);
	mutex_unlock(&vdec->drain);
}

static void run_job(void *priv)
{
	struct vdec_ctx *ctx = priv;

	schedule_work(&ctx->vdec->work);
}

static int job_ready(void *priv)
{
	struct vdec_ctx *ctx = priv;

	return !v4l2_m2m_has_stopped(ctx->fh.m2m_ctx);
}

static const struct v4l2_m2m_ops m2m_ops = {
	.device_run = run_job,
	.job_ready = job_ready,
};

static int vdec_open(struct file *file)
{
	struct vdec_dev *vdec = video_drvdata(file);
	struct vdec_ctx *ctx;
	int ret;

	if (!capable(CAP_SYS_RAWIO) || security_locked_down(LOCKDOWN_DEV_MEM))
		return -EPERM;
	mutex_lock(&vdec->lock);
	if (vdec->removed) {
		ret = -ENODEV;
		goto unlock;
	}
	ctx = kzalloc_obj(*ctx);
	if (!ctx) {
		ret = -ENOMEM;
		goto unlock;
	}
	ctx->vdec = vdec;
	v4l2_fh_init(&ctx->fh, &vdec->video);
	ctx->fh.ctrl_handler = &vdec->controls;
	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(vdec->m2m, ctx, init_queues);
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
	kfree(ctx);
unlock:
	mutex_unlock(&vdec->lock);
	return ret;
}

static int vdec_release(struct file *file)
{
	struct vdec_ctx *ctx = get_ctx(file);
	struct vdec_dev *vdec = ctx->vdec;

	mutex_lock(&vdec->lock);
	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
	v4l2_fh_del(&ctx->fh, file);
	v4l2_fh_exit(&ctx->fh);
	kfree(ctx);
	mutex_unlock(&vdec->lock);
	return 0;
}

static const struct v4l2_file_operations vdec_fops = {
	.owner = THIS_MODULE,
	.open = vdec_open,
	.release = vdec_release,
	.poll = v4l2_m2m_fop_poll,
	.unlocked_ioctl = video_ioctl2,
	.mmap = v4l2_m2m_fop_mmap,
};

static void vdec_destroy(struct v4l2_device *v4l2)
{
	struct vdec_dev *vdec = container_of(v4l2, struct vdec_dev, v4l2);

	cancel_work_sync(&vdec->work);
	v4l2_m2m_release(vdec->m2m);
	v4l2_ctrl_handler_free(&vdec->controls);
	kfree(vdec);
}

static int vdec_register(struct vdec_dev *vdec)
{
	struct video_device *video = &vdec->video;
	int ret;

	INIT_WORK(&vdec->work, decode_job);
	mutex_init(&vdec->lock);
	mutex_init(&vdec->drain);
	strscpy(vdec->v4l2.name, "mt6853-vdec");
	ret = v4l2_device_register(vdec->hw.dev, &vdec->v4l2);
	if (ret)
		return ret;
	vdec->m2m = v4l2_m2m_init(&m2m_ops);
	if (IS_ERR(vdec->m2m)) {
		ret = PTR_ERR(vdec->m2m);
		goto unregister;
	}
	v4l2_ctrl_handler_init(&vdec->controls, 1);
	v4l2_ctrl_new_std(&vdec->controls, NULL, V4L2_CID_MIN_BUFFERS_FOR_CAPTURE,
			  1, 1, 1, 1);
	if (vdec->controls.error) {
		ret = vdec->controls.error;
		goto free_controls;
	}
	video->ctrl_handler = &vdec->controls;
	vdec->v4l2.release = vdec_destroy;
	video->v4l2_dev = &vdec->v4l2;
	video->fops = &vdec_fops;
	video->ioctl_ops = &ioctls;
	video->release = video_device_release_empty;
	video->lock = &vdec->lock;
	video->vfl_dir = VFL_DIR_M2M;
	video->device_caps = V4L2_CAP_VIDEO_M2M | V4L2_CAP_STREAMING;
	strscpy(video->name, "mt6853-vdec");
	video_set_drvdata(video, vdec);
	ret = video_register_device(video, VFL_TYPE_VIDEO, -1);
	if (!ret)
		return 0;
free_controls:
	v4l2_ctrl_handler_free(&vdec->controls);
	v4l2_m2m_release(vdec->m2m);
unregister:
	v4l2_device_unregister(&vdec->v4l2);
	return ret;
}

static void vdec_unregister(struct vdec_dev *vdec)
{
	struct v4l2_fh *fh;

	mutex_lock(&vdec->lock);
	vdec->removed = true;
	v4l2_m2m_suspend(vdec->m2m);
	list_for_each_entry(fh, &vdec->video.fh_list, list) {
		vb2_queue_error(v4l2_m2m_get_src_vq(fh->m2m_ctx));
		vb2_queue_error(v4l2_m2m_get_dst_vq(fh->m2m_ctx));
	}
	if (vdec->active) {
		mt6853_dec_free(&vdec->hw);
		vdec->active = NULL;
	}
	mutex_unlock(&vdec->lock);
	video_unregister_device(&vdec->video);
	v4l2_device_unregister(&vdec->v4l2);
	v4l2_device_put(&vdec->v4l2);
}

static int vdec_probe(struct platform_device *pdev)
{
	struct vdec_dev *vdec;
	int ret;

	vdec = kzalloc_obj(*vdec);
	if (!vdec)
		return -ENOMEM;
	ret = mt6853_dec_init(pdev, &vdec->hw);
	if (ret)
		goto free_dev;
	platform_set_drvdata(pdev, vdec);
	ret = vdec_register(vdec);
	if (!ret)
		return 0;
	platform_set_drvdata(pdev, NULL);
free_dev:
	kfree(vdec);
	return dev_err_probe(&pdev->dev, ret, "failed to register H.264 decoder\n");
}

static void vdec_remove(struct platform_device *pdev)
{
	struct vdec_dev *vdec = platform_get_drvdata(pdev);

	platform_set_drvdata(pdev, NULL);
	vdec_unregister(vdec);
}

static int vdec_suspend(struct device *dev)
{
	struct vdec_dev *vdec = dev_get_drvdata(dev);

	mutex_lock(&vdec->lock);
	v4l2_m2m_suspend(vdec->m2m);
	mutex_unlock(&vdec->lock);
	return 0;
}

static int vdec_resume(struct device *dev)
{
	struct vdec_dev *vdec = dev_get_drvdata(dev);

	v4l2_m2m_resume(vdec->m2m);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(vdec_pm_ops, vdec_suspend, vdec_resume);

static const struct of_device_id vdec_match[] = {
	{ .compatible = "mediatek,mt6853-vcodec-dec" },
	{}
};
MODULE_DEVICE_TABLE(of, vdec_match);

static struct platform_driver vdec_driver = {
	.probe = vdec_probe,
	.remove = vdec_remove,
	.driver = {
		.name = "mt6853-vdec",
		.of_match_table = vdec_match,
		.pm = pm_sleep_ptr(&vdec_pm_ops),
	},
};
module_platform_driver(vdec_driver);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("MediaTek MT6853 H.264 decoder");
