// SPDX-License-Identifier: GPL-2.0
#include <linux/delay.h>
#include "mtk_vcodec_enc.h"
#include "mtk_vcodec_intr.h"
#include "venc_vcu_if.h"

static void handle_query_cap_ack_msg(struct venc_vcu_ipi_query_cap_ack *msg)
{
	struct venc_vcu_inst *vcu = (struct venc_vcu_inst *)(uintptr_t)msg->ap_inst_addr;
	void *data;

	if (!vcu)
		return;
	data = vcu_mapping_dm_addr(vcu->dev, msg->vcu_data_addr);
	if (!data)
		return;
	if (msg->id == VENC_GET_PARAM_CAPABILITY_SUPPORTED_FORMATS)
		memcpy((void *)(uintptr_t)msg->ap_data_addr, data,
		       sizeof(struct mtk_video_fmt) * MTK_MAX_ENC_CODECS_SUPPORT);
	else if (msg->id == VENC_GET_PARAM_CAPABILITY_FRAME_SIZES)
		memcpy((void *)(uintptr_t)msg->ap_data_addr, data,
		       sizeof(struct mtk_codec_framesizes) * MTK_MAX_ENC_CODECS_SUPPORT);
}

int vcu_enc_ipi_handler(void *data, unsigned int len, void *priv)
{
	struct venc_vcu_ipi_msg_common *msg = data;
	struct venc_vcu_inst *vcu;
	struct task_struct *task = NULL;
	unsigned long flags = 0;
	int lock = -1;

	vcu_get_file_lock();
	vcu_get_task(&task, 0);
	vcu_put_file_lock();
	if (!msg || !task || task->tgid != current->tgid || !msg->venc_inst)
		return -EINVAL;

	vcu = (struct venc_vcu_inst *)(uintptr_t)msg->venc_inst;
	if (vcu != priv && msg->msg_id < VCU_IPIMSG_VENC_SEND_BASE)
		return 1;
	if (vcu->daemon_pid != current->tgid)
		return 1;
	if (vcu->abort)
		return -EINVAL;

	switch (msg->msg_id) {
	case VCU_IPIMSG_ENC_INIT_DONE: {
		struct venc_vcu_ipi_msg_init *init_msg = data;

		vcu->inst_addr = init_msg->vcu_inst_addr;
		vcu->vsi = vcu_mapping_dm_addr(vcu->dev, init_msg->vcu_inst_addr);
		break;
	}
	case VCU_IPIMSG_ENC_SET_PARAM_DONE:
	case VCU_IPIMSG_ENC_DEINIT_DONE:
	case VCU_IPIMSG_ENC_ENCODE_ACK:
		break;
	case VCU_IPIMSG_ENC_QUERY_CAP_ACK:
		handle_query_cap_ack_msg(data);
		break;
	case VCU_IPIMSG_ENC_POWER_ON:
		vcu_get_gce_lock(vcu->dev, VCU_VENC);
		while (lock != 0) {
			lock = mtk_vcu_venc_lock(vcu->ctx, 0, true);
			if (lock != 0) {
				vcu_put_gce_lock(vcu->dev, VCU_VENC);
				usleep_range(1000, 2000);
				vcu_get_gce_lock(vcu->dev, VCU_VENC);
			}
		}
		mtk_vcu_venc_encode_prepare(vcu->ctx, 0, &flags);
		vcu_put_gce_lock(vcu->dev, VCU_VENC);
		return 1;
	case VCU_IPIMSG_ENC_POWER_OFF:
		vcu_get_gce_lock(vcu->dev, VCU_VENC);
		mtk_vcu_venc_encode_unprepare(vcu->ctx, 0, &flags);
		mtk_vcu_venc_unlock(vcu->ctx, 0);
		vcu_put_gce_lock(vcu->dev, VCU_VENC);
		return 1;
	case VCU_IPIMSG_ENC_WAIT_ISR: {
		struct venc_vcu_ipi_msg_waitisr *w = data;
		int rc = mtk_vcodec_wait_for_done_ctx(vcu->ctx, 0,
						      MTK_INST_IRQ_RECEIVED,
						      WAIT_INTR_TIMEOUT_MS);
		w->irq_status = vcu->ctx->irq_status;
		w->timeout = (rc < 0) ? 1 : 0;
		return 1;
	}
	case VCU_IPIMSG_ENC_PUT_BUFFER:
		mtk_enc_put_buf(vcu->ctx);
		return 1;
	default:
		mtk_vcodec_err(vcu, "unknown msg id 0x%x status=%d", msg->msg_id, msg->status);
		return 1;
	}

	if (msg->status != VENC_IPI_MSG_STATUS_OK)
		mtk_vcodec_err(vcu, "msg_id 0x%x returned status=%d",
			       msg->msg_id, msg->status);

	if (msg->msg_id != VCU_IPIMSG_ENC_DEINIT_DONE) {
		vcu->signaled = 1;
		vcu->failure = (msg->status != VENC_IPI_MSG_STATUS_OK);
	}
	return 0;
}

static int vcu_enc_send_msg(struct venc_vcu_inst *vcu, void *msg, int len)
{
	struct task_struct *task = NULL;
	int status;

	if (vcu->abort)
		return -EIO;
	vcu_get_file_lock();
	vcu_get_task(&task, 0);
	vcu_put_file_lock();
	if (!task || vcu->daemon_pid != task->tgid) {
		vcu->abort = true;
		return -EIO;
	}
	status = vcu_ipi_send(vcu->dev, vcu->id, msg, len, vcu);
	if (status) {
		mtk_vcodec_err(vcu, "vcu_ipi_send msg_id=0x%x len=%d fail=%d",
			       *(u32 *)msg, len, status);
		if (status == -EIO)
			vcu->abort = true;
		return status;
	}
	if (vcu->failure) {
		mtk_vcodec_err(vcu, "vcu msg_id=0x%x failed in vpud", *(u32 *)msg);
		return -EINVAL;
	}
	return 0;
}

static void vcu_enc_set_pid(struct venc_vcu_inst *vcu)
{
	struct task_struct *task = NULL;

	vcu_get_file_lock();
	vcu_get_task(&task, 0);
	vcu_put_file_lock();
	vcu->daemon_pid = task ? task->tgid : -1;
}

int vcu_enc_init(struct venc_vcu_inst *vcu)
{
	struct venc_ap_ipi_msg_init out = {
		.msg_id = AP_IPIMSG_ENC_INIT,
		.venc_inst = (uintptr_t)vcu,
	};
	int err;

	init_waitqueue_head(&vcu->wq_hd);
	vcu_get_ctx_ipi_binding_lock(vcu->dev, &vcu->ctx_ipi_binding, VCU_VENC);
	err = vcu_ipi_register(vcu->dev, vcu->id, vcu->handler, NULL, vcu);
	if (err)
		return err;
	vcu_enc_set_pid(vcu);
	return vcu_enc_send_msg(vcu, &out, sizeof(out));
}

int vcu_enc_query_cap(struct venc_vcu_inst *vcu, unsigned int id, void *out)
{
	struct venc_ap_ipi_query_cap msg;
	int err;

	vcu->dev = vcu_get_plat_device(vcu->ctx->dev->plat_dev);
	if (!vcu->dev)
		return -EPROBE_DEFER;
	vcu->id = IPI_VENC_COMMON;
	vcu->handler = vcu_enc_ipi_handler;
	err = vcu_ipi_register(vcu->dev, vcu->id, vcu->handler, NULL, vcu);
	if (err)
		return err;

	memset(&msg, 0, sizeof(msg));
	msg.msg_id = AP_IPIMSG_ENC_QUERY_CAP;
	msg.id = id;
	msg.ap_inst_addr = (uintptr_t)vcu;
	msg.ap_data_addr = (uintptr_t)out;

	vcu_enc_set_pid(vcu);
	return vcu_enc_send_msg(vcu, &msg, sizeof(msg));
}

int vcu_enc_set_param(struct venc_vcu_inst *vcu, enum venc_set_param_type id,
		      struct venc_enc_param *p)
{
	struct venc_ap_ipi_msg_set_param out;

	memset(&out, 0, sizeof(out));
	out.msg_id = AP_IPIMSG_ENC_SET_PARAM;
	out.vcu_inst_addr = vcu->inst_addr;
	out.param_id = id;
	switch (id) {
	case VENC_SET_PARAM_ENC:
	case VENC_SET_PARAM_FORCE_INTRA:
	case VENC_SET_PARAM_SKIP_FRAME:
	case VENC_SET_PARAM_PREPEND_HEADER:
	case VENC_SET_PARAM_COLOR_DESC:
		out.data_item = 0;
		break;
	case VENC_SET_PARAM_ADJUST_BITRATE:
		out.data_item = 1;
		out.data[0] = p->bitrate;
		break;
	case VENC_SET_PARAM_ADJUST_FRAMERATE:
		out.data_item = 1;
		out.data[0] = p->frm_rate;
		break;
	case VENC_SET_PARAM_GOP_SIZE:
		out.data_item = 1;
		out.data[0] = p->gop_size;
		break;
	case VENC_SET_PARAM_INTRA_PERIOD:
		out.data_item = 1;
		out.data[0] = p->intra_period;
		break;
	case VENC_SET_PARAM_PREPEND_SPSPPS_TO_IDR:
		out.data_item = 1;
		out.data[0] = p->prependheader;
		break;
	case VENC_SET_PARAM_BITRATE_MODE:
		out.data_item = 1;
		out.data[0] = p->bitratemode;
		break;
	default:
		out.data_item = 0;
		break;
	}
	return vcu_enc_send_msg(vcu, &out, sizeof(out));
}

int vcu_enc_encode(struct venc_vcu_inst *vcu, unsigned int bs_mode,
		   struct venc_frm_buf *frm_buf,
		   struct mtk_vcodec_mem *bs_buf, unsigned int *bs_size)
{
	struct venc_ap_ipi_msg_enc out;
	struct venc_vsi *vsi = vcu->vsi;
	unsigned int i;
	int ret;

	memset(&out, 0, sizeof(out));
	out.msg_id = AP_IPIMSG_ENC_ENCODE;
	out.vcu_inst_addr = vcu->inst_addr;
	out.bs_mode = bs_mode;

	if (frm_buf) {
		out.fb_num_planes = frm_buf->num_planes;
		for (i = 0; i < frm_buf->num_planes && i < 3; i++) {
			out.input_addr[i] = (u32)frm_buf->fb_addr[i].dma_addr;
			out.input_size[i] = (u32)frm_buf->fb_addr[i].size;
			out.input_fd[i] = (s16)vcu_map_dmabuf_token(
				frm_buf->fb_addr[i].dmabuf,
				frm_buf->fb_addr[i].dma_addr,
				frm_buf->fb_addr[i].length);
			out.data_offset[i] = (u32)frm_buf->fb_addr[i].data_offset;
		}
		vsi->meta_fd = 0;
		vsi->meta_size = 0;
		vsi->meta_addr = 0;
	}
	if (bs_buf) {
		out.bs_addr = (u32)bs_buf->dma_addr;
		out.bs_size = (u32)bs_buf->size;
		out.bs_fd = (s16)vcu_map_dmabuf_token(bs_buf->dmabuf,
						      bs_buf->dma_addr,
						      bs_buf->length);
	}

	{
		struct vb2_buffer *src_vb = NULL, *dst_vb = NULL;

		if (frm_buf)
			src_vb = &container_of(frm_buf, struct mtk_video_enc_buf,
					       frm_buf)->vb.vb2_buf;
		if (bs_buf)
			dst_vb = &container_of(bs_buf, struct mtk_video_enc_buf,
					       bs_buf)->vb.vb2_buf;
		mutex_lock(vcu->ctx_ipi_binding);
		vcu_set_codec_ctx(vcu->dev, vcu->ctx, src_vb, dst_vb, VCU_VENC);
		ret = vcu_enc_send_msg(vcu, &out, sizeof(out));
		mutex_unlock(vcu->ctx_ipi_binding);
	}

	if (frm_buf) {
		for (i = 0; i < frm_buf->num_planes && i < 3; i++)
			vcu_unmap_dmabuf_token(out.input_fd[i]);
	}
	if (bs_buf)
		vcu_unmap_dmabuf_token(out.bs_fd);

	if (ret)
		mtk_vcodec_err(vcu,
			       "encode fail mode=%u ret=%d bs_dma=0x%x bs_sz=%u bs_fd=%d in_fd=%d",
			       bs_mode, ret, out.bs_addr, out.bs_size,
			       out.bs_fd, out.input_fd[0]);

	return ret;
}

int vcu_enc_deinit(struct venc_vcu_inst *vcu)
{
	struct venc_ap_ipi_msg_deinit out = {
		.msg_id = AP_IPIMSG_ENC_DEINIT,
		.vcu_inst_addr = vcu->inst_addr,
	};
	int ret;

	mutex_lock(vcu->ctx_ipi_binding);
	ret = vcu_enc_send_msg(vcu, &out, sizeof(out));
	vcu_clear_codec_ctx(vcu->dev, vcu->ctx, VCU_VENC);
	mutex_unlock(vcu->ctx_ipi_binding);
	return ret;
}
