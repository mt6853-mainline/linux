// SPDX-License-Identifier: GPL-2.0
#include <linux/wait.h>
#include <media/v4l2-mem2mem.h>
#include "mtk_vcodec_dec.h"
#include "mtk_vcodec_drv.h"
#include "mtk_vcodec_intr.h"
#include "vdec_drv_if.h"
#include "vdec_ipi_msg.h"
#include "vdec_vcu_if.h"

static void handle_init_ack_msg(struct vdec_vcu_ipi_init_ack *msg)
{
	struct vdec_vcu_inst *vcu = (struct vdec_vcu_inst *)(uintptr_t)msg->ap_inst_addr;

	if (!vcu)
		return;
	vcu->vsi = vcu_mapping_dm_addr(vcu->dev, msg->vcu_inst_addr);
	vcu->inst_addr = msg->vcu_inst_addr;
}

static void handle_query_cap_ack_msg(struct vdec_vcu_ipi_query_cap_ack *msg)
{
	struct vdec_vcu_inst *vcu = (struct vdec_vcu_inst *)(uintptr_t)msg->ap_inst_addr;
	void *data;

	if (!vcu)
		return;
	data = vcu_mapping_dm_addr(vcu->dev, msg->vcu_data_addr);
	if (!data)
		return;
	if (msg->id == GET_PARAM_CAPABILITY_SUPPORTED_FORMATS)
		memcpy((void *)(uintptr_t)msg->ap_data_addr, data,
		       sizeof(struct mtk_video_fmt) * MTK_MAX_DEC_CODECS_SUPPORT);
	else if (msg->id == GET_PARAM_CAPABILITY_FRAME_SIZES)
		memcpy((void *)(uintptr_t)msg->ap_data_addr, data,
		       sizeof(struct mtk_codec_framesizes) * MTK_MAX_DEC_CODECS_SUPPORT);
}

int vcu_dec_ipi_handler(void *data, unsigned int len, void *priv)
{
	struct vdec_vcu_ipi_ack *msg = data;
	struct vdec_vcu_inst *vcu;
	struct vdec_vsi *vsi;
	struct vdec_fb *pfb;
	struct task_struct *task = NULL;
	long timeout_jiff;
	int ret = 0, i;

	vcu_get_file_lock();
	vcu_get_task(&task, 0);
	vcu_put_file_lock();
	if (!msg || !task || task->tgid != current->tgid || !msg->ap_inst_addr)
		return -EINVAL;

	vcu = (struct vdec_vcu_inst *)(uintptr_t)msg->ap_inst_addr;
	if (vcu != priv && msg->msg_id < VCU_IPIMSG_DEC_WAITISR)
		return 1;
	if (vcu->daemon_pid != current->tgid)
		return 1;
	if (vcu->abort)
		return -EINVAL;

	vsi = vcu->vsi;
	if (msg->msg_id == VCU_IPIMSG_DEC_WAITISR) {
		msg->status = mtk_vcodec_wait_for_done_ctx(vcu->ctx, msg->status,
							   MTK_INST_IRQ_RECEIVED,
							   WAIT_INTR_TIMEOUT_MS);
		return 1;
	}

	if (msg->status == 0) {
		switch (msg->msg_id) {
		case VCU_IPIMSG_DEC_INIT_ACK:
			handle_init_ack_msg(data);
			break;
		case VCU_IPIMSG_DEC_QUERY_CAP_ACK:
			handle_query_cap_ack_msg(data);
			break;
		case VCU_IPIMSG_DEC_START_ACK:
		case VCU_IPIMSG_DEC_END_ACK:
		case VCU_IPIMSG_DEC_DEINIT_ACK:
		case VCU_IPIMSG_DEC_RESET_ACK:
		case VCU_IPIMSG_DEC_SET_PARAM_ACK:
			break;
		case VCU_IPIMSG_DEC_LOCK_LAT:
		case VCU_IPIMSG_DEC_LOCK_CORE:
			vdec_decode_prepare(vcu->ctx, MTK_VDEC_CORE);
			return 1;
		case VCU_IPIMSG_DEC_UNLOCK_LAT:
		case VCU_IPIMSG_DEC_UNLOCK_CORE:
			vdec_decode_unprepare(vcu->ctx, MTK_VDEC_CORE);
			return 1;
		case VCU_IPIMSG_DEC_GET_FRAME_BUFFER:
			pfb = mtk_vcodec_get_fb(vcu->ctx);
			timeout_jiff = msecs_to_jiffies(1000);
			while (!pfb) {
				ret = wait_event_interruptible_timeout(
					vcu->ctx->fm_wq,
					v4l2_m2m_num_dst_bufs_ready(vcu->ctx->m2m_ctx) > 0 ||
					vcu->ctx->state >= MTK_STATE_FLUSH ||
					vcu->ctx->aborting,
					timeout_jiff);
				pfb = mtk_vcodec_get_fb(vcu->ctx);
				if (vcu->ctx->state >= MTK_STATE_FLUSH ||
				    vcu->ctx->aborting || ret <= 0)
					break;
			}
			vsi->dec.vdec_fb_va = (u64)(uintptr_t)pfb;
			if (pfb) {
				vsi->dec.index = pfb->index;
				for (i = 0; i < pfb->num_planes; i++) {
					vsi->dec.fb_dma[i] = pfb->fb_base[i].dma_addr;
					pfb->fb_base[i].buf_fd =
						vcu_map_dmabuf_token(pfb->fb_base[i].dmabuf,
								     pfb->fb_base[i].dma_addr,
								     pfb->fb_base[i].length);
					vsi->dec.fb_fd[i] = (u64)pfb->fb_base[i].buf_fd;
				}
				pfb->general_buf_fd = -1;
				vsi->general_buf_fd = -1;
			} else {
				vsi->dec.index = 0xFF;
			}
			return 1;
		case VCU_IPIMSG_DEC_PUT_FRAME_BUFFER:
			mtk_vdec_put_fb(vcu->ctx, msg->msg_id);
			return 1;
		default:
			mtk_vcodec_err(vcu, "unknown msg_id=0x%x status=%d",
				       msg->msg_id, msg->status);
			return 1;
		}
	} else {
		mtk_vcodec_err(vcu, "msg_id=0x%x returned status=%d",
			       msg->msg_id, msg->status);
	}

	if (msg->msg_id != VCU_IPIMSG_DEC_DEINIT_ACK) {
		vcu->signaled = 1;
		vcu->failure = msg->status;
	}
	return 0;
}

static int vcodec_vcu_send_msg(struct vdec_vcu_inst *vcu, void *msg, int len)
{
	struct task_struct *task = NULL;
	int err;

	if (vcu->abort)
		return -EIO;
	vcu_get_file_lock();
	vcu_get_task(&task, 0);
	vcu_put_file_lock();
	if (!task || vcu->daemon_pid != task->tgid) {
		vcu->abort = true;
		return -EIO;
	}
	vcu->failure = 0;
	vcu->signaled = 0;
	err = vcu_ipi_send(vcu->dev, vcu->id, msg, len, vcu);
	if (err) {
		mtk_vcodec_err(vcu, "vcu_ipi_send msg_id=0x%x len=%d err=%d",
			       *(u32 *)msg, len, err);
		if (err == -EIO)
			vcu->abort = true;
		return err;
	}
	if (vcu->failure)
		mtk_vcodec_err(vcu, "msg_id=0x%x failed status=%d",
			       *(u32 *)msg, vcu->failure);
	return vcu->failure;
}

static int vcodec_send_ap_ipi(struct vdec_vcu_inst *vcu, unsigned int msg_id)
{
	struct vdec_ap_ipi_cmd msg = {
		.msg_id = msg_id,
		.vcu_inst_addr = vcu->inst_addr,
	};

	return vcodec_vcu_send_msg(vcu, &msg, sizeof(msg));
}

static void vcu_dec_set_pid(struct vdec_vcu_inst *vcu)
{
	struct task_struct *task = NULL;

	vcu_get_file_lock();
	vcu_get_task(&task, 0);
	vcu_put_file_lock();
	vcu->daemon_pid = task ? task->tgid : -1;
}

int vcu_dec_init(struct vdec_vcu_inst *vcu)
{
	struct vdec_ap_ipi_init msg = {
		.msg_id = AP_IPIMSG_DEC_INIT,
		.ap_inst_addr = (uintptr_t)vcu,
	};
	int err;

	init_waitqueue_head(&vcu->wq);
	vcu_get_ctx_ipi_binding_lock(vcu->dev, &vcu->ctx_ipi_binding, VCU_VDEC);
	err = vcu_ipi_register(vcu->dev, vcu->id, vcu->handler, NULL, vcu);
	if (err)
		return err;
	vcu_dec_set_pid(vcu);
	return vcodec_vcu_send_msg(vcu, &msg, sizeof(msg));
}

int vcu_dec_start(struct vdec_vcu_inst *vcu, u32 *data, unsigned int len,
		  struct mtk_vcodec_mem *bs, struct vdec_fb *fb)
{
	struct vdec_ap_ipi_dec_start msg = {
		.msg_id = AP_IPIMSG_DEC_START,
		.vcu_inst_addr = vcu->inst_addr,
	};
	unsigned int i;
	int err;

	for (i = 0; i < len && i < 3; i++)
		msg.data[i] = data[i];

	{
		struct vb2_buffer *src_vb = NULL, *dst_vb = NULL;

		if (bs)
			src_vb = &container_of(bs, struct mtk_video_dec_buf,
					       bs_buffer)->vb.vb2_buf;
		if (fb)
			dst_vb = &container_of(fb, struct mtk_video_dec_buf,
					       frame_buffer)->vb.vb2_buf;
		mutex_lock(vcu->ctx_ipi_binding);
		vcu_set_codec_ctx(vcu->dev, vcu->ctx, src_vb, dst_vb, VCU_VDEC);
		err = vcodec_vcu_send_msg(vcu, &msg, sizeof(msg));
		mutex_unlock(vcu->ctx_ipi_binding);
	}
	return err;
}

int vcu_dec_deinit(struct vdec_vcu_inst *vcu)
{
	int err;

	mutex_lock(vcu->ctx_ipi_binding);
	err = vcodec_send_ap_ipi(vcu, AP_IPIMSG_DEC_DEINIT);
	vcu_clear_codec_ctx(vcu->dev, vcu->ctx, VCU_VDEC);
	mutex_unlock(vcu->ctx_ipi_binding);
	return err;
}

int vcu_dec_reset(struct vdec_vcu_inst *vcu)
{
	return vcodec_send_ap_ipi(vcu, AP_IPIMSG_DEC_RESET);
}

int vcu_dec_query_cap(struct vdec_vcu_inst *vcu, unsigned int id, void *out)
{
	struct vdec_ap_ipi_query_cap msg;
	int err;

	vcu->dev = vcu_get_plat_device(vcu->ctx->dev->plat_dev);
	if (!vcu->dev)
		return -EPROBE_DEFER;
	vcu->id = IPI_VDEC_COMMON;
	vcu->handler = vcu_dec_ipi_handler;
	err = vcu_ipi_register(vcu->dev, vcu->id, vcu->handler, NULL, vcu);
	if (err)
		return err;

	memset(&msg, 0, sizeof(msg));
	msg.msg_id = AP_IPIMSG_DEC_QUERY_CAP;
	msg.id = id;
	msg.ap_inst_addr = (uintptr_t)vcu;
	msg.ap_data_addr = (uintptr_t)out;

	vcu_dec_set_pid(vcu);
	return vcodec_vcu_send_msg(vcu, &msg, sizeof(msg));
}

int vcu_dec_set_param(struct vdec_vcu_inst *vcu, unsigned int id, void *param,
		      unsigned int size)
{
	struct vdec_ap_ipi_set_param msg;
	unsigned int *p = param;
	unsigned int i;

	memset(&msg, 0, sizeof(msg));
	msg.msg_id = AP_IPIMSG_DEC_SET_PARAM;
	msg.id = id;
	msg.vcu_inst_addr = vcu->inst_addr;
	for (i = 0; i < size && i < 8; i++)
		msg.data[i] = p[i];

	return vcodec_vcu_send_msg(vcu, &msg, sizeof(msg));
}
