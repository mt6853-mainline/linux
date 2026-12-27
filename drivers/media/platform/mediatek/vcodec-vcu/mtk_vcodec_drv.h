/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _MTK_VCODEC_DRV_H_
#define _MTK_VCODEC_DRV_H_

#include <linux/platform_device.h>
#include <linux/semaphore.h>
#include <linux/videodev2.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-ioctl.h>
#include <media/videobuf2-core.h>
#include "mtk_vcodec_pm.h"
#include "mtk_vcodec_util.h"
#include "vcodec_ipi_msg.h"

#define MTK_VCODEC_DEC_NAME		"mtk-vcodec-dec"
#define MTK_VCODEC_ENC_NAME		"mtk-vcodec-enc"
#define MTK_VCODEC_MAX_PLANES		3
#define WAIT_INTR_TIMEOUT_MS		500
#define V4L2_BUF_FLAG_OUTPUT_NOT_GENERATED 0x02000000

enum mtk_instance_type {
	MTK_INST_DECODER = 0,
	MTK_INST_ENCODER = 1,
};

enum mtk_instance_state {
	MTK_STATE_FREE = 0,
	MTK_STATE_INIT = 1,
	MTK_STATE_HEADER = 2,
	MTK_STATE_FLUSH = 3,
	MTK_STATE_ABORT = 4,
};

enum mtk_encode_param {
	MTK_ENCODE_PARAM_NONE = 0,
	MTK_ENCODE_PARAM_BITRATE = (1 << 0),
	MTK_ENCODE_PARAM_FRAMERATE = (1 << 1),
	MTK_ENCODE_PARAM_INTRA_PERIOD = (1 << 2),
	MTK_ENCODE_PARAM_FORCE_INTRA = (1 << 3),
	MTK_ENCODE_PARAM_GOP_SIZE = (1 << 4),
	MTK_ENCODE_PARAM_PREPEND_SPSPPS_TO_IDR = (1 << 9),
	MTK_ENCODE_PARAM_BITRATE_MODE = (1 << 11),
};

enum venc_yuv_fmt {
	VENC_YUV_FORMAT_I420 = 3,
	VENC_YUV_FORMAT_YV12 = 5,
	VENC_YUV_FORMAT_NV12 = 6,
	VENC_YUV_FORMAT_NV21 = 7,
};

enum mtk_q_type {
	MTK_Q_DATA_SRC = 0,
	MTK_Q_DATA_DST = 1,
};

struct mtk_q_data {
	unsigned int visible_width;
	unsigned int visible_height;
	unsigned int coded_width;
	unsigned int coded_height;
	enum v4l2_field field;
	unsigned int bytesperline[MTK_VCODEC_MAX_PLANES];
	unsigned int sizeimage[MTK_VCODEC_MAX_PLANES];
	struct mtk_video_fmt *fmt;
};

enum venc_lock {
	VENC_LOCK_NONE,
	VENC_LOCK_NORMAL,
	VENC_LOCK_SEC
};

struct mtk_dec_params {
	unsigned int decode_mode;
	unsigned int fb_num_planes;
	unsigned int wait_key_frame;
	unsigned int nal_size_length;
	unsigned int svp_mode;
	unsigned int operating_rate;
	u64 timestamp;
	unsigned int total_frame_bufq_count;
	unsigned int queued_frame_buf_count;
};

struct mtk_enc_params {
	unsigned int bitrate;
	unsigned int num_b_frame;
	unsigned int rc_frame;
	unsigned int rc_mb;
	unsigned int seq_hdr_mode;
	unsigned int intra_period;
	unsigned int gop_size;
	unsigned int framerate_num;
	unsigned int framerate_denom;
	unsigned int h264_max_qp;
	unsigned int profile;
	unsigned int level;
	unsigned int tier;
	unsigned int force_intra;
	unsigned int scenario;
	unsigned int nonrefp;
	unsigned int detectframerate;
	unsigned int rfs;
	unsigned int prependheader;
	unsigned int operationrate;
	unsigned int bitratemode;
	unsigned int roion;
	unsigned int heif_grid_size;
	struct mtk_color_desc color_desc;
	unsigned int max_w;
	unsigned int max_h;
	unsigned int slbc_ready;
	unsigned int i_qp;
	unsigned int p_qp;
	unsigned int b_qp;
	unsigned int svp_mode;
	unsigned int tsvc;
	unsigned int nonrefpfreq;
	unsigned int max_qp;
	unsigned int min_qp;
	unsigned int i_p_qp_delta;
	unsigned int qp_control_mode;
	unsigned int frame_level_qp;
	unsigned int maxrefpnum;
	unsigned int refpdistance;
	unsigned int refpfrmnum;
	unsigned int dummynal;
};

struct venc_enc_param {
	enum venc_yuv_fmt input_yuv_fmt;
	unsigned int profile;
	unsigned int level;
	unsigned int tier;
	unsigned int width;
	unsigned int height;
	unsigned int buf_width;
	unsigned int buf_height;
	unsigned int frm_rate;
	unsigned int intra_period;
	unsigned int bitrate;
	unsigned int gop_size;
	unsigned int scenario;
	unsigned int nonrefp;
	unsigned int detectframerate;
	unsigned int rfs;
	unsigned int prependheader;
	unsigned int operationrate;
	unsigned int bitratemode;
	unsigned int roion;
	unsigned int heif_grid_size;
	struct mtk_color_desc *color_desc;
	unsigned int sizeimage[MTK_VCODEC_MAX_PLANES];
	unsigned int max_w;
	unsigned int max_h;
	unsigned int num_b_frame;
	unsigned int slbc_ready;
	unsigned int i_qp;
	unsigned int p_qp;
	unsigned int b_qp;
	unsigned int svp_mode;
	unsigned int tsvc;
	unsigned int nonrefpfreq;
	unsigned int max_qp;
	unsigned int min_qp;
	unsigned int i_p_qp_delta;
	unsigned int qp_control_mode;
	unsigned int frame_level_qp;
	unsigned int maxrefpnum;
	unsigned int refpdistance;
	unsigned int refpfrmnum;
	char *log;
	unsigned int dummynal;
};

struct venc_frm_buf {
	struct mtk_vcodec_mem fb_addr[MTK_VCODEC_MAX_PLANES];
	unsigned int num_planes;
	u64 timestamp;
	unsigned int roimap;
	bool has_meta;
	unsigned int qpmap;
	struct dma_buf *meta_dma;
	dma_addr_t meta_addr;
};

struct vdec_common_if;
struct venc_common_if;
struct mtk_video_dec_buf;
struct mtk_video_enc_buf;

struct mtk_vcodec_ctx {
	enum mtk_instance_type type;
	struct mtk_vcodec_dev *dev;
	struct list_head list;

	struct v4l2_fh fh;
	struct v4l2_m2m_ctx *m2m_ctx;
	struct mtk_q_data q_data[2];
	int id;
	enum mtk_instance_state state;
	struct mtk_dec_params dec_params;
	enum mtk_encode_param param_change;
	struct mtk_enc_params enc_params;

	const struct vdec_common_if *dec_if;
	const struct venc_common_if *enc_if;
	unsigned long drv_handle;

	struct vdec_pic_info picinfo;
	struct v4l2_rect crop_rect;
	int dpb_size;
	unsigned int errormap_info[VB2_MAX_FRAME];
	s64 input_max_ts;

	int int_cond[MTK_VDEC_HW_NUM];
	int int_type;
	wait_queue_head_t queue[MTK_VDEC_HW_NUM];
	unsigned int irq_status;

	struct v4l2_ctrl_handler ctrl_hdl;
	struct work_struct decode_work;
	struct work_struct encode_work;
	struct mtk_video_dec_buf *dec_flush_buf;
	struct mtk_video_enc_buf *enc_flush_buf;
	wait_queue_head_t fm_wq;
	int input_driven;
	struct mutex hw_status;
	int hw_locked[MTK_VDEC_HW_NUM];
	int async_mode;
	int oal_vcodec;

	/* Native NV12 auto-detile flag (true when user chose NV12 on M21S/MM21 HW) */
	bool detile_to_nv12;
	u32 hw_cap_fourcc;
	u32 last_src_fourcc;

	enum v4l2_colorspace colorspace;
	enum v4l2_ycbcr_encoding ycbcr_enc;
	enum v4l2_quantization quantization;
	enum v4l2_xfer_func xfer_func;

	int decoded_frame_cnt;
	int enc_seq_hdr_sent;
	u8 enc_seq_hdr[256];
	unsigned int enc_seq_hdr_sz;
	bool aborting;
	bool res_chg_pending;
	struct mutex buf_lock;
	struct mutex worker_lock;
};

struct mtk_vcodec_dev {
	struct v4l2_device v4l2_dev;
	struct video_device *vfd_dec;
	struct video_device *vfd_enc;

	struct v4l2_m2m_dev *m2m_dev_dec;
	struct v4l2_m2m_dev *m2m_dev_enc;
	struct platform_device *plat_dev;
	struct platform_device *vcu_plat_dev;
	struct list_head ctx_list;
	spinlock_t irqlock;
	struct mtk_vcodec_ctx *curr_dec_ctx[MTK_VDEC_HW_NUM];
	struct mtk_vcodec_ctx *curr_enc_ctx[MTK_VENC_HW_NUM];
	void __iomem *dec_reg_base[NUM_MAX_VDEC_REG_BASE];
	void __iomem *enc_reg_base[NUM_MAX_VENC_REG_BASE];

	bool dec_is_power_on[MTK_VDEC_HW_NUM];
	spinlock_t dec_power_lock[MTK_VDEC_HW_NUM];

	unsigned long id_counter;
	struct workqueue_struct *decode_workqueue;
	struct workqueue_struct *encode_workqueue;
	struct mutex dev_mutex;

	int dec_irq[MTK_VDEC_HW_NUM];
	int enc_irq;

	struct semaphore dec_sem[MTK_VDEC_HW_NUM];
	struct semaphore enc_sem[MTK_VENC_HW_NUM];

	struct mtk_vcodec_pm pm;
	int dec_cnt;
	int enc_cnt;
	enum venc_lock enc_hw_locked[MTK_VENC_HW_NUM];
};

static inline struct mtk_vcodec_ctx *fh_to_ctx(struct v4l2_fh *fh)
{
	return container_of(fh, struct mtk_vcodec_ctx, fh);
}

static inline struct mtk_vcodec_ctx *ctrl_to_ctx(struct v4l2_ctrl *ctrl)
{
	return container_of(ctrl->handler, struct mtk_vcodec_ctx, ctrl_hdl);
}

#endif /* _MTK_VCODEC_DRV_H_ */
