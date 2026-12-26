/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _MTK_VCU_VCU_H_
#define _MTK_VCU_VCU_H_

#include <linux/dma-buf.h>
#include <linux/platform_device.h>
#include <linux/mutex.h>
#include <media/videobuf2-core.h>

typedef int (*ipi_handler_t)(void *data, unsigned int len, void *priv);

enum ipi_id {
	IPI_VCU_INIT = 0,
	IPI_VDEC_COMMON,
	IPI_VDEC_H264,
	IPI_VDEC_H265,
	IPI_VDEC_HEIF,
	IPI_VDEC_VP8,
	IPI_VDEC_VP9,
	IPI_VDEC_MPEG4,
	IPI_VDEC_H263,
	IPI_VDEC_MPEG12,
	IPI_VDEC_WMV,
	IPI_VDEC_RV30,
	IPI_VDEC_RV40,
	IPI_VDEC_AV1,
	IPI_VENC_COMMON,
	IPI_VENC_H264,
	IPI_VENC_H265,
	IPI_VENC_HEIF,
	IPI_VENC_VP8,
	IPI_VENC_MPEG4,
	IPI_VENC_HYBRID_H264,
	IPI_VENC_H263,
	IPI_MDP,
	IPI_MDP_1,
	IPI_MDP_2,
	IPI_MDP_3,
	IPI_CAMERA,
	IPI_MAX = 50,
};

enum vcu_codec_type {
	VCU_VDEC = 0,
	VCU_VENC,
	VCU_CODEC_MAX
};

int vcu_ipi_register(struct platform_device *pdev, enum ipi_id id,
		     ipi_handler_t handler, const char *name, void *priv);
int vcu_ipi_send(struct platform_device *pdev, enum ipi_id id, void *buf,
		 unsigned int len, void *priv);
struct platform_device *vcu_get_plat_device(struct platform_device *pdev);
unsigned int vcu_get_vdec_hw_capa(struct platform_device *pdev);
unsigned int vcu_get_venc_hw_capa(struct platform_device *pdev);
void *vcu_mapping_dm_addr(struct platform_device *pdev,
			  uintptr_t dtcm_dmem_addr);
void vcu_get_task(struct task_struct **task, int reset);
void vcu_get_file_lock(void);
void vcu_put_file_lock(void);
void vcu_get_gce_lock(struct platform_device *pdev, unsigned long codec_type);
void vcu_put_gce_lock(struct platform_device *pdev, unsigned long codec_type);
int vcu_get_ctx_ipi_binding_lock(struct platform_device *pdev,
				 struct mutex **mutex, unsigned long type);
int vcu_set_codec_ctx(struct platform_device *pdev, void *codec_ctx,
		      struct vb2_buffer *src_vb, struct vb2_buffer *dst_vb,
		      unsigned long type);
int vcu_clear_codec_ctx(struct platform_device *pdev, void *codec_ctx,
			unsigned long type);
int vcu_set_log(const char *val);

/* Synthetic 15-bit dma-buf token helpers (Option A: zero fs/file.c edits) */
int vcu_map_dmabuf_token(struct dma_buf *dbuf, dma_addr_t iova, size_t len);
void vcu_unmap_dmabuf_token(int token);

/* Codec callbacks called by mtk-vcu GCE workqueue */
void mtk_vcu_venc_encode_prepare(void *ctx, unsigned int core_id,
				 unsigned long *flags);
void mtk_vcu_venc_encode_unprepare(void *ctx, unsigned int core_id,
				   unsigned long *flags);
int mtk_vcu_venc_lock(void *ctx, int core_id, bool sec);
void mtk_vcu_venc_unlock(void *ctx, int core_id);
void mtk_vcu_vdec_check_release_lock(void *ctx);

#endif /* _MTK_VCU_VCU_H_ */
