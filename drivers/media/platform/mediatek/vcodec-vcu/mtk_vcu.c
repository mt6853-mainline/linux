// SPDX-License-Identifier: GPL-2.0
/*
 * MT6853 VCU (/dev/vcu) bridge driver for Linux 7.3.
 *
 * Bridges the isolated 32-bit Bionic vpud daemon to:
 *   - mtk-vcodec-vcu-dec / mtk-vcodec-vcu-enc (via shared memory + IPI)
 *   - mainline mtk-cmdq GCE mailbox (threads 7 & 12)
 *   - mainline mtk_iommu Region1 (34-bit IOVA 0x100000000..0x1ffffffff)
 *   - synthetic 15-bit dma-buf tokens (Option A: zero fs/file.c edits)
 */
#include <linux/cdev.h>
#include <linux/compat.h>
#include <linux/delay.h>
#include <linux/dma-buf.h>
#include <linux/dma-mapping.h>
#include <linux/freezer.h>
#include <linux/fs.h>
#include <linux/iommu.h>
#include <linux/mailbox_client.h>
#include <linux/mailbox_controller.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/of_address.h>
#include <linux/of_platform.h>
#include <linux/pm_runtime.h>
#include <linux/sched/signal.h>
#include <linux/semaphore.h>
#include <linux/slab.h>
#include <linux/soc/mediatek/mtk-cmdq.h>
#include <linux/suspend.h>
#include <linux/uaccess.h>
#include <linux/workqueue.h>

#include "mtk_vcodec_mem.h"
#include "mtk_vcu.h"
#include "mtk_vcu_controls.h"

#define VCU_DEVNAME			"vcu"
#define IPI_TIMEOUT_MS			5000U
#define VCU_FW_VER_LEN			16
#define VCODEC_INST_MAX			64
#define GCE_EVENT_MAX			64
#define GCE_THNUM_MAX			2
#define GCE_PENDING_CNT			10
#define VCU_MAP_HW_REG_NUM		4
#define VCU_SHMEM_SIZE			0x80000

#define MAP_SHMEM_ALLOC_BASE		0x80000000UL
#define MAP_SHMEM_ALLOC_END		(MAP_SHMEM_ALLOC_BASE + VCU_SHMEM_SIZE)
#define MAP_SHMEM_COMMIT_BASE		0x88000000UL
#define MAP_SHMEM_COMMIT_END		(MAP_SHMEM_COMMIT_BASE + VCU_SHMEM_SIZE)
#define MAP_SHMEM_MM_BASE		0x200000000UL
#define MAP_SHMEM_MM_CACHEABLE_BASE	0x400000000UL
#define MAP_SHMEM_PA_BASE		0x800000000UL
#define MAP_PA_BASE_1GB			0x40000000UL

#define VCU_GCE_PKT_SIZE		(64 * 1024)

struct vcu_mem {
	unsigned long d_vma;
	void *d_va;
	phys_addr_t d_pa;
	unsigned long d_len;
};

struct vcu_run {
	u32 signaled;
	char fw_ver[VCU_FW_VER_LEN];
	unsigned int dec_capability;
	unsigned int enc_capability;
};

struct vcu_ipi_desc {
	ipi_handler_t handler;
	const char *name;
	void *priv;
};

struct map_hw_reg {
	unsigned long base;
	unsigned long len;
};

struct vcu_dmabuf_slot {
	struct dma_buf *dbuf;
	dma_addr_t iova;
	size_t len;
	int refcnt;
	bool vcu_owned;
};

struct vcu_coherent_buf {
	struct device *dev;
	void *va;
	dma_addr_t iova;
	size_t size;
};

struct gce_callback_data {
	struct work_struct work;
	struct list_head node;
	struct gce_cmdq_obj cmdq_buff;
	struct mtk_vcu *vcu;
	struct cmdq_client *cl;
	struct cmdq_pkt pkt;
	struct mtk_vcu_queue *vcu_queue;
	bool in_flight;
};

struct gce_ctx_info {
	void *v4l2_ctx;
	u64 user_hdl;
	atomic_t flush_done;
	atomic_t flush_pending;
};

struct mtk_vcu {
	struct vcu_mem extmem;
	struct vcu_run run;
	struct vcu_ipi_desc ipi_desc[IPI_MAX];
	struct device *dev;
	struct iommu_domain *io_domain;
	bool iommu_padding;
	struct map_hw_reg map_base[VCU_MAP_HW_REG_NUM];

	struct mutex vcu_mutex[VCU_CODEC_MAX];
	struct mutex vcu_gce_mutex[VCU_CODEC_MAX];
	struct mutex ctx_ipi_binding[VCU_CODEC_MAX];
	struct mutex vcu_share;
	struct mutex vpud_file_mutex;
	struct mutex token_lock;

	struct vcu_dmabuf_slot tokens[VCU_DMABUF_TOKEN_MAX];

	wait_queue_head_t ack_wq[VCU_CODEC_MAX];
	bool ipi_id_ack[IPI_MAX];
	wait_queue_head_t get_wq[VCU_CODEC_MAX];
	atomic_t ipi_got[VCU_CODEC_MAX];
	atomic_t ipi_done[VCU_CODEC_MAX];
	struct share_obj user_obj[VCU_CODEC_MAX];

	struct log_test_nofuse *vdec_log_info;
	wait_queue_head_t vdec_log_get_wq;
	atomic_t vdec_log_got;

	dev_t vcu_devno;
	struct cdev *vcu_cdev;
	struct class *vcu_class;
	struct device *vcu_device;
	const char *vcuname;
	int vcuid;

	struct cmdq_client *clt_vdec[GCE_THNUM_MAX];
	struct cmdq_client *clt_venc[GCE_THNUM_MAX];
	int gce_th_num[VCU_CODEC_MAX];
	int gce_codec_eid[GCE_EVENT_MAX];
	struct gce_cmds *gce_cmds[VCU_CODEC_MAX];
	struct workqueue_struct *gce_wq_cb;
	spinlock_t gce_list_lock;
	struct list_head gce_inflight;

	void *curr_ctx[VCU_CODEC_MAX];
	struct vb2_buffer *curr_src_vb[VCU_CODEC_MAX];
	struct vb2_buffer *curr_dst_vb[VCU_CODEC_MAX];
	wait_queue_head_t gce_wq[VCU_CODEC_MAX];
	struct gce_ctx_info gce_info[VCODEC_INST_MAX];
	atomic_t gce_job_cnt[VCU_CODEC_MAX][GCE_THNUM_MAX];
	unsigned long flags[VCU_CODEC_MAX];

	struct task_struct *vcud_task;
	int open_cnt;
	bool abort;
	struct semaphore vpud_killed;
	bool is_entering_suspend;
	struct notifier_block pm_nb;
	int enable_vcu_dbg_log;
};

static struct mtk_vcu *g_vcu;

__weak void mtk_vcu_venc_encode_prepare(void *ctx, unsigned int core_id,
					unsigned long *flags) {}
__weak void mtk_vcu_venc_encode_unprepare(void *ctx, unsigned int core_id,
					  unsigned long *flags) {}
__weak int mtk_vcu_venc_lock(void *ctx, int core_id, bool sec) { return 0; }
__weak void mtk_vcu_venc_unlock(void *ctx, int core_id) {}
__weak void mtk_vcu_vdec_check_release_lock(void *ctx) {}

static inline unsigned int ipi_id_to_inst_id(int id)
{
	if (id < IPI_VENC_COMMON && id >= IPI_VCU_INIT)
		return VCU_VDEC;
	return VCU_VENC;
}

static inline bool vcu_running(struct mtk_vcu *vcu)
{
	return vcu && vcu->run.signaled;
}

/* ---------- Minimal coherent dma_buf exporter (for VCU_DMABUF_ALLOC) ---------- */

static struct sg_table *vcu_dmabuf_map(struct dma_buf_attachment *attach,
				       enum dma_data_direction dir)
{
	struct vcu_coherent_buf *cb = attach->dmabuf->priv;
	struct sg_table *sgt;
	int ret;

	sgt = kzalloc_obj(*sgt, GFP_KERNEL);
	if (!sgt)
		return ERR_PTR(-ENOMEM);
	ret = dma_get_sgtable(cb->dev, sgt, cb->va, cb->iova, cb->size);
	if (ret < 0) {
		kfree(sgt);
		return ERR_PTR(ret);
	}
	sg_dma_address(sgt->sgl) = cb->iova;
	sg_dma_len(sgt->sgl) = cb->size;
	return sgt;
}

static void vcu_dmabuf_unmap(struct dma_buf_attachment *attach,
			     struct sg_table *sgt,
			     enum dma_data_direction dir)
{
	sg_free_table(sgt);
	kfree(sgt);
}

static void vcu_dmabuf_release(struct dma_buf *dbuf)
{
	struct vcu_coherent_buf *cb = dbuf->priv;

	dma_free_coherent(cb->dev, cb->size, cb->va, cb->iova);
	kfree(cb);
}

static int vcu_dmabuf_mmap(struct dma_buf *dbuf, struct vm_area_struct *vma)
{
	struct vcu_coherent_buf *cb = dbuf->priv;

	return dma_mmap_coherent(cb->dev, vma, cb->va, cb->iova, cb->size);
}

static const struct dma_buf_ops vcu_coherent_dmabuf_ops = {
	.map_dma_buf = vcu_dmabuf_map,
	.unmap_dma_buf = vcu_dmabuf_unmap,
	.release = vcu_dmabuf_release,
	.mmap = vcu_dmabuf_mmap,
};

/* ---------- Synthetic 15-bit dma-buf token table (Option A) ---------- */

int vcu_map_dmabuf_token(struct dma_buf *dbuf, dma_addr_t iova, size_t len)
{
	struct mtk_vcu *vcu = g_vcu;
	int i, free_idx = -1;

	if (!vcu || !dbuf)
		return -1;

	mutex_lock(&vcu->token_lock);
	for (i = 0; i < VCU_DMABUF_TOKEN_MAX; i++) {
		if (vcu->tokens[i].dbuf == dbuf) {
			vcu->tokens[i].refcnt++;
			if (iova)
				vcu->tokens[i].iova = iova;
			if (len)
				vcu->tokens[i].len = len;
			mutex_unlock(&vcu->token_lock);
			return VCU_DMABUF_TOKEN_BASE + i;
		}
		if (!vcu->tokens[i].dbuf && free_idx < 0)
			free_idx = i;
	}
	if (free_idx < 0) {
		mutex_unlock(&vcu->token_lock);
		dev_err(vcu->dev, "[VCU] dma-buf token table full\n");
		return -ENOMEM;
	}
	get_dma_buf(dbuf);
	vcu->tokens[free_idx].dbuf = dbuf;
	vcu->tokens[free_idx].iova = iova;
	vcu->tokens[free_idx].len = len ? len : dbuf->size;
	vcu->tokens[free_idx].refcnt = 1;
	vcu->tokens[free_idx].vcu_owned = false;
	mutex_unlock(&vcu->token_lock);
	return VCU_DMABUF_TOKEN_BASE + free_idx;
}
EXPORT_SYMBOL_GPL(vcu_map_dmabuf_token);

void vcu_unmap_dmabuf_token(int token)
{
	struct mtk_vcu *vcu = g_vcu;
	struct dma_buf *put_buf = NULL;
	int idx;

	if (!vcu || !vcu_is_dmabuf_token(token))
		return;
	idx = token - VCU_DMABUF_TOKEN_BASE;
	mutex_lock(&vcu->token_lock);
	if (vcu->tokens[idx].dbuf && vcu->tokens[idx].refcnt > 0) {
		vcu->tokens[idx].refcnt--;
		if (vcu->tokens[idx].refcnt == 0) {
			put_buf = vcu->tokens[idx].dbuf;
			memset(&vcu->tokens[idx], 0, sizeof(vcu->tokens[idx]));
		}
	}
	mutex_unlock(&vcu->token_lock);
	if (put_buf)
		dma_buf_put(put_buf);
}
EXPORT_SYMBOL_GPL(vcu_unmap_dmabuf_token);

static void vcu_free_owned_dmabuf_token(struct mtk_vcu *vcu, int token)
{
	struct dma_buf *put_buf = NULL;
	int idx;

	if (!vcu || !vcu_is_dmabuf_token(token))
		return;
	idx = token - VCU_DMABUF_TOKEN_BASE;
	mutex_lock(&vcu->token_lock);
	if (vcu->tokens[idx].dbuf && vcu->tokens[idx].vcu_owned &&
	    vcu->tokens[idx].refcnt > 0) {
		vcu->tokens[idx].refcnt--;
		if (vcu->tokens[idx].refcnt == 0) {
			put_buf = vcu->tokens[idx].dbuf;
			memset(&vcu->tokens[idx], 0, sizeof(vcu->tokens[idx]));
		}
	}
	mutex_unlock(&vcu->token_lock);
	if (put_buf)
		dma_buf_put(put_buf);
}

static void vcu_release_all_tokens(struct mtk_vcu *vcu)
{
	int i;

	mutex_lock(&vcu->token_lock);
	for (i = 0; i < VCU_DMABUF_TOKEN_MAX; i++) {
		if (vcu->tokens[i].dbuf) {
			struct dma_buf *dbuf = vcu->tokens[i].dbuf;

			memset(&vcu->tokens[i], 0, sizeof(vcu->tokens[i]));
			mutex_unlock(&vcu->token_lock);
			dma_buf_put(dbuf);
			mutex_lock(&vcu->token_lock);
		}
	}
	mutex_unlock(&vcu->token_lock);
}

static int vcu_ioctl_dmabuf_get_iova(struct mtk_vcu *vcu,
				     struct vcu_dmabuf_iova *req)
{
	int i;

	if (vcu_is_dmabuf_token(req->fd)) {
		int idx = req->fd - VCU_DMABUF_TOKEN_BASE;

		mutex_lock(&vcu->token_lock);
		if (!vcu->tokens[idx].dbuf) {
			mutex_unlock(&vcu->token_lock);
			return -ENOENT;
		}
		req->iova = vcu->tokens[idx].iova;
		req->len = vcu->tokens[idx].len;
		mutex_unlock(&vcu->token_lock);
		return 0;
	}

	{
		struct dma_buf *dbuf = dma_buf_get(req->fd);
		struct dma_buf_attachment *attach;
		struct sg_table *sgt;

		if (IS_ERR(dbuf))
			return PTR_ERR(dbuf);

		mutex_lock(&vcu->token_lock);
		for (i = 0; i < VCU_DMABUF_TOKEN_MAX; i++) {
			if (vcu->tokens[i].dbuf == dbuf) {
				req->iova = vcu->tokens[i].iova;
				req->len = vcu->tokens[i].len;
				mutex_unlock(&vcu->token_lock);
				dma_buf_put(dbuf);
				return 0;
			}
		}
		mutex_unlock(&vcu->token_lock);

		attach = dma_buf_attach(dbuf, vcu->dev);
		if (IS_ERR(attach)) {
			dma_buf_put(dbuf);
			return PTR_ERR(attach);
		}
		sgt = dma_buf_map_attachment(attach, DMA_BIDIRECTIONAL);
		if (IS_ERR(sgt)) {
			dma_buf_detach(dbuf, attach);
			dma_buf_put(dbuf);
			return PTR_ERR(sgt);
		}
		req->iova = sg_dma_address(sgt->sgl);
		req->len = dbuf->size;
		dma_buf_unmap_attachment(attach, sgt, DMA_BIDIRECTIONAL);
		dma_buf_detach(dbuf, attach);
		dma_buf_put(dbuf);
		return 0;
	}
}

static int vcu_ioctl_dmabuf_export_fd(struct mtk_vcu *vcu,
				      struct vcu_dmabuf_iova *req)
{
	struct dma_buf *dbuf;
	int fd, idx;

	if (!vcu_is_dmabuf_token(req->fd))
		return -EINVAL;
	idx = req->fd - VCU_DMABUF_TOKEN_BASE;

	mutex_lock(&vcu->token_lock);
	dbuf = vcu->tokens[idx].dbuf;
	if (!dbuf) {
		mutex_unlock(&vcu->token_lock);
		return -ENOENT;
	}
	req->iova = vcu->tokens[idx].iova;
	req->len = vcu->tokens[idx].len;
	get_dma_buf(dbuf);
	mutex_unlock(&vcu->token_lock);

	fd = dma_buf_fd(dbuf, O_CLOEXEC);
	if (fd < 0) {
		dma_buf_put(dbuf);
		return fd;
	}
	req->fd = fd;
	return 0;
}

static int vcu_ioctl_dmabuf_alloc(struct mtk_vcu *vcu,
				  struct vcu_dmabuf_iova *req)
{
	DEFINE_DMA_BUF_EXPORT_INFO(exp_info);
	struct vcu_coherent_buf *cb;
	struct dma_buf *dbuf;
	size_t size = PAGE_ALIGN(req->len ? req->len : PAGE_SIZE);
	int tok;

	if (size > CODEC_ALLOCATE_MAX_BUFFER_SIZE)
		return -EINVAL;

	cb = kzalloc_obj(*cb, GFP_KERNEL);
	if (!cb)
		return -ENOMEM;
	cb->dev = vcu->dev;
	cb->size = size;
	cb->va = dma_alloc_coherent(vcu->dev, size, &cb->iova, GFP_KERNEL);
	if (!cb->va) {
		kfree(cb);
		return -ENOMEM;
	}

	exp_info.ops = &vcu_coherent_dmabuf_ops;
	exp_info.size = size;
	exp_info.flags = O_RDWR | O_CLOEXEC;
	exp_info.priv = cb;
	dbuf = dma_buf_export(&exp_info);
	if (IS_ERR(dbuf)) {
		dma_free_coherent(vcu->dev, size, cb->va, cb->iova);
		kfree(cb);
		return PTR_ERR(dbuf);
	}

	tok = vcu_map_dmabuf_token(dbuf, cb->iova, size);
	dma_buf_put(dbuf);
	if (tok < 0)
		return tok;

	mutex_lock(&vcu->token_lock);
	vcu->tokens[tok - VCU_DMABUF_TOKEN_BASE].vcu_owned = true;
	mutex_unlock(&vcu->token_lock);

	req->fd = tok;
	req->iova = cb->iova;
	req->len = size;
	return 0;
}

static int vcu_ioctl_dmabuf_cache_sync(struct mtk_vcu *vcu,
				       struct vcu_dmabuf_iova *req)
{
	struct dma_buf *dbuf = NULL;
	enum dma_data_direction dir = DMA_BIDIRECTIONAL;

	if (req->flags == 0)
		dir = DMA_TO_DEVICE;
	else if (req->flags == 1)
		dir = DMA_FROM_DEVICE;

	if (vcu_is_dmabuf_token(req->fd)) {
		int idx = req->fd - VCU_DMABUF_TOKEN_BASE;

		mutex_lock(&vcu->token_lock);
		dbuf = vcu->tokens[idx].dbuf;
		if (dbuf)
			get_dma_buf(dbuf);
		mutex_unlock(&vcu->token_lock);
	} else {
		dbuf = dma_buf_get(req->fd);
		if (IS_ERR(dbuf))
			return PTR_ERR(dbuf);
	}
	if (!dbuf)
		return -ENOENT;

	dma_buf_begin_cpu_access(dbuf, dir);
	dma_buf_end_cpu_access(dbuf, dir);
	dma_buf_put(dbuf);
	return 0;
}

/* ---------- IPI API ---------- */

int vcu_ipi_register(struct platform_device *pdev, enum ipi_id id,
		     ipi_handler_t handler, const char *name, void *priv)
{
	struct mtk_vcu *vcu = platform_get_drvdata(pdev);
	unsigned int i;

	if (!vcu)
		return -EPROBE_DEFER;
	if (id < IPI_VCU_INIT || id >= IPI_MAX || !handler)
		return -EINVAL;

	i = ipi_id_to_inst_id(id);
	mutex_lock(&vcu->vcu_mutex[i]);
	vcu->ipi_desc[id].name = name;
	vcu->ipi_desc[id].handler = handler;
	vcu->ipi_desc[id].priv = priv;
	mutex_unlock(&vcu->vcu_mutex[i]);
	return 0;
}
EXPORT_SYMBOL_GPL(vcu_ipi_register);

int vcu_ipi_send(struct platform_device *pdev, enum ipi_id id, void *buf,
		 unsigned int len, void *priv)
{
	struct mtk_vcu *vcu = platform_get_drvdata(pdev);
	unsigned int i;
	unsigned long timeout;
	int ret;

	if (!vcu || id <= IPI_VCU_INIT || id >= IPI_MAX ||
	    len > SHARE_BUF_SIZE || !buf)
		return -EINVAL;
	if (!vcu_running(vcu))
		return -EPERM;

	i = ipi_id_to_inst_id(id);
	mutex_lock(&vcu->vcu_mutex[i]);
	if (vcu->abort) {
		if (vcu->open_cnt > 0 && down_interruptible(&vcu->vpud_killed))
			dev_dbg(vcu->dev, "[VCU] wait vpud_killed interrupted\n");
		mutex_unlock(&vcu->vcu_mutex[i]);
		return -EIO;
	}
	vcu->ipi_id_ack[id] = false;
	vcu->ipi_desc[id].priv = priv;

	memcpy(vcu->user_obj[i].share_buf, buf, len);
	vcu->user_obj[i].len = len;
	vcu->user_obj[i].id = (s32)id;
	atomic_set(&vcu->ipi_got[i], 1);
	atomic_set(&vcu->ipi_done[i], 0);
	wake_up(&vcu->get_wq[i]);

	timeout = msecs_to_jiffies(IPI_TIMEOUT_MS);
	ret = wait_event_timeout(vcu->ack_wq[i], vcu->ipi_id_ack[id], timeout);
	vcu->ipi_id_ack[id] = false;

	if (vcu->abort || ret == 0) {
		dev_err(vcu->dev, "[VCU] ipi %d ack timeout (abort=%d ret=%d)\n",
			id, vcu->abort, ret);
		if (!vcu->abort && vcu->vcud_task) {
			send_sig(SIGTERM, vcu->vcud_task, 0);
			send_sig(SIGKILL, vcu->vcud_task, 0);
		}
		if (vcu->open_cnt > 0 && down_interruptible(&vcu->vpud_killed))
			dev_dbg(vcu->dev, "[VCU] wait vpud_killed interrupted\n");
		mutex_unlock(&vcu->vcu_mutex[i]);
		return -EIO;
	}
	mutex_unlock(&vcu->vcu_mutex[i]);

	while (atomic_read(&vcu->ipi_done[i]) == 0)
		cond_resched();
	return 0;
}
EXPORT_SYMBOL_GPL(vcu_ipi_send);

static int vcu_ipi_get(struct mtk_vcu *vcu, unsigned long arg)
{
	struct share_obj share_buff_data;
	unsigned int i;
	int ret;

	if (copy_from_user(&share_buff_data, (void __user *)arg,
			   sizeof(share_buff_data)))
		return -EFAULT;

	i = ipi_id_to_inst_id(share_buff_data.id);
	atomic_set(&vcu->ipi_done[i], 1);
	ret = wait_event_freezable(vcu->get_wq[i],
				   atomic_read(&vcu->ipi_got[i]));
	if (ret)
		return ret;
	if (copy_to_user((void __user *)arg, &vcu->user_obj[i],
			 sizeof(struct share_obj)))
		return -EFAULT;
	atomic_set(&vcu->ipi_got[i], 0);
	return 0;
}

static int vcu_log_get(struct mtk_vcu *vcu, unsigned long arg)
{
	int ret;

	ret = wait_event_freezable(vcu->vdec_log_get_wq,
				   atomic_read(&vcu->vdec_log_got));
	if (ret)
		return ret;
	if (copy_to_user((void __user *)arg, vcu->vdec_log_info,
			 sizeof(struct log_test_nofuse)))
		return -EFAULT;
	atomic_set(&vcu->vdec_log_got, 0);
	return 0;
}

static int vcu_ipi_handler(struct mtk_vcu *vcu, struct share_obj *rcv_obj)
{
	unsigned int i = ipi_id_to_inst_id(rcv_obj->id);
	int non_ack;

	if (rcv_obj->id < 0 || rcv_obj->id >= IPI_MAX ||
	    !vcu->ipi_desc[rcv_obj->id].handler) {
		dev_err(vcu->dev, "[VCU] No handler for ipi %d\n", rcv_obj->id);
		return -EINVAL;
	}

	non_ack = vcu->ipi_desc[rcv_obj->id].handler(rcv_obj->share_buf,
						    rcv_obj->len,
						    vcu->ipi_desc[rcv_obj->id].priv);
	if (rcv_obj->id > IPI_VCU_INIT && non_ack == 0) {
		vcu->ipi_id_ack[rcv_obj->id] = true;
		wake_up(&vcu->ack_wq[i]);
	}
	return 0;
}

static int vcu_init_ipi_handler(void *data, unsigned int len, void *priv)
{
	struct mtk_vcu *vcu = priv;
	struct vcu_run *run = data;
	int i;

	if (vcu->run.signaled == 1u && run->signaled == 0u) {
		vcu->abort = true;
		for (i = 0; i < IPI_MAX; i++)
			vcu->ipi_id_ack[i] = true;
		for (i = 0; i < VCU_CODEC_MAX; i++) {
			atomic_set(&vcu->ipi_got[i], 1);
			atomic_set(&vcu->ipi_done[i], 0);
			memset(&vcu->user_obj[i], 0, sizeof(struct share_obj));
			wake_up(&vcu->get_wq[i]);
			wake_up(&vcu->ack_wq[i]);
		}
		atomic_set(&vcu->vdec_log_got, 1);
		wake_up(&vcu->vdec_log_get_wq);
		mutex_lock(&vcu->vpud_file_mutex);
		vcu->vcud_task = NULL;
		mutex_unlock(&vcu->vpud_file_mutex);
		dev_info(vcu->dev, "[VCU] vpud shutting down\n");
		return 0;
	}

	vcu->run.signaled = run->signaled;
	strscpy(vcu->run.fw_ver, run->fw_ver, VCU_FW_VER_LEN);
	vcu->run.dec_capability = run->dec_capability;
	vcu->run.enc_capability = run->enc_capability;
	dev_info(vcu->dev, "[VCU] initialized fw=%s dec_cap=0x%x enc_cap=0x%x\n",
		 vcu->run.fw_ver, vcu->run.dec_capability,
		 vcu->run.enc_capability);
	return 0;
}

/* ---------- Helper exports ---------- */

void *vcu_mapping_dm_addr(struct platform_device *pdev, uintptr_t dtcm_dmem_addr)
{
	struct mtk_vcu *vcu = pdev ? platform_get_drvdata(pdev) : NULL;
	uintptr_t off;

	if (!vcu || !vcu->extmem.d_va || !dtcm_dmem_addr)
		return NULL;
	off = dtcm_dmem_addr - vcu->extmem.d_vma;
	if (off >= vcu->extmem.d_len) {
		dev_err(vcu->dev, "[VCU] bad dm_addr 0x%lx (base 0x%lx len 0x%lx)\n",
			(unsigned long)dtcm_dmem_addr, vcu->extmem.d_vma,
			vcu->extmem.d_len);
		return NULL;
	}
	return (u8 *)vcu->extmem.d_va + off;
}
EXPORT_SYMBOL_GPL(vcu_mapping_dm_addr);

struct platform_device *vcu_get_plat_device(struct platform_device *pdev)
{
	struct device_node *np;
	struct platform_device *vcu_pdev;

	np = of_parse_phandle(pdev->dev.of_node, "mediatek,vcu", 0);
	if (!np)
		return NULL;
	vcu_pdev = of_find_device_by_node(np);
	of_node_put(np);
	return vcu_pdev;
}
EXPORT_SYMBOL_GPL(vcu_get_plat_device);

unsigned int vcu_get_vdec_hw_capa(struct platform_device *pdev)
{
	struct mtk_vcu *vcu = platform_get_drvdata(pdev);

	return vcu ? vcu->run.dec_capability : 0;
}
EXPORT_SYMBOL_GPL(vcu_get_vdec_hw_capa);

unsigned int vcu_get_venc_hw_capa(struct platform_device *pdev)
{
	struct mtk_vcu *vcu = platform_get_drvdata(pdev);

	return vcu ? vcu->run.enc_capability : 0;
}
EXPORT_SYMBOL_GPL(vcu_get_venc_hw_capa);

void vcu_get_file_lock(void)
{
	if (g_vcu)
		mutex_lock(&g_vcu->vpud_file_mutex);
}
EXPORT_SYMBOL_GPL(vcu_get_file_lock);

void vcu_put_file_lock(void)
{
	if (g_vcu)
		mutex_unlock(&g_vcu->vpud_file_mutex);
}
EXPORT_SYMBOL_GPL(vcu_put_file_lock);

void vcu_get_task(struct task_struct **task, int reset)
{
	if (!g_vcu) {
		if (task)
			*task = NULL;
		return;
	}
	if (reset)
		g_vcu->vcud_task = NULL;
	if (task)
		*task = g_vcu->vcud_task;
}
EXPORT_SYMBOL_GPL(vcu_get_task);

void vcu_get_gce_lock(struct platform_device *pdev, unsigned long codec_type)
{
	struct mtk_vcu *vcu = platform_get_drvdata(pdev);

	if (vcu && codec_type < VCU_CODEC_MAX)
		mutex_lock(&vcu->vcu_gce_mutex[codec_type]);
}
EXPORT_SYMBOL_GPL(vcu_get_gce_lock);

void vcu_put_gce_lock(struct platform_device *pdev, unsigned long codec_type)
{
	struct mtk_vcu *vcu = platform_get_drvdata(pdev);

	if (vcu && codec_type < VCU_CODEC_MAX)
		mutex_unlock(&vcu->vcu_gce_mutex[codec_type]);
}
EXPORT_SYMBOL_GPL(vcu_put_gce_lock);

int vcu_get_ctx_ipi_binding_lock(struct platform_device *pdev,
				 struct mutex **mutex, unsigned long type)
{
	struct mtk_vcu *vcu = platform_get_drvdata(pdev);

	if (!vcu || type >= VCU_CODEC_MAX)
		return -EINVAL;
	*mutex = &vcu->ctx_ipi_binding[type];
	return 0;
}
EXPORT_SYMBOL_GPL(vcu_get_ctx_ipi_binding_lock);

static int vcu_gce_set_inst_id(struct mtk_vcu *vcu, void *ctx, u64 gce_handle)
{
	int i;

	mutex_lock(&vcu->vcu_share);
	for (i = 0; i < VCODEC_INST_MAX; i++) {
		if (!vcu->gce_info[i].v4l2_ctx) {
			vcu->gce_info[i].v4l2_ctx = ctx;
			vcu->gce_info[i].user_hdl = gce_handle;
			mutex_unlock(&vcu->vcu_share);
			return i;
		}
	}
	mutex_unlock(&vcu->vcu_share);
	return -1;
}

static int vcu_gce_get_inst_id(struct mtk_vcu *vcu, u64 gce_handle)
{
	int i;

	mutex_lock(&vcu->vcu_share);
	for (i = 0; i < VCODEC_INST_MAX; i++) {
		if (vcu->gce_info[i].user_hdl == gce_handle) {
			mutex_unlock(&vcu->vcu_share);
			return i;
		}
	}
	mutex_unlock(&vcu->vcu_share);
	return -1;
}

static void vcu_gce_clear_inst_id(struct mtk_vcu *vcu, void *ctx)
{
	int i;

	mutex_lock(&vcu->vcu_share);
	for (i = 0; i < VCODEC_INST_MAX; i++) {
		if (vcu->gce_info[i].v4l2_ctx == ctx) {
			vcu->gce_info[i].v4l2_ctx = NULL;
			vcu->gce_info[i].user_hdl = 0;
			atomic_set(&vcu->gce_info[i].flush_done, 0);
			atomic_set(&vcu->gce_info[i].flush_pending, 0);
			break;
		}
	}
	mutex_unlock(&vcu->vcu_share);
}

int vcu_set_codec_ctx(struct platform_device *pdev, void *codec_ctx,
		      struct vb2_buffer *src_vb, struct vb2_buffer *dst_vb,
		      unsigned long type)
{
	struct mtk_vcu *vcu = platform_get_drvdata(pdev);

	if (!vcu || type >= VCU_CODEC_MAX)
		return -EINVAL;
	vcu->curr_ctx[type] = codec_ctx;
	vcu->curr_src_vb[type] = src_vb;
	vcu->curr_dst_vb[type] = dst_vb;
	return 0;
}
EXPORT_SYMBOL_GPL(vcu_set_codec_ctx);

int vcu_clear_codec_ctx(struct platform_device *pdev, void *codec_ctx,
			unsigned long type)
{
	struct mtk_vcu *vcu = platform_get_drvdata(pdev);

	if (!vcu || type >= VCU_CODEC_MAX)
		return -EINVAL;
	mutex_lock(&vcu->vcu_gce_mutex[type]);
	vcu_gce_clear_inst_id(vcu, codec_ctx);
	vcu->curr_ctx[type] = NULL;
	vcu->curr_src_vb[type] = NULL;
	vcu->curr_dst_vb[type] = NULL;
	mutex_unlock(&vcu->vcu_gce_mutex[type]);
	return 0;
}
EXPORT_SYMBOL_GPL(vcu_clear_codec_ctx);

int vcu_set_log(const char *val)
{
	if (!g_vcu || !g_vcu->vdec_log_info || !val)
		return -EFAULT;
	strscpy(g_vcu->vdec_log_info->log_info, val, LOG_INFO_SIZE);
	atomic_set(&g_vcu->vdec_log_got, 1);
	wake_up(&g_vcu->vdec_log_get_wq);
	return 0;
}
EXPORT_SYMBOL_GPL(vcu_set_log);

/* ---------- GCE / CMDQ ---------- */

static int vcu_check_reg_base(struct mtk_vcu *vcu, u64 addr, u64 length)
{
	int i;

	if (addr >= MAP_PA_BASE_1GB)
		return -EINVAL;
	for (i = 0; i < VCU_MAP_HW_REG_NUM; i++) {
		if (vcu->map_base[i].len &&
		    addr >= vcu->map_base[i].base &&
		    addr + length <= vcu->map_base[i].base + vcu->map_base[i].len)
			return 0;
	}
	return -EINVAL;
}

static struct vcu_pa_pages *vcu_check_gce_pa_base(struct mtk_vcu_queue *q,
						  u64 addr, u64 length)
{
	struct vcu_pa_pages *tmp;

	list_for_each_entry(tmp, &q->pa_pages, list) {
		if (addr >= (u64)tmp->pa &&
		    addr + length <= (u64)tmp->pa + tmp->size)
			return tmp;
	}
	return NULL;
}

static void vcu_gce_cb_work(struct work_struct *work)
{
	struct gce_callback_data *cb = container_of(work, struct gce_callback_data, work);
	struct mtk_vcu *vcu = cb->vcu;
	unsigned int i = (cb->cmdq_buff.codec_type == VCU_VDEC) ? VCU_VDEC : VCU_VENC;
	unsigned int core_id = cb->cmdq_buff.core_id;
	int j = vcu_gce_get_inst_id(vcu, cb->cmdq_buff.gce_handle);

	if (j >= 0) {
		atomic_inc(&vcu->gce_info[j].flush_done);
		atomic_dec(&vcu->gce_info[j].flush_pending);
	}

	mutex_lock(&vcu->vcu_gce_mutex[i]);
	if (atomic_dec_and_test(&vcu->gce_job_cnt[i][core_id]) &&
	    j >= 0 && vcu->gce_info[j].v4l2_ctx && i == VCU_VENC) {
		mtk_vcu_venc_encode_unprepare(vcu->gce_info[j].v4l2_ctx,
					      core_id, &vcu->flags[i]);
		mtk_vcu_venc_unlock(vcu->gce_info[j].v4l2_ctx, core_id);
	}
	mutex_unlock(&vcu->vcu_gce_mutex[i]);

	wake_up(&vcu->gce_wq[i]);

	pm_runtime_mark_last_busy(cb->cl->chan->mbox->dev);
	pm_runtime_put_autosuspend(cb->cl->chan->mbox->dev);
	cmdq_pkt_destroy(cb->cl, &cb->pkt);
	kfree(cb);
}

static void vcu_gce_rx_callback(struct mbox_client *cl, void *mssg)
{
	struct cmdq_cb_data *data = mssg;
	struct gce_callback_data *cb, *tmp, *match = NULL;
	struct mtk_vcu *vcu = g_vcu;
	unsigned long flags;

	if (!vcu || !data || !data->pkt)
		return;

	spin_lock_irqsave(&vcu->gce_list_lock, flags);
	list_for_each_entry_safe(cb, tmp, &vcu->gce_inflight, node) {
		if (&cb->pkt == data->pkt) {
			list_del_init(&cb->node);
			match = cb;
			break;
		}
	}
	spin_unlock_irqrestore(&vcu->gce_list_lock, flags);

	if (match)
		queue_work(vcu->gce_wq_cb, &match->work);
}

static struct cmdq_client *vcu_cmdq_mbox_create(struct device *dev, int index)
{
	struct cmdq_client *client;

	client = kzalloc_obj(*client, GFP_KERNEL);
	if (!client)
		return ERR_PTR(-ENOMEM);
	client->client.dev = dev;
	client->client.tx_block = false;
	client->client.knows_txdone = true;
	client->client.rx_callback = vcu_gce_rx_callback;
	client->chan = mbox_request_channel(&client->client, index);
	if (IS_ERR(client->chan)) {
		int err = PTR_ERR(client->chan);

		kfree(client);
		return ERR_PTR(err);
	}
	return client;
}

static void vcu_cmdq_mbox_destroy(struct cmdq_client *client)
{
	if (!IS_ERR_OR_NULL(client)) {
		mbox_free_channel(client->chan);
		kfree(client);
	}
}

static void vcu_set_gce_cmd(struct cmdq_pkt *pkt, struct mtk_vcu *vcu,
			    struct mtk_vcu_queue *q, u8 cmd,
			    u64 addr, u64 data, u32 mask)
{
	switch (cmd) {
	case CMD_READ:
		if (!vcu_check_reg_base(vcu, addr, 4)) {
			cmdq_pkt_assign(pkt, CMDQ_THR_SPR_IDX0, CMDQ_ADDR_HIGH(addr));
			cmdq_pkt_read_s(pkt, CMDQ_THR_SPR_IDX0,
					CMDQ_ADDR_LOW(addr), CMDQ_THR_SPR_IDX1);
		}
		break;
	case CMD_WRITE:
		if (!vcu_check_reg_base(vcu, addr, 4)) {
			if (mask == U32_MAX)
				cmdq_pkt_write_pa(pkt, CMDQ_SUBSYS_INVALID,
						  (u32)(addr & ~0xffffULL),
						  (u16)(addr & 0xffffULL),
						  (u32)data);
			else
				cmdq_pkt_write_mask_pa(pkt, CMDQ_SUBSYS_INVALID,
						       (u32)(addr & ~0xffffULL),
						       (u16)(addr & 0xffffULL),
						       (u32)data, mask);
		}
		break;
	case CMD_POLL_REG:
		if (!vcu_check_reg_base(vcu, addr, 4))
			cmdq_pkt_poll_addr(pkt, (dma_addr_t)addr, (u32)data, mask);
		break;
	case CMD_WAIT_EVENT:
		if (data < GCE_EVENT_MAX && vcu->gce_codec_eid[data] >= 0)
			cmdq_pkt_wfe(pkt, (u16)vcu->gce_codec_eid[data], true);
		break;
	case CMD_MEM_MV:
		if ((!vcu_check_reg_base(vcu, addr, 4) ||
		     vcu_check_gce_pa_base(q, addr, 4)) &&
		    vcu_check_gce_pa_base(q, data, 4))
			cmdq_pkt_mem_move(pkt, (dma_addr_t)addr, (dma_addr_t)data);
		break;
	case CMD_POLL_ADDR:
		if (!vcu_check_reg_base(vcu, addr, 4) ||
		    vcu_check_gce_pa_base(q, addr, 4))
			cmdq_pkt_poll_addr(pkt, (dma_addr_t)addr, (u32)data, mask);
		break;
	default:
		break;
	}
}

static int vcu_gce_cmd_flush(struct mtk_vcu *vcu, struct mtk_vcu_queue *q,
			     unsigned long arg)
{
	struct gce_callback_data *cb;
	struct cmdq_client *cl;
	struct gce_cmds *cmds;
	unsigned int i, core_id, idx;
	unsigned long flags;
	int j, ret;

	cb = kzalloc_obj(*cb, GFP_KERNEL);
	if (!cb)
		return -ENOMEM;

	if (copy_from_user(&cb->cmdq_buff, (void __user *)arg,
			   sizeof(struct gce_cmdq_obj))) {
		kfree(cb);
		return -EFAULT;
	}

	i = (cb->cmdq_buff.codec_type == VCU_VDEC) ? VCU_VDEC : VCU_VENC;
	core_id = cb->cmdq_buff.core_id;
	if (i >= VCU_CODEC_MAX || core_id >= vcu->gce_th_num[i]) {
		kfree(cb);
		return -EINVAL;
	}
	if (!cb->cmdq_buff.cmds_user_ptr) {
		kfree(cb);
		return -EINVAL;
	}

	cmds = vcu->gce_cmds[i];
	if (copy_from_user(cmds, (void __user *)(uintptr_t)cb->cmdq_buff.cmds_user_ptr,
			   sizeof(struct gce_cmds))) {
		kfree(cb);
		return -EFAULT;
	}
	if (cmds->cmd_cnt > VCODEC_CMDQ_CMD_MAX)
		cmds->cmd_cnt = VCODEC_CMDQ_CMD_MAX;

	cl = (i == VCU_VDEC) ? vcu->clt_vdec[core_id] : vcu->clt_venc[core_id];
	if (IS_ERR_OR_NULL(cl)) {
		kfree(cb);
		return -ENODEV;
	}

	j = vcu_gce_get_inst_id(vcu, cb->cmdq_buff.gce_handle);
	if (j < 0)
		j = vcu_gce_set_inst_id(vcu, vcu->curr_ctx[i], cb->cmdq_buff.gce_handle);
	if (j < 0) {
		kfree(cb);
		return -ENOSPC;
	}

	mutex_lock(&vcu->vcu_gce_mutex[i]);
	if (i == VCU_VENC && vcu->gce_info[j].v4l2_ctx) {
		int lock = -1;

		while (lock != 0) {
			lock = mtk_vcu_venc_lock(vcu->gce_info[j].v4l2_ctx,
						 core_id, (bool)cb->cmdq_buff.secure);
			if (lock != 0) {
				mutex_unlock(&vcu->vcu_gce_mutex[i]);
				usleep_range(1000, 2000);
				mutex_lock(&vcu->vcu_gce_mutex[i]);
			}
		}
	}
	if (atomic_read(&vcu->gce_job_cnt[i][core_id]) == 0 &&
	    vcu->gce_info[j].v4l2_ctx && i == VCU_VENC)
		mtk_vcu_venc_encode_prepare(vcu->gce_info[j].v4l2_ctx,
					    core_id, &vcu->flags[i]);
	atomic_inc(&vcu->gce_job_cnt[i][core_id]);
	mutex_unlock(&vcu->vcu_gce_mutex[i]);

	ret = cmdq_pkt_create(cl, &cb->pkt, VCU_GCE_PKT_SIZE);
	if (ret < 0) {
		dev_err(vcu->dev, "[VCU] cmdq_pkt_create fail=%d\n", ret);
		goto err_unprepare;
	}

	for (idx = 0; idx < cmds->cmd_cnt; idx++) {
		vcu_set_gce_cmd(&cb->pkt, vcu, q, cmds->cmd[idx],
				cmds->addr[idx], cmds->data[idx],
				cmds->mask[idx]);
	}
	cmdq_pkt_eoc(&cb->pkt);
	cmdq_pkt_jump_rel(&cb->pkt, CMDQ_JUMP_PASS, cmdq_get_shift_pa(cl->chan));
	dma_sync_single_for_device(cl->chan->mbox->dev, cb->pkt.pa_base,
				   cb->pkt.cmd_buf_size, DMA_TO_DEVICE);

	ret = pm_runtime_resume_and_get(cl->chan->mbox->dev);
	if (ret < 0) {
		dev_err(vcu->dev, "[VCU] gce pm_runtime_resume_and_get fail=%d\n", ret);
		cmdq_pkt_destroy(cl, &cb->pkt);
		goto err_unprepare;
	}

	INIT_WORK(&cb->work, vcu_gce_cb_work);
	cb->vcu = vcu;
	cb->cl = cl;
	cb->vcu_queue = q;
	spin_lock_irqsave(&vcu->gce_list_lock, flags);
	list_add_tail(&cb->node, &vcu->gce_inflight);
	spin_unlock_irqrestore(&vcu->gce_list_lock, flags);

	atomic_inc(&vcu->gce_info[j].flush_pending);
	ret = mbox_send_message(cl->chan, &cb->pkt);
	if (ret < 0) {
		dev_err(vcu->dev, "[VCU] mbox_send_message codec=%u fail=%d\n", i, ret);
		atomic_dec(&vcu->gce_info[j].flush_pending);
		spin_lock_irqsave(&vcu->gce_list_lock, flags);
		list_del_init(&cb->node);
		spin_unlock_irqrestore(&vcu->gce_list_lock, flags);
		pm_runtime_mark_last_busy(cl->chan->mbox->dev);
		pm_runtime_put_autosuspend(cl->chan->mbox->dev);
		cmdq_pkt_destroy(cl, &cb->pkt);
		goto err_unprepare;
	}
	mbox_client_txdone(cl->chan, 0);
	return 0;

err_unprepare:
	mutex_lock(&vcu->vcu_gce_mutex[i]);
	if (atomic_dec_and_test(&vcu->gce_job_cnt[i][core_id]) &&
	    vcu->gce_info[j].v4l2_ctx && i == VCU_VENC) {
		mtk_vcu_venc_encode_unprepare(vcu->gce_info[j].v4l2_ctx,
					      core_id, &vcu->flags[i]);
		mtk_vcu_venc_unlock(vcu->gce_info[j].v4l2_ctx, core_id);
	}
	mutex_unlock(&vcu->vcu_gce_mutex[i]);
	kfree(cb);
	return ret;
}

static int vcu_wait_gce_callback(struct mtk_vcu *vcu, unsigned long arg)
{
	struct gce_obj obj;
	unsigned int i;
	int j, ret;

	if (copy_from_user(&obj, (void __user *)arg, sizeof(obj)))
		return -EFAULT;
	i = (obj.codec_type == VCU_VDEC) ? VCU_VDEC : VCU_VENC;
	j = vcu_gce_get_inst_id(vcu, obj.gce_handle);
	if (j < 0)
		return -EINVAL;

	ret = wait_event_interruptible(vcu->gce_wq[i],
				       atomic_read(&vcu->gce_info[j].flush_done) > 0);
	if (ret)
		return ret;
	atomic_dec(&vcu->gce_info[j].flush_done);
	return 0;
}

/* ---------- Character device fops ---------- */

static int mtk_vcu_open(struct inode *inode, struct file *file)
{
	struct mtk_vcu *vcu = g_vcu;
	struct mtk_vcu_queue *q;

	if (!vcu || IS_ERR_OR_NULL(vcu->clt_vdec[0]))
		return -ENODEV;

	if (strcmp(current->comm, "vpud") == 0) {
		mutex_lock(&vcu->vpud_file_mutex);
		if (vcu->vcud_task && current->tgid != vcu->vcud_task->tgid) {
			mutex_unlock(&vcu->vpud_file_mutex);
			return -EACCES;
		}
		vcu->vcud_task = current->group_leader;
		mutex_unlock(&vcu->vpud_file_mutex);
	}

	q = mtk_vcu_mem_init(vcu->dev, vcu->clt_vdec[0]->chan->mbox->dev);
	if (!q)
		return -ENOMEM;
	q->vcu = vcu;
	file->private_data = q;

	vcu->vpud_killed.count = 0;
	vcu->open_cnt++;
	vcu->abort = false;
	dev_info(vcu->dev, "[VCU] opened by %s (pid=%d open_cnt=%d)\n",
		 current->comm, current->tgid, vcu->open_cnt);
	return 0;
}

static int mtk_vcu_release(struct inode *inode, struct file *file)
{
	struct mtk_vcu_queue *q = file->private_data;
	struct mtk_vcu *vcu = q ? q->vcu : g_vcu;

	if (q)
		mtk_vcu_mem_release(q);
	if (!vcu)
		return 0;

	vcu->open_cnt--;
	dev_info(vcu->dev, "[VCU] closed by %s (pid=%d open_cnt=%d)\n",
		 current->comm, current->tgid, vcu->open_cnt);
	if (vcu->open_cnt <= 0) {
		vcu->open_cnt = 0;
		vcu->abort = true;
		vcu->run.signaled = 0;
		mutex_lock(&vcu->vpud_file_mutex);
		vcu->vcud_task = NULL;
		mutex_unlock(&vcu->vpud_file_mutex);
		up(&vcu->vpud_killed);
		up(&vcu->vpud_killed);
		if (vcu->curr_ctx[VCU_VDEC])
			mtk_vcu_vdec_check_release_lock(vcu->curr_ctx[VCU_VDEC]);
		vcu_release_all_tokens(vcu);
	}
	return 0;
}

static void mtk_vcu_buf_vm_close(struct vm_area_struct *vma)
{
	struct file *file = vma->vm_file;
	struct mtk_vcu_queue *q = file ? file->private_data : NULL;

	if (q)
		mtk_vcu_buffer_ref_dec(q, vma->vm_private_data);
}

static const struct vm_operations_struct mtk_vcu_buf_vm_ops = {
	.close = mtk_vcu_buf_vm_close,
};

static int mtk_vcu_mmap(struct file *file, struct vm_area_struct *vma)
{
	struct mtk_vcu_queue *q = file->private_data;
	struct mtk_vcu *vcu = q->vcu;
	unsigned long length = vma->vm_end - vma->vm_start;
	unsigned long pa_start = vma->vm_pgoff << PAGE_SHIFT;
	unsigned long pa_start_base = pa_start;
	unsigned long pa_end = pa_start + length;

	if (q->map_buf_pa >= MAP_SHMEM_PA_BASE) {
		struct vcu_pa_pages *page;

		q->map_buf_pa = 0;
		page = vcu_check_gce_pa_base(q, pa_start, length);
		if (!page)
			return -EINVAL;
		vma->vm_pgoff = pa_start >> PAGE_SHIFT;
		vma->vm_page_prot = pgprot_writecombine(vma->vm_page_prot);
		return remap_pfn_range(vma, vma->vm_start, vma->vm_pgoff,
				       length, vma->vm_page_prot);
	}

	if (pa_start < MAP_PA_BASE_1GB) {
		if (vcu_check_reg_base(vcu, pa_start, length))
			return -EINVAL;
		vma->vm_pgoff = pa_start >> PAGE_SHIFT;
		vma->vm_page_prot = pgprot_noncached(vma->vm_page_prot);
		return remap_pfn_range(vma, vma->vm_start, vma->vm_pgoff,
				       length, vma->vm_page_prot);
	}

	if (pa_start >= MAP_SHMEM_ALLOC_BASE && pa_end <= MAP_SHMEM_ALLOC_END) {
		vma->vm_pgoff = vcu->extmem.d_pa >> PAGE_SHIFT;
		return remap_pfn_range(vma, vma->vm_start, vma->vm_pgoff,
				       length, vma->vm_page_prot);
	}

	if (pa_start >= MAP_SHMEM_COMMIT_BASE && pa_end <= MAP_SHMEM_COMMIT_END) {
		vcu->extmem.d_vma = vma->vm_start;
		vma->vm_pgoff = vcu->extmem.d_pa >> PAGE_SHIFT;
		return remap_pfn_range(vma, vma->vm_start, vma->vm_pgoff,
				       length, vma->vm_page_prot);
	}

	if (pa_start_base >= MAP_SHMEM_MM_BASE && pa_start_base < MAP_SHMEM_PA_BASE) {
		unsigned long start = vma->vm_start;
		unsigned long pos = 0;
		struct mem_obj mobj;
		void *handle;

		if (pa_start_base >= MAP_SHMEM_MM_CACHEABLE_BASE)
			pa_start -= MAP_SHMEM_MM_CACHEABLE_BASE;
		else
			pa_start -= MAP_SHMEM_MM_BASE;

		mobj.iova = vcu->iommu_padding ? (pa_start | 0x100000000ULL) : pa_start;
		mobj.len = length;
		{
			struct vb2_buffer *src_vb = NULL, *dst_vb = NULL;

			if (strcmp(current->comm, "vdec_srv") == 0) {
				src_vb = vcu->curr_src_vb[VCU_VDEC];
				dst_vb = vcu->curr_dst_vb[VCU_VDEC];
			} else if (strcmp(current->comm, "venc_srv") == 0) {
				src_vb = vcu->curr_src_vb[VCU_VENC];
				dst_vb = vcu->curr_dst_vb[VCU_VENC];
			}
			handle = mtk_vcu_set_buffer(q, &mobj, src_vb, dst_vb);
		}
		if (!IS_ERR_OR_NULL(handle)) {
			vma->vm_ops = &mtk_vcu_buf_vm_ops;
			vma->vm_private_data = handle;
			vma->vm_file = file;
		}
		if (pa_start_base < MAP_SHMEM_MM_CACHEABLE_BASE)
			vma->vm_page_prot = pgprot_writecombine(vma->vm_page_prot);

		while (length > 0) {
			u64 iova = vcu->iommu_padding ?
				   ((pa_start + pos) | 0x100000000ULL) :
				   (pa_start + pos);
			phys_addr_t pa = iommu_iova_to_phys(vcu->io_domain, iova);

			if (!pa) {
				dev_err(vcu->dev,
					"[VCU] mmap iommu_iova_to_phys fail iova=0x%llx comm=%s\n",
					iova, current->comm);
				return -EINVAL;
			}
			if (remap_pfn_range(vma, start, pa >> PAGE_SHIFT,
					    PAGE_SIZE, vma->vm_page_prot))
				return -EAGAIN;
			start += PAGE_SIZE;
			pos += PAGE_SIZE;
			length = (length > PAGE_SIZE) ? (length - PAGE_SIZE) : 0;
		}
		return 0;
	}

	dev_err(vcu->dev, "[VCU] mmap invalid pa_start=0x%lx len=0x%lx comm=%s\n",
		pa_start_base, vma->vm_end - vma->vm_start, current->comm);
	return -EINVAL;
}

static long mtk_vcu_unlocked_ioctl(struct file *file, unsigned int cmd,
				   unsigned long arg)
{
	struct mtk_vcu_queue *q = file->private_data;
	struct mtk_vcu *vcu = q->vcu;
	struct share_obj s_obj;
	struct mem_obj m_obj;
	struct vcu_dmabuf_iova d_obj;
	void *priv;
	int ret;

	switch (cmd) {
	case VCU_SET_OBJECT:
		if (copy_from_user(&s_obj, (void __user *)arg, sizeof(s_obj)))
			return -EFAULT;
		if (s_obj.id < 0 || s_obj.id >= IPI_MAX)
			return -EINVAL;
		vcu_ipi_handler(vcu, &s_obj);
		if (copy_to_user((void __user *)arg, &s_obj, sizeof(s_obj)))
			return -EFAULT;
		return 0;
	case VCU_GET_OBJECT:
		return vcu_ipi_get(vcu, arg);
	case VCU_GET_LOG_OBJECT:
		return vcu_log_get(vcu, arg);
	case VCU_MVA_ALLOCATION:
	case VCU_PA_ALLOCATION:
		if (copy_from_user(&m_obj, (void __user *)arg, sizeof(m_obj)))
			return -EFAULT;
		priv = (cmd == VCU_MVA_ALLOCATION) ?
		       mtk_vcu_get_buffer(q, &m_obj) :
		       mtk_vcu_get_page(q, &m_obj);
		if (IS_ERR_OR_NULL(priv)) {
			m_obj.va = (u64)-1;
			m_obj.pa = (u64)-1;
			m_obj.iova = (u64)-1;
			if (copy_to_user((void __user *)arg, &m_obj, sizeof(m_obj)))
				return -EFAULT;
			return IS_ERR(priv) ? PTR_ERR(priv) : -ENOMEM;
		}
		if (copy_to_user((void __user *)arg, &m_obj, sizeof(m_obj)))
			return -EFAULT;
		if (cmd == VCU_PA_ALLOCATION)
			q->map_buf_pa = m_obj.pa + MAP_SHMEM_PA_BASE;
		return 0;
	case VCU_MVA_FREE:
	case VCU_PA_FREE:
		if (copy_from_user(&m_obj, (void __user *)arg, sizeof(m_obj)))
			return -EFAULT;
		if (cmd == VCU_MVA_FREE) {
			if (vcu->iommu_padding)
				m_obj.iova |= 0x100000000ULL;
			ret = mtk_vcu_free_buffer(q, &m_obj);
		} else {
			ret = mtk_vcu_free_page(q, &m_obj);
		}
		if (ret)
			return ret;
		m_obj.va = 0;
		m_obj.pa = 0;
		m_obj.iova = 0;
		return copy_to_user((void __user *)arg, &m_obj, sizeof(m_obj)) ?
		       -EFAULT : 0;
	case VCU_CACHE_FLUSH_ALL:
		return vcu_buffer_flush_all(vcu->dev, q);
	case VCU_CACHE_FLUSH_BUFF:
	case VCU_CACHE_INVALIDATE_BUFF:
		if (copy_from_user(&m_obj, (void __user *)arg, sizeof(m_obj)))
			return -EFAULT;
		if (vcu->iommu_padding)
			m_obj.iova |= 0x100000000ULL;
		ret = vcu_buffer_cache_sync(vcu->dev, q,
					    (dma_addr_t)m_obj.iova,
					    (size_t)m_obj.len,
					    (cmd == VCU_CACHE_FLUSH_BUFF) ?
					    DMA_TO_DEVICE : DMA_FROM_DEVICE);
		if (ret)
			return ret;
		return copy_to_user((void __user *)arg, &m_obj, sizeof(m_obj)) ?
		       -EFAULT : 0;
	case VCU_GCE_SET_CMD_FLUSH:
		return vcu_gce_cmd_flush(vcu, q, arg);
	case VCU_GCE_WAIT_CALLBACK:
		return vcu_wait_gce_callback(vcu, arg);
	case VCU_SET_MMAP_TYPE:
		return 0;
	case VCU_DMABUF_GET_IOVA:
		if (copy_from_user(&d_obj, (void __user *)arg, sizeof(d_obj)))
			return -EFAULT;
		ret = vcu_ioctl_dmabuf_get_iova(vcu, &d_obj);
		if (ret) {
			dev_err(vcu->dev, "[VCU] DMABUF_GET_IOVA fd=%d fail=%d\n",
				d_obj.fd, ret);
			return ret;
		}
		return copy_to_user((void __user *)arg, &d_obj, sizeof(d_obj)) ?
		       -EFAULT : 0;
	case VCU_DMABUF_EXPORT_FD:
		if (copy_from_user(&d_obj, (void __user *)arg, sizeof(d_obj)))
			return -EFAULT;
		ret = vcu_ioctl_dmabuf_export_fd(vcu, &d_obj);
		if (ret) {
			dev_err(vcu->dev, "[VCU] DMABUF_EXPORT_FD fd=%d fail=%d\n",
				d_obj.fd, ret);
			return ret;
		}
		return copy_to_user((void __user *)arg, &d_obj, sizeof(d_obj)) ?
		       -EFAULT : 0;
	case VCU_DMABUF_ALLOC:
		if (copy_from_user(&d_obj, (void __user *)arg, sizeof(d_obj)))
			return -EFAULT;
		ret = vcu_ioctl_dmabuf_alloc(vcu, &d_obj);
		if (ret) {
			dev_err(vcu->dev, "[VCU] DMABUF_ALLOC len=%llu fail=%d\n",
				d_obj.len, ret);
			return ret;
		}
		return copy_to_user((void __user *)arg, &d_obj, sizeof(d_obj)) ?
		       -EFAULT : 0;
	case VCU_DMABUF_CACHE_SYNC:
		if (copy_from_user(&d_obj, (void __user *)arg, sizeof(d_obj)))
			return -EFAULT;
		return vcu_ioctl_dmabuf_cache_sync(vcu, &d_obj);
	case VCU_DMABUF_FREE:
		if (copy_from_user(&d_obj, (void __user *)arg, sizeof(d_obj)))
			return -EFAULT;
		vcu_free_owned_dmabuf_token(vcu, d_obj.fd);
		return 0;
	default:
		dev_warn(vcu->dev, "[VCU] unknown ioctl 0x%x comm=%s\n",
			 cmd, current->comm);
		return -ENOTTY;
	}
}

#if IS_ENABLED(CONFIG_COMPAT)
static long mtk_vcu_compat_ioctl(struct file *file, unsigned int cmd,
				 unsigned long arg)
{
	/* All structs (share_obj, mem_obj, gce_cmdq_obj, gce_obj,
	 * vcu_dmabuf_iova) have identical field offsets/sizes on
	 * 32-bit ARM EABI (8-byte aligned u64) and 64-bit ARM64.
	 */
	return mtk_vcu_unlocked_ioctl(file, cmd, (unsigned long)compat_ptr(arg));
}
#endif

static const struct file_operations vcu_fops = {
	.owner = THIS_MODULE,
	.open = mtk_vcu_open,
	.release = mtk_vcu_release,
	.mmap = mtk_vcu_mmap,
	.unlocked_ioctl = mtk_vcu_unlocked_ioctl,
#if IS_ENABLED(CONFIG_COMPAT)
	.compat_ioctl = mtk_vcu_compat_ioctl,
#endif
};

/* ---------- PM ---------- */

static int mtk_vcu_suspend_notifier(struct notifier_block *nb,
				    unsigned long action, void *data)
{
	struct mtk_vcu *vcu = container_of(nb, struct mtk_vcu, pm_nb);

	if (action == PM_SUSPEND_PREPARE)
		vcu->is_entering_suspend = true;
	else if (action == PM_POST_SUSPEND)
		vcu->is_entering_suspend = false;
	return NOTIFY_OK;
}

static int mtk_vcu_suspend(struct device *dev)
{
	struct mtk_vcu *vcu = dev_get_drvdata(dev);

	if (atomic_read(&vcu->gce_job_cnt[VCU_VDEC][0]) > 0 ||
	    atomic_read(&vcu->gce_job_cnt[VCU_VENC][0]) > 0)
		return -EBUSY;
	return 0;
}

static int mtk_vcu_resume(struct device *dev)
{
	return 0;
}

static const struct dev_pm_ops mtk_vcu_pm_ops = {
	.suspend = mtk_vcu_suspend,
	.resume = mtk_vcu_resume,
};

/* ---------- GCE event DT parser ---------- */

static void vcu_parse_gce_events(struct mtk_vcu *vcu, struct device_node *np)
{
	static const struct {
		const char *name;
		int id;
	} map[] = {
		{ "vdec_pic_start", VDEC_EVENT_0 },
		{ "vdec_decode_done", VDEC_EVENT_1 },
		{ "vdec_pause", VDEC_EVENT_2 },
		{ "vdec_dec_error", VDEC_EVENT_3 },
		{ "vdec_mc_busy_overflow_timeout", VDEC_EVENT_4 },
		{ "vdec_all_dram_req_done", VDEC_EVENT_5 },
		{ "vdec_ini_fetch_rdy", VDEC_EVENT_6 },
		{ "vdec_process_flag", VDEC_EVENT_7 },
		{ "vdec_search_start_code_done", VDEC_EVENT_8 },
		{ "vdec_ref_reorder_done", VDEC_EVENT_9 },
		{ "vdec_wp_tble_done", VDEC_EVENT_10 },
		{ "vdec_count_sram_clr_done", VDEC_EVENT_11 },
		{ "vdec_gce_cnt_op_threshold", VDEC_EVENT_15 },
		{ "venc_eof", VENC_EOF },
		{ "venc_cmdq_pause_done", VENC_CMDQ_PAUSE_DONE },
		{ "venc_mb_done", VENC_MB_DONE },
		{ "venc_128B_cnt_done", VENC_128BYTE_CNT_DONE },
		{ "venc_sps_done", VENC_SPS_DONE },
		{ "venc_pps_done", VENC_PPS_DONE },
	};
	int i;

	for (i = 0; i < GCE_EVENT_MAX; i++)
		vcu->gce_codec_eid[i] = -1;

	for (i = 0; i < ARRAY_SIZE(map); i++) {
		int idx = of_property_match_string(np, "gce-event-names",
						   map[i].name);
		u32 val = 0;

		if (idx >= 0 && !of_property_read_u32_index(np, "gce-events",
							    idx, &val))
			vcu->gce_codec_eid[map[i].id] = (int)val;
	}
}

/* ---------- Probe / Remove ---------- */

static int mtk_vcu_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mtk_vcu *vcu;
	struct resource *res;
	int i, ret;

	vcu = devm_kzalloc(dev, sizeof(*vcu), GFP_KERNEL);
	if (!vcu)
		return -ENOMEM;

	vcu->dev = dev;
	vcu->io_domain = iommu_get_domain_for_dev(dev);
	if (!vcu->io_domain)
		return dev_err_probe(dev, -EPROBE_DEFER, "waiting for iommu domain\n");

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(34));
	if (ret) {
		ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
		if (ret)
			return ret;
		vcu->iommu_padding = false;
	} else {
		vcu->iommu_padding = true;
	}

	of_property_read_u32(dev->of_node, "mediatek,vcuid", &vcu->vcuid);
	if (of_property_read_string(dev->of_node, "mediatek,vcuname", &vcu->vcuname))
		vcu->vcuname = VCU_DEVNAME;

	for (i = 0; i < VCU_MAP_HW_REG_NUM; i++) {
		res = platform_get_resource(pdev, IORESOURCE_MEM, i);
		if (!res)
			break;
		vcu->map_base[i].base = res->start;
		vcu->map_base[i].len = resource_size(res);
	}

	vcu->vdec_log_info = devm_kzalloc(dev, sizeof(*vcu->vdec_log_info), GFP_KERNEL);
	if (!vcu->vdec_log_info)
		return -ENOMEM;

	for (i = 0; i < VCU_CODEC_MAX; i++) {
		mutex_init(&vcu->vcu_mutex[i]);
		mutex_init(&vcu->vcu_gce_mutex[i]);
		mutex_init(&vcu->ctx_ipi_binding[i]);
		init_waitqueue_head(&vcu->ack_wq[i]);
		init_waitqueue_head(&vcu->get_wq[i]);
		init_waitqueue_head(&vcu->gce_wq[i]);
		atomic_set(&vcu->ipi_got[i], 0);
		atomic_set(&vcu->ipi_done[i], 1);
		atomic_set(&vcu->gce_job_cnt[i][0], 0);
		atomic_set(&vcu->gce_job_cnt[i][1], 0);
		vcu->gce_cmds[i] = devm_kzalloc(dev, sizeof(struct gce_cmds), GFP_KERNEL);
		if (!vcu->gce_cmds[i])
			return -ENOMEM;
	}
	mutex_init(&vcu->vcu_share);
	mutex_init(&vcu->vpud_file_mutex);
	mutex_init(&vcu->token_lock);
	init_waitqueue_head(&vcu->vdec_log_get_wq);
	atomic_set(&vcu->vdec_log_got, 0);
	sema_init(&vcu->vpud_killed, 1);
	spin_lock_init(&vcu->gce_list_lock);
	INIT_LIST_HEAD(&vcu->gce_inflight);

	vcu->gce_wq_cb = alloc_ordered_workqueue("mtk_vcu_gce", WQ_HIGHPRI);
	if (!vcu->gce_wq_cb)
		return -ENOMEM;

	vcu->extmem.d_va = kzalloc(VCU_SHMEM_SIZE, GFP_KERNEL);
	if (!vcu->extmem.d_va) {
		ret = -ENOMEM;
		goto err_wq;
	}
	vcu->extmem.d_pa = virt_to_phys(vcu->extmem.d_va);
	vcu->extmem.d_len = VCU_SHMEM_SIZE;

	if (of_property_read_u32(dev->of_node, "mediatek,dec_gce_th_num",
				 &vcu->gce_th_num[VCU_VDEC]) ||
	    vcu->gce_th_num[VCU_VDEC] > GCE_THNUM_MAX)
		vcu->gce_th_num[VCU_VDEC] = 1;
	if (of_property_read_u32(dev->of_node, "mediatek,enc_gce_th_num",
				 &vcu->gce_th_num[VCU_VENC]) ||
	    vcu->gce_th_num[VCU_VENC] > GCE_THNUM_MAX)
		vcu->gce_th_num[VCU_VENC] = 1;

	for (i = 0; i < vcu->gce_th_num[VCU_VDEC]; i++) {
		vcu->clt_vdec[i] = vcu_cmdq_mbox_create(dev, i);
		if (IS_ERR(vcu->clt_vdec[i])) {
			ret = dev_err_probe(dev, PTR_ERR(vcu->clt_vdec[i]),
					    "failed to request vdec gce chan %d\n", i);
			goto err_gce;
		}
	}
	for (i = 0; i < vcu->gce_th_num[VCU_VENC]; i++) {
		vcu->clt_venc[i] = vcu_cmdq_mbox_create(dev, i + vcu->gce_th_num[VCU_VDEC]);
		if (IS_ERR(vcu->clt_venc[i])) {
			ret = dev_err_probe(dev, PTR_ERR(vcu->clt_venc[i]),
					    "failed to request venc gce chan %d\n", i);
			goto err_gce;
		}
	}
	vcu_parse_gce_events(vcu, dev->of_node);

	platform_set_drvdata(pdev, vcu);
	g_vcu = vcu;

	ret = vcu_ipi_register(pdev, IPI_VCU_INIT, vcu_init_ipi_handler,
			       "vcu_init", vcu);
	if (ret)
		goto err_gce;

	ret = alloc_chrdev_region(&vcu->vcu_devno, 0, 1, vcu->vcuname);
	if (ret < 0)
		goto err_gce;

	vcu->vcu_cdev = cdev_alloc();
	if (!vcu->vcu_cdev) {
		ret = -ENOMEM;
		goto err_chrdev;
	}
	vcu->vcu_cdev->owner = THIS_MODULE;
	vcu->vcu_cdev->ops = &vcu_fops;
	ret = cdev_add(vcu->vcu_cdev, vcu->vcu_devno, 1);
	if (ret < 0)
		goto err_cdev;

	vcu->vcu_class = class_create(vcu->vcuname);
	if (IS_ERR(vcu->vcu_class)) {
		ret = PTR_ERR(vcu->vcu_class);
		goto err_cdev;
	}
	vcu->vcu_device = device_create(vcu->vcu_class, NULL, vcu->vcu_devno,
					NULL, "%s", vcu->vcuname);
	if (IS_ERR(vcu->vcu_device)) {
		ret = PTR_ERR(vcu->vcu_device);
		goto err_class;
	}

	vcu->pm_nb.notifier_call = mtk_vcu_suspend_notifier;
	register_pm_notifier(&vcu->pm_nb);
	dev_info(dev, "[VCU] MT6853 VCU ready (/dev/%s, iommu_padding=%d)\n",
		 vcu->vcuname, vcu->iommu_padding);
	return 0;

err_class:
	class_destroy(vcu->vcu_class);
err_cdev:
	cdev_del(vcu->vcu_cdev);
err_chrdev:
	unregister_chrdev_region(vcu->vcu_devno, 1);
err_gce:
	for (i = 0; i < GCE_THNUM_MAX; i++) {
		vcu_cmdq_mbox_destroy(vcu->clt_vdec[i]);
		vcu_cmdq_mbox_destroy(vcu->clt_venc[i]);
	}
	kfree(vcu->extmem.d_va);
	g_vcu = NULL;
err_wq:
	destroy_workqueue(vcu->gce_wq_cb);
	return ret;
}

static void mtk_vcu_remove(struct platform_device *pdev)
{
	struct mtk_vcu *vcu = platform_get_drvdata(pdev);
	int i;

	unregister_pm_notifier(&vcu->pm_nb);
	device_destroy(vcu->vcu_class, vcu->vcu_devno);
	class_destroy(vcu->vcu_class);
	cdev_del(vcu->vcu_cdev);
	unregister_chrdev_region(vcu->vcu_devno, 1);
	vcu_release_all_tokens(vcu);
	for (i = 0; i < GCE_THNUM_MAX; i++) {
		vcu_cmdq_mbox_destroy(vcu->clt_vdec[i]);
		vcu_cmdq_mbox_destroy(vcu->clt_venc[i]);
	}
	destroy_workqueue(vcu->gce_wq_cb);
	kfree(vcu->extmem.d_va);
	g_vcu = NULL;
}

static const struct of_device_id mtk_vcu_match[] = {
	{ .compatible = "mediatek,mt6853-vcu" },
	{ .compatible = "mediatek-vcu" },
	{ }
};
MODULE_DEVICE_TABLE(of, mtk_vcu_match);

static struct platform_driver mtk_vcu_driver = {
	.probe = mtk_vcu_probe,
	.remove = mtk_vcu_remove,
	.driver = {
		.name = "mtk_vcu",
		.pm = &mtk_vcu_pm_ops,
		.of_match_table = mtk_vcu_match,
	},
};
module_platform_driver(mtk_vcu_driver);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("MediaTek MT6853 VCU bridge for Linux 7.3");
