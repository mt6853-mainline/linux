// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6853/MT6631 CONNSYS GPS STP and EMI character device driver.
 *
 * Exposes /dev/stpgps (STP task 2 + WMT GPS ioctls) and /dev/gps_emi
 * (shared CONNSYS EMI window at consys_mem + 0x310000, 0xF0000 bytes)
 * backed by the shared BTIF/STP transport in btmtkuart.c and mtk-consys.c.
 */

#include <linux/cdev.h>
#include <linux/device.h>
#include <linux/fs.h>
#include <linux/io.h>
#include <linux/kfifo.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pm_wakeup.h>
#include <linux/poll.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/soc/mediatek/mtk-consys.h>
#include <linux/soc/mediatek/mtk-stp.h>
#include <linux/spinlock.h>
#include <linux/uaccess.h>
#include <linux/wait.h>

#define STPGPS_DEVNAME			"stpgps"
#define GPSEMI_DEVNAME			"gps_emi"

/* /dev/stpgps ioctls (matching stock MTK stp_chrdev_gps.c ABI) */
#define COMBO_IOC_GPS_HWVER		6
#define COMBO_IOC_GPS_IC_HW_VERSION	7
#define COMBO_IOC_GPS_IC_FW_VERSION	8
#define COMBO_IOC_D1_EFUSE_GET		9
#define COMBO_IOC_RTC_FLAG		10
#define COMBO_IOC_CO_CLOCK_FLAG		11
#define COMBO_IOC_TRIGGER_WMT_ASSERT	12
#define COMBO_IOC_WMT_STATUS		13
#define COMBO_IOC_TAKE_GPS_WAKELOCK	14
#define COMBO_IOC_GIVE_GPS_WAKELOCK	15
#define COMBO_IOC_GET_GPS_LNA_PIN	16
#define COMBO_IOC_GPS_FWCTL		17
#define COMBO_IOC_GPS_HW_SUSPEND	18
#define COMBO_IOC_GPS_HW_RESUME		19
#define COMBO_IOC_GPS_LISTEN_RST_EVT	20
#define COMBO_IOC_GPS_GET_MD_STATUS	21

#define GPS_FWCTL_OPCODE_ENTER_STOP_MODE	4
#define GPS_FWCTL_OPCODE_EXIT_STOP_MODE		5
#define GPS_FWCTL_BUF_MAX			128

struct gps_fwctl_data {
	u32 size;
	u32 tx_len;
	u32 rx_max;
	u32 pad;
	u64 p_tx_buf;
	u64 p_rx_buf;
	u64 p_rx_len;
	u64 p_reserved;
};

/* /dev/gps_emi ioctls (matching stock MTK gps_emi.c ABI) */
#define IOCTL_EMI_MEMORY_INIT		1
#define IOCTL_MNL_NVRAM_FILE_TO_MEM	2
#define IOCTL_MNL_NVRAM_MEM_TO_FILE	3
#define IOCTL_ADC_CAPTURE_ADDR_GET	4

/* MT6853 CONNSYS shared EMI slice for GPS (stock gps_emi.c) */
#define GPS_EMI_OFFSET			0x310000
#define GPS_EMI_SIZE			0x0f0000
#define GPS_ADC_CAPTURE_BUFF_SIZE	0x050000

#define STPGPS_RX_FIFO_SIZE		SZ_16K
#define STPGPS_RD_BUF_MAX		4096
#define STPGPS_WR_BUF_MAX		2048

struct mtk_stpgps_state {
	dev_t devno;
	struct cdev cdev;
	struct class *cls;
	struct device *dev;

	dev_t emi_devno;
	struct cdev emi_cdev;
	struct class *emi_cls;
	struct device *emi_dev;

	struct mutex open_lock;
	struct mutex rd_lock;
	struct mutex wr_lock;
	struct mutex fwctl_lock;
	struct mutex emi_lock;

	spinlock_t rx_lock;
	DECLARE_KFIFO(rx_fifo, u8, STPGPS_RX_FIFO_SIZE);
	wait_queue_head_t rx_wq;
	wait_queue_head_t rst_wq;

	u8 rd_buf[STPGPS_RD_BUF_MAX];
	u8 wr_buf[STPGPS_WR_BUF_MAX];

	unsigned int open_count;
	bool gps_opened;
	bool gps_suspended;
	bool rst_or_close;

	struct wakeup_source *gps_ws;

	phys_addr_t emi_pa;
	void __iomem *emi_va;
};

static struct mtk_stpgps_state *g_gps;

static char *mtk_gps_devnode(const struct device *dev, umode_t *mode)
{
	if (mode)
		*mode = 0660;
	return NULL;
}

static void stpgps_rx_callback(const u8 *data, size_t len, void *priv)
{
	struct mtk_stpgps_state *st = priv;
	unsigned long flags;
	unsigned int copied;

	if (!st || !data || !len)
		return;

	spin_lock_irqsave(&st->rx_lock, flags);
	copied = kfifo_in(&st->rx_fifo, data, len);
	spin_unlock_irqrestore(&st->rx_lock, flags);

	if (copied < len)
		pr_warn_ratelimited("mtk_stpgps: RX fifo overflow (dropped %zu bytes)\n",
				    len - copied);

	wake_up_interruptible(&st->rx_wq);
}

static int stpgps_open(struct inode *inode, struct file *filp)
{
	struct mtk_stpgps_state *st = g_gps;
	unsigned long flags;
	int ret = 0;

	if (!st)
		return -ENODEV;

	mutex_lock(&st->open_lock);

	if (!mtk_stp_is_ready()) {
		ret = -ENODEV;
		goto out;
	}

	if (st->open_count == 0) {
		spin_lock_irqsave(&st->rx_lock, flags);
		kfifo_reset(&st->rx_fifo);
		spin_unlock_irqrestore(&st->rx_lock, flags);

		WRITE_ONCE(st->rst_or_close, false);

		/* Register RX handler before enabling GPS so no early frame is lost. */
		ret = mtk_stp_gps_register_rx_cb(stpgps_rx_callback, st);
		if (ret < 0)
			goto out;

		ret = mtk_stp_gps_power_ctrl(true);
		if (ret < 0) {
			mtk_stp_gps_register_rx_cb(NULL, NULL);
			goto out;
		}

		WRITE_ONCE(st->gps_opened, true);
		st->gps_suspended = false;
		if (st->gps_ws)
			__pm_stay_awake(st->gps_ws);
	}

	st->open_count++;
	filp->private_data = st;
	nonseekable_open(inode, filp);

out:
	mutex_unlock(&st->open_lock);
	return ret;
}

static int stpgps_release(struct inode *inode, struct file *filp)
{
	struct mtk_stpgps_state *st = filp->private_data;

	if (!st)
		return 0;

	mutex_lock(&st->open_lock);

	if (st->open_count > 0 && --st->open_count == 0) {
		WRITE_ONCE(st->gps_opened, false);
		st->gps_suspended = false;
		WRITE_ONCE(st->rst_or_close, true);
		wake_up_interruptible(&st->rst_wq);
		wake_up_interruptible(&st->rx_wq);

		mtk_stp_gps_register_rx_cb(NULL, NULL);
		mtk_stp_gps_power_ctrl(false);

		if (st->gps_ws)
			__pm_relax(st->gps_ws);
	}

	mutex_unlock(&st->open_lock);
	return 0;
}

static ssize_t stpgps_read(struct file *filp, char __user *buf, size_t count,
			   loff_t *f_pos)
{
	struct mtk_stpgps_state *st = filp->private_data;
	unsigned long flags;
	unsigned int got;
	ssize_t ret;

	if (!st || !count)
		return 0;

	if (count > STPGPS_RD_BUF_MAX)
		count = STPGPS_RD_BUF_MAX;

	if (mutex_lock_interruptible(&st->rd_lock))
		return -ERESTARTSYS;

	for (;;) {
		spin_lock_irqsave(&st->rx_lock, flags);
		got = kfifo_out(&st->rx_fifo, st->rd_buf, count);
		spin_unlock_irqrestore(&st->rx_lock, flags);

		if (got > 0)
			break;

		if (!READ_ONCE(st->gps_opened)) {
			ret = 0;
			goto out;
		}

		if (filp->f_flags & O_NONBLOCK) {
			ret = -EAGAIN;
			goto out;
		}

		ret = wait_event_interruptible(st->rx_wq,
					       !kfifo_is_empty(&st->rx_fifo) ||
					       !READ_ONCE(st->gps_opened));
		if (ret)
			goto out;
	}

	if (copy_to_user(buf, st->rd_buf, got))
		ret = -EFAULT;
	else
		ret = got;

out:
	mutex_unlock(&st->rd_lock);
	return ret;
}

static ssize_t stpgps_write(struct file *filp, const char __user *buf,
			    size_t count, loff_t *f_pos)
{
	struct mtk_stpgps_state *st = filp->private_data;
	ssize_t ret;

	if (!st)
		return -ENODEV;
	if (!count)
		return 0;

	if (count > STPGPS_WR_BUF_MAX)
		count = STPGPS_WR_BUF_MAX;

	if (mutex_lock_interruptible(&st->wr_lock))
		return -ERESTARTSYS;

	if (copy_from_user(st->wr_buf, buf, count)) {
		ret = -EFAULT;
		goto out;
	}

	ret = mtk_stp_gps_send(st->wr_buf, count);

out:
	mutex_unlock(&st->wr_lock);
	return ret;
}

static __poll_t stpgps_poll(struct file *filp, struct poll_table_struct *wait)
{
	struct mtk_stpgps_state *st = filp->private_data;
	__poll_t mask = EPOLLOUT | EPOLLWRNORM;

	if (!st)
		return EPOLLERR;

	poll_wait(filp, &st->rx_wq, wait);

	if (!kfifo_is_empty(&st->rx_fifo))
		mask |= EPOLLIN | EPOLLRDNORM;

	return mask;
}

static long stpgps_ioctl_fwctl(struct mtk_stpgps_state *st, unsigned long arg)
{
	struct gps_fwctl_data ctl;
	u8 tx_buf[GPS_FWCTL_BUF_MAX];
	u8 rx_buf[GPS_FWCTL_BUF_MAX];
	u32 rx_len = 0, to_user;
	int ret;

	if (copy_from_user(&ctl, (const void __user *)arg, sizeof(ctl)))
		return -EFAULT;

	if (ctl.size < sizeof(ctl))
		return -EFAULT;

	if (!ctl.tx_len || ctl.tx_len > GPS_FWCTL_BUF_MAX)
		return -EFAULT;

	if (copy_from_user(tx_buf, u64_to_user_ptr(ctl.p_tx_buf), ctl.tx_len))
		return -EFAULT;

	mutex_lock(&st->fwctl_lock);
	ret = mtk_stp_gps_fwctl(tx_buf, ctl.tx_len, rx_buf, sizeof(rx_buf),
				&rx_len);
	mutex_unlock(&st->fwctl_lock);

	if (ret < 0 || rx_len > sizeof(rx_buf) || rx_len < 2) {
		pr_warn("mtk_stpgps: fwctl failed (ret=%d tx0=0x%02x rx_len=%u)\n",
			ret, tx_buf[0], rx_len);
		return -EFAULT;
	}

	to_user = min(ctl.rx_max, rx_len);
	if (to_user && copy_to_user(u64_to_user_ptr(ctl.p_rx_buf), rx_buf, to_user))
		return -EFAULT;

	if (copy_to_user(u64_to_user_ptr(ctl.p_rx_len), &rx_len, sizeof(rx_len)))
		return -EFAULT;

	return 0;
}

static long stpgps_ioctl_hw_suspend(struct mtk_stpgps_state *st, u8 mode)
{
	u8 tx[2] = { GPS_FWCTL_OPCODE_ENTER_STOP_MODE, mode };
	u8 rx[4] = { 0 };
	u32 rx_len = 0;
	int ret;

	mutex_lock(&st->fwctl_lock);
	if (st->gps_suspended) {
		mutex_unlock(&st->fwctl_lock);
		return 0;
	}

	ret = mtk_stp_gps_fwctl(tx, sizeof(tx), rx, sizeof(rx), &rx_len);
	if (ret < 0 || rx_len < 2 || rx[0] != 0) {
		pr_warn("mtk_stpgps: hw_suspend mode=%u failed (ret=%d rx_len=%u rx0=%u)\n",
			mode, ret, rx_len, rx[0]);
		mutex_unlock(&st->fwctl_lock);
		return -EINVAL;
	}

	st->gps_suspended = true;
	mtk_consys_gps_lna_ctrl(false);
	if (st->gps_ws)
		__pm_relax(st->gps_ws);
	mutex_unlock(&st->fwctl_lock);
	return 0;
}

static long stpgps_ioctl_hw_resume(struct mtk_stpgps_state *st, u8 mode)
{
	u8 tx[2] = { GPS_FWCTL_OPCODE_EXIT_STOP_MODE, mode };
	u8 rx[4] = { 0 };
	u32 rx_len = 0;
	int ret;

	mutex_lock(&st->fwctl_lock);
	if (!st->gps_suspended) {
		mutex_unlock(&st->fwctl_lock);
		return 0;
	}

	mtk_consys_gps_lna_ctrl(true);
	if (st->gps_ws)
		__pm_stay_awake(st->gps_ws);

	ret = mtk_stp_gps_fwctl(tx, sizeof(tx), rx, sizeof(rx), &rx_len);
	if (ret < 0 || rx_len < 2 || rx[0] != 0) {
		pr_warn("mtk_stpgps: hw_resume mode=%u failed (ret=%d rx_len=%u rx0=%u)\n",
			mode, ret, rx_len, rx[0]);
		mutex_unlock(&st->fwctl_lock);
		return -EINVAL;
	}

	st->gps_suspended = false;
	mutex_unlock(&st->fwctl_lock);
	return 0;
}

static long stpgps_unlocked_ioctl(struct file *filp, unsigned int cmd,
				  unsigned long arg)
{
	struct mtk_stpgps_state *st = filp->private_data;
	u32 val = 0;
	int ret;

	if (!st)
		return -ENODEV;

	switch (cmd) {
	case COMBO_IOC_GPS_IC_HW_VERSION:
		ret = mtk_stp_get_ic_info(&val, NULL);
		if (ret < 0)
			return ret;
		return copy_to_user((u32 __user *)arg, &val, sizeof(val)) ?
		       -EFAULT : 0;

	case COMBO_IOC_GPS_IC_FW_VERSION:
		ret = mtk_stp_get_ic_info(NULL, &val);
		if (ret < 0)
			return ret;
		return copy_to_user((u32 __user *)arg, &val, sizeof(val)) ?
		       -EFAULT : 0;

	case COMBO_IOC_RTC_FLAG:
		return 0;

	case COMBO_IOC_CO_CLOCK_FLAG:
		return 1;

	case COMBO_IOC_TRIGGER_WMT_ASSERT:
		pr_warn("mtk_stpgps: COMBO_IOC_TRIGGER_WMT_ASSERT ignored (reason=%lu)\n",
			arg);
		return 0;

	case COMBO_IOC_WMT_STATUS:
		return 0;

	case COMBO_IOC_TAKE_GPS_WAKELOCK:
		if (st->gps_ws)
			__pm_stay_awake(st->gps_ws);
		return 0;

	case COMBO_IOC_GIVE_GPS_WAKELOCK:
		if (st->gps_ws)
			__pm_relax(st->gps_ws);
		return 0;

	case COMBO_IOC_GET_GPS_LNA_PIN:
		val = mtk_consys_get_gps_lna_pin();
		return copy_to_user((u32 __user *)arg, &val, sizeof(val)) ?
		       -EFAULT : 0;

	case COMBO_IOC_GPS_FWCTL:
		return stpgps_ioctl_fwctl(st, arg);

	case COMBO_IOC_GPS_HW_SUSPEND:
		return stpgps_ioctl_hw_suspend(st, (u8)(arg & 0xff));

	case COMBO_IOC_GPS_HW_RESUME:
		return stpgps_ioctl_hw_resume(st, (u8)(arg & 0xff));

	case COMBO_IOC_GPS_LISTEN_RST_EVT:
		return wait_event_interruptible(st->rst_wq,
						READ_ONCE(st->rst_or_close));

	case COMBO_IOC_GPS_GET_MD_STATUS:
	case COMBO_IOC_GPS_HWVER:
	case COMBO_IOC_D1_EFUSE_GET:
		return -EFAULT;

	default:
		return -EINVAL;
	}
}

static long stpgps_compat_ioctl(struct file *filp, unsigned int cmd,
				unsigned long arg)
{
	return stpgps_unlocked_ioctl(filp, cmd, arg);
}

static const struct file_operations stpgps_fops = {
	.owner = THIS_MODULE,
	.open = stpgps_open,
	.release = stpgps_release,
	.read = stpgps_read,
	.write = stpgps_write,
	.poll = stpgps_poll,
	.unlocked_ioctl = stpgps_unlocked_ioctl,
	.compat_ioctl = stpgps_compat_ioctl,
};

/* --- /dev/gps_emi --- */

static int gps_emi_ensure_init(struct mtk_stpgps_state *st)
{
	phys_addr_t consys_pa = 0;
	size_t consys_size = 0;
	int ret;

	mutex_lock(&st->emi_lock);

	if (st->emi_va) {
		ret = 0;
		goto out;
	}

	ret = mtk_consys_get_emi_res(&consys_pa, &consys_size);
	if (ret < 0)
		goto out;

	if (consys_size < GPS_EMI_OFFSET + GPS_EMI_SIZE) {
		ret = -ENOMEM;
		goto out;
	}

	st->emi_pa = consys_pa + GPS_EMI_OFFSET;
	st->emi_va = ioremap_wc(st->emi_pa, GPS_EMI_SIZE);
	if (!st->emi_va) {
		st->emi_pa = 0;
		ret = -ENOMEM;
		goto out;
	}

	pr_info("mtk_stpgps: mapped GPS EMI %pa (size 0x%x)\n",
		&st->emi_pa, GPS_EMI_SIZE);
	ret = 0;

out:
	mutex_unlock(&st->emi_lock);
	return ret;
}

static int gps_emi_open(struct inode *inode, struct file *filp)
{
	if (!g_gps)
		return -ENODEV;

	filp->private_data = g_gps;
	return nonseekable_open(inode, filp);
}

static int gps_emi_release(struct inode *inode, struct file *filp)
{
	return 0;
}

static ssize_t gps_emi_read(struct file *filp, char __user *buf, size_t count,
			    loff_t *ppos)
{
	struct mtk_stpgps_state *st = filp->private_data;
	u8 *tmp;
	size_t copied = 0;
	int ret;

	if (!st || !count)
		return 0;

	if (count > GPS_ADC_CAPTURE_BUFF_SIZE)
		count = GPS_ADC_CAPTURE_BUFF_SIZE;

	ret = gps_emi_ensure_init(st);
	if (ret < 0)
		return ret;

	tmp = kmalloc(PAGE_SIZE, GFP_KERNEL);
	if (!tmp)
		return -ENOMEM;

	while (copied < count) {
		size_t chunk = min_t(size_t, count - copied, PAGE_SIZE);

		memcpy_fromio(tmp, st->emi_va + copied, chunk);
		if (copy_to_user(buf + copied, tmp, chunk)) {
			kfree(tmp);
			return copied ? (ssize_t)copied : -EFAULT;
		}
		copied += chunk;
	}

	kfree(tmp);
	return (ssize_t)copied;
}

static long gps_emi_unlocked_ioctl(struct file *filp, unsigned int cmd,
				   unsigned long arg)
{
	struct mtk_stpgps_state *st = filp->private_data;
	u32 addr;
	int ret;

	if (!st)
		return -ENODEV;

	switch (cmd) {
	case IOCTL_EMI_MEMORY_INIT:
		ret = gps_emi_ensure_init(st);
		/* Stock gps_emi.c returns 1 on success. */
		return ret < 0 ? ret : 1;

	case IOCTL_MNL_NVRAM_FILE_TO_MEM:
	case IOCTL_MNL_NVRAM_MEM_TO_FILE:
		return 0;

	case IOCTL_ADC_CAPTURE_ADDR_GET:
		ret = gps_emi_ensure_init(st);
		if (ret < 0)
			return ret;
		addr = (u32)st->emi_pa;
		return copy_to_user((u32 __user *)arg, &addr, sizeof(addr)) ?
		       -EFAULT : 0;

	default:
		return 0;
	}
}

static long gps_emi_compat_ioctl(struct file *filp, unsigned int cmd,
				 unsigned long arg)
{
	return gps_emi_unlocked_ioctl(filp, cmd, arg);
}

static const struct file_operations gps_emi_fops = {
	.owner = THIS_MODULE,
	.open = gps_emi_open,
	.release = gps_emi_release,
	.read = gps_emi_read,
	.unlocked_ioctl = gps_emi_unlocked_ioctl,
	.compat_ioctl = gps_emi_compat_ioctl,
};

static int __init mtk_stpgps_init(void)
{
	struct mtk_stpgps_state *st;
	int ret;

	st = kzalloc(sizeof(*st), GFP_KERNEL);
	if (!st)
		return -ENOMEM;

	mutex_init(&st->open_lock);
	mutex_init(&st->rd_lock);
	mutex_init(&st->wr_lock);
	mutex_init(&st->fwctl_lock);
	mutex_init(&st->emi_lock);
	spin_lock_init(&st->rx_lock);
	INIT_KFIFO(st->rx_fifo);
	init_waitqueue_head(&st->rx_wq);
	init_waitqueue_head(&st->rst_wq);

	st->gps_ws = wakeup_source_register(NULL, "gpswakelock");

	/* Register /dev/stpgps */
	ret = alloc_chrdev_region(&st->devno, 0, 1, STPGPS_DEVNAME);
	if (ret)
		goto err_ws;

	cdev_init(&st->cdev, &stpgps_fops);
	st->cdev.owner = THIS_MODULE;
	ret = cdev_add(&st->cdev, st->devno, 1);
	if (ret)
		goto err_unreg_gps;

	st->cls = class_create("stpgps");
	if (IS_ERR(st->cls)) {
		ret = PTR_ERR(st->cls);
		goto err_del_gps;
	}
	st->cls->devnode = mtk_gps_devnode;

	st->dev = device_create(st->cls, NULL, st->devno, st, STPGPS_DEVNAME);
	if (IS_ERR(st->dev)) {
		ret = PTR_ERR(st->dev);
		goto err_cls_gps;
	}

	/* Register /dev/gps_emi */
	ret = alloc_chrdev_region(&st->emi_devno, 0, 1, GPSEMI_DEVNAME);
	if (ret)
		goto err_dev_gps;

	cdev_init(&st->emi_cdev, &gps_emi_fops);
	st->emi_cdev.owner = THIS_MODULE;
	ret = cdev_add(&st->emi_cdev, st->emi_devno, 1);
	if (ret)
		goto err_unreg_emi;

	st->emi_cls = class_create("gpsemi");
	if (IS_ERR(st->emi_cls)) {
		ret = PTR_ERR(st->emi_cls);
		goto err_del_emi;
	}
	st->emi_cls->devnode = mtk_gps_devnode;

	st->emi_dev = device_create(st->emi_cls, NULL, st->emi_devno, st,
				    GPSEMI_DEVNAME);
	if (IS_ERR(st->emi_dev)) {
		ret = PTR_ERR(st->emi_dev);
		goto err_cls_emi;
	}

	g_gps = st;
	pr_info("mtk_stpgps: registered /dev/%s and /dev/%s\n",
		STPGPS_DEVNAME, GPSEMI_DEVNAME);
	return 0;

err_cls_emi:
	class_destroy(st->emi_cls);
err_del_emi:
	cdev_del(&st->emi_cdev);
err_unreg_emi:
	unregister_chrdev_region(st->emi_devno, 1);
err_dev_gps:
	device_destroy(st->cls, st->devno);
err_cls_gps:
	class_destroy(st->cls);
err_del_gps:
	cdev_del(&st->cdev);
err_unreg_gps:
	unregister_chrdev_region(st->devno, 1);
err_ws:
	wakeup_source_unregister(st->gps_ws);
	kfree(st);
	return ret;
}

static void __exit mtk_stpgps_exit(void)
{
	struct mtk_stpgps_state *st = g_gps;

	if (!st)
		return;

	g_gps = NULL;
	device_destroy(st->emi_cls, st->emi_devno);
	class_destroy(st->emi_cls);
	cdev_del(&st->emi_cdev);
	unregister_chrdev_region(st->emi_devno, 1);

	device_destroy(st->cls, st->devno);
	class_destroy(st->cls);
	cdev_del(&st->cdev);
	unregister_chrdev_region(st->devno, 1);

	if (st->emi_va)
		iounmap(st->emi_va);

	wakeup_source_unregister(st->gps_ws);
	kfree(st);
}

module_init(mtk_stpgps_init);
module_exit(mtk_stpgps_exit);

MODULE_AUTHOR("RMX2111 Mainline Port");
MODULE_DESCRIPTION("MediaTek MT6853/MT6631 CONNSYS GPS STP and EMI character devices");
MODULE_LICENSE("GPL");
