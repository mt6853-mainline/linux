// SPDX-License-Identifier: GPL-2.0
/*
 * PECM30 (MT6853) Wi-Fi <-> CONNSYS glue.
 *
 * What the hardware actually needs, established from the shipped gen4m
 * driver (wlan_drv_gen4m.ko) and from wmt_lib in the OPPO 4.14 source:
 *
 *   - hifAxiProbe() raises VCN33_1/2_WIFI, then calls a chip-specific HW
 *     init and finally the Wi-Fi MAC probe. There is no WMT command that
 *     powers the radio on the SOC flavour.
 *   - The Wi-Fi firmware is already running: mtk-consys.c loads
 *     soc2_0_ram_wifi into EMI 0x1d0000 and programs entry 0xf01d0000 in
 *     MCU register 0x18002508 before releasing the MCU.
 *   - The AP side then only maps 0x18000000, builds PLE/PDMA rings in the
 *     wifi-reserve-memory pool and talks MCU commands.
 *
 * So this file is deliberately tiny: it owns the rails and the callback
 * book-keeping. It is the MT6853 counterpart of the MT6895 port's
 * wlan_adaptor/wifi_pwr_on.c and replaces what conninfra does there.
 */
#include <linux/debugfs.h>
#include <linux/export.h>
#include <linux/mutex.h>
#include <linux/seq_file.h>
#include <linux/string.h>
#include <linux/soc/mediatek/mtk-consys.h>

#include "mtk_wlan_consys.h"

extern bool mtk_wifi_driver_probed(void);

static DEFINE_MUTEX(mtk_wlan_lock);
static const struct mtk_wlan_consys_ops *mtk_wlan_ops;
static bool mtk_wlan_on;
static struct dentry *mtk_wlan_dbg;

/**
 * mtk_wlan_consys_register_ops - register the Wi-Fi MAC driver callbacks
 * @ops: probe/remove callbacks provided by the Wi-Fi driver
 *
 * The driver calls this from its module init, exactly like the vendor
 * mtk_wcn_wlan_reg(). Calls may arrive before CONNSYS has finished probing;
 * power-on is refused until mtk_consys_is_ready() reports success.
 */
int mtk_wlan_consys_register_ops(const struct mtk_wlan_consys_ops *ops)
{
	if (!ops || !ops->probe)
		return -EINVAL;

	mutex_lock(&mtk_wlan_lock);
	mtk_wlan_ops = ops;
	mutex_unlock(&mtk_wlan_lock);

	pr_info("mtk_wlan_consys: Wi-Fi MAC driver registered (consys %s)\n",
		mtk_consys_is_ready() ? "ready" : "not ready");
	return 0;
}
EXPORT_SYMBOL_GPL(mtk_wlan_consys_register_ops);

void mtk_wlan_consys_unregister_ops(void)
{
	mutex_lock(&mtk_wlan_lock);
	mtk_wlan_ops = NULL;
	mutex_unlock(&mtk_wlan_lock);
}
EXPORT_SYMBOL_GPL(mtk_wlan_consys_unregister_ops);

/**
 * mtk_wlan_consys_func_ctrl - power the Wi-Fi function on or off
 * @id: MTK_WLAN_FUNC_ON or MTK_WLAN_FUNC_OFF
 *
 * ON: raise the Wi-Fi LDOs, then let the driver bring its MAC up. OFF: tear
 * the MAC down first, then drop the rails, matching the vendor order so the
 * firmware never loses power while the host still owns DMA rings in EMI.
 */
int mtk_wlan_consys_func_ctrl(enum mtk_wlan_func_id id)
{
	const struct mtk_wlan_consys_ops *ops;
	int ret = 0;

	mutex_lock(&mtk_wlan_lock);

	if (id == MTK_WLAN_FUNC_ON) {
		/*
		 * The NVRAM deferred power-on in gl_init.c brings the MAC up on
		 * its own, without going through this function, so mtk_wlan_on
		 * alone is not enough to tell whether the radio is already up.
		 * Ask the driver, otherwise a second power-on would restart the
		 * firmware download on a running chip (and fail).
		 */
		if (mtk_wlan_on || mtk_wifi_driver_probed()) {
			pr_info("mtk_wlan_consys: Wi-Fi already up, ignoring power-on\n");
			ret = 0;
			goto out;
		}
		if (!mtk_consys_is_ready()) {
			pr_err("mtk_wlan_consys: CONNSYS not ready, refusing Wi-Fi power on\n");
			ret = -EAGAIN;
			goto out;
		}
		ops = mtk_wlan_ops;
		if (!ops || !ops->probe) {
			pr_err("mtk_wlan_consys: no Wi-Fi MAC driver registered\n");
			ret = -ENODEV;
			goto out;
		}

		/* The rails belong to hifAxiProbe()/hifAxiRemove(): they call
		 * mtk_wcn_consys_hw_wifi_paldo_ctrl() themselves in the order
		 * the vendor driver expects, so do not touch them here.
		 */
		ret = ops->probe();
		if (ret) {
			pr_err("mtk_wlan_consys: Wi-Fi probe failed (%d)\n", ret);
			goto out;
		}
		mtk_wlan_on = true;
		pr_info("mtk_wlan_consys: Wi-Fi on\n");
	} else if (id == MTK_WLAN_FUNC_OFF) {
		ops = mtk_wlan_ops;
		if (ops && ops->remove)
			ret = ops->remove();
		mtk_wlan_on = false;
		pr_info("mtk_wlan_consys: Wi-Fi off\n");
	} else {
		ret = -EINVAL;
	}

out:
	mutex_unlock(&mtk_wlan_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(mtk_wlan_consys_func_ctrl);

bool mtk_wlan_consys_is_on(void)
{
	return READ_ONCE(mtk_wlan_on);
}
EXPORT_SYMBOL_GPL(mtk_wlan_consys_is_on);

static int mtk_wlan_consys_state_show(struct seq_file *s, void *data)
{
	mutex_lock(&mtk_wlan_lock);
	seq_printf(s, "consys_ready: %s\n",
		   mtk_consys_is_ready() ? "yes" : "no");
	seq_printf(s, "mac_driver:   %s\n",
		   mtk_wlan_ops && mtk_wlan_ops->probe ? "registered" : "none");
	seq_printf(s, "wifi_power:   %s\n",
		   (mtk_wlan_on || mtk_wifi_driver_probed()) ? "on" : "off");
	mutex_unlock(&mtk_wlan_lock);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(mtk_wlan_consys_state);

static ssize_t mtk_wlan_consys_power_write(struct file *f,
					   const char __user *buf, size_t len,
					   loff_t *off)
{
	char kbuf[8] = {0};
	int ret;

	if (len >= sizeof(kbuf))
		return -EINVAL;
	if (copy_from_user(kbuf, buf, len))
		return -EFAULT;

	if (kbuf[0] == '1')
		ret = mtk_wlan_consys_func_ctrl(MTK_WLAN_FUNC_ON);
	else if (kbuf[0] == '0')
		ret = mtk_wlan_consys_func_ctrl(MTK_WLAN_FUNC_OFF);
	else
		return -EINVAL;

	return ret ? ret : len;
}

/*
 * Runtime DBGLOG control.
 *
 * Every DBGLOG() in gen4m is gated on aucDebugModule[module] & class, and the
 * array is all-zero unless the device tree carries a dbg-mask.  Rebuilding the
 * kernel just to raise the log level is expensive (one fastboot round trip),
 * so expose the same knob debug.c already offers the vendor ioctl:
 *
 *     echo 0xff > /sys/kernel/debug/mtk_wlan_consys/dbgmask   # everything
 *     echo 0x01 > /sys/kernel/debug/mtk_wlan_consys/dbgmask   # errors only
 */
#define MTK_WLAN_DBG_ALL_MODULES 0xFFFFFFFFu
extern uint32_t wlanSetDriverDbgLevel(uint32_t u4DbgIdx, uint32_t u4DbgMask);

static ssize_t mtk_wlan_dbgmask_write(struct file *f, const char __user *buf,
				      size_t len, loff_t *off)
{
	char kbuf[16] = {0};
	u32 mask;
	int ret;

	if (!len || len >= sizeof(kbuf))
		return -EINVAL;
	if (copy_from_user(kbuf, buf, len))
		return -EFAULT;
	if (!strim(kbuf)[0])
		return -EINVAL;

	ret = kstrtou32(strim(kbuf), 0, &mask);
	if (ret)
		return ret;

	if (wlanSetDriverDbgLevel(MTK_WLAN_DBG_ALL_MODULES, mask))
		return -EINVAL;

	pr_info("mtk_wlan_consys: DBGLOG mask 0x%02x applied to all modules\n",
		mask);
	return len;
}

static const struct file_operations mtk_wlan_dbgmask_fops = {
	.owner = THIS_MODULE,
	.write = mtk_wlan_dbgmask_write,
};

static const struct file_operations mtk_wlan_consys_power_fops = {
	.owner = THIS_MODULE,
	.write = mtk_wlan_consys_power_write,
};

/*
 * The gen4m driver is compiled with MTK_WCN_HIF_AXI=1 and
 * CFG_BUILT_IN_DRIVER=1, which (see the tail of gl_init.c) means it does *not*
 * register a device_initcall() of its own -- it only exports
 * mtk_wcn_wlan_gen4_init() and expects the connectivity framework to start it.
 * On Android that is conninfra's do_wlan_drv_init(); mainline has no conninfra,
 * so this is the equivalent hook.  Without it the MAC driver is linked into the
 * image but never initialised: no wiphy, no /dev/wmtWifi, and
 * mtk_wlan_consys_register_ops() is never called ("mac_driver: none").
 *
 * late_initcall() (not device_initcall) is deliberate: mtk-consys is a
 * builtin_platform_driver and therefore probes at device_initcall level, i.e.
 * *after* a device_initcall of ours in link order.  Starting the MAC earlier
 * makes hif/axi claim the 1 MiB 0x18000000 window before CONNSYS has mapped
 * its own mcu/hif/rf blocks, which makes mtk_consys_probe fail with -EBUSY
 * and leaves gConEmiPhyBase unpublished.  Late init also guarantees the EMI
 * pool and the A-die id are already there when the MAC powers on.
 */
extern int mtk_wcn_wlan_gen4_init(void);
/*
 * wlan_adaptor/wmt_cdev_wifi.c is built with MTK_WCN_BUILT_IN_DRIVER, so it
 * only exports mtk_wcn_wmt_wifi_init() instead of registering a module_init().
 * On Android conninfra's do_connectivity_driver_init() calls it; here nothing
 * did, which meant /dev/wmtWifi never appeared *and* wifi_pwr_on_init() never
 * ran -- leaving g_waitq_onoff as an all-zero wait_queue_head.  The deferred
 * NVRAM power-on then called mtk_wcn_wlan_func_ctrl() -> kalSetOnoffEvent()
 * -> wake_up_interruptible(&g_waitq_onoff) on that zeroed head and died with
 * a level-0 translation fault in __wake_up_common().  Bring the adaptor up
 * first: it creates the char device and the mtk_wland_thread that actually
 * performs the power on.
 */
extern int mtk_wcn_wmt_wifi_init(void);

static int __init mtk_wlan_gen4_boot_init(void)
{
	int ret;

	ret = mtk_wcn_wmt_wifi_init();
	if (ret)
		pr_err("mtk_wlan_consys: wmt wifi adaptor init failed (%d)\n",
		       ret);
	else
		pr_info("mtk_wlan_consys: wmtWifi adaptor up (/dev/wmtWifi)\n");

	ret = mtk_wcn_wlan_gen4_init();

	if (ret)
		pr_err("mtk_wlan_consys: gen4m Wi-Fi driver init failed (%d)\n",
		       ret);
	else
		pr_info("mtk_wlan_consys: gen4m Wi-Fi driver initialised\n");

	return ret;
}
late_initcall(mtk_wlan_gen4_boot_init);

static int __init mtk_wlan_consys_init(void)
{
	mtk_wlan_dbg = debugfs_create_dir("mtk_wlan_consys", NULL);
	debugfs_create_file("state", 0444, mtk_wlan_dbg, NULL,
			    &mtk_wlan_consys_state_fops);
	debugfs_create_file("power", 0200, mtk_wlan_dbg, NULL,
			    &mtk_wlan_consys_power_fops);
	debugfs_create_file("dbgmask", 0200, mtk_wlan_dbg, NULL,
			    &mtk_wlan_dbgmask_fops);
	return 0;
}
subsys_initcall(mtk_wlan_consys_init);
