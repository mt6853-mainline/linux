// SPDX-License-Identifier: GPL-2.0
/*
 * WMT entry points for the PECM30 (MT6853) mainline gen4m port.
 *
 * The gen4m driver is written against MediaTek's WMT stack: on Android the
 * "common" driver (wmt_drv/wmt_core) owns CONNSYS, exports these symbols and
 * calls back into Wi-Fi when the radio is powered. Mainline has no such
 * driver here -- mtk-consys.c owns the hardware -- so this file provides the
 * small exported surface and wires the "power on" triggers to the driver's
 * own probe:
 *
 *   /dev/wmtWifi  ->  wmt_chrdev_wifi  ->  wifi_pwr_on thread
 *                                       ->  mtk_wlan_probe_function()
 *                                       ->  hifAxiProbe()
 *   debugfs mtk_wlan_consys/power     ->  same callback
 *
 * hifAxiProbe() itself raises the VCN33_WIFI rails through
 * mtk_wcn_consys_hw_wifi_paldo_ctrl(), which is mapped onto mtk-consys.c.
 */
#include <linux/export.h>
#include <linux/kernel.h>
#include <linux/mutex.h>
#include <linux/types.h>
#include <linux/soc/mediatek/mtk-consys.h>

#include "wmt_exp.h"
#include "wifi_pwr_on.h"

#include "mtk_wlan_consys.h"

/* Gen4m reads these from fw_dl.h; conninfra's emi_mng.c owns them upstream. */
phys_addr_t gConEmiPhyBase;
EXPORT_SYMBOL(gConEmiPhyBase);

unsigned long long gConEmiSize;
EXPORT_SYMBOL(gConEmiSize);

/*
 * gl_init.c:initWlan() copies gConEmiPhyBase into these *before* it calls
 * glRegisterBus(), i.e. before the AXI platform probe has published the
 * window -- so on our setup the copy is always 0. Everything that actually
 * touches EMI (fw_dl.c, pre_cal.c) uses the *Final* pair, therefore keep them
 * in sync from here.
 */
extern phys_addr_t gConEmiPhyBaseFinal;
extern unsigned long long gConEmiSizeFinal;

static struct _MTK_WCN_WMT_WLAN_CB_INFO g_wlan_cb;
static PF_WMT_CB g_msg_cb[WMTDRV_TYPE_MAX];
static bool g_connsys_power_off;
static DEFINE_MUTEX(g_mpu_lock);

static void mtk_wmt_publish_emi(void);

static int mtk_wmt_wlan_probe(void)
{
	if (!g_wlan_cb.wlan_probe_cb)
		return -ENODEV;

	/*
	 * mtk_wlan_gen4_boot_init() is a late_initcall while mtk-consys is a
	 * builtin platform driver.  If CONNSYS probe deferred (typically a
	 * regulator not registered yet), late_initcall can run before the
	 * deferred-probe pass.  Powering the MAC on in that window makes
	 * fw_dl/pre_cal walk a zero EMI base and take the whole boot down,
	 * which also removes the only USB/Wi-Fi debug channels.  Report a
	 * retryable error instead; wlan_power_on_or_retry() reschedules.
	 */
	if (!mtk_consys_is_ready()) {
		pr_info_ratelimited("mtk_wmt_shim: CONNSYS not ready yet, retrying Wi-Fi power-on\n");
		return -EAGAIN;
	}

	/*
	 * Re-read the EMI window here as well: if CONNSYS had not finished
	 * probing when the MAC driver registered (probe deferral, slow PMIC
	 * rail), publish_emi() at registration time found nothing and every
	 * fw_dl/pre_cal user would dereference a zero base.
	 */
	mtk_wmt_publish_emi();
	if (!gConEmiPhyBase) {
		pr_info_ratelimited("mtk_wmt_shim: CONNSYS EMI window not published yet, retrying Wi-Fi power-on\n");
		return -EAGAIN;
	}

	return g_wlan_cb.wlan_probe_cb();
}

static int mtk_wmt_wlan_remove(void)
{
	if (!g_wlan_cb.wlan_remove_cb)
		return -ENODEV;

	return g_wlan_cb.wlan_remove_cb();
}

static const struct mtk_wlan_consys_ops mtk_wmt_wlan_ops = {
	.probe = mtk_wmt_wlan_probe,
	.remove = mtk_wmt_wlan_remove,
};

/*
 * Publish the CONNSYS EMI window to the Wi-Fi driver. The firmware image,
 * the PLE/PDMA rings and the host status block all live there, so both
 * halves of the system must agree on one address.
 */
static void mtk_wmt_publish_emi(void)
{
	phys_addr_t base;
	size_t size;

	if (mtk_consys_get_emi_res(&base, &size))
		return;

	if (gConEmiPhyBase == base && gConEmiSize == size &&
	    gConEmiPhyBaseFinal == base && gConEmiSizeFinal == size)
		return;

	gConEmiPhyBase = base;
	gConEmiSize = size;
	gConEmiPhyBaseFinal = base;
	gConEmiSizeFinal = size;
	pr_info("mtk_wmt_shim: CONNSYS EMI window %pa +0x%zx\n", &base, size);
}

/* ------------------------------------------------------------------------- */
/* WLAN registration                                                         */
/* ------------------------------------------------------------------------- */

int mtk_wcn_wmt_wlan_reg(struct _MTK_WCN_WMT_WLAN_CB_INFO *cb)
{
	if (!cb || !cb->wlan_probe_cb)
		return -EINVAL;

	memcpy(&g_wlan_cb, cb, sizeof(g_wlan_cb));

	/*
	 * Trigger path #1: the Wi-Fi power-on thread in wlan_adaptor, used by
	 * the NVRAM deferred power-on in gl_init.c.  Route it through our
	 * wrapper rather than straight to hifAxiProbe(): on a cold boot
	 * mtk-consys may still be in deferred probe when this work fires, and
	 * hifAxiProbe() would fail with -ENODEV before the EMI window exists.
	 * Returning -EAGAIN from the wrapper makes wlan_power_on_or_retry()
	 * reschedule instead of giving up on the first attempt.
	 */
	mtk_wlan_probe_function = mtk_wmt_wlan_probe;
	mtk_wlan_remove_function = mtk_wmt_wlan_remove;

	/* Trigger path #2: debugfs on top of CONNSYS. */
	mtk_wlan_consys_register_ops(&mtk_wmt_wlan_ops);

	mtk_wmt_publish_emi();

	pr_info("mtk_wmt_shim: gen4m Wi-Fi driver registered\n");
	return 0;
}
EXPORT_SYMBOL(mtk_wcn_wmt_wlan_reg);

int mtk_wcn_wmt_wlan_unreg(void)
{
	memset(&g_wlan_cb, 0, sizeof(g_wlan_cb));
	mtk_wlan_probe_function = NULL;
	mtk_wlan_remove_function = NULL;
	mtk_wlan_consys_unregister_ops();
	pr_info("mtk_wmt_shim: gen4m Wi-Fi driver unregistered\n");
	return 0;
}
EXPORT_SYMBOL(mtk_wcn_wmt_wlan_unreg);

/* ------------------------------------------------------------------------- */
/* Power sequencing                                                          */
/* ------------------------------------------------------------------------- */

/*
 * Called by hifAxiProbe()/hifAxiRemove() around the MAC bring-up. On the SOC
 * flavour this is all "WMT" does for Wi-Fi: there is no WMT command that
 * powers the radio, the AP just raises the rails and runs its own probe.
 */
int mtk_wcn_consys_hw_wifi_paldo_ctrl(unsigned int on)
{
	int ret;

	/* CONNSYS may have probed after we registered (or the reserved-memory
	 * node may have moved between boots): refresh the window before the
	 * driver starts touching EMI.
	 */
	if (on)
		mtk_wmt_publish_emi();

	ret = mtk_consys_wifi_paldo_ctrl(!!on);

	if (ret)
		pr_err("mtk_wmt_shim: VCN33_WIFI %s failed (%d)\n",
		       on ? "on" : "off", ret);

	return ret;
}
EXPORT_SYMBOL(mtk_wcn_consys_hw_wifi_paldo_ctrl);

MTK_WCN_BOOL mtk_wcn_wmt_func_on(ENUM_WMTDRV_TYPE_T type)
{
	/* Only Wi-Fi is meaningful here; BT/GPS have their own drivers. */
	if (type != WMTDRV_TYPE_WIFI)
		return MTK_WCN_BOOL_TRUE;

	return mtk_wcn_wlan_func_ctrl(WLAN_OPID_FUNC_ON) == 0 ?
		MTK_WCN_BOOL_TRUE : MTK_WCN_BOOL_FALSE;
}
EXPORT_SYMBOL(mtk_wcn_wmt_func_on);

MTK_WCN_BOOL mtk_wcn_wmt_func_off(ENUM_WMTDRV_TYPE_T type)
{
	if (type != WMTDRV_TYPE_WIFI)
		return MTK_WCN_BOOL_TRUE;

	return mtk_wcn_wlan_func_ctrl(WLAN_OPID_FUNC_OFF) == 0 ?
		MTK_WCN_BOOL_TRUE : MTK_WCN_BOOL_FALSE;
}
EXPORT_SYMBOL(mtk_wcn_wmt_func_off);

/* ------------------------------------------------------------------------- */
/* Whole-chip message / reset plumbing                                       */
/* ------------------------------------------------------------------------- */

MTK_WCN_BOOL mtk_wcn_wmt_msgcb_reg(ENUM_WMTDRV_TYPE_T type, PF_WMT_CB cb)
{
	if ((unsigned int)type >= WMTDRV_TYPE_MAX || !cb)
		return MTK_WCN_BOOL_FALSE;

	g_msg_cb[type] = cb;
	return MTK_WCN_BOOL_TRUE;
}
EXPORT_SYMBOL(mtk_wcn_wmt_msgcb_reg);

MTK_WCN_BOOL mtk_wcn_wmt_msgcb_unreg(ENUM_WMTDRV_TYPE_T type)
{
	if ((unsigned int)type >= WMTDRV_TYPE_MAX)
		return MTK_WCN_BOOL_FALSE;

	g_msg_cb[type] = NULL;
	return MTK_WCN_BOOL_TRUE;
}
EXPORT_SYMBOL(mtk_wcn_wmt_msgcb_unreg);

/*
 * Request a chip assert. Mainline has no WMT to forward this to and the
 * CONNSYS driver does not implement a Wi-Fi-only assert yet, so record the
 * request and report success: the driver then runs its own reset flow.
 */
MTK_WCN_BOOL mtk_wcn_wmt_assert_keyword(ENUM_WMTDRV_TYPE_T type,
					const char *reason)
{
	pr_info("mtk_wmt_shim: assert requested for drv %d (%s)\n", type,
		reason ? reason : "n/a");
	return MTK_WCN_BOOL_TRUE;
}
EXPORT_SYMBOL(mtk_wcn_wmt_assert_keyword);

int mtk_wcn_wmt_do_reset_only(ENUM_WMTDRV_TYPE_T type)
{
	pr_info("mtk_wmt_shim: reset-only requested for drv %d\n", type);
	return 0;
}
EXPORT_SYMBOL(mtk_wcn_wmt_do_reset_only);

int mtk_wcn_wmt_ic_info_get(ENUM_WMT_IC_INFO_TYPE_T type)
{
	if (type == WMTCHIN_ADIE)
		return (int)mtk_consys_get_adie_chipid();

	return 0;
}
EXPORT_SYMBOL(mtk_wcn_wmt_ic_info_get);

void mtk_wcn_set_connsys_power_off_flag(int flag)
{
	g_connsys_power_off = !!flag;
}
EXPORT_SYMBOL(mtk_wcn_set_connsys_power_off_flag);

void mtk_wcn_wmt_mpu_lock_aquire(void)
{
	mutex_lock(&g_mpu_lock);
}
EXPORT_SYMBOL(mtk_wcn_wmt_mpu_lock_aquire);

void mtk_wcn_wmt_mpu_lock_release(void)
{
	mutex_unlock(&g_mpu_lock);
}
EXPORT_SYMBOL(mtk_wcn_wmt_mpu_lock_release);

/* ------------------------------------------------------------------------- */
/* Bits of conninfra the vendored code references but we do not build        */
/* ------------------------------------------------------------------------- */

void conninfra_core_pre_cal_blocking(void)
{
	/* No conninfra: nothing else drives the chip, so never block. */
}

int conninfra_reg_readable(void)
{
	return 1;
}
