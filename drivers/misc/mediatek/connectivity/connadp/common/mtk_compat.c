// SPDX-License-Identifier: GPL-2.0
/*
 * Minimal MTK platform compatibility stubs for the mainline port.
 * These replace Android/MediaTek display and EMI MPU services that are
 * not needed for basic Wi-Fi operation on xaga.
 */
#include <linux/notifier.h>
#include <linux/module.h>
#include <linux/types.h>

/*
 * Display notifier stubs.  The downstream Wi-Fi/conninfra code registers
 * fb notifiers for display blank events.  When mediatek_v2 is enabled the
 * real driver provides these symbols, so only provide fallback stubs for
 * the non-v2 mainline DRM configuration.
 */
#include "mtk_disp_notify.h"

#if !defined(CONFIG_DRM_MEDIATEK_V2)
static BLOCKING_NOTIFIER_HEAD(disp_notifier_list);

int mtk_disp_notifier_register(const char *source, struct notifier_block *nb)
{
	return blocking_notifier_chain_register(&disp_notifier_list, nb);
}
EXPORT_SYMBOL_GPL(mtk_disp_notifier_register);

int mtk_disp_notifier_unregister(struct notifier_block *nb)
{
	return blocking_notifier_chain_unregister(&disp_notifier_list, nb);
}
EXPORT_SYMBOL_GPL(mtk_disp_notifier_unregister);
#endif /* !CONFIG_DRM_MEDIATEK_V2 */

/*
 * EMI MPU, for real.
 *
 * gen4m's kalSetDrvEmiMpuProtection() (plat/mt6853/plat_priv.c) opens region 18
 * over the driver's own reserved pool -- the 6 MiB "wifi-reserve-memory" at
 * 0xbe000000 that holds every WFDMA descriptor ring, TX buffer and RX buffer --
 * and gives both DOMAIN_AP and DOMAIN_CONN unrestricted access to it.
 *
 * Those functions used to be no-ops here, and that is not cosmetic: EMI MPU
 * decides which bus master may touch which DRAM window, so with region 18 left
 * alone the CONNSYS MCU could not read or write the ring memory at all.  The
 * symptom is very specific and easy to misread:
 *
 *   - firmware download succeeds ("downloadFirmware N9 ret=0") because it goes
 *     through the CONN_HIF "img dl" path and the CONNSYS pool at 0xbf000000,
 *     which mtk-consys.c *does* open (region 27);
 *   - every runtime command then dies: "RX Done bit not ready(PortRead)",
 *     "nicRxWaitResponse fail! status C0000001", and a cfg80211 scan that never
 *     completes because the MCU never gets to see the command ring.
 *
 * The SMC ABI is the vendor one, same as mtk_consys_emi_mpu_setup():
 *   descriptor = (address >> 16) | (region << 24), one call per 8-domain group
 *   with (end >> 16) | (dgroup << 24) and an APC word of 8 x 3-bit permissions.
 */
#include <linux/arm-smccc.h>
#include <linux/slab.h>
#include <linux/soc/mediatek/mtk_sip_svc.h>

#define MTK_EMIMPU_REGION_MAX		32
#define MTK_EMIMPU_DOMAIN_CNT		16
#define MTK_EMIMPU_DGROUP_CNT		(MTK_EMIMPU_DOMAIN_CNT / 8)
#define MTK_EMIMPU_ADDR_ALIGN		16
#define MTK_EMIMPU_NO_PROTECTION	0
#define MTK_EMIMPU_FORBIDDEN		5

#include <soc/mediatek/emi.h>

int mtk_emimpu_init_region(struct emimpu_region_t *rg_info, unsigned int rg_num)
{
	unsigned int i;

	if (!rg_info || rg_num >= MTK_EMIMPU_REGION_MAX)
		return -EINVAL;

	memset(rg_info, 0, sizeof(*rg_info));
	rg_info->rg_num = rg_num;
	rg_info->apc = kcalloc(MTK_EMIMPU_DOMAIN_CNT, sizeof(unsigned int),
			       GFP_KERNEL);
	if (!rg_info->apc)
		return -ENOMEM;

	/* Vendor default: a domain that is not granted access is forbidden. */
	for (i = 0; i < MTK_EMIMPU_DOMAIN_CNT; i++)
		rg_info->apc[i] = MTK_EMIMPU_FORBIDDEN;

	return 0;
}
EXPORT_SYMBOL(mtk_emimpu_init_region);

int mtk_emimpu_set_addr(struct emimpu_region_t *rg_info,
			unsigned long long start, unsigned long long end)
{
	if (!rg_info || start >= end)
		return -EINVAL;

	rg_info->start = start;
	rg_info->end = end;
	return 0;
}
EXPORT_SYMBOL(mtk_emimpu_set_addr);

int mtk_emimpu_set_apc(struct emimpu_region_t *rg_info,
		       unsigned int d_num, unsigned int apc)
{
	if (!rg_info || !rg_info->apc || d_num >= MTK_EMIMPU_DOMAIN_CNT)
		return -EINVAL;

	rg_info->apc[d_num] = apc;
	return 0;
}
EXPORT_SYMBOL(mtk_emimpu_set_apc);

int mtk_emimpu_lock_region(struct emimpu_region_t *rg_info, bool lock)
{
	if (!rg_info)
		return -EINVAL;

	rg_info->lock = lock;
	return 0;
}
EXPORT_SYMBOL(mtk_emimpu_lock_region);

int mtk_emimpu_set_protection(struct emimpu_region_t *rg_info)
{
	struct arm_smccc_res res;
	u32 start_val;
	int dgroup, domain;

	if (!rg_info || !rg_info->apc)
		return -EINVAL;

	start_val = (u32)(rg_info->start >> MTK_EMIMPU_ADDR_ALIGN) |
		    (rg_info->rg_num << 24);

	for (dgroup = MTK_EMIMPU_DGROUP_CNT - 1; dgroup >= 0; dgroup--) {
		u32 group_apc = 0;
		u32 end_val;

		for (domain = 0; domain < 8; domain++) {
			unsigned int perm =
				rg_info->apc[dgroup * 8 + domain] & 0x7;

			group_apc |= perm << (domain * 3);
		}

		end_val = (u32)(rg_info->end >> MTK_EMIMPU_ADDR_ALIGN) |
			  (dgroup << 24);

		arm_smccc_smc(MTK_SIP_EMIMPU_CONTROL, MTK_EMIMPU_SET,
			      start_val, end_val, group_apc, 0, 0, 0, &res);

		pr_info("emimpu: region %u dgroup %d 0x%llx-0x%llx apc=0x%08x ret=%ld%s\n",
			rg_info->rg_num, dgroup, rg_info->start, rg_info->end,
			group_apc, (long)res.a0,
			rg_info->lock ? " (lock requested)" : "");
	}

	/*
	 * rg_info->lock is deliberately not turned into an SMC: the ATF
	 * sub-command for locking a region is not part of the descriptor ABI
	 * used above, and getting it wrong leaves a region nobody can fix up
	 * without a reboot.  Locking only stops later writers, so skipping it
	 * costs nothing during bring-up.
	 */

	return 0;
}
EXPORT_SYMBOL(mtk_emimpu_set_protection);

int mtk_emimpu_free_region(struct emimpu_region_t *rg_info)
{
	if (!rg_info)
		return -EINVAL;

	kfree(rg_info->apc);
	rg_info->apc = NULL;
	return 0;
}
EXPORT_SYMBOL(mtk_emimpu_free_region);

/*
 * WEXT event stub.  Mainline builds with CONFIG_CFG80211_WEXT off do not
 * export wireless_send_event; the downstream gen4m still references it from
 * its legacy WEXT/P2P paths.  A no-op is enough for normal cfg80211 userspace.
 */
#include <net/iw_handler.h>
void wireless_send_event(struct net_device *dev, unsigned int cmd,
 union iwreq_data *wrqu, const char *extra)
{
}
EXPORT_SYMBOL(wireless_send_event);
