/* SPDX-License-Identifier: GPL-2.0 */
/*
 * PECM30 (MT6853) Wi-Fi <-> CONNSYS glue.
 *
 * The API mirrors MediaTek's wlan_adaptor/wifi_pwr_on.h (as used by the
 * MT6895 mainline port): a Wi-Fi MAC driver registers probe/remove callbacks
 * and the connectivity layer asks for power on/off. On MT6853 the difference
 * is that there is no conninfra: CONNSYS is driven by mtk-consys.c, so this
 * file only owns the VCN33_WIFI rails and the callback book-keeping.
 */
#ifndef _MTK_WLAN_CONSYS_H_
#define _MTK_WLAN_CONSYS_H_

#include <linux/types.h>

enum mtk_wlan_func_id {
	MTK_WLAN_FUNC_ON = 0,
	MTK_WLAN_FUNC_OFF,
};

struct mtk_wlan_consys_ops {
	int (*probe)(void);
	int (*remove)(void);
};

int mtk_wlan_consys_register_ops(const struct mtk_wlan_consys_ops *ops);
void mtk_wlan_consys_unregister_ops(void);
int mtk_wlan_consys_func_ctrl(enum mtk_wlan_func_id id);
bool mtk_wlan_consys_is_on(void);

#endif /* _MTK_WLAN_CONSYS_H_ */
