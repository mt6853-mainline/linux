/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Minimal wmt_exp.h for the mainline connectivity port.
 *
 * The full common_main/wmt_drv stack is not built on mainline: mtk-consys.c
 * owns the CONNSYS hardware and wlan_consys/ implements the handful of WMT
 * entry points the Wi-Fi driver links against. Only the declarations that
 * the gen4m driver and wmt_chrdev_wifi actually reference live here.
 */
#ifndef _WMT_EXP_H_
#define _WMT_EXP_H_

#include <linux/types.h>

typedef int MTK_WCN_BOOL;
#define MTK_WCN_BOOL_FALSE 0
#define MTK_WCN_BOOL_TRUE  1

enum _ENUM_WMTDRV_TYPE_T {
	WMTDRV_TYPE_BT = 0,
	WMTDRV_TYPE_FM = 1,
	WMTDRV_TYPE_GPS = 2,
	WMTDRV_TYPE_WIFI = 3,
	WMTDRV_TYPE_WMT = 4,
	WMTDRV_TYPE_STP = 5,
	WMTDRV_TYPE_SDIO1 = 6,
	WMTDRV_TYPE_SDIO2 = 7,
	WMTDRV_TYPE_LPBK = 8,
	WMTDRV_TYPE_MAX
};
typedef enum _ENUM_WMTDRV_TYPE_T ENUM_WMTDRV_TYPE_T;

enum _ENUM_WMTMSG_TYPE_T {
	WMTMSG_TYPE_POWER_ON = 0,
	WMTMSG_TYPE_POWER_OFF = 1,
	WMTMSG_TYPE_RESET = 2,
	WMTMSG_TYPE_STP_RDY = 3,
	WMTMSG_TYPE_HW_FUNC_ON = 4,
	WMTMSG_TYPE_MAX
};
typedef enum _ENUM_WMTMSG_TYPE_T ENUM_WMTMSG_TYPE_T;

enum _ENUM_WMTRSTMSG_TYPE_T {
	WMTRSTMSG_RESET_START = 0x0,	/* whole chip reset (incl. other radios) */
	WMTRSTMSG_RESET_END = 0x1,
	WMTRSTMSG_RESET_END_FAIL = 0x2,
	WMTRSTMSG_0P5RESET_START = 0x3,	/* wfsys reset (wifi only) */
	WMTRSTMSG_RESET_MAX,
	WMTRSTMSG_RESET_INVALID = 0xff
};
typedef enum _ENUM_WMTRSTMSG_TYPE_T ENUM_WMTRSTMSG_TYPE_T;

enum _ENUM_WMT_IC_INFO_TYPE_T {
	WMTCHIN_CHIPID = 0,
	WMTCHIN_HWVER,
	WMTCHIN_FWVER,
	WMTCHIN_ADIE,
	WMTCHIN_MAX
};
typedef enum _ENUM_WMT_IC_INFO_TYPE_T ENUM_WMT_IC_INFO_TYPE_T;

/* Whole-chip message callback, as registered by glResetInit(). */
typedef void (*PF_WMT_CB)(enum _ENUM_WMTDRV_TYPE_T src,
			  enum _ENUM_WMTDRV_TYPE_T dst,
			  enum _ENUM_WMTMSG_TYPE_T type,
			  void *body, unsigned int len);

/*
 * The legacy WMT WLAN registration used when CFG_SUPPORT_CONNINFRA == 0:
 * axi.c hands WMT these callbacks and WMT is expected to invoke
 * wlan_probe_cb/wlan_remove_cb around a Wi-Fi power on/off.
 */
typedef int (*wmt_wlan_probe_cb)(void);
typedef int (*wmt_wlan_remove_cb)(void);
typedef int (*wmt_wlan_bus_cnt_get_cb)(void);
typedef int (*wmt_wlan_bus_cnt_clr_cb)(void);
typedef int (*wmt_wlan_emi_mpu_set_protection_cb)(bool enable);
typedef int (*wmt_wlan_is_wifi_drv_own_cb)(void);

struct _MTK_WCN_WMT_WLAN_CB_INFO {
	wmt_wlan_probe_cb wlan_probe_cb;
	wmt_wlan_remove_cb wlan_remove_cb;
	wmt_wlan_bus_cnt_get_cb wlan_bus_cnt_get_cb;
	wmt_wlan_bus_cnt_clr_cb wlan_bus_cnt_clr_cb;
	wmt_wlan_emi_mpu_set_protection_cb wlan_emi_mpu_set_protection_cb;
	wmt_wlan_is_wifi_drv_own_cb wlan_is_wifi_drv_own_cb;
};

extern MTK_WCN_BOOL mtk_wcn_wmt_func_on(ENUM_WMTDRV_TYPE_T type);
extern MTK_WCN_BOOL mtk_wcn_wmt_func_off(ENUM_WMTDRV_TYPE_T type);
extern MTK_WCN_BOOL mtk_wcn_wmt_msgcb_reg(ENUM_WMTDRV_TYPE_T type,
					  PF_WMT_CB cb);
extern MTK_WCN_BOOL mtk_wcn_wmt_msgcb_unreg(ENUM_WMTDRV_TYPE_T type);
extern MTK_WCN_BOOL mtk_wcn_wmt_assert_keyword(ENUM_WMTDRV_TYPE_T type,
					       const char *reason);
extern int mtk_wcn_wmt_do_reset_only(ENUM_WMTDRV_TYPE_T type);
extern int mtk_wcn_wmt_ic_info_get(ENUM_WMT_IC_INFO_TYPE_T type);
extern int mtk_wcn_wmt_wlan_reg(struct _MTK_WCN_WMT_WLAN_CB_INFO *cb);
extern int mtk_wcn_wmt_wlan_unreg(void);
extern void mtk_wcn_wmt_mpu_lock_aquire(void);
extern void mtk_wcn_wmt_mpu_lock_release(void);
extern void mtk_wcn_set_connsys_power_off_flag(int flag);
extern int mtk_wcn_consys_hw_wifi_paldo_ctrl(unsigned int on);

#endif /* _WMT_EXP_H_ */
