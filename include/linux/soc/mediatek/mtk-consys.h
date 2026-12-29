/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __LINUX_SOC_MEDIATEK_MTK_CONSYS_H
#define __LINUX_SOC_MEDIATEK_MTK_CONSYS_H

#include <linux/types.h>

#if IS_ENABLED(CONFIG_MTK_CONSYS)
bool mtk_consys_is_ready(void);
int mtk_consys_btif_hw_init(void);
int mtk_consys_btif_wakeup(void);
int mtk_consys_btif_wait_tx_empty(unsigned int timeout_us);
u32 mtk_consys_get_adie_chipid(void);
int mtk_consys_bt_paldo_ctrl(bool enable);
int mtk_consys_pmic_rc_setup(void);
int mtk_consys_mcu_pc_log(u32 *log, unsigned int count);
int mtk_consys_xo_wcn_ctrl(bool enable);
int mtk_consys_wifi_paldo_ctrl(bool enable);
int mtk_consys_get_emi_res(phys_addr_t *base, size_t *size);
int mtk_consys_gps_lna_ctrl(bool enable);
u32 mtk_consys_get_gps_lna_pin(void);
#else
static inline bool mtk_consys_is_ready(void)
{
	return true;
}
static inline int mtk_consys_btif_hw_init(void)
{
	return 0;
}
static inline int mtk_consys_btif_wakeup(void)
{
	return 0;
}
static inline int mtk_consys_btif_wait_tx_empty(unsigned int timeout_us)
{
	return 0;
}
static inline u32 mtk_consys_get_adie_chipid(void)
{
	return 0;
}
static inline int mtk_consys_bt_paldo_ctrl(bool enable)
{
	return 0;
}
static inline int mtk_consys_pmic_rc_setup(void)
{
	return 0;
}
static inline int mtk_consys_mcu_pc_log(u32 *log, unsigned int count)
{
	return -ENODEV;
}
static inline int mtk_consys_xo_wcn_ctrl(bool enable)
{
	return 0;
}
static inline int mtk_consys_wifi_paldo_ctrl(bool enable)
{
	return 0;
}
static inline int mtk_consys_get_emi_res(phys_addr_t *base, size_t *size)
{
	return -ENODEV;
}
static inline int mtk_consys_gps_lna_ctrl(bool enable)
{
	return 0;
}
static inline u32 mtk_consys_get_gps_lna_pin(void)
{
	return 0;
}
#endif

#endif /* __LINUX_SOC_MEDIATEK_MTK_CONSYS_H */
