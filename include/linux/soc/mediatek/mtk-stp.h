/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __LINUX_SOC_MEDIATEK_MTK_STP_H
#define __LINUX_SOC_MEDIATEK_MTK_STP_H

#include <linux/errno.h>
#include <linux/types.h>

typedef void (*mtk_stp_rx_cb_t)(const u8 *data, size_t len, void *priv);

#if IS_ENABLED(CONFIG_BT_MTKUART)
bool mtk_stp_is_ready(void);
int mtk_stp_gps_register_rx_cb(mtk_stp_rx_cb_t cb, void *priv);
int mtk_stp_gps_power_ctrl(bool on);
int mtk_stp_gps_send(const u8 *data, size_t len);
int mtk_stp_gps_fwctl(const u8 *tx_buf, u32 tx_len, u8 *rx_buf, u32 rx_max,
		      u32 *rx_len);
int mtk_stp_get_ic_info(u32 *hw_ver, u32 *fw_ver);
#else
static inline bool mtk_stp_is_ready(void)
{
	return false;
}
static inline int mtk_stp_gps_register_rx_cb(mtk_stp_rx_cb_t cb, void *priv)
{
	return -ENODEV;
}
static inline int mtk_stp_gps_power_ctrl(bool on)
{
	return -ENODEV;
}
static inline int mtk_stp_gps_send(const u8 *data, size_t len)
{
	return -ENODEV;
}
static inline int mtk_stp_gps_fwctl(const u8 *tx_buf, u32 tx_len, u8 *rx_buf,
				    u32 rx_max, u32 *rx_len)
{
	return -ENODEV;
}
static inline int mtk_stp_get_ic_info(u32 *hw_ver, u32 *fw_ver)
{
	return -ENODEV;
}
#endif

#endif /* __LINUX_SOC_MEDIATEK_MTK_STP_H */
