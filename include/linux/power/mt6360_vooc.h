/* SPDX-License-Identifier: GPL-2.0 */
#ifndef __LINUX_POWER_MT6360_VOOC_H__
#define __LINUX_POWER_MT6360_VOOC_H__

#include <linux/errno.h>
#include <linux/types.h>

#if IS_ENABLED(CONFIG_CHARGER_MT6360)
int mt6360_charger_set_vooc_suspend(bool suspend);
int mt6360_charger_set_vooc_aicr(u32 aicr_ua);
#else
static inline int mt6360_charger_set_vooc_suspend(bool suspend)
{
	return -ENODEV;
}

static inline int mt6360_charger_set_vooc_aicr(u32 aicr_ua)
{
	return -ENODEV;
}
#endif

#if IS_ENABLED(CONFIG_PHY_MTK_TPHY)
void mtk_tphy_bc11_switch(bool enable);
#else
static inline void mtk_tphy_bc11_switch(bool enable) {}
#endif

#endif /* __LINUX_POWER_MT6360_VOOC_H__ */
