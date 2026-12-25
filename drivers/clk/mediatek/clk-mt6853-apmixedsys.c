// SPDX-License-Identifier: GPL-2.0-only
// Copyright (c) 2026 Osilvfe <osilvfe@gmail.com>
/* Register layout from the MediaTek MT6853 clock driver, copyright 2020. */

#include <linux/clk-provider.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <dt-bindings/clock/mt6853-clk.h>

#include "clk-mtk.h"
#include "clk-pll.h"

/* MAINPLL/UNIVPLL also feed unported consumers; only read their live rates. */
static const struct clk_ops mt6853_shared_pll_ops = {
	.recalc_rate = mtk_pll_recalc_rate,
};

/*
 * AP MCU PLLs (armpll_ll, armpll_l, ccipll) are always running and managed by
 * APMIXEDSYS / MCUCFG. Do not touch pwr_addr or attempt prepare/unprepare,
 * which would write into CON3 analog registers and corrupt the PLL bias.
 */
static const struct clk_ops mt6853_arm_pll_ops = {
	.recalc_rate	= mtk_pll_recalc_rate,
	.determine_rate	= mtk_pll_determine_rate,
	.set_rate	= mtk_pll_set_rate,
};

#define MT6853_PLL_B(_id, _name, _base, _flags, _ops, _div_table) { \
	.id = _id, \
	.name = _name, \
	.reg = _base, \
	.pwr_reg = (_base) + 0xc, \
	.pd_reg = (_base) + 4, \
	.pd_shift = 24, \
	.pcw_reg = (_base) + 4, \
	.pcwbits = 22, \
	.pcwibits = 8, \
	.fmin = 1500UL * MHZ, \
	.fmax = 3800UL * MHZ, \
	.div_table = _div_table, \
	.flags = _flags, \
	.ops = _ops, \
}

#define MT6853_PLL(_id, _name, _base, _flags, _ops) \
	MT6853_PLL_B(_id, _name, _base, _flags, _ops, NULL)

#define MT6853_ARM_PLL(_id, _name, _base) { \
	.id = _id, \
	.name = _name, \
	.reg = _base, \
	.pwr_reg = 0, \
	.pd_reg = (_base) + 4, \
	.pd_shift = 24, \
	.pcw_reg = (_base) + 4, \
	.pcwbits = 22, \
	.pcwibits = 8, \
	.fmin = 1000UL * MHZ, \
	.fmax = 3800UL * MHZ, \
	.flags = 0, \
	.ops = &mt6853_arm_pll_ops, \
}

#define MT6853_APLL(_id, _name, _base, _pcw_reg) { \
	.id = _id, \
	.name = _name, \
	.reg = _base, \
	.pwr_reg = (_base) + 0x10, \
	.pd_reg = (_base) + 4, \
	.pd_shift = 24, \
	.pcw_reg = _pcw_reg, \
	.pcwbits = 32, \
	.pcwibits = 8, \
	.fmin = 1500UL * MHZ, \
	.fmax = 3800UL * MHZ, \
	.flags = 0, \
	.ops = &mt6853_shared_pll_ops, \
}

/*
 * Stock MT6853 gpufreq uses posdiv=4 (POSDIV_POWER_4) across 375-950 MHz and
 * posdiv=8 down to 187.5 MHz; add a div_table so frequencies above 750 MHz
 * stay on posdiv=4 rather than switching to posdiv=2.
 */
static const struct mtk_pll_div_table mt6853_mfgpll_div_table[] = {
	{ .div = 0, .freq = 3800UL * MHZ },
	{ .div = 1, .freq = 1900UL * MHZ },
	{ .div = 2, .freq = 950UL * MHZ },
	{ .div = 3, .freq = 375UL * MHZ },
	{ .div = 4, .freq = 187500000UL },
	{ /* sentinel */ }
};

static const struct mtk_pll_data mt6853_plls[] = {
	MT6853_PLL_B(CLK_APMIXED_MFGPLL, "mfgpll", 0x268, 0, NULL,
		     mt6853_mfgpll_div_table),
	MT6853_PLL(CLK_APMIXED_MAINPLL, "mainpll", 0x340, 0, &mt6853_shared_pll_ops),
	MT6853_PLL(CLK_APMIXED_UNIVPLL, "univpll", 0x308, 0, &mt6853_shared_pll_ops),
	MT6853_PLL(CLK_APMIXED_MSDCPLL, "msdcpll", 0x350, 0, &mt6853_shared_pll_ops),
	MT6853_ARM_PLL(CLK_APMIXED_ARMPLL_LL, "armpll_ll", 0x208),
	MT6853_ARM_PLL(CLK_APMIXED_ARMPLL_L, "armpll_l", 0x218),
	MT6853_ARM_PLL(CLK_APMIXED_CCIPLL, "ccipll", 0x258),
	MT6853_APLL(CLK_APMIXED_APLL1, "apll1", 0x318, 0x320),
	MT6853_APLL(CLK_APMIXED_APLL2, "apll2", 0x32c, 0x334),
	MT6853_PLL(CLK_APMIXED_MMPLL, "mmpll", 0x360, 0,
		   &mt6853_shared_pll_ops),
	MT6853_PLL(CLK_APMIXED_TVDPLL, "tvdpll", 0x380, 0,
		   &mt6853_shared_pll_ops),
};

static int mt6853_apmixed_probe(struct platform_device *pdev)
{
	struct clk_hw_onecell_data *data;
	int ret;

	data = mtk_alloc_clk_data(CLK_APMIXED_NR_CLK);
	if (!data)
		return -ENOMEM;

	ret = mtk_clk_register_plls(&pdev->dev, mt6853_plls,
				  ARRAY_SIZE(mt6853_plls), data);
	if (ret)
		goto free_data;

	ret = of_clk_add_hw_provider(pdev->dev.of_node, of_clk_hw_onecell_get, data);
	if (ret)
		goto unregister_plls;

	platform_set_drvdata(pdev, data);
	return 0;

unregister_plls:
	mtk_clk_unregister_plls(mt6853_plls, ARRAY_SIZE(mt6853_plls), data);
free_data:
	mtk_free_clk_data(data);
	return ret;
}

static void mt6853_apmixed_remove(struct platform_device *pdev)
{
	struct clk_hw_onecell_data *data = platform_get_drvdata(pdev);

	of_clk_del_provider(pdev->dev.of_node);
	mtk_clk_unregister_plls(mt6853_plls, ARRAY_SIZE(mt6853_plls), data);
	mtk_free_clk_data(data);
}

static const struct of_device_id mt6853_apmixed_match[] = {
	{ .compatible = "mediatek,mt6853-apmixedsys" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6853_apmixed_match);

static struct platform_driver mt6853_apmixed_driver = {
	.probe = mt6853_apmixed_probe,
	.remove = mt6853_apmixed_remove,
	.driver = {
		.name = "clk-mt6853-apmixedsys",
		.of_match_table = mt6853_apmixed_match,
	},
};
builtin_platform_driver(mt6853_apmixed_driver);

MODULE_DESCRIPTION("MediaTek MT6853 GPU and shared reference PLLs");
MODULE_LICENSE("GPL");
