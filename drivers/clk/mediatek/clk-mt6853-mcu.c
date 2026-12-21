// SPDX-License-Identifier: GPL-2.0-only
// Copyright (c) 2026 Osilvfe <osilvfe@gmail.com>

#include <linux/clk-provider.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <dt-bindings/clock/mt6853-clk.h>

#include "clk-mtk.h"

static const char * const mcu_armpll_ll_parents[] = {
	"clk26m",
	"armpll_ll",
	"mainpll",
	"univpll_d2"
};

static const char * const mcu_armpll_bl_parents[] = {
	"clk26m",
	"armpll_l",
	"mainpll",
	"univpll_d2"
};

static const char * const mcu_armpll_bus_parents[] = {
	"clk26m",
	"ccipll",
	"mainpll",
	"univpll_d2"
};

/*
 * Configure MCU clock muxes for CPU frequency scaling.
 * Mux bitfield: bits [10:9] (shift 9, width 2) in CKDIV1 registers.
 */
static struct mtk_composite mcu_muxes[] = {
	/* CPU_PLLDIV_CFG0 (Cluster 0: cpu0-cpu5) */
	MUX(CLK_MCU_ARMPLL_LL_SEL, "mcu_armpll_ll_sel", mcu_armpll_ll_parents, 0x2A0, 9, 2),
	/* CPU_PLLDIV_CFG1 (Cluster 1: cpu6-cpu7) */
	MUX(CLK_MCU_ARMPLL_BL_SEL, "mcu_armpll_bl_sel", mcu_armpll_bl_parents, 0x2A4, 9, 2),
	/* BUS_PLLDIV_CFG (CCI Bus) */
	MUX(CLK_MCU_ARMPLL_BUS_SEL, "mcu_armpll_bus_sel", mcu_armpll_bus_parents, 0x2E0, 9, 2),
};

static const struct mtk_clk_desc mcu_desc = {
	.composite_clks = mcu_muxes,
	.num_composite_clks = ARRAY_SIZE(mcu_muxes),
};

static const struct of_device_id of_match_clk_mt6853_mcu[] = {
	{ .compatible = "mediatek,mt6853-mcusys", .data = &mcu_desc },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, of_match_clk_mt6853_mcu);

static struct platform_driver clk_mt6853_mcu_drv = {
	.driver = {
		.name = "clk-mt6853-mcu",
		.of_match_table = of_match_clk_mt6853_mcu,
	},
	.probe = mtk_clk_simple_probe,
	.remove = mtk_clk_simple_remove,
};
builtin_platform_driver(clk_mt6853_mcu_drv);

MODULE_DESCRIPTION("MediaTek MT6853 mcusys clock multiplexer driver");
MODULE_LICENSE("GPL");
