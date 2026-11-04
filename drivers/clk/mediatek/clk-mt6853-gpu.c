// SPDX-License-Identifier: GPL-2.0-only
// Copyright (c) 2026 Osilvfe <osilvfe@gmail.com>
/* Register layout from the MediaTek MT6853 clock driver, copyright 2020. */

#include <linux/clk-provider.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <dt-bindings/clock/mt6853-clk.h>

#include "clk-gate.h"
#include "clk-mtk.h"
#include "clk-mux.h"

static DEFINE_SPINLOCK(mt6853_gpu_clk_lock);

static const char * const mfg_ref_parents[] = {
	"clk26m", "clk26m", "univpll_d6", "mainpll_d5_d2",
};

static const char * const mfg_pll_parents[] = { "mfg_ref_sel", "mfgpll" };

static const char * const spi_parents[] = {
	"clk26m", "mainpll_d5_d4", "mainpll_d6_d4", "msdcpll_d4",
};

static const struct mtk_fixed_factor mt6853_gpu_divs[] = {
	FACTOR_FLAGS(CLK_TOP_MAINPLL_D5_D2, "mainpll_d5_d2", "mainpll", 1, 10, 0),
	FACTOR_FLAGS(CLK_TOP_UNIVPLL_D6, "univpll_d6", "univpll", 1, 6, 0),
	FACTOR_FLAGS(CLK_TOP_MAINPLL_D5_D4, "mainpll_d5_d4", "mainpll", 1, 20, 0),
	FACTOR_FLAGS(CLK_TOP_MAINPLL_D6_D4, "mainpll_d6_d4", "mainpll", 1, 24, 0),
	FACTOR_FLAGS(CLK_TOP_MSDCPLL_D4, "msdcpll_d4", "msdcpll", 1, 4, 0),
};

static const struct mtk_mux mt6853_gpu_muxes[] = {
	MUX_CLR_SET_UPD(CLK_TOP_MFG_REF_SEL, "mfg_ref_sel", mfg_ref_parents,
			0x50, 0x54, 0x58, 16, 2, 0x4, 18),
	MUX_CLR_SET(CLK_TOP_MFG_PLL_SEL, "top_mfg", mfg_pll_parents,
		    0x50, 0x54, 0x58, 18, 1),
	MUX_CLR_SET_UPD(CLK_TOP_SPI_SEL, "spi_sel", spi_parents,
			0x70, 0x74, 0x78, 16, 2, 0x4, 26),
};

static int mt6853_gpu_mux_notifier(struct device *dev, struct clk *clk)
{
	struct mtk_mux_nb *nb;

	nb = devm_kzalloc(dev, sizeof(*nb), GFP_KERNEL);
	if (!nb)
		return -ENOMEM;

	/* Park on mfg_ref_sel while MFGPLL's PCW/post-divider changes. */
	nb->ops = &mtk_mux_clr_set_upd_ops;
	nb->bypass_index = 0;
	return devm_mtk_clk_mux_notifier_register(dev, clk, nb);
}

static const struct mtk_clk_desc mt6853_top_gpu_desc = {
	.factor_clks = mt6853_gpu_divs,
	.num_factor_clks = ARRAY_SIZE(mt6853_gpu_divs),
	.mux_clks = mt6853_gpu_muxes,
	.num_mux_clks = ARRAY_SIZE(mt6853_gpu_muxes),
	.clk_lock = &mt6853_gpu_clk_lock,
	.clk_notifier_func = mt6853_gpu_mux_notifier,
	.mfg_clk_idx = CLK_TOP_MFG_PLL_SEL,
};

static const struct mtk_gate_regs mt6853_mfg_regs = {
	.sta_ofs = 0x0,
	.set_ofs = 0x4,
	.clr_ofs = 0x8,
};

static const struct mtk_gate mt6853_mfg_gates[] = {
	GATE_MTK_FLAGS(CLK_MFG_BG3D, "mfg_bg3d", "top_mfg", &mt6853_mfg_regs,
		       0, &mtk_clk_gate_ops_setclr, CLK_SET_RATE_PARENT),
};

static const struct mtk_clk_desc mt6853_mfg_desc = {
	.clks = mt6853_mfg_gates,
	.num_clks = ARRAY_SIZE(mt6853_mfg_gates),
	.need_runtime_pm = true,
};

static const struct of_device_id mt6853_gpu_clk_match[] = {
	{ .compatible = "mediatek,mt6853-topckgen", .data = &mt6853_top_gpu_desc },
	{ .compatible = "mediatek,mt6853-mfgsys", .data = &mt6853_mfg_desc },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6853_gpu_clk_match);

static struct platform_driver mt6853_gpu_clk_driver = {
	.probe = mtk_clk_simple_probe,
	.remove = mtk_clk_simple_remove,
	.driver = {
		.name = "clk-mt6853-gpu",
		.of_match_table = mt6853_gpu_clk_match,
	},
};
module_platform_driver(mt6853_gpu_clk_driver);

MODULE_DESCRIPTION("MediaTek MT6853 GPU and SPI source clocks");
MODULE_LICENSE("GPL");
