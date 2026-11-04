// SPDX-License-Identifier: GPL-2.0-only
// Copyright (c) 2026 Osilvfe <osilvfe@gmail.com>
/*
 * Register layout from the MediaTek MT6853 clock driver.
 * Copyright (c) 2020 MediaTek Inc.
 */

#include <linux/module.h>
#include <linux/platform_device.h>
#include <dt-bindings/clock/mt6853-clk.h>

#include "clk-gate.h"
#include "clk-mtk.h"

static const struct mtk_gate_regs mt6853_infra_spi0_regs = {
	.set_ofs = 0x88,
	.clr_ofs = 0x8c,
	.sta_ofs = 0x94,
};

static const struct mtk_gate_regs mt6853_infra_spi1_regs = {
	.set_ofs = 0xa4,
	.clr_ofs = 0xa8,
	.sta_ofs = 0xac,
};

static const struct mtk_gate_regs mt6853_infra_spi6_regs = {
	.set_ofs = 0xc0,
	.clr_ofs = 0xc4,
	.sta_ofs = 0xc8,
};

#define GATE_SPI(_id, _name, _regs, _shift) \
	GATE_MTK(_id, _name, "spi_sel", _regs, _shift, &mtk_clk_gate_ops_setclr)

static const struct mtk_gate mt6853_infra_spi_gates[] = {
	GATE_SPI(CLK_INFRA_SPI0, "infra_spi0", &mt6853_infra_spi0_regs, 1),
	GATE_SPI(CLK_INFRA_SPI1, "infra_spi1", &mt6853_infra_spi1_regs, 6),
	GATE_SPI(CLK_INFRA_SPI2, "infra_spi2", &mt6853_infra_spi1_regs, 9),
	GATE_SPI(CLK_INFRA_SPI3, "infra_spi3", &mt6853_infra_spi1_regs, 10),
	GATE_SPI(CLK_INFRA_SPI4, "infra_spi4", &mt6853_infra_spi1_regs, 25),
	GATE_SPI(CLK_INFRA_SPI5, "infra_spi5", &mt6853_infra_spi1_regs, 26),
	GATE_SPI(CLK_INFRA_SPI6, "infra_spi6", &mt6853_infra_spi6_regs, 30),
	GATE_SPI(CLK_INFRA_SPI7, "infra_spi7", &mt6853_infra_spi6_regs, 31),
};

static const struct mtk_clk_desc mt6853_infra_desc = {
	.clks = mt6853_infra_spi_gates,
	.num_clks = ARRAY_SIZE(mt6853_infra_spi_gates),
};

static const struct of_device_id mt6853_infra_match[] = {
	{ .compatible = "mediatek,mt6853-infracfg", .data = &mt6853_infra_desc },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6853_infra_match);

static struct platform_driver mt6853_infra_driver = {
	.probe = mtk_clk_simple_probe,
	.remove = mtk_clk_simple_remove,
	.driver = {
		.name = "clk-mt6853-infracfg",
		.of_match_table = mt6853_infra_match,
	},
};
module_platform_driver(mt6853_infra_driver);

MODULE_DESCRIPTION("MediaTek MT6853 infrastructure SPI clocks");
MODULE_LICENSE("GPL");
