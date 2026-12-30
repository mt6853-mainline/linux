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

static const struct mtk_gate_regs mt6853_infra_btif_regs = {
	.set_ofs = 0x80,
	.clr_ofs = 0x84,
	.sta_ofs = 0x90,
};

static const struct mtk_gate_regs mt6853_infra_apdma_regs = {
	.set_ofs = 0xd0,
	.clr_ofs = 0xd4,
	.sta_ofs = 0xd8,
};

#define GATE_SPI(_id, _name, _regs, _shift) \
	GATE_MTK(_id, _name, "spi_sel", _regs, _shift, &mtk_clk_gate_ops_setclr)

#define GATE_CONN(_id, _name, _regs, _shift) \
	GATE_MTK(_id, _name, "clk26m", _regs, _shift, &mtk_clk_gate_ops_setclr)

#define GATE_MD(_id, _name, _regs, _shift) \
	GATE_MTK(_id, _name, "axi_ck", _regs, _shift, &mtk_clk_gate_ops_setclr)

static const struct mtk_gate mt6853_infra_gates[] = {
	GATE_SPI(CLK_INFRA_SPI0, "infra_spi0", &mt6853_infra_spi0_regs, 1),
	GATE_SPI(CLK_INFRA_SPI1, "infra_spi1", &mt6853_infra_spi1_regs, 6),
	GATE_SPI(CLK_INFRA_SPI2, "infra_spi2", &mt6853_infra_spi1_regs, 9),
	GATE_SPI(CLK_INFRA_SPI3, "infra_spi3", &mt6853_infra_spi1_regs, 10),
	GATE_SPI(CLK_INFRA_SPI4, "infra_spi4", &mt6853_infra_spi1_regs, 25),
	GATE_SPI(CLK_INFRA_SPI5, "infra_spi5", &mt6853_infra_spi1_regs, 26),
	GATE_SPI(CLK_INFRA_SPI6, "infra_spi6", &mt6853_infra_spi6_regs, 30),
	GATE_SPI(CLK_INFRA_SPI7, "infra_spi7", &mt6853_infra_spi6_regs, 31),
	GATE_CONN(CLK_INFRA_BTIF, "infra_btif", &mt6853_infra_btif_regs, 31),
	GATE_CONN(CLK_INFRA_CCIF4_AP, "infra_ccif4_ap", &mt6853_infra_spi6_regs, 28),
	GATE_CONN(CLK_INFRA_AP_DMA, "infra_ap_dma", &mt6853_infra_apdma_regs, 31),
	GATE_CONN(CLK_INFRA_AUDIO, "infra_audio", &mt6853_infra_spi0_regs, 25),
	GATE_CONN(CLK_INFRA_AUDIO_26M_B, "infra_audio_26m_b", &mt6853_infra_spi1_regs, 4),
	GATE_MD(CLK_INFRA_CCIF_AP, "infra_ccif_ap", &mt6853_infra_spi0_regs, 23),
	GATE_MD(CLK_INFRA_CCIF_MD, "infra_ccif_md", &mt6853_infra_spi0_regs, 26),
	GATE_MD(CLK_INFRA_CCIF1_AP, "infra_ccif1_ap", &mt6853_infra_spi0_regs, 12),
	GATE_MD(CLK_INFRA_CCIF1_MD, "infra_ccif1_md", &mt6853_infra_spi0_regs, 13),
	GATE_MD(CLK_INFRA_CCIF2_AP, "infra_ccif2_ap", &mt6853_infra_spi6_regs, 16),
	GATE_MD(CLK_INFRA_CCIF2_MD, "infra_ccif2_md", &mt6853_infra_spi6_regs, 17),
	GATE_MD(CLK_INFRA_CCIF4_MD, "infra_ccif4_md", &mt6853_infra_spi6_regs, 29),
	GATE_MD(CLK_INFRA_CCIF5_MD, "infra_ccif5_md", &mt6853_infra_spi6_regs, 10),
	GATE_MD(CLK_INFRA_CLDMA_BCLK, "infra_cldma_bclk", &mt6853_infra_spi1_regs, 3),
	GATE_MD(CLK_INFRA_GCE, "infra_gce", &mt6853_infra_btif_regs, 8),
	GATE_CONN(CLK_INFRA_GCE_26M, "infra_gce_26m", &mt6853_infra_btif_regs, 27),
	GATE_MTK(CLK_INFRA_DPMAIF_MAIN, "infra_dpmaif_main", "dpmaif_main_ck",
		 &mt6853_infra_spi6_regs, 26, &mtk_clk_gate_ops_setclr),
	GATE_MD(CLK_INFRA_MSDC1, "infra_msdc1", &mt6853_infra_spi0_regs, 4),
	GATE_MTK(CLK_INFRA_MSDC1_SRC, "infra_msdc1_src", "msdc30_1_ck",
		 &mt6853_infra_spi0_regs, 16, &mtk_clk_gate_ops_setclr),
	GATE_MD(CLK_INFRA_THERM, "infra_therm", &mt6853_infra_btif_regs, 10),
};

static const struct mtk_clk_desc mt6853_infra_desc = {
	.clks = mt6853_infra_gates,
	.num_clks = ARRAY_SIZE(mt6853_infra_gates),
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
