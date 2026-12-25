// SPDX-License-Identifier: GPL-2.0-only
// Copyright (c) 2026 Osilvfe <osilvfe@gmail.com>
/* Register layout from the MediaTek MT6853 clock driver, copyright 2020. */

#include <linux/clk-provider.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <dt-bindings/clock/mt6853-clk.h>

#include "clk-gate.h"
#include "clk-mtk.h"

static const struct mtk_gate_regs mt6853_imgsys_cg_regs = {
	.set_ofs = 0x4,
	.clr_ofs = 0x8,
	.sta_ofs = 0x0,
};

#define GATE_IMG(_id, _name, _parent, _shift) \
	GATE_MTK(_id, _name, _parent, &mt6853_imgsys_cg_regs, _shift, \
		 &mtk_clk_gate_ops_setclr)

#define GATE_VENC(_id, _name, _shift) \
	GATE_MTK(_id, _name, "venc_ck", &mt6853_imgsys_cg_regs, _shift, \
		 &mtk_clk_gate_ops_setclr_inv_no_read)

static const struct mtk_gate_regs mt6853_vdec_regs = {
	.set_ofs = 0x0,
	.clr_ofs = 0x4,
	.sta_ofs = 0x0,
};

static const struct mtk_gate_regs mt6853_vdec_larb_regs = {
	.set_ofs = 0x8,
	.clr_ofs = 0xc,
	.sta_ofs = 0x8,
};

static const struct mtk_gate mt6853_vdec_clks[] = {
	GATE_MTK(CLK_VDEC_CKEN, "vdec_core", "vdec_ck", &mt6853_vdec_regs, 0,
		 &mtk_clk_gate_ops_setclr_inv_no_read),
	GATE_MTK(CLK_VDEC_ACTIVE, "vdec_active", "vdec_ck", &mt6853_vdec_regs, 4,
		 &mtk_clk_gate_ops_setclr_inv_no_read),
	GATE_MTK(CLK_VDEC_LARB1_CKEN, "vdec_larb", "vdec_ck", &mt6853_vdec_larb_regs,
		 0, &mtk_clk_gate_ops_setclr_inv_no_read),
};

static const struct mtk_clk_desc mt6853_vdec_desc = {
	.clks = mt6853_vdec_clks,
	.num_clks = ARRAY_SIZE(mt6853_vdec_clks),
};

static const struct mtk_gate mt6853_venc_clks[] = {
	GATE_VENC(CLK_VENC_SET0_LARB, "venc_larb", 0),
	GATE_VENC(CLK_VENC_SET1_VENC, "venc_core", 4),
	GATE_VENC(CLK_VENC_SET2_JPGENC, "venc_jpgenc", 8),
	GATE_VENC(CLK_VENC_SET5_GALS, "venc_gals", 28),
};

static const struct mtk_clk_desc mt6853_venc_desc = {
	.clks = mt6853_venc_clks,
	.num_clks = ARRAY_SIZE(mt6853_venc_clks),
};

static const struct mtk_gate mt6853_imgsys1_clks[] = {
	GATE_IMG(CLK_IMGSYS1_LARB9, "imgsys1_larb9", "img1_ck", 0),
	GATE_IMG(CLK_IMGSYS1_LARB10, "imgsys1_larb10", "img1_ck", 1),
	GATE_IMG(CLK_IMGSYS1_DIP, "imgsys1_dip", "img1_ck", 2),
	GATE_IMG(CLK_IMGSYS1_GALS, "imgsys1_gals", "img1_ck", 12),
};

static const struct mtk_gate mt6853_imgsys2_clks[] = {
	GATE_IMG(CLK_IMGSYS2_LARB9, "imgsys2_larb9", "img1_ck", 0),
	GATE_IMG(CLK_IMGSYS2_LARB10, "imgsys2_larb10", "img1_ck", 1),
	GATE_IMG(CLK_IMGSYS2_MFB, "imgsys2_mfb", "img1_ck", 6),
	GATE_IMG(CLK_IMGSYS2_WPE, "imgsys2_wpe", "img1_ck", 7),
	GATE_IMG(CLK_IMGSYS2_MSS, "imgsys2_mss", "img1_ck", 8),
	GATE_IMG(CLK_IMGSYS2_GALS, "imgsys2_gals", "img1_ck", 12),
};

static const struct mtk_clk_desc mt6853_imgsys1_desc = {
	.clks = mt6853_imgsys1_clks,
	.num_clks = ARRAY_SIZE(mt6853_imgsys1_clks),
	.need_runtime_pm = true,
};

static const struct mtk_clk_desc mt6853_imgsys2_desc = {
	.clks = mt6853_imgsys2_clks,
	.num_clks = ARRAY_SIZE(mt6853_imgsys2_clks),
	.need_runtime_pm = true,
};

static const struct of_device_id mt6853_imgsys_match[] = {
	{ .compatible = "mediatek,mt6853-imgsys1", .data = &mt6853_imgsys1_desc },
	{ .compatible = "mediatek,mt6853-imgsys2", .data = &mt6853_imgsys2_desc },
	{ .compatible = "mediatek,mt6853-vdecsys", .data = &mt6853_vdec_desc },
	{ .compatible = "mediatek,mt6853-vencsys", .data = &mt6853_venc_desc },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6853_imgsys_match);

static struct platform_driver mt6853_imgsys_driver = {
	.probe = mtk_clk_simple_probe,
	.remove = mtk_clk_simple_remove,
	.driver = {
		.name = "clk-mt6853-imgsys",
		.of_match_table = mt6853_imgsys_match,
	},
};
module_platform_driver(mt6853_imgsys_driver);

MODULE_DESCRIPTION("MediaTek MT6853 IMGSYS and video codec clock gates");
MODULE_LICENSE("GPL");
