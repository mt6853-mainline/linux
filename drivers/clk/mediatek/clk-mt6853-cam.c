// SPDX-License-Identifier: GPL-2.0-only
// Copyright (c) 2026 Osilvfe <osilvfe@gmail.com>
/* Register layout from the MediaTek MT6853 clock driver, copyright 2020. */

#include <linux/clk-provider.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <dt-bindings/clock/mt6853-clk.h>

#include "clk-gate.h"
#include "clk-mtk.h"

/* CAMSYS_MAIN (0x1a000000) gates: set 0x4 / clr 0x8 / sta 0x0. */
static const struct mtk_gate_regs mt6853_cam_m_cg_regs = {
	.set_ofs = 0x4,
	.clr_ofs = 0x8,
	.sta_ofs = 0x0,
};

#define GATE_CAM_M(_id, _name, _shift) \
	GATE_MTK(_id, _name, "cam_ck", &mt6853_cam_m_cg_regs, _shift, \
		 &mtk_clk_gate_ops_setclr)

static const struct mtk_gate mt6853_cam_m_clks[] = {
	GATE_CAM_M(CLK_CAM_M_LARB13, "cam_m_larb13", 0),
	GATE_CAM_M(CLK_CAM_M_LARB14, "cam_m_larb14", 2),
	GATE_CAM_M(CLK_CAM_M_RESERVED0, "cam_m_reserved0", 3),
	GATE_CAM_M(CLK_CAM_M_CAM, "cam_m_cam", 6),
	GATE_CAM_M(CLK_CAM_M_CAMTG, "cam_m_camtg", 7),
	GATE_CAM_M(CLK_CAM_M_SENINF, "cam_m_seninf", 8),
	/* Shift 10 = vendor CAMSYS_CAMSV0_CGPDN; the CAMSV3 block at
	 * 0x1a092000 is clocked by this gate (verified on hardware). */
	GATE_CAM_M(CLK_CAM_M_CAMSV1, "cam_m_camsv1", 10),
	GATE_CAM_M(CLK_CAM_M_CAMSV2, "cam_m_camsv2", 11),
	GATE_CAM_M(CLK_CAM_M_CAMSV3, "cam_m_camsv3", 12),
	GATE_CAM_M(CLK_CAM_M_CCU0, "cam_m_ccu0", 13),
	GATE_CAM_M(CLK_CAM_M_CCU1, "cam_m_ccu1", 14),
	GATE_CAM_M(CLK_CAM_M_MRAW0, "cam_m_mraw0", 15),
	GATE_CAM_M(CLK_CAM_M_RESERVED2, "cam_m_reserved2", 16),
	GATE_CAM_M(CLK_CAM_M_FAKE_ENG, "cam_m_fake_eng", 17),
	GATE_CAM_M(CLK_CAM_M_CCU_GALS, "cam_m_ccu_gals", 18),
	GATE_CAM_M(CLK_CAM_M_CAM2MM_GALS, "cam_m_cam2mm_gals", 19),
};

static const struct mtk_clk_desc mt6853_cam_m_desc = {
	.clks = mt6853_cam_m_clks,
	.num_clks = ARRAY_SIZE(mt6853_cam_m_clks),
	.need_runtime_pm = true,
};

/* CAMSYS_RAWA (0x1a04f000) / CAMSYS_RAWB (0x1a06f000): set 0x4 / clr 0x8 / sta 0x0. */
static const struct mtk_gate_regs mt6853_cam_ra_cg_regs = {
	.set_ofs = 0x4,
	.clr_ofs = 0x8,
	.sta_ofs = 0x0,
};

#define GATE_CAM_R(_id, _name, _shift) \
	GATE_MTK(_id, _name, "cam_ck", &mt6853_cam_ra_cg_regs, _shift, \
		 &mtk_clk_gate_ops_setclr)

static const struct mtk_gate mt6853_cam_ra_clks[] = {
	GATE_CAM_R(CLK_CAM_RA_LARBX, "cam_ra_larbx", 0),
	GATE_CAM_R(CLK_CAM_RA_CAM, "cam_ra_cam", 1),
	GATE_CAM_R(CLK_CAM_RA_CAMTG, "cam_ra_camtg", 2),
};

static const struct mtk_gate mt6853_cam_rb_clks[] = {
	GATE_CAM_R(CLK_CAM_RB_LARBX, "cam_rb_larbx", 0),
	GATE_CAM_R(CLK_CAM_RB_CAM, "cam_rb_cam", 1),
	GATE_CAM_R(CLK_CAM_RB_CAMTG, "cam_rb_camtg", 2),
};

static const struct mtk_clk_desc mt6853_cam_ra_desc = {
	.clks = mt6853_cam_ra_clks,
	.num_clks = ARRAY_SIZE(mt6853_cam_ra_clks),
	.need_runtime_pm = true,
};

static const struct mtk_clk_desc mt6853_cam_rb_desc = {
	.clks = mt6853_cam_rb_clks,
	.num_clks = ARRAY_SIZE(mt6853_cam_rb_clks),
	.need_runtime_pm = true,
};

static const struct of_device_id mt6853_cam_m_match[] = {
	{ .compatible = "mediatek,mt6853-camsys_main", .data = &mt6853_cam_m_desc },
	{ .compatible = "mediatek,mt6853-camsys_rawa", .data = &mt6853_cam_ra_desc },
	{ .compatible = "mediatek,mt6853-camsys_rawb", .data = &mt6853_cam_rb_desc },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6853_cam_m_match);

static struct platform_driver mt6853_cam_m_driver = {
	.probe = mtk_clk_simple_probe,
	.remove = mtk_clk_simple_remove,
	.driver = {
		.name = "clk-mt6853-cam_m",
		.of_match_table = mt6853_cam_m_match,
	},
};
module_platform_driver(mt6853_cam_m_driver);

MODULE_DESCRIPTION("MediaTek MT6853 camsys main/rawa/rawb clock gates");
MODULE_LICENSE("GPL");
