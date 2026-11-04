// SPDX-License-Identifier: GPL-2.0-only
// Copyright (c) 2026 Osilvfe <osilvfe@gmail.com>
/* Copyright (c) 2020 MediaTek Inc. */

#include <linux/clk-provider.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <dt-bindings/clock/mt6853-clk.h>

#include "clk-gate.h"
#include "clk-mtk.h"

static const struct mtk_gate_regs mt6853_mm0_cg_regs = {
	.set_ofs = 0x104,
	.clr_ofs = 0x108,
	.sta_ofs = 0x100,
};

static const struct mtk_gate_regs mt6853_mm1_cg_regs = {
	.set_ofs = 0x1a4,
	.clr_ofs = 0x1a8,
	.sta_ofs = 0x1a0,
};

#define GATE_MM0(_id, _name, _shift) \
	GATE_MTK(_id, _name, "top_disp", &mt6853_mm0_cg_regs, _shift, \
		 &mtk_clk_gate_ops_setclr)
#define GATE_MM1(_id, _name, _shift) \
	GATE_MTK(_id, _name, "top_disp", &mt6853_mm1_cg_regs, _shift, \
		 &mtk_clk_gate_ops_setclr)

static const struct mtk_gate mt6853_mm_clks[] = {
	GATE_MM0(CLK_MM_DISP_MUTEX0, "mm_disp_mutex0", 0),
	GATE_MM0(CLK_MM_APB_MM_BUS, "mm_apb_mm_bus", 1),
	GATE_MM0(CLK_MM_DISP_OVL0, "mm_disp_ovl0", 2),
	GATE_MM0(CLK_MM_DISP_RDMA0, "mm_disp_rdma0", 3),
	GATE_MM0(CLK_MM_DISP_OVL0_2L, "mm_disp_ovl0_2l", 4),
	GATE_MM0(CLK_MM_DISP_WDMA0, "mm_disp_wdma0", 5),
	GATE_MM0(CLK_MM_DISP_CCORR1, "mm_disp_ccorr1", 6),
	GATE_MM0(CLK_MM_DISP_RSZ0, "mm_disp_rsz0", 7),
	GATE_MM0(CLK_MM_DISP_AAL0, "mm_disp_aal0", 8),
	GATE_MM0(CLK_MM_DISP_CCORR0, "mm_disp_ccorr0", 9),
	GATE_MM0(CLK_MM_DISP_COLOR0, "mm_disp_color0", 10),
	GATE_MM0(CLK_MM_SMI_INFRA, "mm_smi_infra", 11),
	GATE_MM0(CLK_MM_DISP_DSC_WRAP0, "mm_disp_dsc_wrap0", 12),
	GATE_MM0(CLK_MM_DISP_GAMMA0, "mm_disp_gamma0", 13),
	GATE_MM0(CLK_MM_DISP_POSTMASK0, "mm_disp_postmask0", 14),
	GATE_MM0(CLK_MM_DISP_SPR0, "mm_disp_spr0", 15),
	GATE_MM0(CLK_MM_DISP_DITHER0, "mm_disp_dither0", 16),
	GATE_MM0(CLK_MM_SMI_COMMON, "mm_smi_common", 17),
	GATE_MM0(CLK_MM_DISP_CM0, "mm_disp_cm0", 18),
	GATE_MM0(CLK_MM_DSI0, "mm_dsi0", 19),
	GATE_MM0(CLK_MM_DISP_FAKE_ENG0, "mm_disp_fake_eng0", 20),
	GATE_MM0(CLK_MM_DISP_FAKE_ENG1, "mm_disp_fake_eng1", 21),
	GATE_MM0(CLK_MM_SMI_GALS, "mm_smi_gals", 22),
	GATE_MM0(CLK_MM_SMI_IOMMU, "mm_smi_iommu", 24),
	GATE_MM1(CLK_MM_DSI0_DSI_CK_DOMAIN, "mm_dsi0_dsi_domain", 0),
	GATE_MM1(CLK_MM_DISP_26M, "mm_disp_26m_ck", 10),
};

static const struct mtk_clk_desc mt6853_mm_desc = {
	.clks = mt6853_mm_clks,
	.num_clks = ARRAY_SIZE(mt6853_mm_clks),
};

static const struct platform_device_id clk_mt6853_mm_id_table[] = {
	{ "clk-mt6853-mm", (kernel_ulong_t)&mt6853_mm_desc },
	{ }
};
MODULE_DEVICE_TABLE(platform, clk_mt6853_mm_id_table);

static struct platform_driver clk_mt6853_mm_driver = {
	.probe = mtk_clk_pdev_probe,
	.remove = mtk_clk_pdev_remove,
	.driver = {
		.name = "clk-mt6853-mm",
	},
	.id_table = clk_mt6853_mm_id_table,
};
module_platform_driver(clk_mt6853_mm_driver);

MODULE_DESCRIPTION("MediaTek MT6853 multimedia clocks");
MODULE_LICENSE("GPL");
