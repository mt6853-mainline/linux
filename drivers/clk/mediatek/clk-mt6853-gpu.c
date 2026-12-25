// SPDX-License-Identifier: GPL-2.0-only
// Copyright (c) 2026 Osilvfe <osilvfe@gmail.com>
/* Register layout from the MediaTek MT6853 clock driver, copyright 2020. */

#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <dt-bindings/clock/mt6853-clk.h>

#include "clk-gate.h"
#include "clk-mtk.h"
#include "clk-mux.h"

static DEFINE_SPINLOCK(mt6853_top_clk_lock);

static const char * const axi_parents[] = {
	"clk26m", "mainpll_d4_d4", "mainpll_d7_d2", "mainpll_d4_d2",
	"mainpll_d5_d2", "mainpll_d6_d2", "osc_d4",
};

static const char * const dpmaif_main_parents[] = {
	"clk26m", "univpll_d4_d4", "mainpll_d6", "mainpll_d4_d2",
	"univpll_d4_d2",
};

static const char * const mfg_ref_parents[] = {
	"clk26m", "clk26m", "univpll_d6", "mainpll_d5_d2",
};

static const char * const mfg_pll_parents[] = { "mfg_ref_sel", "mfgpll" };

static const char * const spi_parents[] = {
	"clk26m", "mainpll_d5_d4", "mainpll_d6_d4", "msdcpll_d4",
};

static const char * const audio_parents[] = {
	"clk26m", "mainpll_d5_d8", "mainpll_d7_d8", "mainpll_d4_d16",
};

static const char * const aud_intbus_parents[] = {
	"clk26m", "mainpll_d4_d4", "mainpll_d7_d4",
};

static const char * const aud_engen1_parents[] = {
	"clk26m", "apll1_d2", "apll1_d4", "apll1_d8",
};

static const char * const aud_engen2_parents[] = {
	"clk26m", "apll2_d2", "apll2_d4", "apll2_d8",
};

static const char * const aud_1_parents[] = {
	"clk26m", "apll1_ck",
};

static const char * const aud_2_parents[] = {
	"clk26m", "apll2_ck",
};

static const char * const audio_h_parents[] = {
	"clk26m", "univpll_d7", "apll1_ck", "apll2_ck",
};

static const char * const apll_i2s_m_parents[] = {
	"aud_1_sel", "aud_2_sel",
};

/* Stock clk-mt6853.c cam_parents / camtg_parents.  Index 1 of the camtg
 * lists is univpll_192m_d8 (24 MHz), the sensor MCLK source. */
static const char * const cam_parents[] = {
	"tck_26m_mx9_ck", "mainpll_d4", "mmpll_d6", "univpll_d4",
	"univpll_d5", "univpll_d6", "mmpll_d7", "univpll_d4_d2",
	"mainpll_d4_d2", "univpll_d6_d2",
};

static const char * const camtg_parents[] = {
	"clk26m", "univpll_192m_d8", "univpll_d6_d8", "univpll_192m_d4",
	"univpll_d6_d16", "csw_f26m_d2", "univpll_192m_d16",
	"univpll_192m_d32",
};

static const char * const img1_parents[] = {
	"tck_26m_mx9_ck", "univpll_d4", "tvdpll_ck", "mainpll_d4",
	"univpll_d5", "mmpll_d6", "univpll_d6", "mainpll_d6",
	"mmpll_d4_d2", "mainpll_d4_d2", "mmpll_d6_d2", "mmpll_d5_d2",
};

static const char * const img2_parents[] = {
	"tck_26m_mx9_ck", "univpll_d4", "tvdpll_ck", "mainpll_d4",
	"univpll_d5", "mmpll_d6", "univpll_d6", "mainpll_d6",
	"mmpll_d4_d2", "mainpll_d4_d2", "mmpll_d6_d2", "mmpll_d5_d2",
};

static const char * const vdec_parents[] = {
	"tck_26m_mx9_ck", "univpll_192m_d2", "univpll_d5_d4", "mainpll_d5",
	"mainpll_d5_d2", "mmpll_d6_d2", "univpll_d5_d2", "mainpll_d4_d2",
	"univpll_d4_d2", "univpll_d7", "mmpll_d7", "mmpll_d6",
	"univpll_d5", "mainpll_d4", "univpll_d4", "univpll_d6",
};

static const char * const venc_parents[] = {
	"tck_26m_mx9_ck", "mmpll_d7", "mainpll_d6", "univpll_d4_d2",
	"mainpll_d4_d2", "univpll_d6", "mmpll_d6", "mainpll_d5_d2",
	"mainpll_d6_d2", "mmpll_d9", "univpll_d4_d4", "mainpll_d4",
	"univpll_d4", "univpll_d5", "univpll_d5_d2", "mainpll_d5",
};

static const char * const dsp_parents[] = {
	"tck_26m_mx9_ck", "mainpll_d9", "univpll_d4_d2", "univpll_d5",
	"univpll_d4", "univpll_d6", "mainpll_d3", "univpll_d3",
};

static const char * const dsp_core_parents[] = {
	"tck_26m_mx9_ck", "npupll_ck", "mainpll_d4_d2", "mainpll_d4",
	"univpll_d4", "mainpll_d3", "univpll_d3", "univpll_d4_d2",
};

static const char * const dsp1_npupll_parents[] = { "dsp1_sel", "npupll_ck" };
static const char * const dsp2_npupll_parents[] = { "dsp2_sel", "npupll_ck" };

static const char * const ipu_if_parents[] = {
	"tck_26m_mx9_ck", "univpll_d6_d2", "mainpll_d4_d2", "univpll_d4_d2",
	"univpll_d6", "mainpll_d4", "tvdpll_ck", "univpll_d4",
};

static const struct mtk_fixed_factor mt6853_top_divs[] = {
	FACTOR_FLAGS(CLK_TOP_UNIVPLL_D2, "univpll_d2", "univpll", 1, 2, 0),
	FACTOR_FLAGS(CLK_TOP_MAINPLL_D7_D2, "mainpll_d7_d2", "mainpll", 1, 14, 0),
	FACTOR_FLAGS(CLK_TOP_MAINPLL_D6, "mainpll_d6", "mainpll", 1, 6, 0),
	FACTOR_FLAGS(CLK_TOP_MAINPLL_D6_D2, "mainpll_d6_d2", "mainpll", 1, 12, 0),
	FACTOR_FLAGS(CLK_TOP_UNIVPLL_D4_D4, "univpll_d4_d4", "univpll", 1, 16, 0),
	FACTOR_FLAGS(CLK_TOP_UNIVPLL_D4_D2, "univpll_d4_d2", "univpll", 1, 8, 0),
	FACTOR_FLAGS(CLK_TOP_OSC_D4, "osc_d4", "ulposc", 1, 4, 0),
	FACTOR_FLAGS(CLK_TOP_AXI, "axi_ck", "axi_sel", 1, 1, 0),
	FACTOR_FLAGS(CLK_TOP_DPMAIF_MAIN, "dpmaif_main_ck", "dpmaif_main_sel", 1, 1, 0),
	FACTOR_FLAGS(CLK_TOP_MAINPLL_D5_D2, "mainpll_d5_d2", "mainpll", 1, 10, 0),
	FACTOR_FLAGS(CLK_TOP_UNIVPLL_D6, "univpll_d6", "univpll", 1, 6, 0),
	FACTOR_FLAGS(CLK_TOP_MAINPLL_D5_D4, "mainpll_d5_d4", "mainpll", 1, 20, 0),
	FACTOR_FLAGS(CLK_TOP_MAINPLL_D6_D4, "mainpll_d6_d4", "mainpll", 1, 24, 0),
	FACTOR_FLAGS(CLK_TOP_MSDCPLL_D4, "msdcpll_d4", "msdcpll", 1, 4, 0),
	FACTOR_FLAGS(CLK_TOP_MAINPLL_D4, "mainpll_d4", "mainpll", 1, 4, 0),
	FACTOR_FLAGS(CLK_TOP_MAINPLL_D4_D2, "mainpll_d4_d2", "mainpll_d4", 1, 2, 0),
	FACTOR_FLAGS(CLK_TOP_MAINPLL_D4_D4, "mainpll_d4_d4", "mainpll_d4", 1, 4, 0),
	FACTOR_FLAGS(CLK_TOP_MAINPLL_D4_D8, "mainpll_d4_d8", "mainpll_d4", 1, 8, 0),
	FACTOR_FLAGS(CLK_TOP_MAINPLL_D4_D16, "mainpll_d4_d16", "mainpll_d4", 1, 16, 0),
	FACTOR_FLAGS(CLK_TOP_MAINPLL_D5_D8, "mainpll_d5_d8", "mainpll", 1, 40, 0),
	FACTOR_FLAGS(CLK_TOP_MAINPLL_D7_D4, "mainpll_d7_d4", "mainpll", 1, 28, 0),
	FACTOR_FLAGS(CLK_TOP_MAINPLL_D7_D8, "mainpll_d7_d8", "mainpll", 1, 56, 0),
	FACTOR_FLAGS(CLK_TOP_UNIVPLL_D7, "univpll_d7", "univpll", 1, 7, 0),
	FACTOR(CLK_TOP_MMPLL_D4, "mmpll_d4", "mmpll", 1, 4),
	FACTOR(CLK_TOP_MMPLL_D4_D2, "mmpll_d4_d2", "mmpll", 1, 8),
	FACTOR(CLK_TOP_MMPLL_D5_D2, "mmpll_d5_d2", "mmpll", 1, 10),
	FACTOR(CLK_TOP_MMPLL_D6, "mmpll_d6", "mmpll", 1, 6),
	FACTOR(CLK_TOP_MMPLL_D6_D2, "mmpll_d6_d2", "mmpll", 1, 12),
	FACTOR(CLK_TOP_MMPLL_D7, "mmpll_d7", "mmpll", 1, 7),
	FACTOR(CLK_TOP_TVDPLL, "tvdpll_ck", "tvdpll", 1, 1),
	FACTOR(CLK_TOP_APLL1, "apll1_ck", "apll1", 1, 1),
	FACTOR(CLK_TOP_APLL1_D2, "apll1_d2", "apll1", 1, 2),
	FACTOR(CLK_TOP_APLL1_D4, "apll1_d4", "apll1", 1, 4),
	FACTOR(CLK_TOP_APLL1_D8, "apll1_d8", "apll1", 1, 8),
	FACTOR(CLK_TOP_APLL2, "apll2_ck", "apll2", 1, 1),
	FACTOR(CLK_TOP_APLL2_D2, "apll2_d2", "apll2", 1, 2),
	FACTOR(CLK_TOP_APLL2_D4, "apll2_d4", "apll2", 1, 4),
	FACTOR(CLK_TOP_APLL2_D8, "apll2_d8", "apll2", 1, 8),
	FACTOR(CLK_TOP_UNIVPLL_192M, "univpll_192m_ck", "univpll", 1, 13),
	FACTOR(CLK_TOP_UNIVPLL_192M_D2, "univpll_192m_d2", "univpll_192m_ck", 1, 2),
	FACTOR(CLK_TOP_UNIVPLL_192M_D4, "univpll_192m_d4", "univpll_192m_ck", 1, 4),
	FACTOR(CLK_TOP_UNIVPLL_192M_D8, "univpll_192m_d8", "univpll_192m_ck", 1, 8),
	FACTOR(CLK_TOP_UNIVPLL_192M_D16, "univpll_192m_d16", "univpll_192m_ck", 1, 16),
	FACTOR(CLK_TOP_UNIVPLL_192M_D32, "univpll_192m_d32", "univpll_192m_ck", 1, 32),
	FACTOR(CLK_TOP_UNIVPLL_D4, "univpll_d4", "univpll", 1, 4),
	FACTOR(CLK_TOP_UNIVPLL_D5, "univpll_d5", "univpll", 1, 5),
	FACTOR(CLK_TOP_UNIVPLL_D6_D8, "univpll_d6_d8", "univpll", 1, 48),
	FACTOR(CLK_TOP_UNIVPLL_D6_D16, "univpll_d6_d16", "univpll", 1, 96),
	FACTOR(CLK_TOP_UNIVPLL_D6_D2, "univpll_d6_d2", "univpll", 1, 12),
	FACTOR(CLK_TOP_CSW_F26M_CK_D2, "csw_f26m_d2", "clk26m", 1, 2),
	FACTOR(CLK_TOP_TCK_26M_MX9, "tck_26m_mx9_ck", "clk26m", 1, 1),
	FACTOR(CLK_TOP_CAM, "cam_ck", "cam_sel", 1, 1),
	FACTOR(CLK_TOP_CAMTG, "fcamtg_ck", "camtg_sel", 1, 1),
	FACTOR(CLK_TOP_CAMTG2, "fcamtg2_ck", "camtg2_sel", 1, 1),
	FACTOR(CLK_TOP_CAMTG3, "fcamtg3_ck", "camtg3_sel", 1, 1),
	FACTOR(CLK_TOP_CAMTG4, "fcamtg4_ck", "camtg4_sel", 1, 1),
	FACTOR(CLK_TOP_CAMTG5, "fcamtg5_ck", "camtg5_sel", 1, 1),
	FACTOR(CLK_TOP_IMG1, "img1_ck", "img1_sel", 1, 1),
	FACTOR(CLK_TOP_IMG2, "img2_ck", "img2_sel", 1, 1),
	FACTOR(CLK_TOP_MAINPLL_D5, "mainpll_d5", "mainpll", 1, 5),
	FACTOR(CLK_TOP_UNIVPLL_D5_D2, "univpll_d5_d2", "univpll", 1, 10),
	FACTOR(CLK_TOP_MMPLL_D9, "mmpll_d9", "mmpll", 1, 9),
	FACTOR(CLK_TOP_VENC, "venc_ck", "venc_sel", 1, 1),
	FACTOR(CLK_TOP_UNIVPLL_D5_D4, "univpll_d5_d4", "univpll", 1, 20),
	FACTOR(CLK_TOP_VDEC, "vdec_ck", "vdec_sel", 1, 1),
	FACTOR_FLAGS(CLK_TOP_MAINPLL_D3, "mainpll_d3", "mainpll", 1, 3, 0),
	FACTOR_FLAGS(CLK_TOP_MAINPLL_D9, "mainpll_d9", "mainpll", 1, 9, 0),
	FACTOR_FLAGS(CLK_TOP_UNIVPLL_D3, "univpll_d3", "univpll", 1, 3, 0),
	FACTOR_FLAGS(CLK_TOP_NPUPLL, "npupll_ck", "npupll", 1, 1, 0),
	FACTOR(CLK_TOP_DSP, "dsp_ck", "dsp_sel", 1, 1),
	FACTOR(CLK_TOP_DSP1, "dsp1_ck", "dsp1_npupll_sel", 1, 1),
	FACTOR(CLK_TOP_DSP2, "dsp2_ck", "dsp2_npupll_sel", 1, 1),
	FACTOR(CLK_TOP_IPU_IF, "ipu_if_ck", "ipu_if_sel", 1, 1),
};

static const struct mtk_mux mt6853_top_muxes[] = {
	GATE_CLR_SET_UPD_FLAGS(CLK_TOP_AXI_SEL, "axi_sel", axi_parents,
			      0x10, 0x14, 0x18, 0, 3, 0, 0x4, 0,
			      CLK_SET_RATE_NO_REPARENT, mtk_mux_clr_set_upd_ops),
	MUX_GATE_CLR_SET_UPD_FLAGS(CLK_TOP_DPMAIF_MAIN_SEL, "dpmaif_main_sel",
				 dpmaif_main_parents, 0xe0, 0xe4, 0xe8,
				 24, 3, 31, 0x8, 24, CLK_SET_RATE_NO_REPARENT),
	MUX_CLR_SET_UPD(CLK_TOP_DSP_SEL, "dsp_sel", dsp_parents,
			0x40, 0x44, 0x48, 0, 3, 0x4, 12),
	MUX_CLR_SET_UPD(CLK_TOP_DSP1_SEL, "dsp1_sel", dsp_core_parents,
			0x40, 0x44, 0x48, 8, 3, 0x4, 13),
	MUX_CLR_SET(CLK_TOP_DSP1_NPUPLL_SEL, "dsp1_npupll_sel", dsp1_npupll_parents,
		    0x40, 0x44, 0x48, 11, 1),
	MUX_CLR_SET_UPD(CLK_TOP_DSP2_SEL, "dsp2_sel", dsp_core_parents,
			0x40, 0x44, 0x48, 16, 3, 0x4, 14),
	MUX_CLR_SET(CLK_TOP_DSP2_NPUPLL_SEL, "dsp2_npupll_sel", dsp2_npupll_parents,
		    0x40, 0x44, 0x48, 19, 1),
	MUX_CLR_SET_UPD(CLK_TOP_IPU_IF_SEL, "ipu_if_sel", ipu_if_parents,
			0x50, 0x54, 0x58, 8, 3, 0x4, 17),
	MUX_CLR_SET_UPD(CLK_TOP_MFG_REF_SEL, "mfg_ref_sel", mfg_ref_parents,
			0x50, 0x54, 0x58, 16, 2, 0x4, 18),
	MUX_CLR_SET(CLK_TOP_MFG_PLL_SEL, "top_mfg", mfg_pll_parents,
		    0x50, 0x54, 0x58, 18, 1),
	MUX_CLR_SET_UPD(CLK_TOP_SPI_SEL, "spi_sel", spi_parents,
			0x70, 0x74, 0x78, 16, 2, 0x4, 26),
	MUX_GATE_CLR_SET_UPD(CLK_TOP_AUDIO_SEL, "audio_sel", audio_parents,
			     0x080, 0x084, 0x088, 24, 2, 31, 0x008, 0),
	MUX_GATE_CLR_SET_UPD(CLK_TOP_AUD_INTBUS_SEL, "aud_intbus_sel", aud_intbus_parents,
			     0x090, 0x094, 0x098, 0, 2, 7, 0x008, 1),
	MUX_GATE_CLR_SET_UPD(CLK_TOP_AUD_ENGEN1_SEL, "aud_engen1_sel", aud_engen1_parents,
			     0x0d0, 0x0d4, 0x0d8, 0, 2, 7, 0x008, 17),
	MUX_GATE_CLR_SET_UPD(CLK_TOP_AUD_ENGEN2_SEL, "aud_engen2_sel", aud_engen2_parents,
			     0x0d0, 0x0d4, 0x0d8, 8, 2, 15, 0x008, 18),
	MUX_GATE_CLR_SET_UPD(CLK_TOP_AUD_1_SEL, "aud_1_sel", aud_1_parents,
			     0x0e0, 0x0e4, 0x0e8, 0, 1, 7, 0x008, 21),
	MUX_GATE_CLR_SET_UPD(CLK_TOP_AUD_2_SEL, "aud_2_sel", aud_2_parents,
			     0x0e0, 0x0e4, 0x0e8, 8, 1, 15, 0x008, 22),
	MUX_GATE_CLR_SET_UPD(CLK_TOP_AUDIO_H_SEL, "audio_h_sel", audio_h_parents,
			     0x100, 0x104, 0x108, 0, 2, 7, 0x008, 29),
	MUX_GATE_CLR_SET_UPD_FLAGS(CLK_TOP_VENC_SEL, "venc_sel", venc_parents,
				   0x0f0, 0x0f4, 0x0f8, 0, 4, 7, 0x008, 25,
				   CLK_SET_PARENT_GATE),
	MUX_GATE_CLR_SET_UPD(CLK_TOP_VDEC_SEL, "vdec_sel", vdec_parents,
			     0x0f0, 0x0f4, 0x0f8, 8, 4, 15, 0x008, 26),
	MUX_CLR_SET_UPD(CLK_TOP_CAM_SEL, "cam_sel", cam_parents,
			0x30, 0x34, 0x38, 16, 4, 0x4, 10),
	MUX_CLR_SET_UPD(CLK_TOP_IMG1_SEL, "img1_sel", img1_parents,
			0x20, 0x24, 0x28, 16, 4, 0x4, 6),
	MUX_CLR_SET_UPD(CLK_TOP_IMG2_SEL, "img2_sel", img2_parents,
			0x20, 0x24, 0x28, 24, 4, 0x4, 7),
	MUX_CLR_SET_UPD(CLK_TOP_CAMTG_SEL, "camtg_sel", camtg_parents,
			0x50, 0x54, 0x58, 24, 3, 0x4, 19),
	MUX_CLR_SET_UPD(CLK_TOP_CAMTG2_SEL, "camtg2_sel", camtg_parents,
			0x60, 0x64, 0x68, 0, 3, 0x4, 20),
	MUX_CLR_SET_UPD(CLK_TOP_CAMTG3_SEL, "camtg3_sel", camtg_parents,
			0x60, 0x64, 0x68, 8, 3, 0x4, 21),
	MUX_CLR_SET_UPD(CLK_TOP_CAMTG4_SEL, "camtg4_sel", camtg_parents,
			0x60, 0x64, 0x68, 16, 3, 0x4, 22),
	MUX_CLR_SET_UPD(CLK_TOP_CAMTG5_SEL, "camtg5_sel", camtg_parents,
			0x60, 0x64, 0x68, 24, 3, 0x4, 23),
};

static const struct mtk_composite mt6853_top_composites[] = {
	MUX(CLK_TOP_APLL_I2S0_M_SEL, "apll_i2s0_m_sel", apll_i2s_m_parents, 0x320, 16, 1),
	MUX(CLK_TOP_APLL_I2S1_M_SEL, "apll_i2s1_m_sel", apll_i2s_m_parents, 0x320, 17, 1),
	MUX(CLK_TOP_APLL_I2S2_M_SEL, "apll_i2s2_m_sel", apll_i2s_m_parents, 0x320, 18, 1),
	MUX(CLK_TOP_APLL_I2S3_M_SEL, "apll_i2s3_m_sel", apll_i2s_m_parents, 0x320, 19, 1),
	MUX(CLK_TOP_APLL_I2S4_M_SEL, "apll_i2s4_m_sel", apll_i2s_m_parents, 0x320, 20, 1),
	MUX(CLK_TOP_APLL_I2S5_M_SEL, "apll_i2s5_m_sel", apll_i2s_m_parents, 0x320, 21, 1),
	MUX(CLK_TOP_APLL_I2S6_M_SEL, "apll_i2s6_m_sel", apll_i2s_m_parents, 0x320, 22, 1),
	MUX(CLK_TOP_APLL_I2S7_M_SEL, "apll_i2s7_m_sel", apll_i2s_m_parents, 0x320, 23, 1),
	MUX(CLK_TOP_APLL_I2S8_M_SEL, "apll_i2s8_m_sel", apll_i2s_m_parents, 0x320, 24, 1),
	MUX(CLK_TOP_APLL_I2S9_M_SEL, "apll_i2s9_m_sel", apll_i2s_m_parents, 0x320, 25, 1),
	DIV_GATE(CLK_TOP_APLL12_DIV0, "apll12_div0", "apll_i2s0_m_sel", 0x320, 0, 0x328, 8, 0),
	DIV_GATE(CLK_TOP_APLL12_DIV1, "apll12_div1", "apll_i2s1_m_sel", 0x320, 1, 0x328, 8, 8),
	DIV_GATE(CLK_TOP_APLL12_DIV2, "apll12_div2", "apll_i2s2_m_sel", 0x320, 2, 0x328, 8, 16),
	DIV_GATE(CLK_TOP_APLL12_DIV3, "apll12_div3", "apll_i2s3_m_sel", 0x320, 3, 0x328, 8, 24),
	DIV_GATE(CLK_TOP_APLL12_DIV4, "apll12_div4", "apll_i2s4_m_sel", 0x320, 4, 0x334, 8, 0),
	DIV_GATE(CLK_TOP_APLL12_DIVB, "apll12_divb", "apll12_div4", 0x320, 5, 0x334, 8, 8),
	DIV_GATE(CLK_TOP_APLL12_DIV5, "apll12_div5", "apll_i2s5_m_sel", 0x320, 6, 0x334, 8, 16),
	DIV_GATE(CLK_TOP_APLL12_DIV6, "apll12_div6", "apll_i2s6_m_sel", 0x320, 7, 0x334, 8, 24),
	DIV_GATE(CLK_TOP_APLL12_DIV7, "apll12_div7", "apll_i2s7_m_sel", 0x320, 8, 0x338, 8, 0),
	DIV_GATE(CLK_TOP_APLL12_DIV8, "apll12_div8", "apll_i2s8_m_sel", 0x320, 9, 0x338, 8, 8),
	DIV_GATE(CLK_TOP_APLL12_DIV9, "apll12_div9", "apll_i2s9_m_sel", 0x320, 10, 0x338, 8, 16),
};

static int mt6853_gpu_mux_change(struct notifier_block *nb,
				 unsigned long event, void *arg)
{
	struct clk_notifier_data *data = arg;
	struct clk_hw *hw = __clk_get_hw(data->clk);
	int parent;

	switch (event) {
	case PRE_RATE_CHANGE:
		parent = 0;
		break;
	case POST_RATE_CHANGE:
	case ABORT_RATE_CHANGE:
		parent = clk_hw_get_parent_index(hw);
		if (parent < 0)
			return notifier_from_errno(parent);
		break;
	default:
		return NOTIFY_DONE;
	}

	return notifier_from_errno(mtk_mux_clr_set_upd_ops.set_parent(hw, parent));
}

static int mt6853_gpu_mux_notifier(struct device *dev, struct clk *clk)
{
	struct notifier_block *nb;

	nb = devm_kzalloc(dev, sizeof(*nb), GFP_KERNEL);
	if (!nb)
		return -ENOMEM;

	/* Park on mfg_ref_sel while MFGPLL's PCW/post-divider changes. */
	nb->notifier_call = mt6853_gpu_mux_change;
	return devm_clk_notifier_register(dev, clk, nb);
}

static const struct mtk_clk_desc mt6853_top_desc = {
	.factor_clks = mt6853_top_divs,
	.num_factor_clks = ARRAY_SIZE(mt6853_top_divs),
	.mux_clks = mt6853_top_muxes,
	.num_mux_clks = ARRAY_SIZE(mt6853_top_muxes),
	.composite_clks = mt6853_top_composites,
	.num_composite_clks = ARRAY_SIZE(mt6853_top_composites),
	.clk_lock = &mt6853_top_clk_lock,
	.clk_notifier_func = mt6853_gpu_mux_notifier,
	.mfg_clk_idx = CLK_TOP_MFG_PLL_SEL,
	.shared_io = true,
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
	{ .compatible = "mediatek,mt6853-topckgen", .data = &mt6853_top_desc },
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

MODULE_DESCRIPTION("MediaTek MT6853 GPU, SPI, Audio and camera source clocks");
MODULE_LICENSE("GPL");
