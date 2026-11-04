// SPDX-License-Identifier: GPL-2.0-only
// Copyright (c) 2026 Osilvfe <osilvfe@gmail.com>
/* MT6853 sequence derived from MediaTek's 2015 GPLv2 MIPI TX driver. */
/* Copyright (c) 2015 MediaTek Inc. */

#include "phy-mtk-io.h"
#include "phy-mtk-mipi-dsi.h"

#define MIPITX_LANE_CON		0x000c
#define MIPITX_PRESERVED		0x0014
#define MIPITX_PLL_PWR		0x0028
#define PLL_PWR_ON		BIT(0)
#define PLL_ISO_EN		BIT(1)
#define MIPITX_PLL_CON0		0x002c
#define MIPITX_PLL_CON1		0x0030
#define PLL_EN			BIT(4)
#define PLL_POSDIV		GENMASK(10, 8)
#define MIPITX_PLL_CON4		0x003c
#define MIPITX_SW_CTRL_CON4	0x0060
#define SW_ANA_CK_EN		BIT(0)
#define MIPITX_CK_CKMODE_EN	0x0328
#define CKMODE_EN		BIT(0)

static void mt6853_mipi_tx_lane_control(struct mtk_mipi_tx *tx, bool software)
{
	unsigned int lane;

	for (lane = 0; lane < 5; lane++)
		mtk_phy_update_bits(tx->regs + 0x144 + lane * 0x100, BIT(0), software);
}

static int mt6853_mipi_tx_pll_prepare(struct clk_hw *hw)
{
	struct mtk_mipi_tx *tx = mtk_mipi_tx_from_clk_hw(hw);
	void __iomem *base = tx->regs;
	unsigned int posdiv;
	u64 pcw;

	if (tx->data_rate < 125000000 || tx->data_rate > 1600000000)
		return -EINVAL;
	if (tx->data_rate >= 1000000000)
		posdiv = 1;
	else if (tx->data_rate >= 500000000)
		posdiv = 2;
	else if (tx->data_rate > 250000000)
		posdiv = 3;
	else
		posdiv = 4;

	mtk_phy_clear_bits(base + MIPITX_PLL_CON1, PLL_EN);
	writel(0, base + MIPITX_PRESERVED);
	writel(0x00ff12e0, base + MIPITX_PLL_CON4);
	/* MT6853 requires bits 16:29 in addition to the bandgap control. */
	writel(0x3fff0180, base + MIPITX_LANE_CON);
	usleep_range(500, 600);
	writel(0x3fff0080, base + MIPITX_LANE_CON);
	mt6853_mipi_tx_lane_control(tx, true);

	mtk_phy_set_bits(base + MIPITX_PLL_PWR, PLL_PWR_ON);
	usleep_range(30, 100);
	mtk_phy_clear_bits(base + MIPITX_PLL_PWR, PLL_ISO_EN);
	pcw = div_u64(((u64)tx->data_rate << posdiv) << 24, 26000000);
	writel(pcw, base + MIPITX_PLL_CON0);
	mtk_phy_update_field(base + MIPITX_PLL_CON1, PLL_POSDIV, posdiv);
	mtk_phy_set_bits(base + MIPITX_PLL_CON1, PLL_EN);
	usleep_range(50, 100);
	mtk_phy_set_bits(base + MIPITX_SW_CTRL_CON4, SW_ANA_CK_EN);

	return 0;
}

static void mt6853_mipi_tx_pll_unprepare(struct clk_hw *hw)
{
	struct mtk_mipi_tx *tx = mtk_mipi_tx_from_clk_hw(hw);
	void __iomem *base = tx->regs;

	mtk_phy_clear_bits(base + MIPITX_PLL_CON1, PLL_EN);
	mtk_phy_clear_bits(base + MIPITX_SW_CTRL_CON4, SW_ANA_CK_EN);
	mtk_phy_set_bits(base + MIPITX_PLL_PWR, PLL_ISO_EN);
	mtk_phy_clear_bits(base + MIPITX_PLL_PWR, PLL_PWR_ON);
	writel(0x3fff0180, base + MIPITX_LANE_CON);
	writel(0x3fff0100, base + MIPITX_LANE_CON);
}

static int mt6853_mipi_tx_determine_rate(struct clk_hw *hw, struct clk_rate_request *req)
{
	req->rate = clamp_val(req->rate, 125000000, 1600000000);

	return 0;
}

static const struct clk_ops mt6853_mipi_tx_clk_ops = {
	.prepare = mt6853_mipi_tx_pll_prepare,
	.unprepare = mt6853_mipi_tx_pll_unprepare,
	.determine_rate = mt6853_mipi_tx_determine_rate,
	.set_rate = mtk_mipi_tx_pll_set_rate,
	.recalc_rate = mtk_mipi_tx_pll_recalc_rate,
};

static void mt6853_mipi_tx_enable_signal(struct phy *phy)
{
	struct mtk_mipi_tx *tx = phy_get_drvdata(phy);

	/* Keep the LK-programmed impedance trims until MT6853 efuses are mapped. */
	mtk_phy_set_bits(tx->regs + MIPITX_CK_CKMODE_EN, CKMODE_EN);
	mt6853_mipi_tx_lane_control(tx, false);
}

static void mt6853_mipi_tx_disable_signal(struct phy *phy)
{
	mt6853_mipi_tx_lane_control(phy_get_drvdata(phy), true);
}

const struct mtk_mipitx_data mt6853_mipitx_data = {
	.mipi_tx_clk_ops = &mt6853_mipi_tx_clk_ops,
	.mipi_tx_enable_signal = mt6853_mipi_tx_enable_signal,
	.mipi_tx_disable_signal = mt6853_mipi_tx_disable_signal,
};
