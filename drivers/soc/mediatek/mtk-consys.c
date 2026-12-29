// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6853 CONNSYS Connectivity Subsystem Loader
 *
 * Copyright (c) 2026 Osilvfe <osilvfe@gmail.com>
 *
 * Powers up the CONNSYS microcontroller subsystem, maps the EMI reserved
 * memory, stages MCU and wireless ROM patches into RAM, and releases the MCU
 * from reset to enable Bluetooth and Wi-Fi operation.
 */

#include <linux/clk.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_platform.h>
#include <linux/of_reserved_mem.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/soc/mediatek/mtk-consys.h>
#include <linux/soc/mediatek/mtk_sip_svc.h>
#include <linux/arm-smccc.h>

#define CONSYS_MCU_RESET_CR		0x600
#define CONSYS_MCU_RESET_VAL		0x1d1e
#define CONSYS_MCU_PWR_CTL_CR		0x16c
#define CONSYS_MCU_PWR_CTRL_REG		0x440
#define CONSYS_MCU_PWR_CTRL_VAL		0x90000002
#define CONSYS_MCU_BT_FW_ADDR_REG	0x504
#define CONSYS_MCU_BT_FW_ADDR_VAL	0xf0110000
#define CONSYS_MCU_WIFI_FW_ADDR_REG	0x508
#define CONSYS_MCU_WIFI_FW_ADDR_VAL	0xf01d0000

#define CONSYS_HIF_PWR_CR		0x000
#define CONSYS_HIF_PWR_VAL		0x30000
#define CONSYS_HIF_ON_CR		0x104
#define CONSYS_HIF_ON_VAL		0xb7c
#define CONSYS_HIF_DBG_SEL		0x014
#define CONSYS_HIF_DBG_SEL_MASK		0x7e

/*
 * Wi-Fi ("WF") CSR window. The vendor gen4m driver's hif_axi layer maps the
 * same 0x18000000 window that the wifi@18000000 node describes and reads these
 * offsets to report HIF state (wlan_drv_gen4m.ko, connac2x2ShowHifInfo).
 * Reading them does not enable anything: the CONNSYS MCU drives the Wi-Fi
 * core, so a zero/aborted read means "the WF block is not clocked yet", which
 * is the expected state until a Wi-Fi driver exists.
 */
#define CONSYS_WF_BASE			0x18000000
#define CONSYS_WF_SIZE			0x100000
#define CONSYS_WF_HIF_DBG		0x713c
#define CONSYS_WF_HIF_INFO		0xbc010
#define CONSYS_WF_HIF_INFO_COUNT	5
#define CONSYS_WF_TOP_MISC		0xc1144

#define CONSYS_RF_VERSION_CR		0x010
#define CONSYS_RF_VERSION_EXPECT	0x10090000

#define CONSYS_BUS_CLK_GATE1		0x168
#define CONSYS_BUS_CLK_GATE2		0x500

#define CONSYS_RF_CTRL_MT6631		0x130
#define CONSYS_RF_CTRL_COCLOCK		0x200
#define CONSYS_RF_CTRL_COCLOCK_CFG	0x204
#define CONSYS_RF_CTRL_COCLOCK_CLR	0x240

/*
 * A-die identification. On MT6853 the companion RF die (MT6631) sits behind a
 * host-visible SPI bridge, so unlike later SoCs it is probed from the AP while
 * CONNSYS is powered but the MCU is still held in reset. The vendor does the
 * same in consys_adie_chipid_checking_flow().
 */
#define CONSYS_TOP_MISC_ON_BASE		0x180c1000
#define CONSYS_IDENTIFY_ADIE_ADDR	0x180c1130
#define CONSYS_IDENTIFY_ADIE_BIT	BIT(8)
#define CONSYS_ON_ADIE_CTL_OFFSET	0x500
#define CONSYS_ON_ADIE_CTL_EN		BIT(0)
#define CONSYS_RF_SPI_BASE		0x180c6000
#define CONSYS_RF_SPI_TOP_ADDR		0x50
#define CONSYS_RF_SPI_TOP_WDAT		0x54
#define CONSYS_RF_SPI_TOP_RDAT		0x58
#define CONSYS_RF_SPI_BUSY		BIT(0)
#define CONSYS_RF_SPI_RD_BUSY		BIT(5)
#define CONSYS_RF_SPI_PRIMARY_ADDR	0x0000b024
#define CONSYS_ADIE_MT6631		0x6631
#define CONSYS_ADIE_MT6635		0x6635

/* mc_usys AHB timeout: vendor CONSYS_AHB_TIMEOUT_EN_VALUE */
#define CONSYS_AHB_TIMEOUT_REG		0x18002440
#define CONSYS_AHB_TIMEOUT_VAL		0x90000002

/* conn_top_misc_on + 0x168: conn2ap EMI access in hardware mode */
#define CONSYS_ACCESS_EMI_HW_MODE	0x168

#define PERICFG_CON_PWR_ON		0x314

#define CONSYS_AP2CONN_OSC_EN_REG	0xf00
#define INFRACFG_CONSYS_EMI_MAPPING	0x380
#define INFRACFG_PERISYS_MAPPING	0x388
#define INFRACFG_SSPM_SMEM_MAPPING	0x39c
#define PERICFG_CLOCK_SQUARER_CR	0x014

#define CCIF4_BASE_ADDR			0x1024c000
#define CCIF4_BUSY_REG			0x154
#define IOCFG_BASE_ADDR			0x10005000
#define DRIVING_BASE_ADDR		0x11ea0000
#define SPM_BASE_ADDR			0x10006000
#define TOPRGU_BASE_ADDR		0x10007000
#define TOPRGU_WDT_SWSYS_RST_REG	0x18
#define TOPRGU_CONSYS_MCU_RST_BIT	BIT(12)
#define TOPRGU_KEY			0x88000000

#define BTIF_RBR_THR			0x00
#define BTIF_IER			0x04
#define BTIF_IIR_FCR			0x08
#define BTIF_LCR			0x0c
#define BTIF_LSR			0x14
#define BTIF_SLEEP_EN			0x48
#define BTIF_DMA_EN			0x4c
#define BTIF_TRI_LVL			0x60
#define BTIF_WAKE			0x64
#define BTIF_HANDSHAKE			0x6c

#define BTIF_IER_RX			BIT(0)
#define BTIF_IER_TX			BIT(1)
#define BTIF_FCR_CLR_RX			BIT(1)
#define BTIF_FCR_CLR_TX			BIT(2)
#define BTIF_DMA_EN_RX			BIT(0)
#define BTIF_DMA_EN_TX			BIT(1)
#define BTIF_DMA_EN_AUTORST		BIT(2)
#define BTIF_TRI_LVL_TX(x)		((x) & 0xf)
#define BTIF_TRI_LVL_RX(x)		(((x) & 0x7) << 4)
#define BTIF_TRI_LVL_LOOP		BIT(7)
#define BTIF_TRI_TX_THRESHOLD		8
#define BTIF_TRI_RX_THRESHOLD		1

#define CONSYS_EMI_MCU_OFFSET		0x000000
#define CONSYS_EMI_BT_OFFSET		0x110000
#define CONSYS_EMI_WIFI_OFFSET		0x1d0000
/*
 * Vendor consys_reset_emi_coredump() clears 0xF0068000..0xF0107FFF, i.e. the
 * 0xa0000 window starting at offset 0x68000 of the reserved EMI base.
 */
#define CONSYS_EMI_SCRATCH_OFFSET	0x068000
#define CONSYS_EMI_SCRATCH_SIZE		0x0a0000

#define CONSYS_FW_MCU	"mediatek/mt6853/soc2_0_ram_mcu_3c_1_hdr.bin"
#define CONSYS_FW_BT	"mediatek/mt6853/soc2_0_ram_bt_3c_1_hdr.bin"
#define CONSYS_FW_WIFI	"mediatek/mt6853/soc2_0_ram_wifi_3c_1_hdr.bin"

struct mtk_consys {
	struct device *dev;
	void __iomem *mcu_base;
	void __iomem *hif_base;
	void __iomem *wf_base;
	void __iomem *rf_base;
	void __iomem *rf_tuning_base;
	void __iomem *bus_base;
	void __iomem *rf_ctrl_base;
	void __iomem *infracfg_base;
	void __iomem *pericfg_base;
	void __iomem *btif_base;
	void __iomem *top_misc_on_base;
	void __iomem *rf_spi_base;
	void __iomem *emi_va;
	phys_addr_t emi_pa;
	size_t emi_size;
	u32 adie_chipid;
	struct regulator *vcn18;
	struct regulator *vcn13;
	struct regulator *vcn33_1;
	struct regulator *vcn33_2;
	struct clk *ccif_clk;
	struct clk *btif_clk;
	struct clk *apdma_clk;

	struct pinctrl *pinctrl;
	struct pinctrl_state *gps_lna_init;
	struct pinctrl_state *gps_lna_oh;
	struct pinctrl_state *gps_lna_ol;
	u32 gps_lna_pin;

	/* HIF_ON (MCU CUPC R) sampled before system suspend, for resume logs. */
	u32 suspend_hif_on;
};

static struct mtk_consys *g_consys;
static bool mtk_consys_ready;

bool mtk_consys_is_ready(void)
{
	return mtk_consys_ready;
}
EXPORT_SYMBOL_GPL(mtk_consys_is_ready);

/**
 * mtk_consys_get_emi_res - address/size of the shared CONNSYS EMI window
 * @base: filled with the AP physical base of the reserved EMI region
 * @size: filled with its size
 *
 * The Wi-Fi and Bluetooth firmwares, their ring buffers and the host
 * status block all live in this window. Consumers outside this driver
 * (wlan_consys, providing the gen4m driver's gConEmiPhyBase) must use the
 * very same region, so expose it instead of re-parsing the device tree.
 *
 * Returns 0 on success or -ENODEV when CONNSYS has not probed yet.
 */
int mtk_consys_get_emi_res(phys_addr_t *base, size_t *size)
{
	if (!g_consys || !g_consys->emi_pa)
		return -ENODEV;

	if (base)
		*base = g_consys->emi_pa;
	if (size)
		*size = g_consys->emi_size;

	return 0;
}
EXPORT_SYMBOL_GPL(mtk_consys_get_emi_res);

u32 mtk_consys_get_adie_chipid(void)
{
	return g_consys ? g_consys->adie_chipid : 0;
}
EXPORT_SYMBOL_GPL(mtk_consys_get_adie_chipid);

int mtk_consys_gps_lna_ctrl(bool enable)
{
	struct pinctrl_state *state;

	if (!g_consys || !g_consys->pinctrl)
		return 0;

	if (enable)
		state = g_consys->gps_lna_oh;
	else
		state = g_consys->gps_lna_ol ? g_consys->gps_lna_ol :
					       g_consys->gps_lna_init;

	if (!state)
		return 0;

	return pinctrl_select_state(g_consys->pinctrl, state);
}
EXPORT_SYMBOL_GPL(mtk_consys_gps_lna_ctrl);

u32 mtk_consys_get_gps_lna_pin(void)
{
	return g_consys ? g_consys->gps_lna_pin : 0;
}
EXPORT_SYMBOL_GPL(mtk_consys_get_gps_lna_pin);

/*
 * BT PALDO is VCN33_1_BT. The vendor turns it on before RF calibration and
 * before the BT function is enabled, and off again afterwards
 * (consys_hw_bt_vcn33_ctrl). Regulator core synchronises the VCN33_1_BT and
 * VCN33_1_WIFI enable bits, so enabling "vcn33_1" is enough here.
 */
int mtk_consys_bt_paldo_ctrl(bool enable)
{
	int ret;

	if (!g_consys || !g_consys->vcn33_1)
		return -ENODEV;

	/*
	 * Vendor consys_hw_bt_vcn33_ctrl() returns immediately unless the
	 * companion die is MT6635 ("6631 not supported"). On this phone the
	 * A-die is MT6631, whose VCN33_1_BT rail is already enabled by the
	 * RC-mode setup in pwr_on; touching it here would power the PA down
	 * again and the subsequent BT function-on handler faults.
	 */
	if (enable && g_consys->adie_chipid != 0x6635)
		return 0;

	if (!enable) {
		if (g_consys->adie_chipid != 0x6635)
			return 0;
		regulator_disable(g_consys->vcn33_1);
		return 0;
	}

	regulator_set_voltage(g_consys->vcn33_1, 3300000, 3300000);
	ret = regulator_enable(g_consys->vcn33_1);
	if (ret)
		return ret;

	/* Give the PA supply time to settle before the MCU starts using it. */
	usleep_range(300, 400);
	return 0;
}
EXPORT_SYMBOL_GPL(mtk_consys_bt_paldo_ctrl);

/*
 * MT6359P RC-mode PMIC setup.
 *
 * With CONSYS_RC_MODE_ENABLE the vendor does not rely on the regulator
 * framework alone: consys_hw_vcn18_ctrl()/consys_hw_vcn33_primary_rc_mode_enable()
 * additionally program the SRCLKEN hardware-vote bits of VCN18, VCN33_1 and
 * VCN33_2 ("HW_OP_EN = 1, HW_OP_CFG = 0", SW_LP = 0). These votes are what
 * keeps the rails up when the MCU switches SRCLKEN during RF calibration.
 *
 */
#define MT6359P_LDO_VCN33_1_CON0	0x1be2
#define MT6359P_LDO_VCN33_1_OP_EN	0x1be8
#define MT6359P_LDO_VCN33_1_OP_EN_SET	0x1bea
#define MT6359P_LDO_VCN33_1_OP_CFG	0x1bee
#define MT6359P_LDO_VCN33_1_OP_CFG_SET	0x1bf0
#define MT6359P_LDO_VCN33_2_CON0	0x1c08
#define MT6359P_LDO_VCN33_2_OP_EN	0x1c0e
#define MT6359P_LDO_VCN33_2_OP_EN_SET	0x1c10
#define MT6359P_LDO_VCN33_2_OP_CFG	0x1c14
#define MT6359P_LDO_VCN33_2_OP_CFG_SET	0x1c16
#define MT6359P_LDO_VCN13_CON0		0x1c1c
#define MT6359P_LDO_VCN13_OP_EN_SET	0x1c24
#define MT6359P_LDO_VCN13_OP_CFG_SET	0x1c2a
#define MT6359P_LDO_VCN18_CON0		0x1c2e
#define MT6359P_LDO_VCN18_OP_EN		0x1c34
#define MT6359P_LDO_VCN18_OP_EN_SET	0x1c36
#define MT6359P_LDO_VCN18_OP_CFG		0x1c3a
#define MT6359P_LDO_VCN18_OP_CFG_SET	0x1c3c
#define MT6359_LDO_LP_BIT		BIT(1)

/*
 * MT6359 DCXO_CW00 controls the external clock buffers. XO_WCN (buffer 2)
 * feeds the MT6631 reference clock. The stock configuration leaves it in
 * "EN_BB_G" mode (bit 3 set, EN_M clear), i.e. gated by the modem. With no
 * modem running in mainline that gate never opens, so force it to manual
 * mode and enable it explicitly around RF calibration.
 */
#define MT6359_DCXO_CW00		0x0788
#define MT6359_DCXO_CW00_SET		0x078a
#define MT6359_DCXO_CW00_CLR		0x078c
#define MT6359_XO_EXTBUF2_MODE_MASK	0x3
#define MT6359_XO_EXTBUF2_MODE_SHIFT	3
#define MT6359_XO_EXTBUF2_EN_M_MASK	0x1
#define MT6359_XO_EXTBUF2_EN_M_SHIFT	5

static struct regmap *g_pmic_regmap;

static struct regmap *mtk_consys_get_pmic_regmap(void)
{
	struct device_node *np;
	struct platform_device *pdev;
	struct regmap *map;

	if (g_pmic_regmap)
		return g_pmic_regmap;

	np = of_find_compatible_node(NULL, NULL, "mediatek,mt6359");
	if (!np)
		return NULL;

	pdev = of_find_device_by_node(np);
	of_node_put(np);
	if (!pdev)
		return NULL;

	/* The MT6397 MFD inherits its regmap from the PMIC wrapper parent. */
	map = dev_get_regmap(pdev->dev.parent, NULL);
	if (!map)
		map = dev_get_regmap(&pdev->dev, NULL);

	g_pmic_regmap = map;
	return map;
}

static int mtk_consys_pmic_rc_vote(struct regmap *map,
				    u32 op_en_reg, u32 op_cfg_reg,
				    u32 con0_reg, u32 op_en, u32 op_cfg)
{
	int bit;
	int ret;

	for (bit = 0; bit < 32; bit++) {
		if (!(op_en & BIT(bit)))
			continue;
		ret = regmap_write(map, op_en_reg, BIT(bit));
		if (ret)
			return ret;
		ret = regmap_update_bits(map, op_cfg_reg, BIT(bit), BIT(bit) & op_cfg);
		if (ret)
			return ret;
	}
	return regmap_update_bits(map, con0_reg, MT6359_LDO_LP_BIT, 0);
}

int mtk_consys_pmic_rc_setup(void)
{
	struct regmap *map = mtk_consys_get_pmic_regmap();
	int ret;

	if (!map)
		return -EPROBE_DEFER;

	/* VCN18: PMRC_EN[7][6][5][4] */
	ret = mtk_consys_pmic_rc_vote(map, MT6359P_LDO_VCN18_OP_EN_SET,
				MT6359P_LDO_VCN18_OP_CFG,
				MT6359P_LDO_VCN18_CON0,
				BIT(7) | BIT(6) | BIT(5) | BIT(4), 0);
	if (ret)
		return ret;

	/* VCN33_1 (BT PA on MT6631): PMRC_EN[7][6][5][4] */
	ret = mtk_consys_pmic_rc_vote(map, MT6359P_LDO_VCN33_1_OP_EN_SET,
				MT6359P_LDO_VCN33_1_OP_CFG,
				MT6359P_LDO_VCN33_1_CON0,
				BIT(7) | BIT(6) | BIT(5) | BIT(4), 0);
	if (ret)
		return ret;

	/*
	 * VCN33_2 is the VCN28 rail the calibration reads efuse through. In
	 * co-clock mode the vendor only votes PMRC_EN[7] and [4]
	 * (co_clock_flag = 1 in WMT_SOC.cfg skips the [6]/[5] pair).
	 */
	ret = mtk_consys_pmic_rc_vote(map, MT6359P_LDO_VCN33_2_OP_EN_SET,
				MT6359P_LDO_VCN33_2_OP_CFG,
				MT6359P_LDO_VCN33_2_CON0, BIT(7) | BIT(4), 0);
	if (ret)
		return ret;

	{
		unsigned int v18 = 0, v33_1 = 0, v33_2 = 0, lp18 = 0;

		ret = regmap_read(map, MT6359P_LDO_VCN18_OP_EN, &v18);
		if (ret)
			return ret;
		ret = regmap_read(map, MT6359P_LDO_VCN33_1_OP_EN, &v33_1);
		if (ret)
			return ret;
		ret = regmap_read(map, MT6359P_LDO_VCN33_2_OP_EN, &v33_2);
		if (ret)
			return ret;
		ret = regmap_read(map, MT6359P_LDO_VCN18_CON0, &lp18);
		if (ret)
			return ret;
		pr_info("mtk-consys: PMIC RC votes vcn18=0x%x vcn33_1=0x%x vcn33_2=0x%x vcn18_con0=0x%x\n",
			v18, v33_1, v33_2, lp18);
	}

	return 0;
}
EXPORT_SYMBOL_GPL(mtk_consys_pmic_rc_setup);

/*
 * Force the MT6631 reference clock (XO_WCN / DCXO buffer 2) on. The vendor
 * clock-buffer driver normally leaves this buffer in BB-gate mode, which
 * requires a running modem to turn the clock on. Mainline has no modem, so
 * RF calibration would otherwise run with a dead reference clock.
 */
int mtk_consys_xo_wcn_ctrl(bool enable)
{
	struct regmap *map = mtk_consys_get_pmic_regmap();
	unsigned int cw00 = 0;
	int ret;

	if (!map)
		return -EPROBE_DEFER;

	/* Switch buffer 2 to manual mode, then drive EN_M directly. */
	ret = regmap_write(map, MT6359_DCXO_CW00_CLR,
		     MT6359_XO_EXTBUF2_MODE_MASK << MT6359_XO_EXTBUF2_MODE_SHIFT);
	if (ret)
		return ret;
	if (enable)
		ret = regmap_write(map, MT6359_DCXO_CW00_SET,
			     MT6359_XO_EXTBUF2_EN_M_MASK << MT6359_XO_EXTBUF2_EN_M_SHIFT);
	else
		ret = regmap_write(map, MT6359_DCXO_CW00_CLR,
			     MT6359_XO_EXTBUF2_EN_M_MASK << MT6359_XO_EXTBUF2_EN_M_SHIFT);
	if (ret)
		return ret;

	ret = regmap_read(map, MT6359_DCXO_CW00, &cw00);
	if (ret)
		return ret;
	pr_info("mtk-consys: XO_WCN %s, DCXO_CW00=0x%04x (mode=%u en_m=%u)\n",
		enable ? "on" : "off", cw00,
		(cw00 >> MT6359_XO_EXTBUF2_MODE_SHIFT) & MT6359_XO_EXTBUF2_MODE_MASK,
		(cw00 >> MT6359_XO_EXTBUF2_EN_M_SHIFT) & MT6359_XO_EXTBUF2_EN_M_MASK);

	return 0;
}
EXPORT_SYMBOL_GPL(mtk_consys_xo_wcn_ctrl);

/*
 * Wi-Fi PALDO, mapped from the vendor's consys_hw_wifi_vcn33_ctrl().
 *
 * That function starts with `if (adie != MT6635) return 0;` ("6631 not
 * supported").  PECM30 reports A-die 0x6631, where the Wi-Fi/BT combo is
 * fed from the same VCN33_1 rail that consys_hw_vcn18_ctrl() already raises
 * at CONNSYS power-on, and VCN33_2 stays at its 2.8 V "efuse/VCN28"
 * setting.  So for this board the vendor touches no rail here and neither
 * should we: re-programming VCN33_2 to 3.3 V at Wi-Fi power-on would be a
 * deviation from stock with no vendor code behind it.
 *
 * Only the MT6635 companion die has a separate Wi-Fi PA rail
 * (VCN33_1_WIFI + VCN33_2_WIFI voted through PMRC_EN[6]/[5] and [6] in RC
 * mode).  Keep that path complete so the driver also behaves correctly if
 * the die is ever reported as 0x6635, but do not run it on MT6631.
 */
int mtk_consys_wifi_paldo_ctrl(bool enable)
{
	struct regmap *map;
	int ret;

	if (!g_consys)
		return -ENODEV;

	if (g_consys->adie_chipid != CONSYS_ADIE_MT6635) {
		if (enable)
			dev_info(g_consys->dev,
				 "Wi-Fi PALDO: no-op on A-die 0x%04x, VCN33 rails stay as CONNSYS set them\n",
				 g_consys->adie_chipid);
		return 0;
	}

	if (!enable)
		return 0;

	/*
	 * RC mode: hardware votes keep the rails up while the MCU switches its
	 * reference clock.  consys_hw_wifi_vcn33_rc_mode_enable() votes
	 * PMRC_EN[6] and [5] on VCN33_1 and PMRC_EN[6] on VCN33_2 with
	 * HW_OP_CFG = 0, and clears SW_LP.
	 */
	map = mtk_consys_get_pmic_regmap();
	if (map) {
		regmap_write(map, MT6359P_LDO_VCN33_1_OP_EN_SET, BIT(6));
		regmap_write(map, MT6359P_LDO_VCN33_1_OP_CFG_SET, 0);
		regmap_write(map, MT6359P_LDO_VCN33_1_OP_EN_SET, BIT(5));
		regmap_write(map, MT6359P_LDO_VCN33_1_OP_CFG_SET, 0);
		regmap_update_bits(map, MT6359P_LDO_VCN33_1_CON0,
				   MT6359_LDO_LP_BIT, 0);

		regmap_write(map, MT6359P_LDO_VCN33_2_OP_EN_SET, BIT(6));
		regmap_write(map, MT6359P_LDO_VCN33_2_OP_CFG_SET, 0);
		regmap_update_bits(map, MT6359P_LDO_VCN33_2_CON0,
				   MT6359_LDO_LP_BIT, 0);
	}

	if (g_consys->vcn33_1) {
		regulator_set_voltage(g_consys->vcn33_1, 3300000, 3300000);
		ret = regulator_enable(g_consys->vcn33_1);
		if (ret)
			return ret;
	}

	if (g_consys->vcn33_2) {
		regulator_set_voltage(g_consys->vcn33_2, 3300000, 3300000);
		ret = regulator_enable(g_consys->vcn33_2);
		if (ret)
			return ret;
	}

	dev_info(g_consys->dev, "Wi-Fi PALDO on (MT6635 companion die)\n");

	usleep_range(300, 400);
	return 0;
}
EXPORT_SYMBOL_GPL(mtk_consys_wifi_paldo_ctrl);

/*
 * The MCU exposes a 42-entry PC history through the HIF debug index
 * register. This is the exact sequence vendor
 * dump_conn_mcu_pc_log_mt6853() walks: select the slot in 0x14 (bits 6:1),
 * then read the captured PC from 0x104. Slots 0..40 hold backtrace frames
 * (index steps by two), slot 41 (0x7e) selects the current PC.
 */
#define CONSYS_MCU_PC_LOG_ENTRIES	42

int mtk_consys_mcu_pc_log(u32 *log, unsigned int count)
{
	unsigned int i;

	if (!g_consys || !g_consys->hif_base)
		return -ENODEV;
	if (!log || !count)
		return -EINVAL;

	count = min(count, (unsigned int)CONSYS_MCU_PC_LOG_ENTRIES);

	for (i = 0; i < count; i++) {
		u32 sel = (i < CONSYS_MCU_PC_LOG_ENTRIES - 1) ? i * 2 : 0x7e;
		u32 val = readl(g_consys->hif_base + CONSYS_HIF_DBG_SEL);

		val = (val & ~CONSYS_HIF_DBG_SEL_MASK) |
		      (sel & CONSYS_HIF_DBG_SEL_MASK);
		writel(val, g_consys->hif_base + CONSYS_HIF_DBG_SEL);
		log[i] = readl(g_consys->hif_base + CONSYS_HIF_ON_CR);
	}

	return count;
}
EXPORT_SYMBOL_GPL(mtk_consys_mcu_pc_log);

int mtk_consys_btif_wakeup(void)
{
	void __iomem *base;

	if (!g_consys || !g_consys->btif_base)
		return -ENODEV;

	base = g_consys->btif_base;

	/* PIO mode for TX/RX with the RX timeout counter auto reset */
	writel((readl(base + BTIF_DMA_EN) & ~(BTIF_DMA_EN_RX | BTIF_DMA_EN_TX)) |
	       BTIF_DMA_EN_AUTORST, base + BTIF_DMA_EN);

	/* Pulse CONNSYS BT wakeup line: bit 0 low for 128..160 us, then high */
	writel(readl(base + BTIF_WAKE) & ~0x1, base + BTIF_WAKE);
	usleep_range(128, 160);
	writel(readl(base + BTIF_WAKE) | 0x1, base + BTIF_WAKE);
	usleep_range(1000, 2000);

	return 0;
}
EXPORT_SYMBOL_GPL(mtk_consys_btif_wakeup);

/*
 * The 8250 core only waits for its own shift register, not for the BTIF
 * FIFO. Before the host may switch from raw patch streaming back to STP
 * framing it has to be sure the whole FIFO has been pushed out, otherwise
 * the trailing patch bytes swallow the following reset frame.
 */
int mtk_consys_btif_wait_tx_empty(unsigned int timeout_us)
{
	void __iomem *base;
	u32 lsr;

	if (!g_consys || !g_consys->btif_base)
		return -ENODEV;

	base = g_consys->btif_base;

	while (timeout_us--) {
		lsr = readl(base + BTIF_LSR);
		if (lsr & BIT(6))
			return 0;
		udelay(1);
	}

	return -ETIMEDOUT;
}
EXPORT_SYMBOL_GPL(mtk_consys_btif_wait_tx_empty);

int mtk_consys_btif_hw_init(void)
{
	void __iomem *base;
	u32 fcr;

	if (!g_consys || !g_consys->btif_base)
		return -ENODEV;

	base = g_consys->btif_base;

	/* In stock kernel hal_btif_hw_init (0xc3a380), LCR is cleared to 0 */
	writel(0x00, base + BTIF_LCR);

	/* New handshake mode, matching the vendor hal_btif_hw_init() */
	writel(1, base + BTIF_HANDSHAKE);

	/* Pulse the RX then the TX FIFO clear bit */
	fcr = readl(base + BTIF_IIR_FCR);
	writel(fcr | BTIF_FCR_CLR_RX, base + BTIF_IIR_FCR);
	writel(fcr & ~BTIF_FCR_CLR_RX, base + BTIF_IIR_FCR);
	writel(fcr | BTIF_FCR_CLR_TX, base + BTIF_IIR_FCR);
	writel(fcr & ~BTIF_FCR_CLR_TX, base + BTIF_IIR_FCR);

	/*
	 * Vendor BTIF_TRI_LVL layout: TX threshold in bits 3:0, RX threshold in
	 * bits 6:4, loopback in bit 7. An RX threshold of 0 keeps an RX
	 * interrupt asserted with an empty FIFO.
	 */
	writel(BTIF_TRI_LVL_TX(BTIF_TRI_TX_THRESHOLD) |
	       BTIF_TRI_LVL_RX(BTIF_TRI_RX_THRESHOLD), base + BTIF_TRI_LVL);

	/* PIO for both directions, RX timeout counter auto reset */
	writel((readl(base + BTIF_DMA_EN) & ~(BTIF_DMA_EN_RX | BTIF_DMA_EN_TX)) |
	       BTIF_DMA_EN_AUTORST, base + BTIF_DMA_EN);

	/* RX interrupt enabled, TX interrupt left to the tty layer */
	writel(BTIF_IER_RX, base + BTIF_IER);

	/* Send wakeup pulse */
	mtk_consys_btif_wakeup();

	dev_info(g_consys->dev, "BTIF initialized: dma=0x%08x, tri=0x%08x, wake=0x%08x, hsk=0x%08x, lcr=0x%08x, ier=0x%08x\n",
		 readl(base + BTIF_DMA_EN), readl(base + BTIF_TRI_LVL),
		 readl(base + BTIF_WAKE), readl(base + BTIF_HANDSHAKE),
		 readl(base + BTIF_LCR), readl(base + BTIF_IER));

	return 0;
}
EXPORT_SYMBOL_GPL(mtk_consys_btif_hw_init);

static int mtk_consys_load_firmware(struct device *dev, void __iomem *emi_va,
				    const char *name, size_t offset, size_t max_size)
{
	const struct firmware *fw;
	size_t copy_size, src_offset = 0;
	int ret;

	ret = request_firmware(&fw, name, dev);
	if (ret) {
		dev_err(dev, "Failed to load firmware %s: %d\n", name, ret);
		return ret;
	}

	/* Vendor wmt_drv.ko skips 48-byte ALPS header for EMI RAM firmware */
	if (fw->size >= 48 && memcmp(fw->data + 16, "ALPS", 4) == 0) {
		src_offset = 48;
		copy_size = fw->size - 48;
	} else {
		copy_size = fw->size;
	}

	if (copy_size > max_size) {
		dev_err(dev, "Firmware %s exceeds allocated size (%zu > %zu)\n",
			name, copy_size, max_size);
		release_firmware(fw);
		return -EINVAL;
	}

	memcpy_toio(emi_va + offset, fw->data + src_offset, copy_size);
	dev_info(dev, "Loaded %s (%zu bytes, src_offset=%zu) to EMI offset 0x%zx\n",
		 name, copy_size, src_offset, offset);
	release_firmware(fw);
	return 0;
}

/*
 * Open the CONNSYS EMI window to the AP and CONNSYS domains.
 *
 * The vendor does this from consys_emi_mpu_set_region_protection() using
 * mtk_emimpu_*(); that driver is absent from mainline, so the same SMC is
 * issued directly, following the exact ABI of mtk_emimpu_set_protection():
 *
 *   - the descriptor is (address >> addr_align) | (region << 24) for the
 *     start, and (address >> addr_align) | (dgroup << 24) for the end;
 *   - addr_align is 16, so raw[31:16] is the aligned address;
 *   - one SMC has to be issued per 8-domain group, with the APC word built
 *     as 8 x 3-bit permissions, and every domain that is not explicitly
 *     allowed defaults to FORBIDDEN (5).
 *
 * Sending a single word with a zero APC (as an earlier revision did) leaves
 * all other domains forbidden and, more importantly, the ATF rejects a
 * descriptor whose end address lacks the group index - which wedges the
 * CONNSYS MCU so badly that even the patch reset stops answering.
 */
#define MTK_EMIMPU_REGION_CONN		27
#define MTK_EMIMPU_ADDR_ALIGN		16
#define MTK_EMIMPU_DOMAIN_CNT		16
#define MTK_EMIMPU_DGROUP_CNT		(MTK_EMIMPU_DOMAIN_CNT / 8)
#define MTK_EMIMPU_NO_PROTECTION	0
#define MTK_EMIMPU_FORBIDDEN		5
#define MTK_EMIMPU_DOMAIN_AP		0
#define MTK_EMIMPU_DOMAIN_CONN		2

static void mtk_consys_emi_mpu_setup(struct mtk_consys *consys)
{
	struct arm_smccc_res res;
	u32 start_val, group_apc;
	u64 start, end;
	int dgroup, domain;

	start = consys->emi_pa;
	end = consys->emi_pa + consys->emi_size - 1;

	start_val = (u32)(start >> MTK_EMIMPU_ADDR_ALIGN) |
		    (MTK_EMIMPU_REGION_CONN << 24);

	for (dgroup = MTK_EMIMPU_DGROUP_CNT - 1; dgroup >= 0; dgroup--) {
		u32 end_val = (u32)(end >> MTK_EMIMPU_ADDR_ALIGN) |
			      (dgroup << 24);

		group_apc = 0;
		for (domain = 0; domain < 8; domain++) {
			unsigned int domain_id = dgroup * 8 + domain;
			u32 permission = MTK_EMIMPU_FORBIDDEN;

			if (domain_id == MTK_EMIMPU_DOMAIN_AP ||
			    domain_id == MTK_EMIMPU_DOMAIN_CONN)
				permission = MTK_EMIMPU_NO_PROTECTION;
			group_apc |= permission << (domain * 3);
		}

		arm_smccc_smc(MTK_SIP_EMIMPU_CONTROL, MTK_EMIMPU_SET,
			      start_val, end_val, group_apc, 0, 0, 0, &res);
		pr_info("mtk-consys: EMI MPU region %d dgroup %d 0x%llx-0x%llx apc=0x%08x ret=%ld\n",
			MTK_EMIMPU_REGION_CONN, dgroup, start, end, group_apc,
			(long)res.a0);
	}
}

static void mtk_consys_set_if_pinmux(struct device *dev, bool enable)
{
	void __iomem *iocfg;
	void __iomem *driving;
	u32 val;

	iocfg = ioremap(IOCFG_BASE_ADDR, 0x1000);
	if (!iocfg) {
		dev_err(dev, "Failed to ioremap iocfg 0x%08x\n", IOCFG_BASE_ADDR);
		return;
	}

	driving = ioremap(DRIVING_BASE_ADDR, 0x100);
	if (!driving) {
		dev_err(dev, "Failed to ioremap driving 0x%08x\n", DRIVING_BASE_ADDR);
		iounmap(iocfg);
		return;
	}

	if (enable) {
		/*
		 * Exact vendor consys_set_if_pinmux() sequence:
		 *   0x10005480 = 0x11111111                (CONN_MCU_* pins)
		 *   0x10005490 = (old & 0xfffff000) | 0x111  (CONN_WF_CTRL0..2)
		 *   0x11ea0000 = (old & 0xc003ffff) | 0x08240000 (2 mA driving)
		 *   0x11ea0010 = (old & 0xffe00000) | 0x1
		 */
		writel(0x11111111, iocfg + 0x480);

		val = readl(iocfg + 0x490);
		val = (val & 0xfffff000) | 0x111;
		writel(val, iocfg + 0x490);

		val = readl(driving + 0x00);
		val = (val & 0xc003ffff) | 0x08240000;
		writel(val, driving + 0x00);

		val = readl(driving + 0x10);
		val = (val & 0xffe00000) | 0x1;
		writel(val, driving + 0x10);
	} else {
		writel(0x0, iocfg + 0x480);
		val = readl(iocfg + 0x490);
		val &= ~0xfff;
		writel(val, iocfg + 0x490);
	}

	iounmap(driving);
	iounmap(iocfg);
	dev_info(dev, "CONSYS pinmux & driving configured (enable=%d)\n", enable);
}

static void mtk_consys_coclock_init(struct device *dev)
{
	void __iomem *coclock;
	void __iomem *srclken;
	u32 srclken_val = 0;

	coclock = ioremap(0x180c1200, 0x100);
	if (!coclock) {
		dev_warn(dev, "Failed to ioremap coclock 0x180c1200\n");
		return;
	}

	srclken = ioremap(0x1000f800, 0x10);
	if (srclken) {
		srclken_val = readl(srclken + 0x4);
		iounmap(srclken);
	}

	dev_info(dev, "Co-clock init: srclken_val=0x%08x\n", srclken_val);

	if (srclken_val & BIT(0)) {
		/*
		 * Vendor consys_set_xo_osc_ctrl() picks the value from
		 * wmt_plat_soc_co_clock_flag_get(): with co_clock_flag = 1
		 * (WMT_SOC.cfg on this phone) it programs
		 * CONSYS_COCLOCK_RC_CTL_1_XO_VALUE, i.e. 0x02080706. The
		 * TCXO variant (0x02434241) is only used when the flag is 0.
		 * Stock calibration succeeds with 0x02080706, so match it.
		 */
		u32 val = 0x02080706;
		writel(val, coclock + 0x44);
		writel(readl(coclock + 0x48) & ~0x10000, coclock + 0x48);
		writel(val, coclock + 0x4c);
		writel(readl(coclock + 0x50) & ~0x10000, coclock + 0x50);
		writel(val, coclock + 0x54);
		writel(readl(coclock + 0x58) & ~0x10000, coclock + 0x58);
		writel(val, coclock + 0x5c);
		writel(readl(coclock + 0x60) & ~0x10000, coclock + 0x60);
		writel(readl(coclock + 0x40) | 0x1010, coclock + 0x40);
		writel(readl(coclock + 0x40) | 0x2020, coclock + 0x40);
		writel(readl(coclock + 0x40) | 0x4040, coclock + 0x40);
		writel(readl(coclock + 0x40) | 0x8080, coclock + 0x40);
		writel(readl(coclock + 0x40) & ~0x100, coclock + 0x40);
	} else {
		writel(readl(coclock + 0x40) & ~0x80, coclock + 0x40);
		writel((readl(coclock + 0x00) & 0xffff0000) | 0x708, coclock + 0x00);
		writel((readl(coclock + 0x04) & 0xffff00fe) | 0x600, coclock + 0x04);
	}

	dev_info(dev, "Co-clock configured: 0x00=0x%08x, 0x04=0x%08x, 0x40=0x%08x\n",
		 readl(coclock + 0x00), readl(coclock + 0x04), readl(coclock + 0x40));
	iounmap(coclock);
}

static int mtk_consys_rf_spi_read(struct mtk_consys *consys, u32 addr, u32 *val)
{
	u32 status;
	int ret;

	/* Wait for the bridge to finish any previous transaction. */
	ret = readl_poll_timeout(consys->rf_spi_base, status,
				 !(status & CONSYS_RF_SPI_BUSY), 500, 5000);
	if (ret)
		return ret;

	writel(addr, consys->rf_spi_base + CONSYS_RF_SPI_TOP_ADDR);
	writel(0, consys->rf_spi_base + CONSYS_RF_SPI_TOP_WDAT);

	ret = readl_poll_timeout(consys->rf_spi_base, status,
				 !(status & CONSYS_RF_SPI_RD_BUSY), 500, 10000);
	if (ret)
		return ret;

	*val = readl(consys->rf_spi_base + CONSYS_RF_SPI_TOP_RDAT);
	return 0;
}

/*
 * Probe the companion A-die through the host SPI bridge. This has to happen
 * while CONNSYS is powered and the MCU is still held in reset, exactly like
 * the vendor consys_adie_chipid_checking_flow(). A failing probe is not fatal
 * for Bluetooth, but the result gates the A-die specific register setup.
 */
static u32 mtk_consys_adie_detect(struct mtk_consys *consys)
{
	struct device *dev = consys->dev;
	u32 val = 0;
	int ret;

	if (!consys->top_misc_on_base || !consys->rf_spi_base) {
		dev_warn(dev, "A-die probe unavailable (missing register window)\n");
		return 0;
	}

	writel(readl(consys->top_misc_on_base + CONSYS_ON_ADIE_CTL_OFFSET) |
	       CONSYS_ON_ADIE_CTL_EN,
	       consys->top_misc_on_base + CONSYS_ON_ADIE_CTL_OFFSET);
	usleep_range(150, 200);

	ret = mtk_consys_rf_spi_read(consys, CONSYS_RF_SPI_PRIMARY_ADDR, &val);

	writel(readl(consys->top_misc_on_base + CONSYS_ON_ADIE_CTL_OFFSET) &
	       ~CONSYS_ON_ADIE_CTL_EN,
	       consys->top_misc_on_base + CONSYS_ON_ADIE_CTL_OFFSET);

	if (ret) {
		dev_warn(dev, "A-die SPI transaction timed out (%d)\n", ret);
		return 0;
	}

	consys->adie_chipid = val >> 16;
	dev_info(dev, "A-die chip id = 0x%04x (raw SPI read 0x%08x)\n",
		 consys->adie_chipid, val);

	return consys->adie_chipid;
}

static void mtk_consys_identify_adie(struct mtk_consys *consys)
{
	u32 val;

	if (!consys->top_misc_on_base)
		return;

	val = readl(consys->top_misc_on_base + (CONSYS_IDENTIFY_ADIE_ADDR -
						CONSYS_TOP_MISC_ON_BASE));
	if (consys->adie_chipid == CONSYS_ADIE_MT6631)
		val |= CONSYS_IDENTIFY_ADIE_BIT;
	else
		val &= ~CONSYS_IDENTIFY_ADIE_BIT;

	writel(val, consys->top_misc_on_base + (CONSYS_IDENTIFY_ADIE_ADDR -
						CONSYS_TOP_MISC_ON_BASE));
	dev_info(consys->dev, "CONSYS identify A-die: 0x%08x\n", val);
}



/*
 * The vendor detects the companion A-die in a standalone power cycle before
 * the real BT power-on (mtk_wcn_consys_detect_adie_chipid() runs from
 * wmt_plat_init(), after probe and before any user opens the chip).  It
 * powers CONNSYS on, reads the A-die through the RF SPI bridge, and then
 * powers everything off again.  Keeping the detection inline left the RF SPI
 * bridge and the A-die control block dirty for the following boot, and the
 * calibration handler faulted (EVA=0xF000A574).  Reproduce the vendor's
 * two-stage sequence: mini power cycle here, full power-on below.
 */
static int mtk_consys_adie_power_cycle(struct mtk_consys *consys)
{
	struct device *dev = consys->dev;
	void __iomem *spm;
	void __iomem *toprgu;
	u32 val;
	int ret;

	spm = ioremap(SPM_BASE_ADDR, 0x100);
	if (spm) {
		writel(readl(spm) | 0x0b160001, spm);
		iounmap(spm);
	}

	toprgu = ioremap(TOPRGU_BASE_ADDR, 0x100);
	if (!toprgu)
		return -ENOMEM;

	val = readl(toprgu + TOPRGU_WDT_SWSYS_RST_REG);
	writel((val & 0x00ffffff) | TOPRGU_CONSYS_MCU_RST_BIT | TOPRGU_KEY,
	       toprgu + TOPRGU_WDT_SWSYS_RST_REG);
	udelay(100);

	ret = clk_prepare_enable(consys->ccif_clk);
	if (ret) {
		iounmap(toprgu);
		return ret;
	}

	ret = regulator_set_voltage(consys->vcn18, 1800000, 1800000);
	if (ret)
		goto out_clk;
	ret = regulator_enable(consys->vcn18);
	if (ret)
		goto out_clk;
	udelay(300);

	mtk_consys_set_if_pinmux(dev, true);
	udelay(150);

	writel(0xff, consys->pericfg_base + PERICFG_CLOCK_SQUARER_CR);
	writel(0x1, consys->pericfg_base + PERICFG_CON_PWR_ON);
	usleep_range(10, 20);

	val = readl(consys->infracfg_base + CONSYS_AP2CONN_OSC_EN_REG);
	writel(val & ~BIT(9), consys->infracfg_base + CONSYS_AP2CONN_OSC_EN_REG);
	usleep_range(64, 96);
	writel(val | BIT(9), consys->infracfg_base + CONSYS_AP2CONN_OSC_EN_REG);
	usleep_range(64, 96);

	ret = readl_poll_timeout(consys->rf_base + CONSYS_RF_VERSION_CR, val,
				 val == CONSYS_RF_VERSION_EXPECT, 20000, 500000);
	if (ret)
		dev_warn(dev, "A-die mini cycle: RF version 0x%08x (ret=%d)\n",
			 val, ret);

	/* Vendor consys_adie_chipid_checking_flow() programs the AFE words and
	 * the co-clock XO values while the MCU is still held in reset. */
	if (consys->rf_tuning_base) {
		writel(0x0, consys->rf_tuning_base + 0x10);
		writel(0x144b0160, consys->rf_tuning_base + 0x18);
		writel(0x10990c13, consys->rf_tuning_base + 0x40);
		writel(0xcd258051, consys->rf_tuning_base + 0x58);
		writel(0xc5258251, consys->rf_tuning_base + 0x78);
		writel(0xc5258251, consys->rf_tuning_base + 0x94);
		writel(0x10990c13, consys->rf_tuning_base + 0x100);
	}
	mtk_consys_coclock_init(dev);
	mtk_consys_adie_detect(consys);

	/* Vendor powers CONNSYS completely down after the detection. */
	writel(0x0, consys->pericfg_base + PERICFG_CON_PWR_ON);
	usleep_range(100, 200);
	mtk_consys_set_if_pinmux(dev, false);
	regulator_disable(consys->vcn18);
	udelay(300);

out_clk:
	clk_disable_unprepare(consys->ccif_clk);
	iounmap(toprgu);
	return ret;
}

static int mtk_consys_regulators_enable(struct mtk_consys *consys)
{
	struct regulator *rails[] = {
		consys->vcn18, consys->vcn13, consys->vcn33_1, consys->vcn33_2,
	};
	const int voltages[] = { 1800000, 1300000, 3300000, 2800000 };
	int count = ARRAY_SIZE(rails);
	int index, ret;

	for (index = 0; index < count; index++) {
		if (index == 1 && consys->adie_chipid != CONSYS_ADIE_MT6635)
			continue;
		ret = regulator_set_voltage(rails[index], voltages[index], voltages[index]);
		if (ret)
			return ret;
	}

	for (index = 0; index < count; index++) {
		if (index == 1 && consys->adie_chipid != CONSYS_ADIE_MT6635)
			continue;
		ret = regulator_enable(rails[index]);
		if (ret)
			goto disable_rails;
	}
	return 0;

disable_rails:
	while (index-- > 0) {
		if (index == 1 && consys->adie_chipid != CONSYS_ADIE_MT6635)
			continue;
		regulator_disable(rails[index]);
	}
	return ret;
}

static void mtk_consys_regulators_disable(struct mtk_consys *consys)
{
	regulator_disable(consys->vcn33_2);
	regulator_disable(consys->vcn33_1);
	if (consys->adie_chipid == CONSYS_ADIE_MT6635)
		regulator_disable(consys->vcn13);
	regulator_disable(consys->vcn18);
}

static int mtk_consys_hw_init(struct mtk_consys *consys)
{
	struct device *dev = consys->dev;
	void __iomem *spm;
	void __iomem *toprgu;
	void __iomem *ccif4;
	u32 val;
	int ret;
	ret = mtk_consys_pmic_rc_setup();
	if (ret)
		return dev_err_probe(dev, ret, "Failed to configure PMIC RC votes\n");

	/*
	 * 0. Detect the A-die exactly like the vendor: a separate mini
	 * power cycle that ends with CONNSYS powered off.  The real power-on
	 * below then starts from a clean RF SPI / A-die state.
	 */
	ret = mtk_consys_adie_power_cycle(consys);
	if (ret)
		return dev_err_probe(dev, ret, "A-die mini power cycle failed\n");
	dev_info(dev, "A-die detection cycle done: chip id 0x%04x\n",
		 consys->adie_chipid);

	/* 1. Unlock SPM and hold CONNSYS MCU in reset via TOPRGU */
	spm = ioremap(SPM_BASE_ADDR, 0x100);
	if (spm) {
		writel(readl(spm) | 0x0b160001, spm);
		iounmap(spm);
	}

	toprgu = ioremap(TOPRGU_BASE_ADDR, 0x100);
	if (!toprgu) {
		dev_err(dev, "Failed to ioremap toprgu at 0x%08x\n", TOPRGU_BASE_ADDR);
		return -ENOMEM;
	}

	/* Assert CONNSYS MCU reset in TOPRGU (WDT_SWSYS_RST bit 12) */
	val = readl(toprgu + TOPRGU_WDT_SWSYS_RST_REG);
	dev_info(dev, "TOPRGU WDT_SWSYS_RST initial: 0x%08x, MCU reset_cr: 0x%08x\n",
		 val, readl(consys->mcu_base + CONSYS_MCU_RESET_CR));
	writel((val & 0x00ffffff) | TOPRGU_CONSYS_MCU_RST_BIT | TOPRGU_KEY,
	       toprgu + TOPRGU_WDT_SWSYS_RST_REG);
	udelay(100);

	/* MT6631 (primary) only uses VCN18/VCN33; VCN13 is the secondary
	 * die rail and must stay off, as in consys_hw_vcn18_ctrl(). */
	ret = mtk_consys_regulators_enable(consys);
	if (ret) {
		iounmap(toprgu);
		return dev_err_probe(dev, ret, "Failed to enable CONNSYS supplies\n");
	}

	/*
	 * Stock keeps the CONNSYS clock buffer (XO_WCN / DCXO buffer 2) on
	 * for the whole powered session; it is opened from
	 * consys_clock_buffer_ctrl() before the chip-id poll.
	 */
	ret = mtk_consys_xo_wcn_ctrl(true);
	if (ret) {
		mtk_consys_regulators_disable(consys);
		iounmap(toprgu);
		return dev_err_probe(dev, ret, "Failed to enable XO_WCN\n");
	}

	/* 3. Turn on clocks */
	ret = clk_prepare_enable(consys->ccif_clk);
	if (ret) {
		mtk_consys_regulators_disable(consys);
		iounmap(toprgu);
		return dev_err_probe(dev, ret, "Failed to enable ccif clock\n");
	}

	ret = clk_prepare_enable(consys->btif_clk);
	if (ret)
		goto err_disable_ccif;
	ret = clk_prepare_enable(consys->apdma_clk);
	if (ret)
		goto err_disable_btif;

	/* 4. Turn on clock squarer in pericfg and AP2CONN oscillator clock in infracfg */
	writel(0xff, consys->pericfg_base + PERICFG_CLOCK_SQUARER_CR);

	/*
	 * Assert CON_PWR_ON in the AP2MD PCCIF4 mailbox. The vendor's
	 * consys_hw_power_ctrl() writes CON_STA_REG[0] before it polls the
	 * CONNSYS chip id, and it is also what releases the CONNSYS bus to the
	 * AP; without it the RF and A-die register windows read back stale data.
	 */
	writel(0x1, consys->pericfg_base + PERICFG_CON_PWR_ON);
	usleep_range(10, 20);
	dev_info(dev, "CON_PWR_ON asserted (CON_STA_REG=0x%08x)\n",
		 readl(consys->pericfg_base + PERICFG_CON_PWR_ON));

	val = readl(consys->infracfg_base + CONSYS_AP2CONN_OSC_EN_REG);
	writel(val & ~BIT(9), consys->infracfg_base + CONSYS_AP2CONN_OSC_EN_REG);
	usleep_range(64, 96);
	writel(val | BIT(9), consys->infracfg_base + CONSYS_AP2CONN_OSC_EN_REG);
	usleep_range(64, 96);
	dev_info(dev, "CONSYS AP2CONN oscillator enabled: 0x%08x\n",
		 readl(consys->infracfg_base + CONSYS_AP2CONN_OSC_EN_REG));

	/* 5. Configure EMI, Perisys and SSPM shared memory remapping in infracfg */
	val = readl(consys->infracfg_base + INFRACFG_CONSYS_EMI_MAPPING);
	val = (val & 0xfff00000) | ((consys->emi_pa >> 16) & 0xffff);
	writel(val, consys->infracfg_base + INFRACFG_CONSYS_EMI_MAPPING);

	val = readl(consys->infracfg_base + INFRACFG_PERISYS_MAPPING);
	val = (val & 0xfff00000) | 0x1000;
	writel(val, consys->infracfg_base + INFRACFG_PERISYS_MAPPING);

	val = readl(consys->infracfg_base + INFRACFG_SSPM_SMEM_MAPPING);
	val = (val & 0xfff00000) | ((0x7feb0000 >> 16) & 0xffff);
	writel(val, consys->infracfg_base + INFRACFG_SSPM_SMEM_MAPPING);

	/* 6. CONNSYS interface pinmux & driving */
	mtk_consys_set_if_pinmux(dev, true);

	/*
	 * 6.5 Open the EMI MPU region the vendor's
	 * consys_emi_mpu_set_region_protection() programs, using the same
	 * descriptor ABI (see mtk_consys_emi_mpu_setup()).
	 */
	mtk_consys_emi_mpu_setup(consys);

	/* 7. Verify CONNSYS RF chip version */
	ret = readl_poll_timeout(consys->rf_base + CONSYS_RF_VERSION_CR, val,
				 val == CONSYS_RF_VERSION_EXPECT, 20000, 500000);
	if (ret)
		dev_warn(dev, "CONNSYS RF version check: 0x%08x (expected 0x%08x)\n",
			 val, CONSYS_RF_VERSION_EXPECT);
	else
		dev_info(dev, "CONNSYS RF version verified: 0x%08x\n", val);

	/*
	 * 8.4 Vendor consys_hw_reg_ctrl() programs the MT6631 AFE/analogue
	 * words from consys_afe_reg_setting() right after the chip-id poll
	 * and before it releases the MCU reset. Our earlier revision moved
	 * them after the reset release, where 0x180b3100 read back as 0 -
	 * match the vendor order instead.
	 */
	if (consys->rf_tuning_base) {
		writel(0x0, consys->rf_tuning_base + 0x10);
		writel(0x144b0160, consys->rf_tuning_base + 0x18);
		writel(0x10990c13, consys->rf_tuning_base + 0x40);
		writel(0xcd258051, consys->rf_tuning_base + 0x58);
		writel(0xc5258251, consys->rf_tuning_base + 0x78);
		writel(0xc5258251, consys->rf_tuning_base + 0x94);
		writel(0x10990c13, consys->rf_tuning_base + 0x100);
		dev_info(dev, "RF AFE tuning: 0x10=0x%08x 0x18=0x%08x 0x100=0x%08x\n",
			 readl(consys->rf_tuning_base + 0x10),
			 readl(consys->rf_tuning_base + 0x18),
			 readl(consys->rf_tuning_base + 0x100));
	}

	/* 8.5 Apply the A-die identification bit from the mini-cycle result. */
	mtk_consys_identify_adie(consys);

	/*
	 * Match the vendor's pwr_on sequence: enable the CONNSYS AHB bus
	 * timeout, and let the CONNSYS side access EMI in hardware mode.
	 * Without the latter the MCU reads stale data from the BT firmware
	 * window and the WMT handlers take the exception path.
	 */
	writel(CONSYS_AHB_TIMEOUT_VAL, consys->mcu_base + (CONSYS_AHB_TIMEOUT_REG - 0x18002000));
	if (consys->top_misc_on_base)
		writel(readl(consys->top_misc_on_base + CONSYS_ACCESS_EMI_HW_MODE) | BIT(0),
		       consys->top_misc_on_base + CONSYS_ACCESS_EMI_HW_MODE);
	dev_info(dev, "CONNSYS AHB timeout=0x%08x, EMI hw mode=0x%08x\n",
		 readl(consys->mcu_base + (CONSYS_AHB_TIMEOUT_REG - 0x18002000)),
		 consys->top_misc_on_base ?
		 readl(consys->top_misc_on_base + CONSYS_ACCESS_EMI_HW_MODE) : 0);

	/*
	 * 9. Reset only the MCU coredump window, exactly like the vendor's
	 * consys_reset_emi_coredump() (0xF0068000..0xF0107FFF).  The rest of
	 * the reserved EMI window can carry calibration data shared by the
	 * WiFi/BT firmware (stock stores the WiFi calibration result at EMI
	 * offset 0x213580); wiping the whole 4 MiB destroys it before the
	 * first BT calibration runs.
	 */
	memset_io(consys->emi_va + 0x68000, 0, 0x108000 - 0x68000);

	/* 10. Load firmware binaries into EMI reserved memory */
	ret = mtk_consys_load_firmware(dev, consys->emi_va, CONSYS_FW_MCU,
				      CONSYS_EMI_MCU_OFFSET, 0x110000);
	if (ret)
		goto err_disable_all;

	ret = mtk_consys_load_firmware(dev, consys->emi_va, CONSYS_FW_BT,
				      CONSYS_EMI_BT_OFFSET, 0xc0000);
	if (ret)
		goto err_disable_all;

	ret = mtk_consys_load_firmware(dev, consys->emi_va, CONSYS_FW_WIFI,
				      CONSYS_EMI_WIFI_OFFSET, 0x100000);
	if (ret)
		goto err_disable_all;

	/* 11. Write MCU firmware boot pointers */
	writel(CONSYS_MCU_BT_FW_ADDR_VAL, consys->mcu_base + CONSYS_MCU_BT_FW_ADDR_REG);
	writel(CONSYS_MCU_WIFI_FW_ADDR_VAL, consys->mcu_base + CONSYS_MCU_WIFI_FW_ADDR_REG);

	/* 12. Configure Co-clock */
	mtk_consys_coclock_init(dev);

	/* Memory barrier to ensure firmware and register writes are posted */
	wmb();

	/* 13. Set AP CCIF4 sleep handshake busy bit (bit 1) */
	ccif4 = ioremap(CCIF4_BASE_ADDR, 0x1000);
	if (ccif4)
		writel(readl(ccif4 + CCIF4_BUSY_REG) | BIT(1), ccif4 + CCIF4_BUSY_REG);

	/* 14. RELEASE MCU FROM RESET VIA TOPRGU WDT_SWSYS_RST BIT 12 */
	val = readl(toprgu + TOPRGU_WDT_SWSYS_RST_REG);
	dev_info(dev, "TOPRGU WDT_SWSYS_RST before release: 0x%08x\n", val);
	val = (val & 0x77ffefff) | TOPRGU_KEY;
	writel(val, toprgu + TOPRGU_WDT_SWSYS_RST_REG);
	wmb();
	dev_info(dev, "TOPRGU WDT_SWSYS_RST after release: 0x%08x\n",
		 readl(toprgu + TOPRGU_WDT_SWSYS_RST_REG));

	/* 15. Poll MCU reset status register (0x18002600) until it reads 0x1d1e */
	ret = readl_poll_timeout(consys->mcu_base + CONSYS_MCU_RESET_CR, val,
				 val == CONSYS_MCU_RESET_VAL, 5000, 200000);
	if (ret) {
		dev_warn(dev, "CONNSYS MCU reset poll warning: reg 0x%04x (ret=%d), 0x16c=0x%08x, 0x7104=0x%08x, proceeding...\n",
			 val, ret, readl(consys->mcu_base + CONSYS_MCU_PWR_CTL_CR),
			 readl(consys->hif_base + CONSYS_HIF_ON_CR));
	} else {
		dev_info(dev, "CONNSYS MCU running successfully (reset status: 0x%04x, 0x7104: 0x%08x)\n",
			 val, readl(consys->hif_base + CONSYS_HIF_ON_CR));
	}

	/* 16. Clear AP CCIF4 sleep handshake busy bit */
	if (ccif4) {
		writel(readl(ccif4 + CCIF4_BUSY_REG) & ~BIT(1), ccif4 + CCIF4_BUSY_REG);
		iounmap(ccif4);
	}
	iounmap(toprgu);

	/*
	 * Publish the global only once the hardware is actually usable.  On
	 * probe failure devres frees @consys, and leaving g_consys pointing at
	 * it would turn a later mtk_consys_get_emi_res()/paldo call into a
	 * use-after-free.  btif_init() below also needs it.
	 */
	g_consys = consys;
	mtk_consys_ready = true;

	/* 19. Initialize BTIF hardware and pulse wakeup */
	mtk_consys_btif_hw_init();

	return 0;

err_disable_all:
	if (consys->apdma_clk)
		clk_disable_unprepare(consys->apdma_clk);
err_disable_btif:
	if (consys->btif_clk)
		clk_disable_unprepare(consys->btif_clk);
err_disable_ccif:
	clk_disable_unprepare(consys->ccif_clk);
	mtk_consys_regulators_disable(consys);
	if (toprgu)
		iounmap(toprgu);
	return ret;
}

static void mtk_consys_hw_deinit(struct mtk_consys *consys)
{
	void __iomem *toprgu;

	mtk_consys_ready = false;
	/*
	 * Drop the global before devres frees @consys.  Consumers such as the
	 * Wi-Fi WMT shim check mtk_consys_is_ready() first, but keeping the
	 * pointer around after remove() would still be a use-after-free in
	 * any path that races with unbind.
	 */
	g_consys = NULL;

	/* Put MCU into reset via TOPRGU WDT_SWSYS_RST bit 12 */
	toprgu = ioremap(TOPRGU_BASE_ADDR, 0x100);
	if (toprgu) {
		writel((readl(toprgu + TOPRGU_WDT_SWSYS_RST_REG) | TOPRGU_CONSYS_MCU_RST_BIT) | TOPRGU_KEY,
		       toprgu + TOPRGU_WDT_SWSYS_RST_REG);
		iounmap(toprgu);
	}

	writel(0x0, consys->hif_base + CONSYS_HIF_PWR_CR);
	writel(0x0, consys->hif_base + CONSYS_HIF_ON_CR);

	/* Disable AP2CONN oscillator clock buffer */
	if (consys->infracfg_base)
		writel(readl(consys->infracfg_base + CONSYS_AP2CONN_OSC_EN_REG) & ~BIT(9),
		       consys->infracfg_base + CONSYS_AP2CONN_OSC_EN_REG);

	/* Restore pinmux & driving */
	mtk_consys_set_if_pinmux(consys->dev, false);

	if (consys->apdma_clk)
		clk_disable_unprepare(consys->apdma_clk);
	if (consys->btif_clk)
		clk_disable_unprepare(consys->btif_clk);
	clk_disable_unprepare(consys->ccif_clk);
	mtk_consys_regulators_disable(consys);
}

#define CONSYS_EMI_MCU_LOG_OFFSET	0x036500
#define CONSYS_EMI_MCU_LOG_SIZE		0x030000

static int mtk_consys_mcu_log_show(struct seq_file *s, void *data)
{
	struct mtk_consys *consys = s->private;

	if (!consys || !consys->emi_va)
		return -ENODEV;

	seq_write(s, (const void __force *)(consys->emi_va + CONSYS_EMI_MCU_LOG_OFFSET),
		  CONSYS_EMI_MCU_LOG_SIZE);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(mtk_consys_mcu_log);

/*
 * The MCU writes its assertion context into fixed EMI offsets (paged trace
 * 0x400, paged dump 0x8400, full dump 0x10400) and keeps a heartbeat in the
 * CPUPCR register. Both are far more informative than the generic
 * "<EXCEPTION>" text the patch prints on the STP debug channel.
 */
static int mtk_consys_emi_dump_show(struct seq_file *s, void *data)
{
	struct mtk_consys *consys = s->private;
	static const struct {
		const char *name;
		size_t offset;
		size_t size;
	} regions[] = {
		/*
		 * CONSYS_EMI_FW_PHY_BASE (0xF0068000) and the reserved-memory
		 * base are the same RAM, so the vendor offsets apply directly.
		 */
		{ "paged_trace", 0x400, 0x4000 },
		{ "paged_dump", 0x8400, 0x8000 },
		{ "full_dump", 0x10400, 0x1e100 },
		{ "mcu_log", 0x36500, 0x30000 },
		/*
		 * Vendor CONSYS_EMI_COREDUMP_OFFSET / _MEM_SIZE. This is where
		 * the MCU writes the assertion record referenced by the
		 * "EVA=" field of its <EXCEPTION> message.
		 */
		{ "coredump", 0x68000, 0x10000 },
		/*
		 * The patched MCU copies the build times of the images it
		 * actually started into these slots (vendor
		 * CONSYS_EMI_RAM_*_BUILDTIME_OFFSET). Finding the strings here
		 * proves the ROM patch really executed.
		 */
		{ "buildtime", 0x68300, 0x60 },
	};

	if (!consys || !consys->emi_va)
		return -ENODEV;

	for (unsigned int i = 0; i < ARRAY_SIZE(regions); i++) {
		const u8 *p = (const void __force *)(consys->emi_va + regions[i].offset);
		size_t len = min(regions[i].size, consys->emi_size - regions[i].offset);

		seq_printf(s, "=== %s (offset 0x%zx, %zu bytes) ===\n",
			   regions[i].name, regions[i].offset, len);
		seq_hex_dump(s, "", DUMP_PREFIX_OFFSET, 16, 1, p, len, false);
	}

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(mtk_consys_emi_dump);

static int mtk_consys_regs_show(struct seq_file *s, void *data)
{
	struct mtk_consys *consys = s->private;

	if (!consys)
		return -ENODEV;

	seq_printf(s, "mcu_reset_cr   (0x18002600) = 0x%08x\n",
		   readl(consys->mcu_base + CONSYS_MCU_RESET_CR));
	seq_printf(s, "mcu_pwr_ctl_cr (0x1800216c) = 0x%08x\n",
		   readl(consys->mcu_base + CONSYS_MCU_PWR_CTL_CR));
	seq_printf(s, "hif_on         (0x18007104) = 0x%08x\n",
		   readl(consys->hif_base + CONSYS_HIF_ON_CR));
	seq_printf(s, "hif_pwr        (0x18007000) = 0x%08x\n",
		   readl(consys->hif_base + CONSYS_HIF_PWR_CR));
	if (consys->top_misc_on_base) {
		seq_printf(s, "adie_identify  (0x180c1130) = 0x%08x\n",
			   readl(consys->top_misc_on_base +
				 (CONSYS_IDENTIFY_ADIE_ADDR - CONSYS_TOP_MISC_ON_BASE)));
		seq_printf(s, "emi_hw_mode    (0x180c1168) = 0x%08x\n",
			   readl(consys->top_misc_on_base + CONSYS_ACCESS_EMI_HW_MODE));
	}
	seq_printf(s, "pericfg_con_pwr(0x10003314) = 0x%08x\n",
		   readl(consys->pericfg_base + PERICFG_CON_PWR_ON));
	seq_printf(s, "rf_version     (0x180b1010) = 0x%08x\n",
		   readl(consys->rf_base + CONSYS_RF_VERSION_CR));
	seq_printf(s, "cpupcr         (0x18007104) = 0x%08x\n",
		   readl(consys->hif_base + CONSYS_HIF_ON_CR));

	/*
	 * Sample CPUPCR a second time: a live MCU keeps incrementing it, a
	 * halted one leaves it frozen. This distinguishes "the MCU faulted"
	 * from "the MCU is fine but the WMT handler is stuck".
	 */
	mdelay(2);
	seq_printf(s, "cpupcr again   (0x18007104) = 0x%08x\n",
		   readl(consys->hif_base + CONSYS_HIF_ON_CR));

	if (consys->rf_spi_base) {
		u32 die = 0;

		if (!mtk_consys_rf_spi_read(consys, CONSYS_RF_SPI_PRIMARY_ADDR, &die))
			seq_printf(s, "a-die spi read          = 0x%08x\n", die);
		else
			seq_printf(s, "a-die spi read          = <timeout>\n");
	}

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(mtk_consys_regs);

/*
 * Read-only Wi-Fi subsystem snapshot.
 *
 * The shipped gen4m driver gives us the shape of the bring-up: hif_axiProbe()
 * only raises the VCN33_WIFI rails (mtk_wcn_consys_hw_wifi_paldo_ctrl(1)) and
 * then calls the vendor probe, which maps this same 0x18000000 window and
 * allocates its TX/RX rings in the wifi-reserve-memory pool. There is no
 * standalone "switch the radio on" register for us to replay: the CONNSYS MCU
 * owns the Wi-Fi core, and the AP side only ever speaks PDMA plus MCU commands.
 *
 * So what is left to check without a driver is exactly this: does the WF CSR
 * block answer while CONNSYS is up. A read that traps or returns zero is the
 * expected answer until someone writes the host half of the stack.
 */
static int mtk_consys_wf_show(struct seq_file *s, void *data)
{
	struct mtk_consys *consys = s->private;

	if (!consys)
		return -ENODEV;

	seq_printf(s, "mcu_bt_fw_addr   (0x18002504) = 0x%08x\n",
		   readl(consys->mcu_base + CONSYS_MCU_BT_FW_ADDR_REG));
	seq_printf(s, "mcu_wifi_fw_addr (0x18002508) = 0x%08x\n",
		   readl(consys->mcu_base + CONSYS_MCU_WIFI_FW_ADDR_REG));
	seq_printf(s, "hif_on           (0x18007104) = 0x%08x\n",
		   readl(consys->hif_base + CONSYS_HIF_ON_CR));

	if (!consys->wf_base) {
		seq_puts(s, "wf csr window not mapped\n");
		return 0;
	}

	seq_printf(s, "wf_hif_dbg       (0x%08x) = 0x%08x\n",
		   CONSYS_WF_BASE + CONSYS_WF_HIF_DBG,
		   readl(consys->wf_base + CONSYS_WF_HIF_DBG));
	if (consys->top_misc_on_base)
		seq_printf(s, "wf_top_misc      (0x%08x) = 0x%08x\n",
			   CONSYS_WF_BASE + CONSYS_WF_TOP_MISC,
			   readl(consys->top_misc_on_base +
				 (CONSYS_WF_BASE + CONSYS_WF_TOP_MISC -
				  CONSYS_TOP_MISC_ON_BASE)));

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(mtk_consys_wf);

/*
 * The five words connac2x2ShowHifInfo() reads sit in a part of the 0x18000000
 * window that nothing else in this driver touches. If the WF block is clock
 * gated the read can take an external abort, so it is a separate file: read it
 * deliberately rather than as part of a routine status dump.
 */
static int mtk_consys_wf_info_show(struct seq_file *s, void *data)
{
	struct mtk_consys *consys = s->private;
	u32 i;

	if (!consys || !consys->wf_base)
		return -ENODEV;

	for (i = 0; i < CONSYS_WF_HIF_INFO_COUNT; i++) {
		u32 off = CONSYS_WF_HIF_INFO + i * 4;

		seq_printf(s, "wf_hif_info[%u]   (0x%08x) = 0x%08x\n", i,
			   CONSYS_WF_BASE + off,
			   readl(consys->wf_base + off));
	}

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(mtk_consys_wf_info);

static int mtk_consys_pc_log_show(struct seq_file *s, void *data)
{
	struct mtk_consys *consys = s->private;
	u32 log[CONSYS_MCU_PC_LOG_ENTRIES];
	int i, ret;

	if (!consys)
		return -ENODEV;

	ret = mtk_consys_mcu_pc_log(log, ARRAY_SIZE(log));
	if (ret < 0)
		return ret;

	for (i = 0; i < ret; i++)
		seq_printf(s, "pc_log[%02d] sel=0x%02x = 0x%08x\n",
			   i, i < ret - 1 ? i * 2 : 0x7e, log[i]);

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(mtk_consys_pc_log);

/*
 * Dump the MT6359 DCXO / clock-buffer registers. The vendor clock-buffer
 * driver programs the output impedance and slew for each buffer from the
 * device tree; those settings decide whether the MT6631 sees a usable 26 MHz
 * reference, so they are worth comparing against a stock boot.
 */
static int mtk_consys_pmic_show(struct seq_file *s, void *data)
{
	static const struct { const char *name; u32 reg; } dcxo[] = {
		{ "CW00", 0x0788 }, { "CW01", 0x078e }, { "CW02", 0x0790 },
		{ "CW08", 0x079c }, { "CW09", 0x079e }, { "CW10", 0x07a4 },
		{ "CW12", 0x07a8 }, { "CW13", 0x07aa }, { "CW15", 0x07ae },
		{ "CW19", 0x07b6 },
	};
	static const struct { const char *name; u32 reg; } ldo[] = {
		{ "VCN18_CON0", 0x1c2e },   { "VCN33_1_CON0", 0x1be2 },
		{ "VCN33_2_CON0", 0x1c08 }, { "VCN13_CON0", 0x1c1a },
		{ "VCN18_OP_EN_SET", 0x1c36 }, { "VCN33_1_OP_EN_SET", 0x1bea },
		{ "VCN33_2_OP_EN_SET", 0x1c10 },
	};
	struct regmap *map = mtk_consys_get_pmic_regmap();
	unsigned int val;
	unsigned int i;

	if (!map)
		return -ENODEV;

	for (i = 0; i < ARRAY_SIZE(dcxo); i++) {
		if (regmap_read(map, dcxo[i].reg, &val))
			continue;
		seq_printf(s, "DCXO_%s (0x%04x) = 0x%04x\n", dcxo[i].name,
			   dcxo[i].reg, val);
	}

	for (i = 0; i < ARRAY_SIZE(ldo); i++) {
		if (regmap_read(map, ldo[i].reg, &val))
			continue;
		seq_printf(s, "%-18s (0x%04x) = 0x%04x\n", ldo[i].name,
			   ldo[i].reg, val);
	}

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(mtk_consys_pmic);

static int mtk_consys_adie_show(struct seq_file *s, void *data)
{
	seq_printf(s, "0x%04x\n", mtk_consys_get_adie_chipid());
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(mtk_consys_adie);

static int mtk_consys_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *rmem_np;
	struct reserved_mem *rmem;
	struct mtk_consys *consys;
	int ret;

	dev_info(dev, "mtk_consys_probe starting for %s\n", dev_name(dev));

	consys = devm_kzalloc(dev, sizeof(*consys), GFP_KERNEL);
	if (!consys)
		return -ENOMEM;

	consys->dev = dev;

	consys->mcu_base = devm_platform_ioremap_resource_byname(pdev, "mcu");
	if (IS_ERR(consys->mcu_base)) {
		dev_err(dev, "Failed to remap mcu resource: %ld\n", PTR_ERR(consys->mcu_base));
		return PTR_ERR(consys->mcu_base);
	}

	consys->hif_base = devm_platform_ioremap_resource_byname(pdev, "hif");
	if (IS_ERR(consys->hif_base)) {
		dev_err(dev, "Failed to remap hif resource: %ld\n", PTR_ERR(consys->hif_base));
		return PTR_ERR(consys->hif_base);
	}

	consys->rf_base = devm_platform_ioremap_resource_byname(pdev, "rf");
	if (IS_ERR(consys->rf_base)) {
		dev_err(dev, "Failed to remap rf resource: %ld\n", PTR_ERR(consys->rf_base));
		return PTR_ERR(consys->rf_base);
	}

	consys->rf_tuning_base = devm_platform_ioremap_resource_byname(pdev, "rf_tuning");
	if (IS_ERR(consys->rf_tuning_base))
		consys->rf_tuning_base = NULL;

	consys->bus_base = devm_platform_ioremap_resource_byname(pdev, "bus");
	if (IS_ERR(consys->bus_base)) {
		consys->bus_base = devm_ioremap(dev, 0x18004000, 0x1000);
		if (!consys->bus_base)
			dev_warn(dev, "Failed to ioremap bus registers at 0x18004000\n");
	}

	/*
	 * The Wi-Fi CSR window is not part of this node; take it directly. Only
	 * used by the read-only /sys/kernel/debug/mtk_consys/wf files.
	 */
	consys->wf_base = devm_ioremap(dev, CONSYS_WF_BASE, CONSYS_WF_SIZE);
	if (!consys->wf_base)
		dev_warn(dev, "Failed to ioremap Wi-Fi CR window at 0x%08x\n",
			 CONSYS_WF_BASE);

	consys->infracfg_base = devm_ioremap(dev, 0x10001000, 0x1000);
	if (!consys->infracfg_base) {
		dev_err(dev, "Failed to ioremap infracfg at 0x10001000\n");
		return -ENOMEM;
	}

	consys->pericfg_base = devm_ioremap(dev, 0x10003000, 0x1000);
	if (!consys->pericfg_base) {
		dev_err(dev, "Failed to ioremap pericfg at 0x10003000\n");
		return -ENOMEM;
	}

	consys->top_misc_on_base = devm_ioremap(dev, CONSYS_TOP_MISC_ON_BASE, 0x1000);
	if (!consys->top_misc_on_base)
		dev_warn(dev, "Failed to ioremap conn top misc on at 0x%08x\n",
			 CONSYS_TOP_MISC_ON_BASE);

	consys->rf_spi_base = devm_ioremap(dev, CONSYS_RF_SPI_BASE, 0x100);
	if (!consys->rf_spi_base)
		dev_warn(dev, "Failed to ioremap conn RF SPI at 0x%08x\n",
			 CONSYS_RF_SPI_BASE);

	consys->vcn18 = devm_regulator_get(dev, "vcn18");
	if (IS_ERR(consys->vcn18)) {
		ret = PTR_ERR(consys->vcn18);
		dev_info(dev, "vcn18 regulator not ready: %d\n", ret);
		return dev_err_probe(dev, ret, "Failed to get vcn18 regulator\n");
	}

	consys->vcn13 = devm_regulator_get(dev, "vcn13");
	if (IS_ERR(consys->vcn13)) {
		ret = PTR_ERR(consys->vcn13);
		dev_info(dev, "vcn13 regulator not ready: %d\n", ret);
		return dev_err_probe(dev, ret, "Failed to get vcn13 regulator\n");
	}

	consys->vcn33_1 = devm_regulator_get(dev, "vcn33_1");
	if (IS_ERR(consys->vcn33_1)) {
		ret = PTR_ERR(consys->vcn33_1);
		dev_info(dev, "vcn33_1 regulator not ready: %d\n", ret);
		return dev_err_probe(dev, ret, "Failed to get vcn33_1 regulator\n");
	}

	consys->vcn33_2 = devm_regulator_get(dev, "vcn33_2");
	if (IS_ERR(consys->vcn33_2)) {
		ret = PTR_ERR(consys->vcn33_2);
		dev_info(dev, "vcn33_2 regulator not ready: %d\n", ret);
		return dev_err_probe(dev, ret, "Failed to get vcn33_2 regulator\n");
	}

	consys->ccif_clk = devm_clk_get(dev, "ccif");
	if (IS_ERR(consys->ccif_clk)) {
		ret = PTR_ERR(consys->ccif_clk);
		dev_info(dev, "ccif clk not ready: %d\n", ret);
		return dev_err_probe(dev, ret, "Failed to get ccif clock\n");
	}

	consys->btif_clk = devm_clk_get_optional(dev, "btif");
	if (IS_ERR(consys->btif_clk)) {
		ret = PTR_ERR(consys->btif_clk);
		dev_info(dev, "btif clk not ready: %d\n", ret);
		return dev_err_probe(dev, ret, "Failed to get btif clock\n");
	}

	consys->apdma_clk = devm_clk_get_optional(dev, "apdma");
	if (IS_ERR(consys->apdma_clk)) {
		ret = PTR_ERR(consys->apdma_clk);
		dev_info(dev, "apdma clk not ready: %d\n", ret);
		return dev_err_probe(dev, ret, "Failed to get apdma clock\n");
	}

	consys->btif_base = devm_ioremap(dev, 0x1100c000, 0x1000);
	if (!consys->btif_base)
		dev_warn(dev, "Failed to ioremap BTIF registers at 0x1100c000\n");

	/* Optional external GPS LNA pinctrl (absent on PECM30). */
	consys->pinctrl = devm_pinctrl_get(dev);
	if (IS_ERR(consys->pinctrl)) {
		consys->pinctrl = NULL;
	} else {
		struct pinctrl_state *st;

		st = pinctrl_lookup_state(consys->pinctrl, "gps_lna_state_init");
		consys->gps_lna_init = IS_ERR(st) ? NULL : st;
		st = pinctrl_lookup_state(consys->pinctrl, "gps_lna_state_oh");
		consys->gps_lna_oh = IS_ERR(st) ? NULL : st;
		st = pinctrl_lookup_state(consys->pinctrl, "gps_lna_state_ol");
		consys->gps_lna_ol = IS_ERR(st) ? NULL : st;

		if (consys->gps_lna_init) {
			ret = pinctrl_select_state(consys->pinctrl,
						   consys->gps_lna_init);
			if (ret)
				dev_warn(dev, "Failed to select gps_lna_state_init: %d\n", ret);
		}
	}
	of_property_read_u32(dev->of_node, "mediatek,gps-lna-pin",
			     &consys->gps_lna_pin);

	rmem_np = of_parse_phandle(dev->of_node, "memory-region", 0);
	if (!rmem_np) {
		dev_err(dev, "Missing memory-region for consys EMI\n");
		return -EINVAL;
	}

	rmem = of_reserved_mem_lookup(rmem_np);
	of_node_put(rmem_np);
	if (!rmem) {
		dev_err(dev, "Failed to lookup reserved memory\n");
		return -EINVAL;
	}

	consys->emi_pa = rmem->base;
	consys->emi_size = rmem->size;

	consys->emi_va = devm_ioremap_wc(dev, consys->emi_pa, consys->emi_size);
	if (!consys->emi_va) {
		dev_err(dev, "Failed to ioremap EMI memory at %pa\n", &consys->emi_pa);
		return -ENOMEM;
	}

	platform_set_drvdata(pdev, consys);

	pm_runtime_enable(dev);
	ret = pm_runtime_resume_and_get(dev);
	if (ret < 0) {
		pm_runtime_disable(dev);
		dev_info(dev, "CONNSYS power domain resume failed: %d\n", ret);
		return dev_err_probe(dev, ret, "Failed to resume CONNSYS power domain\n");
	}

	ret = mtk_consys_hw_init(consys);
	if (ret) {
		pm_runtime_put_sync(dev);
		pm_runtime_disable(dev);
		return ret;
	}

	dev_info(dev, "CONNSYS probe completed successfully!\n");

	/*
	 * Mark CONNSYS as a wakeup source.  Paired with MTK_SCPD_ACTIVE_WAKEUP
	 * on the CONN domain, this stops genpd from powering the domain down
	 * during system suspend (see mtk_consys_suspend() above).
	 */
	ret = device_init_wakeup(dev, true);
	if (ret)
		dev_warn(dev, "device_init_wakeup(true) failed: %d\n", ret);

	{
		struct dentry *dbg_dir = debugfs_create_dir("mtk_consys", NULL);
		debugfs_create_file("mcu_log", 0444, dbg_dir, consys,
				    &mtk_consys_mcu_log_fops);
		debugfs_create_file("adie_chipid", 0444, dbg_dir, consys,
				    &mtk_consys_adie_fops);
		debugfs_create_file("emi_dump", 0444, dbg_dir, consys,
				    &mtk_consys_emi_dump_fops);
		debugfs_create_file("regs", 0444, dbg_dir, consys,
				    &mtk_consys_regs_fops);
		debugfs_create_file("wf", 0444, dbg_dir, consys,
				    &mtk_consys_wf_fops);
		debugfs_create_file("wf_info", 0444, dbg_dir, consys,
				    &mtk_consys_wf_info_fops);
		debugfs_create_file("pc_log", 0444, dbg_dir, consys,
				    &mtk_consys_pc_log_fops);
		debugfs_create_file("pmic", 0444, dbg_dir, consys,
				    &mtk_consys_pmic_fops);
	}

	return 0;
}

static void mtk_consys_remove(struct platform_device *pdev)
{
	struct mtk_consys *consys = platform_get_drvdata(pdev);

	device_init_wakeup(&pdev->dev, false);
	mtk_consys_hw_deinit(consys);
	pm_runtime_put_sync(&pdev->dev);
	pm_runtime_disable(&pdev->dev);
}

/*
 * CONNSYS runs both the Wi-Fi and the Bluetooth firmware out of the EMI
 * window.  The domain must stay powered while the system is suspended,
 * otherwise the MCU loses its reset vector and the Wi-Fi MAC comes back to a
 * dead chip after resume.  device_init_wakeup() + MTK_SCPD_ACTIVE_WAKEUP on
 * the CONN domain make genpd_finish_suspend() skip the power-down, exactly
 * like the vendor conninfra consys_platform_spm_conn_ctrl_mt6893() path.
 */
static int mtk_consys_suspend(struct device *dev)
{
	struct mtk_consys *consys = dev_get_drvdata(dev);

	if (!consys || !consys->hif_base)
		return 0;

	consys->suspend_hif_on = readl(consys->hif_base + CONSYS_HIF_ON_CR);
	dev_info(dev, "suspend: hif_on=0x%08x, domain kept on\n",
		 consys->suspend_hif_on);
	return 0;
}

static int mtk_consys_resume(struct device *dev)
{
	struct mtk_consys *consys = dev_get_drvdata(dev);
	u32 hif_on, hif_on_again;

	if (!consys || !consys->hif_base)
		return 0;

	hif_on = readl(consys->hif_base + CONSYS_HIF_ON_CR);
	mdelay(2);
	hif_on_again = readl(consys->hif_base + CONSYS_HIF_ON_CR);
	dev_info(dev, "resume: hif_on=0x%08x -> 0x%08x (suspend 0x%08x)%s\n",
		 hif_on, hif_on_again, consys->suspend_hif_on,
		 hif_on == hif_on_again ? " [MCU PC FROZEN]" : "");
	return 0;
}

static const struct dev_pm_ops mtk_consys_pm_ops = {
	.suspend = mtk_consys_suspend,
	.resume = mtk_consys_resume,
};

static const struct of_device_id mtk_consys_of_match[] = {
	{ .compatible = "mediatek,mt6853-consys" },
	{ }
};
MODULE_DEVICE_TABLE(of, mtk_consys_of_match);

static struct platform_driver mtk_consys_driver = {
	.probe = mtk_consys_probe,
	.remove = mtk_consys_remove,
	.driver = {
		.name = "mtk-consys",
		.of_match_table = mtk_consys_of_match,
		.pm = &mtk_consys_pm_ops,
	},
};

static int __init mtk_consys_driver_init(void)
{
	pr_info("[mtk-consys] platform driver registered\n");
	return platform_driver_register(&mtk_consys_driver);
}
module_init(mtk_consys_driver_init);

static void __exit mtk_consys_driver_exit(void)
{
	platform_driver_unregister(&mtk_consys_driver);
}
module_exit(mtk_consys_driver_exit);

MODULE_AUTHOR("Osilvfe <osilvfe@gmail.com>");
MODULE_DESCRIPTION("MediaTek CONNSYS Connectivity Subsystem Loader");
MODULE_LICENSE("GPL");
