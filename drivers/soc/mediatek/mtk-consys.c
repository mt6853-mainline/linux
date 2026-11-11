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
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/soc/mediatek/mtk-consys.h>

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
#define CONSYS_EMI_SCRATCH_OFFSET	0x068000
#define CONSYS_EMI_SCRATCH_SIZE		0x0a0000

#define CONSYS_FW_MCU	"mediatek/mt6853/soc2_0_ram_mcu_3c_1_hdr.bin"
#define CONSYS_FW_BT	"mediatek/mt6853/soc2_0_ram_bt_3c_1_hdr.bin"
#define CONSYS_FW_WIFI	"mediatek/mt6853/soc2_0_ram_wifi_3c_1_hdr.bin"

struct mtk_consys {
	struct device *dev;
	void __iomem *mcu_base;
	void __iomem *hif_base;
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
};

static struct mtk_consys *g_consys;
static bool mtk_consys_ready;

bool mtk_consys_is_ready(void)
{
	return mtk_consys_ready;
}
EXPORT_SYMBOL_GPL(mtk_consys_is_ready);

u32 mtk_consys_get_adie_chipid(void)
{
	return g_consys ? g_consys->adie_chipid : 0;
}
EXPORT_SYMBOL_GPL(mtk_consys_get_adie_chipid);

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

	if (!enable) {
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
		/* GPIO 192..199: Mode 1 (CONN_MCU_TRST/TDO/TMS/TCK/TDI/DBGACK/DBGI, CONN_HRST_B) */
		writel(0x11111111, iocfg + 0x480);

		/* GPIO 200..202: Mode 1 (CONN_WF_CTRL0..2) */
		val = readl(iocfg + 0x490);
		val = (val & ~0xfff) | 0x111;
		writel(val, iocfg + 0x490);

		/* Interface driving strengths reverse-engineered from stock consys_set_if_pinmux */
		val = readl(driving + 0x00);
		val = (val & ~(0xfff << 18)) | (0x209 << 18);
		writel(val, driving + 0x00);

		val = readl(driving + 0x10);
		val = (val & ~0x1fffff) | 0x1;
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
		u32 val = 0x02080706; /* co-clock enabled */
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

static int mtk_consys_hw_init(struct mtk_consys *consys)
{
	struct device *dev = consys->dev;
	void __iomem *spm;
	void __iomem *toprgu;
	void __iomem *ccif4;
	u32 val;
	int ret;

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

	/* 2. Turn on PMIC regulators */
	regulator_set_voltage(consys->vcn13, 1300000, 1300000);
	regulator_set_voltage(consys->vcn33_1, 3300000, 3300000);
	regulator_set_voltage(consys->vcn33_2, 2800000, 2800000);

	ret = regulator_enable(consys->vcn18);
	if (ret) {
		iounmap(toprgu);
		return dev_err_probe(dev, ret, "Failed to enable vcn18\n");
	}

	ret = regulator_enable(consys->vcn13);
	if (ret) {
		regulator_disable(consys->vcn18);
		iounmap(toprgu);
		return dev_err_probe(dev, ret, "Failed to enable vcn13\n");
	}

	ret = regulator_enable(consys->vcn33_1);
	if (ret) {
		regulator_disable(consys->vcn13);
		regulator_disable(consys->vcn18);
		iounmap(toprgu);
		return dev_err_probe(dev, ret, "Failed to enable vcn33_1\n");
	}

	ret = regulator_enable(consys->vcn33_2);
	if (ret) {
		regulator_disable(consys->vcn33_1);
		regulator_disable(consys->vcn13);
		regulator_disable(consys->vcn18);
		iounmap(toprgu);
		return dev_err_probe(dev, ret, "Failed to enable vcn33_2\n");
	}

	/* 3. Turn on clocks */
	ret = clk_prepare_enable(consys->ccif_clk);
	if (ret) {
		regulator_disable(consys->vcn33_2);
		regulator_disable(consys->vcn33_1);
		regulator_disable(consys->vcn13);
		regulator_disable(consys->vcn18);
		iounmap(toprgu);
		return dev_err_probe(dev, ret, "Failed to enable ccif clock\n");
	}

	if (consys->btif_clk)
		clk_prepare_enable(consys->btif_clk);
	if (consys->apdma_clk)
		clk_prepare_enable(consys->apdma_clk);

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

	/* 7. Verify CONNSYS RF chip version */
	ret = readl_poll_timeout(consys->rf_base + CONSYS_RF_VERSION_CR, val,
				 val == CONSYS_RF_VERSION_EXPECT, 20000, 500000);
	if (ret)
		dev_warn(dev, "CONNSYS RF version check: 0x%08x (expected 0x%08x)\n",
			 val, CONSYS_RF_VERSION_EXPECT);
	else
		dev_info(dev, "CONNSYS RF version verified: 0x%08x\n", val);

	/* 8. Configure MT6631 RF PLL tuning registers */
	if (consys->rf_tuning_base) {
		writel(0x0, consys->rf_tuning_base + 0x10);
		writel(0x144b0160, consys->rf_tuning_base + 0x18);
		writel(0x10990c13, consys->rf_tuning_base + 0x40);
		writel(0xcd258051, consys->rf_tuning_base + 0x58);
		writel(0xc5258251, consys->rf_tuning_base + 0x78);
		writel(0xc5258251, consys->rf_tuning_base + 0x94);
		writel(0x10990c13, consys->rf_tuning_base + 0x100);
	}

	/* 8.5 Identify the companion A-die and apply its identification bit */
	mtk_consys_adie_detect(consys);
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

	/* 9. Reset CONNSYS MCU runtime data/heap scratch in EMI (640 KB) */
	memset_io(consys->emi_va + CONSYS_EMI_SCRATCH_OFFSET, 0, CONSYS_EMI_SCRATCH_SIZE);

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

	mtk_consys_ready = true;

	/* 19. Initialize BTIF hardware and pulse wakeup */
	mtk_consys_btif_hw_init();

	return 0;

err_disable_all:
	if (toprgu)
		iounmap(toprgu);
	if (consys->apdma_clk)
		clk_disable_unprepare(consys->apdma_clk);
	if (consys->btif_clk)
		clk_disable_unprepare(consys->btif_clk);
	clk_disable_unprepare(consys->ccif_clk);
	regulator_disable(consys->vcn33_2);
	regulator_disable(consys->vcn33_1);
	regulator_disable(consys->vcn13);
	regulator_disable(consys->vcn18);
	return ret;
}

static void mtk_consys_hw_deinit(struct mtk_consys *consys)
{
	void __iomem *toprgu;

	mtk_consys_ready = false;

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
	regulator_disable(consys->vcn33_2);
	regulator_disable(consys->vcn33_1);
	regulator_disable(consys->vcn13);
	regulator_disable(consys->vcn18);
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

	g_consys = consys;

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

	{
		struct dentry *dbg_dir = debugfs_create_dir("mtk_consys", NULL);
		debugfs_create_file("mcu_log", 0444, dbg_dir, consys,
				    &mtk_consys_mcu_log_fops);
		debugfs_create_file("adie_chipid", 0444, dbg_dir, consys,
				    &mtk_consys_adie_fops);
	}

	return 0;
}

static void mtk_consys_remove(struct platform_device *pdev)
{
	struct mtk_consys *consys = platform_get_drvdata(pdev);

	mtk_consys_hw_deinit(consys);
	pm_runtime_put_sync(&pdev->dev);
	pm_runtime_disable(&pdev->dev);
}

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
