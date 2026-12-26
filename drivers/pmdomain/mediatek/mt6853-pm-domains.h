// SPDX-License-Identifier: GPL-2.0-only
// Copyright (c) 2026 Osilvfe <osilvfe@gmail.com>

#ifndef __PMDOMAIN_MEDIATEK_MT6853_PM_DOMAINS_H
#define __PMDOMAIN_MEDIATEK_MT6853_PM_DOMAINS_H

#include <dt-bindings/power/mediatek,mt6853-power.h>
#include "mtk-pm-domains.h"

/* Verified against the PECM30 stock spm_mtcmos_ctrl_* routines. */
#define MT6853_PROT_SET		0x2a0
#define MT6853_PROT_CLR		0x2a4
#define MT6853_PROT_STA		0x228
#define MT6853_PROT_1_SET		0x2a8
#define MT6853_PROT_1_CLR		0x2ac
#define MT6853_PROT_1_STA		0x258
#define MT6853_PROT_2_SET		0x714
#define MT6853_PROT_2_CLR		0x718
#define MT6853_PROT_2_STA		0x724
#define MT6853_PROT_MM_SET	0x2d4
#define MT6853_PROT_MM_CLR	0x2d8
#define MT6853_PROT_MM_STA	0x2ec
#define MT6853_PROT_MM_2_SET	0xdcc
#define MT6853_PROT_MM_2_CLR	0xdd0
#define MT6853_PROT_MM_2_STA	0xdd8
#define MT6853_VDNR_SET		0xb84
#define MT6853_VDNR_CLR		0xb88
#define MT6853_VDNR_STA		0xb90
#define MT6853_BCRM_MFG1		0x04c

static enum scpsys_bus_prot_block scpsys_bus_prot_blocks_mt6853[] = {
	BUS_PROT_BLOCK_INFRA,
	BUS_PROT_BLOCK_INFRA_BCRM,
};

/*
 * Release order differs from the reverse assertion order. The core traverses
 * these arrays backwards. Unlike the INFRA clear registers, BCRM requires an
 * explicit 0x1800 write followed by an acknowledgment of both bits.
 */
static const struct scpsys_bus_prot_data mt6853_mfg1_bp_clr[SPM_MAX_BUS_PROT_DATA] = {
	BUS_PROT_WR_IGN(INFRA, GENMASK(6, 5),
			MT6853_PROT_2_SET, MT6853_PROT_2_CLR, MT6853_PROT_2_STA),
	BUS_PROT_WR_IGN(INFRA, BIT(21),
			MT6853_PROT_1_SET, MT6853_PROT_1_CLR, MT6853_PROT_1_STA),
	BUS_PROT_WR_IGN(INFRA, BIT(7),
			MT6853_PROT_2_SET, MT6853_PROT_2_CLR, MT6853_PROT_2_STA),
	BUS_PROT_WR_IGN(INFRA, GENMASK(22, 21),
			MT6853_PROT_SET, MT6853_PROT_CLR, MT6853_PROT_STA),
	_BUS_PROT(INFRA_BCRM, GENMASK(12, 11), MT6853_BCRM_MFG1, MT6853_BCRM_MFG1,
		  GENMASK(12, 11), MT6853_BCRM_MFG1, BUS_PROT_INVERTED),
};

static const struct scpsys_bus_prot_data mt6853_disp_bp_clr[SPM_MAX_BUS_PROT_DATA] = {
	BUS_PROT_WR_IGN(INFRA, BIT(8),
			MT6853_PROT_MM_2_SET, MT6853_PROT_MM_2_CLR, MT6853_PROT_MM_2_STA),
	BUS_PROT_WR_IGN(INFRA, 0x05011405,
			MT6853_PROT_MM_SET, MT6853_PROT_MM_CLR, MT6853_PROT_MM_STA),
	BUS_PROT_WR_IGN(INFRA, BIT(9),
			MT6853_PROT_MM_2_SET, MT6853_PROT_MM_2_CLR, MT6853_PROT_MM_2_STA),
	BUS_PROT_WR_IGN(INFRA, 0x0a02000a,
			MT6853_PROT_MM_SET, MT6853_PROT_MM_CLR, MT6853_PROT_MM_STA),
	BUS_PROT_WR_IGN(INFRA, BIT(23) | BIT(6),
			MT6853_PROT_SET, MT6853_PROT_CLR, MT6853_PROT_STA),
};

/*
 * CAM bus protection (stock spm_mtcmos_ctrl_cam_bus_prot): five ordered
 * steps, asserted step1_0 -> step1_1 -> step2_0 -> step2_1 -> step2_2 and
 * released step2_0 -> step2_1 -> step2_2 -> step1_0 -> step1_1.  The core
 * walks bp_cfg forwards when asserting and bp_clr_cfg backwards when
 * releasing, hence the reversed bp_clr_cfg.
 */
static const struct scpsys_bus_prot_data mt6853_cam_bp_clr[SPM_MAX_BUS_PROT_DATA] = {
	BUS_PROT_WR_IGN(INFRA, BIT(0) | BIT(2),
			MT6853_PROT_MM_SET, MT6853_PROT_MM_CLR, MT6853_PROT_MM_STA),
	BUS_PROT_WR_IGN(INFRA, BIT(0),
			MT6853_PROT_2_SET, MT6853_PROT_2_CLR, MT6853_PROT_2_STA),
	BUS_PROT_WR_IGN(INFRA, BIT(19),
			MT6853_VDNR_SET, MT6853_VDNR_CLR, MT6853_VDNR_STA),
	BUS_PROT_WR_IGN(INFRA, BIT(1) | BIT(3),
			MT6853_PROT_MM_SET, MT6853_PROT_MM_CLR, MT6853_PROT_MM_STA),
	BUS_PROT_WR_IGN(INFRA, BIT(22),
			MT6853_PROT_1_SET, MT6853_PROT_1_CLR, MT6853_PROT_1_STA),
};

/*
 * ISP bus protection (stock spm_mtcmos_ctrl_isp_bus_prot): step1 = MM_2 bit8,
 * step2 = MM_2 bit9; asserted step1 -> step2 and released step2 -> step1
 * after the SRAM PDN is cleared.  The core walks bp_clr_cfg in reverse, so
 * the array lists step1 first.
 */
static const struct scpsys_bus_prot_data mt6853_isp_bp_clr[SPM_MAX_BUS_PROT_DATA] = {
	BUS_PROT_WR_IGN(INFRA, BIT(8),
			MT6853_PROT_MM_2_SET, MT6853_PROT_MM_2_CLR,
			MT6853_PROT_MM_2_STA),
	BUS_PROT_WR_IGN(INFRA, BIT(9),
			MT6853_PROT_MM_2_SET, MT6853_PROT_MM_2_CLR,
			MT6853_PROT_MM_2_STA),
};

static const struct scpsys_domain_data scpsys_domain_data_mt6853[] = {
	[MT6853_POWER_DOMAIN_MD] = {
		.name = "md",
		.sta_mask = BIT(0),
		.ctl_offs = 0x300,
		.pwr_sta_offs = 0x16c,
		.pwr_sta2nd_offs = 0x16c,
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF | MTK_SCPD_MT6853_MD_PWRSEQ,
	},
	[MT6853_POWER_DOMAIN_MFG0] = {
		.name = "mfg0",
		.sta_mask = BIT(2),
		.ctl_offs = 0x308,
		.pwr_sta_offs = 0x16c,
		.pwr_sta2nd_offs = 0x170,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF | MTK_SCPD_DOMAIN_SUPPLY,
	},
	[MT6853_POWER_DOMAIN_MFG1] = {
		.name = "mfg1",
		.sta_mask = BIT(3),
		.ctl_offs = 0x30c,
		.pwr_sta_offs = 0x16c,
		.pwr_sta2nd_offs = 0x170,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.bp_cfg = {
			BUS_PROT_WR(INFRA_BCRM, BIT(12),
				    MT6853_BCRM_MFG1, MT6853_BCRM_MFG1, MT6853_BCRM_MFG1),
			BUS_PROT_WR(INFRA, BIT(21),
				    MT6853_PROT_1_SET, MT6853_PROT_1_CLR, MT6853_PROT_1_STA),
			BUS_PROT_WR(INFRA, GENMASK(6, 5),
				    MT6853_PROT_2_SET, MT6853_PROT_2_CLR, MT6853_PROT_2_STA),
			BUS_PROT_WR(INFRA, GENMASK(22, 21),
				    MT6853_PROT_SET, MT6853_PROT_CLR, MT6853_PROT_STA),
			BUS_PROT_WR(INFRA, BIT(7),
				    MT6853_PROT_2_SET, MT6853_PROT_2_CLR, MT6853_PROT_2_STA),
		},
		.bp_clr_cfg = mt6853_mfg1_bp_clr,
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF | MTK_SCPD_DOMAIN_SUPPLY,
	},
	[MT6853_POWER_DOMAIN_MFG2] = {
		.name = "mfg2",
		.sta_mask = BIT(4),
		.ctl_offs = 0x310,
		.pwr_sta_offs = 0x16c,
		.pwr_sta2nd_offs = 0x170,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF,
	},
	[MT6853_POWER_DOMAIN_MFG3] = {
		.name = "mfg3",
		.sta_mask = BIT(5),
		.ctl_offs = 0x314,
		.pwr_sta_offs = 0x16c,
		.pwr_sta2nd_offs = 0x170,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF,
	},
	[MT6853_POWER_DOMAIN_MFG5] = {
		.name = "mfg5",
		.sta_mask = BIT(7),
		.ctl_offs = 0x31c,
		.pwr_sta_offs = 0x16c,
		.pwr_sta2nd_offs = 0x170,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF,
	},
	[MT6853_POWER_DOMAIN_DISP] = {
		.name = "disp",
		.sta_mask = BIT(20),
		.ctl_offs = 0x350,
		.pwr_sta_offs = 0x16c,
		.pwr_sta2nd_offs = 0x170,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.bp_cfg = {
			BUS_PROT_WR(INFRA, 0x05011405,
				    MT6853_PROT_MM_SET, MT6853_PROT_MM_CLR, MT6853_PROT_MM_STA),
			BUS_PROT_WR(INFRA, BIT(8),
				    MT6853_PROT_MM_2_SET, MT6853_PROT_MM_2_CLR,
				    MT6853_PROT_MM_2_STA),
			BUS_PROT_WR(INFRA, BIT(23) | BIT(6),
				    MT6853_PROT_SET, MT6853_PROT_CLR, MT6853_PROT_STA),
			BUS_PROT_WR(INFRA, 0x0a02000a,
				    MT6853_PROT_MM_SET, MT6853_PROT_MM_CLR, MT6853_PROT_MM_STA),
			BUS_PROT_WR(INFRA, BIT(9),
				    MT6853_PROT_MM_2_SET, MT6853_PROT_MM_2_CLR,
				    MT6853_PROT_MM_2_STA),
		},
		.bp_clr_cfg = mt6853_disp_bp_clr,
		/* Keep the bootloader's display domain on during initial bring-up. */
		.caps = MTK_SCPD_ALWAYS_ON,
	},
	[MT6853_POWER_DOMAIN_CONN] = {
		.name = "conn",
		.sta_mask = PWR_STATUS_CONN,
		.ctl_offs = 0x304,
		.pwr_sta_offs = 0x16c,
		.pwr_sta2nd_offs = 0x170,
		.sram_pdn_bits = 0,
		.sram_pdn_ack_bits = 0,
		.bp_cfg = {
			BUS_PROT_WR(INFRA,
				    MT8192_TOP_AXI_PROT_EN_CONN,
				    MT6853_PROT_SET,
				    MT6853_PROT_CLR,
				    MT6853_PROT_STA),
			BUS_PROT_WR(INFRA,
				    MT8192_TOP_AXI_PROT_EN_CONN_2ND,
				    MT6853_PROT_SET,
				    MT6853_PROT_CLR,
				    MT6853_PROT_STA),
			BUS_PROT_WR(INFRA,
				    MT8192_TOP_AXI_PROT_EN_1_CONN,
				    MT6853_PROT_1_SET,
				    MT6853_PROT_1_CLR,
				    MT6853_PROT_1_STA),
		},
		/*
		 * The CONNSYS device registers itself as a wakeup source, so the
		 * top-level suspend path must not drop this domain: the Wi-Fi/BT
		 * MCU firmware lives in EMI and is not reloaded on resume.
		 */
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF | MTK_SCPD_ACTIVE_WAKEUP,
	},
	[MT6853_POWER_DOMAIN_AUDIO] = {
		.name = "audio",
		.sta_mask = BIT(21),
		.ctl_offs = 0x354,
		.pwr_sta_offs = 0x16c,
		.pwr_sta2nd_offs = 0x170,
		.sram_pdn_bits = GENMASK(8, 8),
		.sram_pdn_ack_bits = GENMASK(12, 12),
		.bp_cfg = {
			BUS_PROT_WR(INFRA,
				    MT8192_TOP_AXI_PROT_EN_2_AUDIO,
				    MT6853_PROT_2_SET,
				    MT6853_PROT_2_CLR,
				    MT6853_PROT_2_STA),
		},
	},
	[MT6853_POWER_DOMAIN_CAM] = {
		.name = "cam",
		.sta_mask = BIT(23),
		.ctl_offs = 0x35c,
		.pwr_sta_offs = 0x16c,
		.pwr_sta2nd_offs = 0x170,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.bp_cfg = {
			BUS_PROT_WR_IGN(INFRA, BIT(0),
					MT6853_PROT_2_SET, MT6853_PROT_2_CLR,
					MT6853_PROT_2_STA),
			BUS_PROT_WR_IGN(INFRA, BIT(0) | BIT(2),
					MT6853_PROT_MM_SET, MT6853_PROT_MM_CLR,
					MT6853_PROT_MM_STA),
			BUS_PROT_WR_IGN(INFRA, BIT(22),
					MT6853_PROT_1_SET, MT6853_PROT_1_CLR,
					MT6853_PROT_1_STA),
			BUS_PROT_WR_IGN(INFRA, BIT(1) | BIT(3),
					MT6853_PROT_MM_SET, MT6853_PROT_MM_CLR,
					MT6853_PROT_MM_STA),
			BUS_PROT_WR_IGN(INFRA, BIT(19),
					MT6853_VDNR_SET, MT6853_VDNR_CLR,
					MT6853_VDNR_STA),
		},
		.bp_clr_cfg = mt6853_cam_bp_clr,
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF,
	},
	[MT6853_POWER_DOMAIN_CAM_RAWA] = {
		.name = "cam_rawa",
		.sta_mask = BIT(24),
		.ctl_offs = 0x360,
		.pwr_sta_offs = 0x16c,
		.pwr_sta2nd_offs = 0x170,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF,
	},
	[MT6853_POWER_DOMAIN_CAM_RAWB] = {
		.name = "cam_rawb",
		.sta_mask = BIT(25),
		.ctl_offs = 0x364,
		.pwr_sta_offs = 0x16c,
		.pwr_sta2nd_offs = 0x170,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF,
	},
	[MT6853_POWER_DOMAIN_ISP] = {
		.name = "isp",
		.sta_mask = BIT(12),
		.ctl_offs = 0x330,
		.pwr_sta_offs = 0x16c,
		.pwr_sta2nd_offs = 0x170,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.bp_cfg = {
			BUS_PROT_WR_IGN(INFRA, BIT(8),
					MT6853_PROT_MM_2_SET,
					MT6853_PROT_MM_2_CLR,
					MT6853_PROT_MM_2_STA),
			BUS_PROT_WR_IGN(INFRA, BIT(9),
					MT6853_PROT_MM_2_SET,
					MT6853_PROT_MM_2_CLR,
					MT6853_PROT_MM_2_STA),
		},
		.bp_clr_cfg = mt6853_isp_bp_clr,
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF,
	},
	[MT6853_POWER_DOMAIN_VENC] = {
		.name = "venc",
		.sta_mask = BIT(17),
		.ctl_offs = 0x344,
		.pwr_sta_offs = 0x16c,
		.pwr_sta2nd_offs = 0x170,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.bp_cfg = {
			BUS_PROT_WR_IGN(INFRA, BIT(26),
					MT6853_PROT_MM_SET, MT6853_PROT_MM_CLR,
					MT6853_PROT_MM_STA),
			BUS_PROT_WR_IGN(INFRA, BIT(27),
					MT6853_PROT_MM_SET, MT6853_PROT_MM_CLR,
					MT6853_PROT_MM_STA),
		},
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF,
	},
	[MT6853_POWER_DOMAIN_VDEC] = {
		.name = "vdec",
		.sta_mask = BIT(15),
		.ctl_offs = 0x33c,
		.pwr_sta_offs = 0x16c,
		.pwr_sta2nd_offs = 0x170,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.bp_cfg = {
			BUS_PROT_WR_IGN(INFRA, BIT(24),
					MT6853_PROT_MM_SET, MT6853_PROT_MM_CLR,
					MT6853_PROT_MM_STA),
			BUS_PROT_WR_IGN(INFRA, BIT(25),
					MT6853_PROT_MM_SET, MT6853_PROT_MM_CLR,
					MT6853_PROT_MM_STA),
		},
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF,
	},
	[MT6853_POWER_DOMAIN_ISP2] = {
		.name = "isp2",
		.sta_mask = BIT(13),
		.ctl_offs = 0x334,
		.pwr_sta_offs = 0x16c,
		.pwr_sta2nd_offs = 0x170,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF,
	},
};

static const struct scpsys_soc_data mt6853_scpsys_data = {
	.domains_data = scpsys_domain_data_mt6853,
	.num_domains = ARRAY_SIZE(scpsys_domain_data_mt6853),
	.bus_prot_blocks = scpsys_bus_prot_blocks_mt6853,
	.num_bus_prot_blocks = ARRAY_SIZE(scpsys_bus_prot_blocks_mt6853),
};

#endif /* __PMDOMAIN_MEDIATEK_MT6853_PM_DOMAINS_H */
