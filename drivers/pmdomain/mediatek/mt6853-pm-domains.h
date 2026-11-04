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

static const struct scpsys_domain_data scpsys_domain_data_mt6853[] = {
	[MT6853_POWER_DOMAIN_MFG0] = {
		.name = "mfg0",
		.sta_mask = BIT(2),
		.ctl_offs = 0x308,
		.pwr_sta_offs = 0x16c,
		.pwr_sta2nd_offs = 0x170,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF,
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
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF,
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
};

static const struct scpsys_soc_data mt6853_scpsys_data = {
	.domains_data = scpsys_domain_data_mt6853,
	.num_domains = ARRAY_SIZE(scpsys_domain_data_mt6853),
	.bus_prot_blocks = scpsys_bus_prot_blocks_mt6853,
	.num_bus_prot_blocks = ARRAY_SIZE(scpsys_bus_prot_blocks_mt6853),
};

#endif /* __PMDOMAIN_MEDIATEK_MT6853_PM_DOMAINS_H */
