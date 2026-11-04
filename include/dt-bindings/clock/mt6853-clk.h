// SPDX-License-Identifier: GPL-2.0-only
// Copyright (c) 2026 Osilvfe <osilvfe@gmail.com>

#ifndef _DT_BINDINGS_CLK_MT6853_H
#define _DT_BINDINGS_CLK_MT6853_H

/* APMIXEDSYS: GPU PLL and the shared reference parents. */
#define CLK_APMIXED_MFGPLL		0
#define CLK_APMIXED_MAINPLL		1
#define CLK_APMIXED_UNIVPLL		2
#define CLK_APMIXED_MSDCPLL		3
#define CLK_APMIXED_NR_CLK		4

/* TOPCKGEN: GPU and SPI branches. */
#define CLK_TOP_MFG_REF_SEL		0
#define CLK_TOP_MFG_PLL_SEL		1
#define CLK_TOP_MAINPLL_D5_D2		2
#define CLK_TOP_UNIVPLL_D6		3
#define CLK_TOP_MAINPLL_D5_D4		4
#define CLK_TOP_MAINPLL_D6_D4		5
#define CLK_TOP_MSDCPLL_D4		6
#define CLK_TOP_SPI_SEL			7
#define CLK_TOP_NR_CLK			8

/* INFRACFG_AO: SPI controller gates. */
#define CLK_INFRA_SPI0			0
#define CLK_INFRA_SPI1			1
#define CLK_INFRA_SPI2			2
#define CLK_INFRA_SPI3			3
#define CLK_INFRA_SPI4			4
#define CLK_INFRA_SPI5			5
#define CLK_INFRA_SPI6			6
#define CLK_INFRA_SPI7			7
#define CLK_INFRA_NR_CLK			8

/* MFGCFG */
#define CLK_MFG_BG3D			0
#define CLK_MFG_NR_CLK			1

/* MMSYS */
#define CLK_MM_DISP_MUTEX0		0
#define CLK_MM_APB_MM_BUS		1
#define CLK_MM_DISP_OVL0		2
#define CLK_MM_DISP_RDMA0		3
#define CLK_MM_DISP_OVL0_2L		4
#define CLK_MM_DISP_WDMA0		5
#define CLK_MM_DISP_CCORR1		6
#define CLK_MM_DISP_RSZ0		7
#define CLK_MM_DISP_AAL0		8
#define CLK_MM_DISP_CCORR0		9
#define CLK_MM_DISP_COLOR0		10
#define CLK_MM_SMI_INFRA		11
#define CLK_MM_DISP_DSC_WRAP0		12
#define CLK_MM_DISP_GAMMA0		13
#define CLK_MM_DISP_POSTMASK0		14
#define CLK_MM_DISP_SPR0		15
#define CLK_MM_DISP_DITHER0		16
#define CLK_MM_SMI_COMMON		17
#define CLK_MM_DISP_CM0			18
#define CLK_MM_DSI0			19
#define CLK_MM_DISP_FAKE_ENG0		20
#define CLK_MM_DISP_FAKE_ENG1		21
#define CLK_MM_SMI_GALS			22
#define CLK_MM_SMI_IOMMU		23
#define CLK_MM_DSI0_DSI_CK_DOMAIN	24
#define CLK_MM_DISP_26M			25
#define CLK_MM_NR_CLK			26

#endif /* _DT_BINDINGS_CLK_MT6853_H */
