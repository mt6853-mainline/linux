// SPDX-License-Identifier: GPL-2.0-only
// Copyright (c) 2026 Osilvfe <osilvfe@gmail.com>

#ifndef __SOC_MEDIATEK_MT6853_MMSYS_H
#define __SOC_MEDIATEK_MT6853_MMSYS_H

/* MT6853 routing registers differ from MT8192 despite similar DDP blocks. */
static const struct mtk_mmsys_routes mt6853_mmsys_routing_table[] = {
	MMSYS_ROUTE(OVL, 0, RDMA, 0, 0xf04, GENMASK(1, 0), BIT(0)),
	MMSYS_ROUTE(OVL, 0, RDMA, 0, 0xf18, BIT(0), BIT(0)),
	MMSYS_ROUTE(OVL, 0, RDMA, 0, 0xf28, GENMASK(1, 0), 0),
	MMSYS_ROUTE(OVL, 0, OVL_2L, 0, 0xf04, GENMASK(1, 0), BIT(1)),
	MMSYS_ROUTE(OVL_2L, 0, RDMA, 0, 0xf04, GENMASK(3, 2), BIT(2)),
	MMSYS_ROUTE(OVL_2L, 0, RDMA, 0, 0xf14, BIT(0), BIT(0)),
	MMSYS_ROUTE(OVL_2L, 0, RDMA, 0, 0xf28, GENMASK(1, 0), 2),
	MMSYS_ROUTE(RDMA, 0, COLOR, 0, 0xf0c, BIT(0), 1),
	/* DITHER -> bypass SPR -> DSC is routed without a SPR engine. */
	MMSYS_ROUTE(DITHER, 0, DSC, 0, 0xf20, BIT(0), BIT(0)),
	MMSYS_ROUTE(DITHER, 0, DSC, 0, 0xf2c, BIT(0), 0),
	MMSYS_ROUTE(DITHER, 0, DSC, 0, 0xf10, GENMASK(2, 0), BIT(2)),
	MMSYS_ROUTE(DSC, 0, DSI, 0, 0xf30, GENMASK(1, 0), 2),
};

#endif
