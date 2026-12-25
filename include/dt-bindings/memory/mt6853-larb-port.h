/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (c) 2020 MediaTek Inc.
 *
 * MT6853 MM IOMMU (M4U) LARB port definitions.
 */
#ifndef _DT_BINDINGS_MEMORY_MT6853_LARB_PORT_H_
#define _DT_BINDINGS_MEMORY_MT6853_LARB_PORT_H_

#include <dt-bindings/memory/mtk-memory-port.h>

/* larb0 -- display */
#define M4U_PORT_L0_DISP_POSTMASK0		MTK_M4U_ID(0, 0)
#define M4U_PORT_L0_OVL_RDMA0_HDR		MTK_M4U_ID(0, 1)
#define M4U_PORT_L0_OVL_RDMA0			MTK_M4U_ID(0, 2)
#define M4U_PORT_L0_DISP_FAKE0			MTK_M4U_ID(0, 3)

/* larb1 -- display */
#define M4U_PORT_L1_OVL_2L_RDMA0_HDR		MTK_M4U_ID(1, 0)
#define M4U_PORT_L1_OVL_2L_RDMA0		MTK_M4U_ID(1, 1)
#define M4U_PORT_L1_DISP_RDMA0			MTK_M4U_ID(1, 2)
#define M4U_PORT_L1_DISP_WDMA0			MTK_M4U_ID(1, 3)
#define M4U_PORT_L1_DISP_FAKE1			MTK_M4U_ID(1, 4)

/* larb2 -- mdp */
#define M4U_PORT_L2_MDP_RDMA0			MTK_M4U_ID(2, 0)
#define M4U_PORT_L2_MDP_RDMA1			MTK_M4U_ID(2, 1)
#define M4U_PORT_L2_MDP_WROT0			MTK_M4U_ID(2, 2)
#define M4U_PORT_L2_MDP_WROT1			MTK_M4U_ID(2, 3)
#define M4U_PORT_L2_MDP_DISP_FAKE0		MTK_M4U_ID(2, 4)

#endif
