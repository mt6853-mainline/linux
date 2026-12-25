// SPDX-License-Identifier: GPL-2.0-only
// Copyright (c) 2026 Osilvfe <osilvfe@gmail.com>
/*
 * MediaTek MT6853 ISP5.0 camera ISP core driver.
 *
 * The ISP5.0 CAM_A/CAM_B blocks (0x1a030000 / 0x1a050000) have two register
 * views: the outer control view at the block base and the inner ("active")
 * view 0x8000 bytes later.  Configuration written to the outer view only
 * reaches the hardware after a double-buffer commit; the inner view is what
 * the pipeline actually runs from.
 *
 * Capture path (M4-12b, front IMX355 -> SENINF3/CSI2 -> CAM mux 0 ->
 * ISP CAM_A -> IMGO DMA):
 *  - The register programming is still replay based: the front pipeline
 *    state verified with the out-of-tree diagnostic module lives in
 *    mtk-isp5-front-tables.h.  Direct register mode is used (no CQ ring,
 *    double buffer off); IMGO is the only DMA port armed.
 *  - Output format: packed RAW10 (V4L2_PIX_FMT_SRGGB10P, 4 pixels in 5
 *    bytes), stride 4080 for the 3264x1840 front mode.  This is the
 *    native IMGO packed layout; libcamera's Packing::CSI2 consumes it
 *    directly.
 *  - Teardown order matters: stop sensor -> stop TG -> disarm DMA -> drain
 *    LARB16 -> gate clocks -> power domain off.  Cutting the ISP power
 *    while the TG/DMA are running once hung the whole SoC.
 */

#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/ktime.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_graph.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/string.h>

#include <media/media-device.h>
#include <media/media-entity.h>
#include <media/v4l2-async.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fh.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mc.h>
#include <media/v4l2-mediabus.h>
#include <media/videobuf2-dma-contig.h>
#include <media/videobuf2-v4l2.h>

#include "mtk-isp5-front-tables.h"
#include "mtk-isp5-rear-tables.h"
#include "mtk-isp5-gc02-tables.h"
#include "mtk-isp5-lsc.h"
#include "mtk-isp5-obc.h"

#define MTK_ISP5_DRV_NAME	"mtk-isp5"

/* Address range of one ISP5.0 core instance (outer + inner view). */
#define MTK_ISP5_CORE_SIZE	0x10000
#define MTK_ISP5_INNER_OFFSET	0x8000

/* Event bit used when no DMA-done bit is available to sync an update. */
#define MTK_ISP5_FRAME_WAIT_VS	BIT(31)

/* ISP5.0 core registers (offsets from the base of either view). */
#define ISP5_CTL_EN			0x00004
#define ISP5_CTL_EN2			0x00008
#define ISP5_CTL_EN3			0x0000c
#define ISP5_CTL_DMA_EN			0x00014
#define ISP5_CTL_DMA2_EN		0x00018
/* CTL_DMA_EN bits: one per output DMA port. */
#define ISP5_DMA_IMGO_EN		BIT(0)
#define ISP5_DMA_RRZO_EN		BIT(2)
#define ISP5_DMA_YUVO_EN		BIT(4)
#define ISP5_DMA_AAO_EN			BIT(8)
#define ISP5_DMA_AFO_EN			BIT(10)
#define ISP5_DMA_CRZO_EN		BIT(19)
#define ISP5_CTL_CRZO_EN		BIT(19)
#define ISP5_CTL_MISC			0x00054
#define ISP5_CTL_SW_CTL			0x0007c
#define ISP5_CTL_FMT_SEL		0x00048
#define ISP5_CTL_FMT_PIXEL_ID		GENMASK(1, 0)
#define ISP5_CTL_RAW_INT_EN		0x00100
#define ISP5_CTL_RAW_INT_STATUS		0x00104
#define ISP5_CTL_RAW_INT2_EN		0x00110
#define ISP5_CTL_RAW_INT2_STATUS	0x00114
/* Six raw interrupt status banks, 0x10 apart (INT..INT6). */
#define ISP5_INT_BANKS			6
#define ISP5_INT_BANK(i)		(ISP5_CTL_RAW_INT_STATUS + (i) * 0x10)

#define ISP5_CQ_EN			0x00200
#define ISP5_CQ_THR_CTL(n)		(0x00210 + (n) * 0xc)
#define ISP5_CQ_THR_COUNT		25

#define ISP5_SEP_R1_CROP		0x00384
#define ISP5_SEP_R1_VSIZE		0x00388
#define ISP5_CRP_R5_X			0x00540
#define ISP5_CRP_R5_Y			0x00544
#define ISP5_RRZ_CROP_X			0x00744
#define ISP5_RRZ_VSIZE			0x00748
#define ISP5_RRZ_CTL			0x01100
#define ISP5_RRZ_INPUT			0x01104
#define ISP5_RRZ_OUTPUT			0x01108
#define ISP5_RRZ_H_STEP			0x0110c
#define ISP5_RRZ_V_STEP			0x01110
#define ISP5_RRZ_FILTER			0x01134
#define ISP5_RRZ_FILTER_EXT		0x01138
#define ISP5_AF_CROP_X			0x01340
#define ISP5_AF_CROP_Y			0x01344
#define ISP5_AF_WIDTH			0x01390
#define ISP5_AF_OFFSET			0x01394
#define ISP5_AF_BLOCK			0x0139c
#define ISP5_SEP_R2_CROP		0x01d84
#define ISP5_SEP_R2_VSIZE		0x01d88
#define ISP5_MRG_R3_CROP		0x02744
#define ISP5_MRG_R3_VSIZE		0x02748
#define ISP5_MRG_R12_CROP		0x02ac4
#define ISP5_MRG_R12_VSIZE		0x02ac8
#define ISP5_MRG_RRZ_CROP		0x02bc4
#define ISP5_MRG_RRZO_CROP		0x02c04
#define ISP5_TG_SEN_MODE		0x01f00
#define ISP5_TG_VF_CON			0x01f04
#define ISP5_TG_GRAB_PXL		0x01f08
#define ISP5_TG_GRAB_LIN		0x01f0c
#define ISP5_TG_PATH_CFG		0x01f10
#define ISP5_TG_FRMSIZE_ST		0x01f38
#define ISP5_TG_INTER_ST		0x01f3c

#define ISP5_DMA_FH_EN0			0x04014
#define ISP5_DMA_FH_EN1			0x040bc
#define ISP5_DMA_FH_IMGO_EN		BIT(18)
#define ISP5_DMA_FH_CRZO_EN		BIT(25)
#define ISP5_DMA_FH_AFO_EN		BIT(11)
#define ISP5_IMGO_BASE_ADDR		0x04820
#define ISP5_IMGO_OFST_ADDR		0x04824
#define ISP5_IMGO_XSIZE			0x0482c
#define ISP5_IMGO_YSIZE			0x04830
#define ISP5_IMGO_STRIDE		0x04834

/* RRZO (resize output) port, same register layout as IMGO.  Its geometry
 * comes from the replayed sensor tables (front 2128x1200 stride 4000,
 * rear 1600x1200 stride 3008, both FG_BAYER10); only the base address is
 * rewritten. */
#define ISP5_RRZO_BASE_ADDR		0x04900
#define ISP5_RRZO_OFST_ADDR		0x04904

/* YUVO (DIP / post-processing YUV output).  The front snapshot carries the
 * vendor default "YUVO 640" config (CON=0x80000280), but no XSIZE/YSIZE/
 * STRIDE, so the driver programs those from the port format. */
#define ISP5_YUVO_BASE_ADDR		0x049e0
#define ISP5_YUVO_OFST_ADDR		0x049e4
#define ISP5_YUVO_XSIZE			0x049ec
#define ISP5_YUVO_YSIZE			0x049f0
#define ISP5_YUVO_STRIDE		0x049f4

/* CRZO_R1 (DMAO_B "case 2"): P1 crop/resize YUV422 output.  The Android
 * snapshots configure the whole DYUV/CRZ path and leave CRZO_R1 active
 * (CTL_DMA_EN bit 19, 0x4b80 bit 0, FH enable bit 25).  Only the base
 * address and line/frame geometry are rewritten by the driver. */
#define ISP5_CRZO_BASE_ADDR		0x04b30
#define ISP5_CRZO_OFST_ADDR		0x04b34
#define ISP5_CRZO_XSIZE			0x04b3c
#define ISP5_CRZO_YSIZE			0x04b40
#define ISP5_CRZO_STRIDE		0x04b44
#define ISP5_CRZO_HEADER_TAG9		0x04b80
#define ISP5_CRZO_ERR_STAT		0x04084
#define ISP5_IMGO_ERR_STAT		0x04068
#define ISP5_RRZO_ERR_STAT		0x04070
#define ISP5_AAO_ERR_STAT		0x04048

/* DYUV gates for the CRZO_R1 path.  The front snapshot has CTL_EN bit25
 * and CTL_EN3 bits 6/28 set, while the rear snapshot leaves all three
 * clear.  The full mask is what vendor CAM_DYUV_PIPE::_config() ORs in
 * when the direct-YUV pipe is active. */
#define ISP5_CTL_DYUV_EN		BIT(25)
#define ISP5_CTL_EN3_DYUV_BIT6		BIT(6)
#define ISP5_CTL_EN3_DYUV_BIT28		BIT(28)
#define ISP5_CTL_EN3_DYUV_ALL		0x79e101fe

/* AAO: 3A statistics output (AE/AWB).  Unlike the image ports this block
 * has its own layout: the "sec" base is at +0x54 (not +0x58) and the
 * frame-header base must stay 0 without the FH feature.  The snapshot
 * already carries the front AAO geometry (XSIZE=0xeff -> 3840 bytes =
 * 120 blocks x 32 B, YSIZE=0x59 -> 90 rows), so keep_geometry is set. */
#define ISP5_AAO_BASE_ADDR		0x044a0
#define ISP5_AAO_XSIZE			0x044ac
#define ISP5_AAO_YSIZE			0x044b0
#define ISP5_AAO_FH_BASE_ADDR		0x044cc
#define ISP5_AAO_SEC_BASE_ADDR		0x044f4

/* AFO: autofocus statistics output.  The rear OV16A10 snapshot carries the
 * vendor AF block configuration and geometry (49 active blocks per row, 64
 * rows, 48 B per block, row pitch 0x1260 = 4704 B).  The DMA registers use
 * the generic port layout except for the "sec" base at +0x54 (like AAO). */
#define ISP5_AFO_BASE_ADDR		0x04510
#define ISP5_AFO_XSIZE			0x0451c
#define ISP5_AFO_YSIZE			0x04520
#define ISP5_AFO_STRIDE			0x04524
#define ISP5_AFO_FH_BASE_ADDR		0x0453c
#define ISP5_AFO_SEC_BASE_ADDR		0x04564
#define ISP5_AFO_ERR_STAT		0x0404c

/* AAO has its own FBC block.  The front snapshot leaves it in queue mode
 * (FBC_EN=1, FBC_MODE=1, FBC_CNT=4 from CTL2=0x00043438): exactly four
 * AAO_DONE events then DMA stops, like the image ports used to before
 * their FBC block was cleared.  Clear it at start too. */
#define ISP5_FBC_AAO_CTL1		0x00e38

/* Per-port secondary base registers: the frame-handler base at +0x2c and
 * the "sec" base at +0x58.  Both hold Android physical addresses in the
 * replayed snapshot and must follow the DMA base (see port_set_base()). */
#define ISP5_PORT_FH_BASE(ofs)		((ofs) + 0x2c)
#define ISP5_PORT_SEC_BASE(ofs)		((ofs) + 0x58)

/* FBC (frame buffer control / enqueue) block, CAM_A. */
#define ISP5_FBC_IMGO_CTL1		0x00e00
#define ISP5_FBC_IMGO_CTL2		0x00e04
#define ISP5_FBC_RRZO_CTL1		0x00e08
#define ISP5_FBC_AFO_CTL1		0x00e30
#define ISP5_FBC_YUVO_CTL1		0x00e68
#define ISP5_FBC_CRZO_CTL1		0x00e80
#define ISP5_FBC_CRZO_CTL2		0x00e84

#define ISP5_OBC_GAIN_RB		0x00514
#define ISP5_OBC_OFFSET_B		0x0051c
#define ISP5_OBC_OFFSET_R		0x00528

/*
 * White balance (P1 WB module; the snapshot already has CTL_EN bit 7 set).
 *   0x600 = (G << 16) | B   (call it GB, used by V4L2_CID_BLUE_BALANCE)
 *   0x604 = (R << 16) | G   (used by V4L2_CID_RED_BALANCE)
 * Gains are Q9: 0x200 = 1x.  The snapshot default for the front preview is
 * R=0x47a, B=0x2ed.  Written to both the outer and the inner view, like
 * vendor ISP_MGR_WB::apply_P1 (0xbb8bc).  AAO and IMGO are sampled before
 * WB (pre-WB); RRZO is post-WB, so RRZO is the output used to verify WB.
 */
#define ISP5_WB_GAIN_GB			0x00600
#define ISP5_WB_GAIN_RG			0x00604
#define ISP5_WB_GAIN_1X			0x200
#define ISP5_WB_R_DEFAULT		0x47a	/* front (IMX355) snapshot */
#define ISP5_WB_B_DEFAULT		0x2ed
#define ISP5_WB_R_REAR_DEFAULT		0x433	/* rear (OV16A10) snapshot */
#define ISP5_WB_B_REAR_DEFAULT		0x376

/* CTL_MISC: double-buffer (shadow bank) enable. */
#define ISP5_CTL_MISC_DB_EN		BIT(4)
/* CTL_EN2 bit 17 gates the AF statistics module (vendor TuningMgr AF). */
#define ISP5_CTL_EN2_AF_STAT		BIT(17)
#define ISP5_CTL_LSC_EN			BIT(6)
#define ISP5_CTL_LTM_EN			BIT(8)
#define ISP5_DMA2_LSCI_EN		BIT(3)
#define ISP5_LSC_CTL1			0x005c0
#define ISP5_LSC_CTL2			0x005c4
#define ISP5_LSC_CTL3			0x005c8
#define ISP5_LSC_LAST_BLOCK		0x005cc
#define ISP5_LSC_RATIO			0x005d0
#define ISP5_LSC_OFFSET			0x005d8
#define ISP5_LSC_RATIO_2		0x005e0
#define ISP5_LSCI_BASE_ADDR		0x04390
#define ISP5_LSCI_OFST_ADDR		0x04394
#define ISP5_LSCI_XSIZE			0x0439c
#define ISP5_LSCI_YSIZE			0x043a0
#define ISP5_LSCI_STRIDE		0x043a4
/* TG_VF_CON / TG_SEN_MODE enable bits. */
#define ISP5_TG_VF_EN			BIT(0)
#define ISP5_TG_CMOS_EN			BIT(0)
/* TG_PATH_CFG: block the TG double-buffer load. */
#define ISP5_TG_PATH_DB_LOAD_DIS	BIT(8)

/* Raw interrupt status bits (observed on mt6853 hardware). */
#define ISP5_INT_VS			BIT(0)
#define ISP5_INT_TG_INT1		BIT(1)
#define ISP5_INT_TG_ERR			BIT(4)
#define ISP5_INT_TG_GBERR		BIT(5)
#define ISP5_INT_SOF			BIT(6)
#define ISP5_INT_LSCI_ERR		BIT(18)
#define ISP5_INT_DMA_ERR		BIT(23)
#define ISP5_INT2_IMGO_DONE		BIT(0)
#define ISP5_INT2_RRZO_DONE		BIT(2)
#define ISP5_INT2_YUVO_DONE		BIT(4)
#define ISP5_INT2_AAO_DONE		BIT(8)
#define ISP5_INT2_AFO_DONE		BIT(10)
#define ISP5_INT2_CRZO_DONE		BIT(19)
#define ISP5_INT_ERR_MASK		(ISP5_INT_TG_ERR | ISP5_INT_TG_GBERR | \
					 ISP5_INT_LSCI_ERR | ISP5_INT_DMA_ERR)

/* CAMSYS_MAIN (0x1a000000) DMA halt control registers (vendor
 * ISP_ConfigDMAControl). */
#define ISP5_CAMSYS_HALT_0		0x350
#define ISP5_CAMSYS_HALT_1		0x354
#define ISP5_CAMSYS_HALT_2		0x358
#define ISP5_CAMSYS_HALT_3		0x35c
#define ISP5_CAMSYS_HALT_4		0x360
#define ISP5_CAMSYS_HALT_5		0x364
#define ISP5_CAMSYS_HALT_6		0x368
#define ISP5_CAMSYS_HALT_7		0x36c
#define ISP5_CAMSYS_HALT_8		0x3bc
#define ISP5_CAMSYS_HALT_VAL		0x00000001
#define ISP5_CAMSYS_HALT_VAL_W		0x00008001

/* SMI / LARB registers. */
#define LARB_SLP_CON			0x000c
#define LARB_CMD_THRT_CON		0x0024
#define LARB_SW_FLAG			0x0040
#define LARB_OSTDL_PORT			0x0200
#define LARB_NONSEC_CON			0x0380
#define LARB_BUSY			0x00c4

/* SENINF sub-common block (SENINF base + 0x8000). */
#define ISP5_SMI_SUBCOM			0x8000

#define MTK_ISP5_DEF_WIDTH		3264
#define MTK_ISP5_DEF_HEIGHT		1840
#define MTK_ISP5_REAR_SENSOR_WIDTH	4608
#define MTK_ISP5_REAR_SENSOR_HEIGHT	2992

/*
 * Private fourccs for the ISP5 FG_BAYER10 RRZO output.  The hardware packs
 * 15 bits per pixel in a contiguous LSB-first bit stream: each two output
 * pixels consume three consecutive 10-bit samples, so eight pixels are
 * exactly 15 bytes.  A 1600-pixel line is 3000 active bytes and the
 * hardware pads the row to a 3008-byte stride.  This 3-sample-per-2-pixel
 * layout cannot be described by a standard V4L2 fourcc, so the established
 * pBMT/pRMT fourcc bytes are kept as the ABI key and decoded by libcamera.
 */
#define V4L2_PIX_FMT_SBGGR10_FGBAYER10	v4l2_fourcc('p', 'B', 'M', 'T')
#define V4L2_PIX_FMT_SRGGB10_FGBAYER10	v4l2_fourcc('p', 'R', 'M', 'T')
#define V4L2_PIX_FMT_SGRBG10_FGBAYER10	v4l2_fourcc('p', 'G', 'M', 'T')
#define V4L2_PIX_FMT_SGBRG10_FGBAYER10	v4l2_fourcc('p', 'g', 'M', 'T')
#define V4L2_PIX_FMT_Y10_FGBAYER10	v4l2_fourcc('m', 'B', 'M', 'T')

/* RRZO V4L2 geometries verified from the programmed DMA registers.  FG_BAYER10
 * uses 15 bytes per 8 pixels: 2128 pixels = 3990 active bytes (4000 stride),
 * 1600 pixels = 3000 active bytes (3008 stride). */
#define MTK_ISP5_RRZO_FRONT_WIDTH	2128
#define MTK_ISP5_RRZO_FRONT_HEIGHT	1200
#define MTK_ISP5_RRZO_FRONT_STRIDE	4000
#define MTK_ISP5_RRZO_REAR_WIDTH		1600
#define MTK_ISP5_RRZO_REAR_HEIGHT	1200
#define MTK_ISP5_RRZO_REAR_STRIDE	3008
#define MTK_ISP5_RRZO_AUX_WIDTH		1280
#define MTK_ISP5_RRZO_AUX_HEIGHT	960
#define MTK_ISP5_RRZO_AUX_STRIDE	2400
/* YUVO: vendor default "YUVO 640" (640x480, YUV422 = 2 bytes/px). */
#define MTK_ISP5_YUVO_WIDTH		640
#define MTK_ISP5_YUVO_HEIGHT		480
#define MTK_ISP5_YUVO_STRIDE		1280
/* CRZO_R1: front and rear 640x160 YUYV, both with 1280 B stride.
 * The CRZO DMA also emits a 64-byte hardware frame header through its
 * separate FH base register (CRZO_FH_BASE_ADDR at 0x4b5c). */
#define MTK_ISP5_CRZO_FRONT_WIDTH	640
#define MTK_ISP5_CRZO_REAR_WIDTH	640
#define MTK_ISP5_CRZO_HEIGHT		160
#define MTK_ISP5_CRZO_STRIDE		1280
#define MTK_ISP5_CRZO_HEADER_SIZE	64
/* AAO statistics: 120 x 90 blocks, 32 bytes per block record
 * (bytesperline 3840 -> sizeimage 345600, matches (XS+1)*(YS+1) bytes). */
#define MTK_ISP5_AAO_WIDTH		120
#define MTK_ISP5_AAO_HEIGHT		90
#define MTK_ISP5_AAO_STRIDE		3840
#define MTK_ISP5_AAO_FMT		v4l2_fourcc('A', 'A', 'O', '1')

/* AFO statistics: 49 valid blocks per row (48 B each) in a 4704 B row
 * pitch.  AF_BLK_1 reports 49x65 windows and the ISP check sets
 * AFO_YSIZE = ywin - 1 = 0x40, so the DMA writes 65 rows
 * (0x4520 is N-1, like the image ports).  The second half of every row
 * is padding. */
#define MTK_ISP5_AFO_WIDTH		49
#define MTK_ISP5_AFO_HEIGHT		65
#define MTK_ISP5_BIN_AF_WIDTH		46
#define MTK_ISP5_BIN_AF_HEIGHT		26
#define MTK_ISP5_BIN_AF_LEFT		24
#define MTK_ISP5_BIN_AF_TOP		18
#define MTK_ISP5_AFO_STRIDE		4704
#define MTK_ISP5_AFO_FMT		v4l2_fourcc('A', 'F', 'O', '1')

struct mtk_isp5_buffer {
	struct vb2_v4l2_buffer vbuf;
	struct list_head list;
};

enum mtk_isp5_sensor_id {
	MTK_ISP5_SENSOR_IMX355 = 0,
	MTK_ISP5_SENSOR_OV16A10,
	MTK_ISP5_SENSOR_GC02M1B,
	MTK_ISP5_SENSOR_GC02K0,
	MTK_ISP5_SENSOR_S5KGM1ST,
	MTK_ISP5_SENSOR_S5K3P9SP,
	MTK_ISP5_SENSOR_HI846,
	MTK_ISP5_SENSOR_OV02B1B,
	MTK_ISP5_SENSOR_MAX,
};

struct mtk_isp5_profile {
	const char *name;
	const char *compatible;
	u32 seninf_off;
	u8 top_mux_src;
	u8 csi2_lanes;		/* 0 = keep snapshot CSI2_EN */
	u8 mipi_switch_mode;	/* 0 = none, 1 = low, 2 = high */
	const struct mtk_isp5_reg *isp_table;
	size_t isp_len;
	const struct mtk_isp5_reg *seninf_table;
	size_t seninf_len;
	const struct mtk_isp5_reg *phy_table;
	size_t phy_len;
	unsigned int sensor_width;
	unsigned int sensor_height;
	unsigned int imgo_width;
	unsigned int imgo_height;
	unsigned int still_width;
	unsigned int still_height;
	u32 mbus_code;
	u32 imgo_fourcc_unpacked;
	u32 imgo_fourcc_packed;
	u32 rrzo_fourcc;
	unsigned int rrzo_width;
	unsigned int rrzo_height;
	unsigned int rrzo_stride;
	u32 wb_r_default;
	u32 wb_b_default;
	u16 lsc_edge_x;
	u16 lsc_edge_y;
	u16 bin_edge_x;
	u16 bin_edge_y;
	u8 bin_filter;
	bool has_afo;
};

struct mtk_isp5_lsc_table {
	struct mtk_isp5_lsc_block blocks[ISP5_LSC_BLOCKS * ISP5_LSC_BLOCKS];
};

struct mtk_isp5;

/*
 * The ISP feeds two capture nodes from one pipeline (sensor -> SENINF -> TG):
 * IMGO is the raw frame, RRZO the resized FG_BAYER10 frame
 * (front 2128x1200, rear 1600x1200) produced by the ISP resize block.  Each
 * node owns a vb2 queue and one DMA port; the hardware is started when the
 * first node starts streaming and stopped when
 * the last one stops.  A port with no queued buffer writes into its drop
 * buffer.
 */
enum mtk_isp5_port_id {
	MTK_ISP5_PORT_IMGO = 0,
	MTK_ISP5_PORT_RRZO,
	MTK_ISP5_PORT_YUVO,
	MTK_ISP5_PORT_AAO,
	MTK_ISP5_PORT_AFO,
	MTK_ISP5_PORT_CRZO,
	MTK_ISP5_PORT_COUNT
};

struct mtk_isp5_port {
	struct mtk_isp5 *isp;
	unsigned int id;
	const char *name;
	u32 base_reg;		/* DMA base address register */
	u32 fbc_reg;		/* FBC CTL1 register, cleared at start (0 = none) */
	u32 sec_reg;		/* secondary base register (default +0x58) */
	u32 fh_reg;		/* frame-header base register (default +0x2c) */
	bool fh_zero;		/* keep the FH base 0 (statistics ports) */
	u32 dma_en_bit;		/* CTL_DMA_EN bit (== RAW_INT2 done bit) */
	u32 done_bit;
	bool keep_geometry;	/* leave snapshot XSIZE/YSIZE/STRIDE alone */
	u32 profile_mask;	/* sensor profiles for which this port is valid */
	bool sync_on_imgo_done;	/* deliver with IMGO_DONE (AFO has no done IRQ) */
	unsigned int width;	/* default format */
	unsigned int height;
	unsigned int bytesperline;

	struct video_device vdev;
	struct media_pad pad;
	struct vb2_queue queue;
	struct v4l2_pix_format pix;

	struct list_head buffers;
	struct mtk_isp5_buffer *active;
	struct mtk_isp5_buffer *armed_next;
	void *drop_buf;
	dma_addr_t drop_dma;
	size_t drop_size;
	void *fh_buf;
	dma_addr_t fh_dma;
	size_t fh_size;
	unsigned int sequence;
	bool streaming;		/* this node is streaming */
	bool prearm_ready;	/* next-frame base may be pre-armed at SOF */
	bool armed_valid;	/* hardware base already holds armed_next/drop */
	bool skip_frame;	/* TG_GBERR seen: drop the partial frame */
	bool registered;	/* video node exists (YUVO may be left out) */

	/* diagnostics, reset at pipeline start and printed at stop */
	u32 n_vs;		/* VS_INT (bit 0) interrupts */
	u32 n_done;		/* *_DONE interrupts */
	u32 n_delivered;	/* buffers handed back to vb2 */
	u32 n_skip;		/* frames dropped because of TG_GBERR */
	u32 n_starve;		/* *_DONE with no queued buffer available */
	u32 n_prearm;		/* SOF pre-arm writes */
};

struct mtk_isp5 {
	struct device *dev;
	void __iomem *base;	/* outer control view */
	void __iomem *inner;	/* inner active view (base + 0x8000) */
	void __iomem *seninf;
	void __iomem *phy;	/* CSI-2 RX PHY */
	void __iomem *larb13;
	void __iomem *larb16;
	struct regmap *camsys;	/* CAMSYS_MAIN (DMA HALT control) */
	struct gpio_desc *mipi_switch;	/* optional board CSI-2 mux GPIO */
	int irq;
	struct clk_bulk_data clks[8];

	struct v4l2_device v4l2_dev;
	struct media_device mdev;
	struct mtk_isp5_port ports[MTK_ISP5_PORT_COUNT];
	struct mtk_isp5_lsc_table *lsc;
	dma_addr_t lsc_dma;

	struct v4l2_async_notifier notifier;
	struct v4l2_subdev *sensor;	/* sensor of the active profile */
	struct v4l2_subdev *sensors[MTK_ISP5_SENSOR_MAX];
	struct v4l2_subdev *legacy_lens;
	enum mtk_isp5_sensor_id active_profile;
	bool full_frame;
	bool binned;
	bool arm_idle;
	bool afo_relay;
	struct dev_pm_domain_list *pds;

	struct mutex lock;		/* protects queues/formats */
	spinlock_t buflock;		/* protects the port buffer lists */
	struct v4l2_ctrl_handler ctrl_handler;
	struct v4l2_ctrl *wb_r;		/* V4L2_CID_RED_BALANCE, Q9 */
	struct v4l2_ctrl *wb_b;		/* V4L2_CID_BLUE_BALANCE, Q9 */
	int wb_profile;			/* profile of the WB controls, -1 = none */
	bool streaming;		/* pipeline (TG + DMA) running */
	struct mtk_isp5_port *attach_port;	/* dynamic attach pending IRQ */
	u32 frame_wait_mask;		/* port done bits awaited for attach */
	struct completion frame_done;
	bool has_port;
	int dbg_irqs;
	u32 csi2_irq_start;
	u32 csi2_pkt_start;
	struct delayed_work mon;	/* streaming monitor (diagnostic) */
};

static const struct mtk_isp5_profile mtk_isp5_profiles[MTK_ISP5_SENSOR_MAX] = {
	[MTK_ISP5_SENSOR_IMX355] = {
		.name = "imx355",
		.compatible = "sony,imx355",
		.seninf_off = 0x2000,
		.top_mux_src = 2,
		.isp_table = mtk_isp5_front_isp,
		.isp_len = ARRAY_SIZE(mtk_isp5_front_isp),
		.seninf_table = mtk_isp5_front_seninf,
		.seninf_len = ARRAY_SIZE(mtk_isp5_front_seninf),
		.phy_table = mtk_isp5_front_phy,
		.phy_len = ARRAY_SIZE(mtk_isp5_front_phy),
		.sensor_width = MTK_ISP5_DEF_WIDTH,
		.sensor_height = MTK_ISP5_DEF_HEIGHT,
		.imgo_width = MTK_ISP5_DEF_WIDTH,
		.imgo_height = MTK_ISP5_DEF_HEIGHT,
		.still_width = 3264,
		.still_height = 2448,
		.mbus_code = MEDIA_BUS_FMT_SRGGB10_1X10,
		.imgo_fourcc_unpacked = V4L2_PIX_FMT_SRGGB10,
		.imgo_fourcc_packed = V4L2_PIX_FMT_SRGGB10P,
		.rrzo_fourcc = V4L2_PIX_FMT_SRGGB10_FGBAYER10,
		.rrzo_width = MTK_ISP5_RRZO_FRONT_WIDTH,
		.rrzo_height = MTK_ISP5_RRZO_FRONT_HEIGHT,
		.rrzo_stride = MTK_ISP5_RRZO_FRONT_STRIDE,
		.wb_r_default = ISP5_WB_R_DEFAULT,
		.wb_b_default = ISP5_WB_B_DEFAULT,
		.lsc_edge_x = 1621,
		.lsc_edge_y = 500,
		.bin_edge_x = 1653,
		.bin_edge_y = 913,
		.bin_filter = 7,
	},
	[MTK_ISP5_SENSOR_OV16A10] = {
		.name = "ov16a10",
		.compatible = "ovti,ov16a10",
		.seninf_off = 0x4000,
		.top_mux_src = 4,
		.isp_table = mtk_isp5_rear_isp,
		.isp_len = ARRAY_SIZE(mtk_isp5_rear_isp),
		.seninf_table = mtk_isp5_rear_seninf,
		.seninf_len = ARRAY_SIZE(mtk_isp5_rear_seninf),
		.phy_table = mtk_isp5_rear_phy,
		.phy_len = ARRAY_SIZE(mtk_isp5_rear_phy),
		.sensor_width = MTK_ISP5_REAR_SENSOR_WIDTH,
		.sensor_height = MTK_ISP5_REAR_SENSOR_HEIGHT,
		.imgo_width = MTK_ISP5_DEF_WIDTH,
		.imgo_height = MTK_ISP5_DEF_HEIGHT,
		.still_width = 4608,
		.still_height = 3456,
		.mbus_code = MEDIA_BUS_FMT_SBGGR10_1X10,
		.imgo_fourcc_unpacked = V4L2_PIX_FMT_SBGGR10,
		.imgo_fourcc_packed = V4L2_PIX_FMT_SBGGR10P,
		.rrzo_fourcc = V4L2_PIX_FMT_SBGGR10_FGBAYER10,
		.rrzo_width = MTK_ISP5_RRZO_REAR_WIDTH,
		.rrzo_height = MTK_ISP5_RRZO_REAR_HEIGHT,
		.rrzo_stride = MTK_ISP5_RRZO_REAR_STRIDE,
		.wb_r_default = ISP5_WB_R_REAR_DEFAULT,
		.wb_b_default = ISP5_WB_B_REAR_DEFAULT,
		.lsc_edge_x = 920,
		.lsc_edge_y = 261,
		.bin_edge_x = 2150,
		.bin_edge_y = 1093,
		.bin_filter = 13,
		.has_afo = true,
	},
	[MTK_ISP5_SENSOR_GC02M1B] = {
		.name = "gc02m1b",
		.compatible = "galaxycore,gc02m1b",
		.seninf_off = 0x0000,
		.top_mux_src = 0,
		.isp_table = mtk_isp5_gc02m1b_isp,
		.isp_len = ARRAY_SIZE(mtk_isp5_gc02m1b_isp),
		.seninf_table = mtk_isp5_gc02m1b_seninf,
		.seninf_len = ARRAY_SIZE(mtk_isp5_gc02m1b_seninf),
		.phy_table = mtk_isp5_gc02m1b_phy,
		.phy_len = ARRAY_SIZE(mtk_isp5_gc02m1b_phy),
		.sensor_width = 1600,
		.sensor_height = 1200,
		.imgo_width = 1600,
		.imgo_height = 1200,
		.mbus_code = MEDIA_BUS_FMT_Y10_1X10,
		.imgo_fourcc_unpacked = V4L2_PIX_FMT_Y10,
		.imgo_fourcc_packed = V4L2_PIX_FMT_Y10P,
		.rrzo_fourcc = V4L2_PIX_FMT_Y10_FGBAYER10,
		.rrzo_width = MTK_ISP5_RRZO_AUX_WIDTH,
		.rrzo_height = MTK_ISP5_RRZO_AUX_HEIGHT,
		.rrzo_stride = MTK_ISP5_RRZO_AUX_STRIDE,
		.wb_r_default = 0x200,
		.wb_b_default = 0x200,
		.lsc_edge_x = 1936,
		.lsc_edge_y = 1049,
	},
	[MTK_ISP5_SENSOR_GC02K0] = {
		.name = "gc02k0",
		.compatible = "galaxycore,gc02k0",
		.seninf_off = 0x1000,
		.top_mux_src = 1,
		.isp_table = mtk_isp5_gc02k0_isp,
		.isp_len = ARRAY_SIZE(mtk_isp5_gc02k0_isp),
		.seninf_table = mtk_isp5_gc02k0_seninf,
		.seninf_len = ARRAY_SIZE(mtk_isp5_gc02k0_seninf),
		.phy_table = mtk_isp5_gc02k0_phy,
		.phy_len = ARRAY_SIZE(mtk_isp5_gc02k0_phy),
		.sensor_width = 1600,
		.sensor_height = 1200,
		.imgo_width = 1600,
		.imgo_height = 1200,
		.mbus_code = MEDIA_BUS_FMT_SBGGR10_1X10,
		.imgo_fourcc_unpacked = V4L2_PIX_FMT_SBGGR10,
		.imgo_fourcc_packed = V4L2_PIX_FMT_SBGGR10P,
		.rrzo_fourcc = V4L2_PIX_FMT_SBGGR10_FGBAYER10,
		.rrzo_width = MTK_ISP5_RRZO_AUX_WIDTH,
		.rrzo_height = MTK_ISP5_RRZO_AUX_HEIGHT,
		.rrzo_stride = MTK_ISP5_RRZO_AUX_STRIDE,
		.wb_r_default = 0x2e5,
		.wb_b_default = 0x285,
		.lsc_edge_x = 2108,
		.lsc_edge_y = 1070,
	},
	[MTK_ISP5_SENSOR_S5KGM1ST] = {
		.name = "s5kgm1st",
		.compatible = "samsung,s5kgm1st",
		.seninf_off = 0x4000,
		.top_mux_src = 4,
		.mipi_switch_mode = 2,
		.isp_table = mtk_isp5_rear_isp,
		.isp_len = ARRAY_SIZE(mtk_isp5_rear_isp),
		.seninf_table = mtk_isp5_rear_seninf,
		.seninf_len = ARRAY_SIZE(mtk_isp5_rear_seninf),
		.phy_table = mtk_isp5_rear_phy,
		.phy_len = ARRAY_SIZE(mtk_isp5_rear_phy),
		.sensor_width = 2000,
		.sensor_height = 1500,
		.imgo_width = 2000,
		.imgo_height = 1500,
		.still_width = 4000,
		.still_height = 3000,
		.mbus_code = MEDIA_BUS_FMT_SGRBG10_1X10,
		.imgo_fourcc_unpacked = V4L2_PIX_FMT_SGRBG10,
		.imgo_fourcc_packed = V4L2_PIX_FMT_SGRBG10P,
		.rrzo_fourcc = V4L2_PIX_FMT_SGRBG10_FGBAYER10,
		.rrzo_width = MTK_ISP5_RRZO_REAR_WIDTH,
		.rrzo_height = MTK_ISP5_RRZO_REAR_HEIGHT,
		.rrzo_stride = MTK_ISP5_RRZO_REAR_STRIDE,
		.wb_r_default = 0x380,
		.wb_b_default = 0x300,
		.lsc_edge_x = 920,
		.lsc_edge_y = 261,
		.bin_edge_x = 2150,
		.bin_edge_y = 1093,
		.bin_filter = 13,
		.has_afo = true,
	},
	[MTK_ISP5_SENSOR_S5K3P9SP] = {
		.name = "s5k3p9sp",
		.compatible = "samsung,s5k3p9sp",
		.seninf_off = 0x4000,
		.top_mux_src = 4,
		.mipi_switch_mode = 1,
		.isp_table = mtk_isp5_rear_isp,
		.isp_len = ARRAY_SIZE(mtk_isp5_rear_isp),
		.seninf_table = mtk_isp5_rear_seninf,
		.seninf_len = ARRAY_SIZE(mtk_isp5_rear_seninf),
		.phy_table = mtk_isp5_rear_phy,
		.phy_len = ARRAY_SIZE(mtk_isp5_rear_phy),
		.sensor_width = 2320,
		.sensor_height = 1744,
		.imgo_width = 2320,
		.imgo_height = 1744,
		.still_width = 4640,
		.still_height = 3488,
		.mbus_code = MEDIA_BUS_FMT_SGBRG10_1X10,
		.imgo_fourcc_unpacked = V4L2_PIX_FMT_SGBRG10,
		.imgo_fourcc_packed = V4L2_PIX_FMT_SGBRG10P,
		.rrzo_fourcc = V4L2_PIX_FMT_SGBRG10_FGBAYER10,
		.rrzo_width = MTK_ISP5_RRZO_REAR_WIDTH,
		.rrzo_height = MTK_ISP5_RRZO_REAR_HEIGHT,
		.rrzo_stride = MTK_ISP5_RRZO_REAR_STRIDE,
		.wb_r_default = 0x380,
		.wb_b_default = 0x300,
		.lsc_edge_x = 1621,
		.lsc_edge_y = 500,
		.bin_edge_x = 1653,
		.bin_edge_y = 913,
		.bin_filter = 13,
	},
	[MTK_ISP5_SENSOR_HI846] = {
		.name = "hi846",
		.compatible = "hynix,hi846-24m",
		.seninf_off = 0x2000,
		.top_mux_src = 2,
		.csi2_lanes = 2,
		.isp_table = mtk_isp5_front_isp,
		.isp_len = ARRAY_SIZE(mtk_isp5_front_isp),
		.seninf_table = mtk_isp5_front_seninf,
		.seninf_len = ARRAY_SIZE(mtk_isp5_front_seninf),
		.phy_table = mtk_isp5_front_phy,
		.phy_len = ARRAY_SIZE(mtk_isp5_front_phy),
		.sensor_width = 3264,
		.sensor_height = 2448,
		.imgo_width = 3264,
		.imgo_height = 2448,
		.still_width = 3264,
		.still_height = 2448,
		.mbus_code = MEDIA_BUS_FMT_SGRBG10_1X10,
		.imgo_fourcc_unpacked = V4L2_PIX_FMT_SGRBG10,
		.imgo_fourcc_packed = V4L2_PIX_FMT_SGRBG10P,
		.rrzo_fourcc = V4L2_PIX_FMT_SGRBG10_FGBAYER10,
		.rrzo_width = MTK_ISP5_RRZO_REAR_WIDTH,
		.rrzo_height = MTK_ISP5_RRZO_REAR_HEIGHT,
		.rrzo_stride = MTK_ISP5_RRZO_REAR_STRIDE,
		.wb_r_default = 0x380,
		.wb_b_default = 0x300,
		.lsc_edge_x = 1621,
		.lsc_edge_y = 500,
		.bin_edge_x = 1653,
		.bin_edge_y = 913,
		.bin_filter = 22,
	},
	[MTK_ISP5_SENSOR_OV02B1B] = {
		.name = "ov02b1b",
		.compatible = "ovti,ov02b1b",
		.seninf_off = 0x0000,
		.top_mux_src = 0,
		.isp_table = mtk_isp5_gc02m1b_isp,
		.isp_len = ARRAY_SIZE(mtk_isp5_gc02m1b_isp),
		.seninf_table = mtk_isp5_gc02m1b_seninf,
		.seninf_len = ARRAY_SIZE(mtk_isp5_gc02m1b_seninf),
		.phy_table = mtk_isp5_gc02m1b_phy,
		.phy_len = ARRAY_SIZE(mtk_isp5_gc02m1b_phy),
		.sensor_width = 1600,
		.sensor_height = 1200,
		.imgo_width = 1600,
		.imgo_height = 1200,
		.mbus_code = MEDIA_BUS_FMT_Y10_1X10,
		.imgo_fourcc_unpacked = V4L2_PIX_FMT_Y10,
		.imgo_fourcc_packed = V4L2_PIX_FMT_Y10P,
		.rrzo_fourcc = V4L2_PIX_FMT_Y10_FGBAYER10,
		.rrzo_width = MTK_ISP5_RRZO_AUX_WIDTH,
		.rrzo_height = MTK_ISP5_RRZO_AUX_HEIGHT,
		.rrzo_stride = MTK_ISP5_RRZO_AUX_STRIDE,
		.wb_r_default = 0x200,
		.wb_b_default = 0x200,
		.lsc_edge_x = 1936,
		.lsc_edge_y = 1049,
	},
};

static struct mtk_isp5 *mtk_isp5_diag_isp;
static int mtk_isp5_debug;
module_param_named(debug, mtk_isp5_debug, int, 0644);
MODULE_PARM_DESC(debug, "dump hardware state around stream start/stop");

/* Streaming monitor (250 ms dmesg line with CSI-2/TG counters); off by default. */
static bool mtk_isp5_mon_enable;
module_param_named(mon, mtk_isp5_mon_enable, bool, 0644);
MODULE_PARM_DESC(mon, "log CSI-2/TG monitor counters every 250 ms while streaming");

/*
 * IMGO output format.  The Android snapshot's CTL_FMT_SEL IMGO_FMT field
 * (bits[8:4]) = 9 selects 10-bit packed "le10" bytes, which no mainline
 * fourcc describes.  Field values measured on MT6853 with this driver:
 *   9  = 10-bit packed le10 (snapshot)
 *   13 = 10-bit values, unpacked 16-bit container (one LE u16 per pixel)
 *   14 = 12-bit unpacked, 15 = 14-bit unpacked; 0 = no IMGO_DONE
 * Default (unpacked=1): field 13 + V4L2_PIX_FMT_SRGGB10, a standard
 * format libcamera understands (Packing::None).  unpacked=0 keeps the
 * snapshot field 9 with V4L2_PIX_FMT_SRGGB10P/SBGGR10P as a legacy
 * placeholder; that path is separate from the RRZO FG_BAYER10 packing.
 */
static int mtk_isp5_unpacked = 1;
module_param_named(unpacked, mtk_isp5_unpacked, int, 0644);
MODULE_PARM_DESC(unpacked, "IMGO unpacked 16-bit (SRGGB10) instead of snapshot packed format (SRGGB10P placeholder)");

/*
 * By default the sensors are linked to IMGO, preserving the existing
 * unpacked/full-resolution capture path.  Set rrzo_primary=1 at module load
 * to link them to RRZO instead and exercise the resize output (FG_BAYER10).
 */
static int mtk_isp5_rrzo_primary;
module_param_named(rrzo_primary, mtk_isp5_rrzo_primary, int, 0444);
MODULE_PARM_DESC(rrzo_primary, "Link sensors to RRZO instead of IMGO (requires module reload)");

static bool mtk_isp5_lsc = true;
module_param_named(lsc, mtk_isp5_lsc, bool, 0644);
MODULE_PARM_DESC(lsc, "Apply lens shading correction on RRZO pipeline start");

/*
 * YUVO (the P1 "direct YUV" output) is not functional yet: the CAM_A
 * snapshot was captured in raw-only mode, no YUV-domain module is
 * configured and the hardware never raises YUVO_DONE no matter which
 * CTL_EN/CTL_EN2/CTL_EN3 bits are forced (see camera plan M4-12f).  Keep
 * the node off by default so libcamera/cam does not see a dead capture
 * device; yuvo=1 registers it again for further experiments.
 */
static int mtk_isp5_yuvo;
module_param_named(yuvo, mtk_isp5_yuvo, int, 0444);
MODULE_PARM_DESC(yuvo, "register the YUVO capture node (work in progress, default off)");

/* CRZO_R1 (P1 cropped/resized YUV422 output) capture node.  The vendor
 * DYUV/CRZ state is already present in both snapshots; keep the node off by
 * default so it only appears when explicitly testing the CRZO path. */
static int mtk_isp5_crzo;
module_param_named(crzo, mtk_isp5_crzo, int, 0644);
MODULE_PARM_DESC(crzo, "register the CRZO_R1 (YUYV) capture node");

/*
 * CRZO_R1 bring-up diagnostics (bitmask so gates can be isolated without
 * rebuilding):
 *   1   force CTL_EN bit25 (DYUV master)
 *   2   force CTL_EN3 bit6
 *   4   force CTL_EN3 bit28
 *   8   force the full vendor CAM_DYUV_PIPE::_config() masks
 *   16  skip the CRZO +0x2c ("fh") base write
 *   32  skip the CRZO +0x58 ("sec") base write
 *   64  keep CRZO on its initial base (skip port_done rewrites)
 *   128 use the vendor setBaseAddr order: sec, offset, main (no fh)
 *   256 skip the CRZO main base write (sec/fh only)
 *   512 gate CRZO DMA off around each base write
 *   1024 legacy: clear CTL_MISC.DB_EN after start (direct updates are now
 *        always enabled)
 *   2048 pulse FBC_CRZO_CTL1 reset bit8 instead of plain clear
 *   4096 keep CRZO frame-header DMA disabled and clear its FH base
 *   8192 pulse CRZO tag9 enable around each base update
 *   16384 legacy CRZO CTL_EN bit19 enable (known to break rear IMGO)
 */
#define CRZO_MODE_CTL_EN_DYUV		BIT(0)
#define CRZO_MODE_CTL_EN3_BIT6		BIT(1)
#define CRZO_MODE_CTL_EN3_BIT28		BIT(2)
#define CRZO_MODE_DYUV_FULL		BIT(3)
#define CRZO_MODE_SKIP_FH		BIT(4)
#define CRZO_MODE_SKIP_SEC		BIT(5)
#define CRZO_MODE_SKIP_BASE_UPD		BIT(6)
#define CRZO_MODE_VENDOR_ORDER		BIT(7)
#define CRZO_MODE_SKIP_MAIN		BIT(8)
#define CRZO_MODE_DMA_TOGGLE		BIT(9)
#define CRZO_MODE_DB_OFF		BIT(10)
#define CRZO_MODE_FBC_RESET		BIT(11)
#define CRZO_MODE_NO_FH		BIT(12)
#define CRZO_MODE_TAG9_TOGGLE	BIT(13)
#define CRZO_MODE_LEGACY_CTL_B19 BIT(14)
static int mtk_isp5_crzo_mode;
module_param_named(crzo_mode, mtk_isp5_crzo_mode, int, 0644);
MODULE_PARM_DESC(crzo_mode, "CRZO_R1 diagnostic bitmask");

static int mtk_isp5_crzo_rear_width = MTK_ISP5_CRZO_REAR_WIDTH;
module_param_named(crzo_rear_width, mtk_isp5_crzo_rear_width, int, 0644);
MODULE_PARM_DESC(crzo_rear_width, "override rear CRZO output width");

static int mtk_isp5_crzo_rear_stride = MTK_ISP5_CRZO_STRIDE;
module_param_named(crzo_rear_stride, mtk_isp5_crzo_rear_stride, int, 0644);
MODULE_PARM_DESC(crzo_rear_stride, "override rear CRZO stride");

static int mtk_isp5_crzo_fh_sep = 1;
module_param_named(crzo_fh_sep, mtk_isp5_crzo_fh_sep, int, 0444);
MODULE_PARM_DESC(crzo_fh_sep,
		 "give CRZO_R1 a dedicated 64-byte frame-header buffer (default 1)");

/*
 * AAO (3A statistics: AE/AWB block statistics) capture node.  Enabled by
 * default; the node only produces data while the pipeline streams (any
 * other port or the AAO node itself starts it) and the front snapshot's
 * CTL_EN bit 1 (AA/AF statistics gate) is kept set.
 */
static int mtk_isp5_aao = 1;
module_param_named(aao, mtk_isp5_aao, int, 0644);
MODULE_PARM_DESC(aao, "register the AAO (3A statistics) capture node");

/* AFO (autofocus block statistics) capture node.  The AF block table in the
 * rear snapshot is used only for the rear profile; the front profile leaves
 * the AF module gated off. */
static int mtk_isp5_afo = 1;
module_param_named(afo, mtk_isp5_afo, int, 0644);
MODULE_PARM_DESC(afo, "register the AFO (AF statistics) capture node");

/* Diagnostic override for CTL_MISC (0x54); -1 keeps the replayed value. */
static int mtk_isp5_misc_ovr = -1;
module_param_named(misc_ovr, mtk_isp5_misc_ovr, int, 0644);
MODULE_PARM_DESC(misc_ovr, "override CTL_MISC after replay (-1 = replayed value)");

/* Diagnostic override list: "off:val,off:val,..." in hex, applied to the
 * outer CAM_A view after replay and before the DMA setup / DB commit. */
#define MTK_ISP5_OVR_LIST_LEN	32768
static char mtk_isp5_ovr_list[MTK_ISP5_OVR_LIST_LEN];
module_param_string(ovr_list, mtk_isp5_ovr_list, MTK_ISP5_OVR_LIST_LEN, 0444);
MODULE_PARM_DESC(ovr_list,
		 "comma-separated hex off:val overrides applied after replay");

/* Diagnostic: also mirror DMA base updates into the inner view. */
static int mtk_isp5_base_both;
module_param_named(base_both, mtk_isp5_base_both, int, 0644);
MODULE_PARM_DESC(base_both, "mirror DMA base writes into the inner view");

/*
 * Write the next DMA buffer base at the VS/SOF frame boundary, instead of
 * waiting for this port's *_DONE interrupt.  RRZO_DONE can arrive only a few
 * tens of microseconds before the next frame latches its base register; the
 * old DONE-time rewrite then loses that race and the next frame lands in the
 * previous buffer (the skipped buffer is later reported as unwritten).
 * Pre-arming at SOF gives the hardware almost a full frame to observe the
 * next base.  Set prearm=0 to keep the legacy DONE-time rewrite for A/B.
 */
static int mtk_isp5_prearm = 1;
module_param_named(prearm, mtk_isp5_prearm, int, 0644);
MODULE_PARM_DESC(prearm, "pre-arm next DMA buffer base at VS/SOF");

#define MTK_ISP5_PREARM_EVENT	(ISP5_INT_VS | ISP5_INT_SOF)
#define MTK_ISP5_FRAME_SYNC_TIMEOUT_MS	1000

/*
 * Keep the output/statistics DMA ports (including CRZO_R1) armed on their
 * drop buffers for the whole pipeline lifetime.  Dynamic attach then only
 * switches the base at a frame boundary; it never toggles CTL_DMA_EN while
 * other ports are running.  Toggling DMA enable on a live pipeline was found
 * to lose one frame slot (an unwritten IMGO/RRZO/AAO buffer) right after a
 * CRZO attach committed inside the IMGO_DONE IRQ.
 * arm_idle=0 retains the old enable/disable path for A/B diagnostics.
 */
static int mtk_isp5_arm_idle = 1;
module_param_named(arm_idle, mtk_isp5_arm_idle, int, 0644);
MODULE_PARM_DESC(arm_idle, "keep IMGO/RRZO/YUVO/AAO/CRZO DMA armed on drop buffers (default 1)");

/*
 * AFO bring-up diagnostics.  afo_mode is a bitmask so different base-address
 * update orders can be tried without rebuilding the module:
 *   1  toggle the shadow-bank commit after an AFO base update
 *   2  clear CTL_MISC.DB_EN before an AFO base update
 *   4  also write the inner register view on an AFO base update
 *   8  skip the primary AFO base register (0x4510)
 *   16 skip the secondary AFO base register (0x4564)
 *   32 gate CTL_DMA_EN.AFO around the AFO base update
 *   64 gate CTL_EN2.AF_STAT around the AFO base update
 *   128 rotate the AFO buffer ring on RAW_INT bit 0 instead of IMGO_DONE
 *   256 leave FBC_AFO_CTL1 at the replayed value instead of clearing it
 *   512 skip the start-of-pipeline shadow commit
 *   1024 rotate the AFO buffer ring on RAW_INT bit 1 instead of IMGO_DONE
 *   2048 skip the shadow commit after the dynamic AFO attach (A/B test)
 *   4096 skip the AFO DMA frame-header enable (A/B test)
 */
static int mtk_isp5_afo_mode;
module_param_named(afo_mode, mtk_isp5_afo_mode, int, 0644);
MODULE_PARM_DESC(afo_mode, "AFO base-update/commit diagnostic bitmask");

static int mtk_isp5_afo_dbg;
module_param_named(afo_dbg, mtk_isp5_afo_dbg, int, 0644);
MODULE_PARM_DESC(afo_dbg, "log AFO base updates and completion state");

/*
 * Unlike IMGO/RRZO/AAO, the AFO DMA keeps writing the address that was
 * programmed when the pipeline started: re-writing AFO_BASE_ADDR after a
 * frame is ignored by the hardware (see camera plan 3.69).  With
 * afo_relay=1 the AFO DMA stays pointed at the port's coherent drop buffer
 * and the completed statistics are copied into the vb2 buffer handed to
 * userspace, so the node behaves like a normal multi-buffer capture queue.
 * afo_relay=0 keeps the plain hardware base-address path for the A/B test.
 */
static int mtk_isp5_afo_relay = 1;
module_param_named(afo_relay, mtk_isp5_afo_relay, int, 0644);
MODULE_PARM_DESC(afo_relay, "copy AFO stats from the fixed DMA buffer into vb2 buffers");

#define AFO_MODE_DB_COMMIT	BIT(0)
#define AFO_MODE_DB_OFF		BIT(1)
#define AFO_MODE_INNER		BIT(2)
#define AFO_MODE_SKIP_BASE	BIT(3)
#define AFO_MODE_SKIP_SEC	BIT(4)
#define AFO_MODE_DMA_TOGGLE	BIT(5)
#define AFO_MODE_EN2_TOGGLE	BIT(6)
#define AFO_MODE_ROTATE_VS0	BIT(7)
#define AFO_MODE_KEEP_FBC	BIT(8)
#define AFO_MODE_NO_START_DB	BIT(9)
#define AFO_MODE_ROTATE_VS1	BIT(10)
#define AFO_MODE_NO_DYN_DB	BIT(11)
#define AFO_MODE_NO_FH		BIT(12)

/* CTL_FMT_SEL IMGO_FMT field value for 10-bit unpacked output. */
#define ISP5_IMGO_FMT_UNPACKED_10	13

static inline struct mtk_isp5_port *mtk_isp5_qport(struct vb2_queue *q)
{
	return container_of(q, struct mtk_isp5_port, queue);
}

/* DMA address of the buffer a port is currently pointed at. */
static inline dma_addr_t mtk_isp5_port_dma(struct mtk_isp5_port *port)
{
	if (port->active)
		return vb2_dma_contig_plane_dma_addr(
			&port->active->vbuf.vb2_buf, 0);
	return port->drop_dma;
}

static void mtk_isp5_port_geometry(struct mtk_isp5_port *port);

/* ---------------------------------------------------------------------- */
/* Register programming                                                   */
/* ---------------------------------------------------------------------- */

static struct mtk_isp5_port *mtk_isp5_primary_port(struct mtk_isp5 *isp)
{
	if (mtk_isp5_rrzo_primary && isp->ports[MTK_ISP5_PORT_RRZO].registered)
		return &isp->ports[MTK_ISP5_PORT_RRZO];
	return &isp->ports[MTK_ISP5_PORT_IMGO];
}

static u32 mtk_isp5_imgo_fourcc(enum mtk_isp5_sensor_id id)
{
	const struct mtk_isp5_profile *profile = &mtk_isp5_profiles[id];

	return mtk_isp5_unpacked ? profile->imgo_fourcc_unpacked :
				   profile->imgo_fourcc_packed;
}

static bool mtk_isp5_imgo_fourcc_supported(u32 fmt)
{
	int i;

	for (i = 0; i < MTK_ISP5_SENSOR_MAX; i++)
		if (mtk_isp5_imgo_fourcc(i) == fmt)
			return true;
	return false;
}

static int mtk_isp5_profile_by_imgo_fourcc(u32 fmt)
{
	int i;

	for (i = 0; i < MTK_ISP5_SENSOR_MAX; i++)
		if (mtk_isp5_imgo_fourcc(i) == fmt)
			return i;
	return -1;
}

static int mtk_isp5_profile_by_rrzo_fourcc(u32 fmt)
{
	int i;

	for (i = 0; i < MTK_ISP5_SENSOR_MAX; i++)
		if (mtk_isp5_profiles[i].rrzo_fourcc == fmt)
			return i;
	return -1;
}

static int mtk_isp5_profile_by_mbus_code(u32 code)
{
	int i;

	for (i = 0; i < MTK_ISP5_SENSOR_MAX; i++)
		if (mtk_isp5_profiles[i].mbus_code == code)
			return i;
	return -1;
}

static bool mtk_isp5_sensor_link_enabled(struct mtk_isp5 *isp, int id)
{
	struct mtk_isp5_port *primary = mtk_isp5_primary_port(isp);
	struct media_link *link;

	if (id < 0 || id >= MTK_ISP5_SENSOR_MAX || !isp->sensors[id])
		return false;

	link = media_entity_find_link(&isp->sensors[id]->entity.pads[0],
				      &primary->vdev.entity.pads[0]);
	return link && (link->flags & MEDIA_LNK_FL_ENABLED);
}

static int mtk_isp5_enabled_profile(struct mtk_isp5 *isp,
				    enum mtk_isp5_sensor_id *id)
{
	int count = 0;
	int found = -1;
	int i;

	for (i = 0; i < MTK_ISP5_SENSOR_MAX; i++) {
		if (!mtk_isp5_sensor_link_enabled(isp, i))
			continue;
		found = i;
		count++;
	}

	if (!count)
		return -ENOENT;
	if (count > 1)
		return -EBUSY;
	*id = found;
	return 0;
}

static enum mtk_isp5_sensor_id
mtk_isp5_first_sensor_id(struct mtk_isp5 *isp)
{
	int i;

	if (isp->sensors[MTK_ISP5_SENSOR_IMX355])
		return MTK_ISP5_SENSOR_IMX355;
	if (isp->sensors[MTK_ISP5_SENSOR_S5KGM1ST])
		return MTK_ISP5_SENSOR_S5KGM1ST;
	for (i = 0; i < MTK_ISP5_SENSOR_MAX; i++)
		if (isp->sensors[i])
			return i;
	return MTK_ISP5_SENSOR_IMX355;
}

static enum mtk_isp5_sensor_id
mtk_isp5_current_profile(struct mtk_isp5 *isp, struct mtk_isp5_port *port)
{
	enum mtk_isp5_sensor_id id;
	int inferred;
	int i;

	if (isp->streaming)
		return isp->active_profile;

	if (!mtk_isp5_enabled_profile(isp, &id))
		return id;

	/* Multiple links are an invalid streaming configuration, but format
	 * negotiation still needs a stable choice.  Prefer the first enabled
	 * link, then the format already programmed on the capture node. */
	for (i = 0; i < MTK_ISP5_SENSOR_MAX; i++)
		if (mtk_isp5_sensor_link_enabled(isp, i))
			return i;

	if (port && port->id == MTK_ISP5_PORT_RRZO) {
		inferred = mtk_isp5_profile_by_rrzo_fourcc(port->pix.pixelformat);
		if (inferred >= 0)
			return inferred;
	}
	if (port && port->id == MTK_ISP5_PORT_IMGO) {
		inferred = mtk_isp5_profile_by_imgo_fourcc(port->pix.pixelformat);
		if (inferred >= 0)
			return inferred;
	}
	inferred = mtk_isp5_profile_by_imgo_fourcc(
		isp->ports[MTK_ISP5_PORT_IMGO].pix.pixelformat);
	if (inferred >= 0)
		return inferred;
	return mtk_isp5_first_sensor_id(isp);
}

static void mtk_isp5_rrzo_geometry(enum mtk_isp5_sensor_id id,
				   unsigned int *width, unsigned int *height,
				   unsigned int *stride)
{
	const struct mtk_isp5_profile *profile = &mtk_isp5_profiles[id];

	if (mtk_isp5_rrzo_primary && profile->still_width) {
		*width = MTK_ISP5_RRZO_REAR_WIDTH;
		*height = MTK_ISP5_RRZO_REAR_HEIGHT;
		*stride = MTK_ISP5_RRZO_REAR_STRIDE;
		return;
	}
	*width = profile->rrzo_width;
	*height = profile->rrzo_height;
	*stride = profile->rrzo_stride;
}

static void mtk_isp5_crzo_geometry(enum mtk_isp5_sensor_id id,
				   unsigned int *width, unsigned int *height,
				   unsigned int *stride)
{
	bool front = id == MTK_ISP5_SENSOR_IMX355;

	*width = front ? MTK_ISP5_CRZO_FRONT_WIDTH : mtk_isp5_crzo_rear_width;
	*height = MTK_ISP5_CRZO_HEIGHT;
	*stride = front ? MTK_ISP5_CRZO_STRIDE : mtk_isp5_crzo_rear_stride;
}

static void mtk_isp5_crzo_update_pix(struct mtk_isp5_port *port,
				     enum mtk_isp5_sensor_id id)
{
	unsigned int width, height, stride;

	mtk_isp5_crzo_geometry(id, &width, &height, &stride);
	port->pix.width = width;
	port->pix.height = height;
	port->pix.bytesperline = stride;
	/* With a dedicated FH buffer the pixel DMA starts at offset 0;
	 * without one the hardware puts its 64-byte header at the front. */
	port->pix.sizeimage = stride * height +
		(port->fh_buf ? 0 : MTK_ISP5_CRZO_HEADER_SIZE);
}

static void mtk_isp5_crzo_apply_dyuv(struct mtk_isp5 *isp)
{
	u32 v;

	if (mtk_isp5_crzo_mode & CRZO_MODE_CTL_EN_DYUV) {
		v = readl(isp->base + ISP5_CTL_EN);
		writel(v | ISP5_CTL_DYUV_EN, isp->base + ISP5_CTL_EN);
	}
	if (mtk_isp5_crzo_mode & CRZO_MODE_CTL_EN3_BIT6) {
		v = readl(isp->base + ISP5_CTL_EN3);
		writel(v | ISP5_CTL_EN3_DYUV_BIT6, isp->base + ISP5_CTL_EN3);
	}
	if (mtk_isp5_crzo_mode & CRZO_MODE_CTL_EN3_BIT28) {
		v = readl(isp->base + ISP5_CTL_EN3);
		writel(v | ISP5_CTL_EN3_DYUV_BIT28, isp->base + ISP5_CTL_EN3);
	}
	if (mtk_isp5_crzo_mode & CRZO_MODE_DYUV_FULL) {
		v = readl(isp->base + ISP5_CTL_EN);
		writel(v | BIT(24) | BIT(25), isp->base + ISP5_CTL_EN);
		v = readl(isp->base + ISP5_CTL_EN3);
		writel(v | ISP5_CTL_EN3_DYUV_ALL, isp->base + ISP5_CTL_EN3);
		v = readl(isp->base + ISP5_CTL_EN2);
		writel(v | BIT(19), isp->base + ISP5_CTL_EN2);
	}
}

/* CRZO_R1 is enabled through CTL_DMA_EN bit19, CTL_RAW_INT2_EN bit19,
 * tag9 and the FH register.  CTL_EN bit19 is not part of the vendor CRZO
 * enable path; setting it while rear IMGO is streaming makes IMGO stop
 * delivering frames with DMA_ERR.  Keep the legacy write behind a
 * diagnostic bit for A/B comparison. */
static void mtk_isp5_crzo_enable_ctl(struct mtk_isp5 *isp)
{
	u32 v = readl(isp->base + ISP5_CTL_EN);
	u32 nv = v;

	if (mtk_isp5_crzo_mode & CRZO_MODE_LEGACY_CTL_B19)
		nv |= ISP5_CTL_CRZO_EN;
	else
		nv &= ~ISP5_CTL_CRZO_EN;
	if (nv != v)
		writel(nv, isp->base + ISP5_CTL_EN);
}

static void mtk_isp5_crzo_fbc_disable(struct mtk_isp5 *isp,
				      const struct mtk_isp5_port *port)
{
	u32 v;

	if (!port->fbc_reg)
		return;
	if (!(mtk_isp5_crzo_mode & CRZO_MODE_FBC_RESET)) {
		writel(0, isp->base + port->fbc_reg);
		return;
	}

	/* Vendor STT_FBC_Reset(): pulse FBC_RESET (bit 8), clear it, then
	 * restore the CTL2 counter snapshot.  Finally clear CTL1 so queue
	 * mode stays off for our direct-base capture path. */
	v = readl(isp->base + port->fbc_reg);
	writel(v | 0x100, isp->base + port->fbc_reg);
	writel(v & ~0x100, isp->base + port->fbc_reg);
	writel(0, isp->base + port->fbc_reg);
	writel(readl(isp->base + port->fbc_reg + 4),
	       isp->base + port->fbc_reg + 4);
}


static void mtk_isp5_write_table(void __iomem *base,
				 const struct mtk_isp5_reg *t, size_t n)
{
	size_t i;

	for (i = 0; i < n; i++)
		writel(t[i].val, base + t[i].off);
}

static void mtk_isp5_apply_overrides(struct mtk_isp5 *isp)
{
	char *list, *p, *tok;
	unsigned int n = 0;

	if (!mtk_isp5_ovr_list[0])
		return;

	list = kstrdup(mtk_isp5_ovr_list, GFP_KERNEL);
	if (!list) {
		dev_warn(isp->dev, "ovr_list allocation failed\n");
		return;
	}

	p = list;
	while ((tok = strsep(&p, ",")) != NULL) {
		unsigned int off, val;

		if (sscanf(tok, "%x:%x", &off, &val) != 2) {
			dev_warn(isp->dev, "bad ovr_list token '%s'\n", tok);
			continue;
		}
		writel(val, isp->base + off);
		dev_info(isp->dev,
			 "ovr[%u]: [0x%04x] <= 0x%08x (read 0x%08x)\n",
			 n, off, val, readl(isp->base + off));
		n++;
	}
	kfree(list);
	dev_info(isp->dev, "ovr_list applied %u entries\n", n);
}

/*
 * The SENINF / CSI-2 PHY replay tables are vendor snapshots taken while
 * only one sensor streamed, so each also carries idle values for the
 * other paths.  Replaying those over a live stream breaks it, so only the
 * registers owned by the profile being started are written; the shared
 * ones (SENINF_TOP_MUX_CTRL_0, CAM_MUX_SRC_SEL, CAM_MUX_EN) are written
 * field-wise in mtk_isp5_replay_seninf().
 *
 * Each profile owns one SENINF/CSI-2 block:
 *   GC02M1B: 0x0000 block, CSI-2 RX at +0x0a00, top mux0 source 0
 *   GC02K0:  0x1000 block, CSI-2 RX at +0x1a00, top mux0 source 1
 *   IMX355:  0x2000 block, CSI-2 RX at +0x2a00, top mux0 source 2
 *   OV16A10: 0x4000 block, CSI-2 RX at +0x4a00, top mux0 source 4
 *
 * All four profiles feed CAM_A through SENINF mux0 (0x0d00), so that
 * block and the shared top configuration below 0x0a00 are replayed too.
 */
static bool mtk_isp5_seninf_skip(u32 off, enum mtk_isp5_sensor_id id)
{
	const struct mtk_isp5_profile *profile = &mtk_isp5_profiles[id];
	u32 block = profile->seninf_off;
	bool keep;

	/* Handled field-wise by mtk_isp5_replay_seninf(). */
	if (off == 0x0010 || off == 0x0404 || off == 0x0410)
		return true;

	/* CAMSV uses cam mux5; the ISP5 path must never touch it. */
	if (off == 0x0434 || off == 0x0554 || off == 0x0558)
		return true;

	/* Keep only this route's SENINF top path enable. */
	switch (block) {
	case 0x2000:
		if (off == 0x0060 || off == 0x0068)
			return true;
		break;
	case 0x4000:
		if (off == 0x0060 || off == 0x0064)
			return true;
		break;
	case 0x0000:
	case 0x1000:
		if (off == 0x0064 || off == 0x0068)
			return true;
		break;
	default:
		return true;
	}

	keep = off < 0x0a00 || (off >= 0x0d00 && off < 0x0e00) ||
	       (off >= block && off < block + 0x1000);
	return !keep;
}

static bool mtk_isp5_phy_skip(u32 off, enum mtk_isp5_sensor_id id)
{
	u32 block = mtk_isp5_profiles[id].seninf_off;

	/* Global PHY setup lives below 0x4000.  The two shared CSI-2 PHY
	 * ports are 0x4000..0x7fff (seninf3 / 0x2000) and 0x8000..0xbfff
	 * (seninf5 / 0x4000); seninf1/2 (0x0000/0x1000) use 0x0000..0x3fff. */
	if (off < 0x4000)
		return false;
	if (block == 0x2000)
		return off >= 0x8000;
	if (block == 0x4000)
		return off < 0x8000;
	return true;
}

static void mtk_isp5_write_table_skip(void __iomem *base,
				      const struct mtk_isp5_reg *t, size_t n,
				      bool (*skip)(u32 off,
						   enum mtk_isp5_sensor_id id),
				      enum mtk_isp5_sensor_id id)
{
	size_t i;

	for (i = 0; i < n; i++)
		if (!skip(t[i].off, id))
			writel(t[i].val, base + t[i].off);
}

static void mtk_isp5_cq_disarm(void __iomem *base)
{
	int i;

	writel(0, base + ISP5_CQ_EN);
	for (i = 0; i < ISP5_CQ_THR_COUNT; i++)
		writel(0, base + ISP5_CQ_THR_CTL(i));
}

/* Commit the shadow bank: CTL_MISC bit 4 0 -> 1. */
static void mtk_isp5_db_toggle(struct mtk_isp5 *isp)
{
	u32 v = readl(isp->base + ISP5_CTL_MISC);

	writel(v & ~ISP5_CTL_MISC_DB_EN, isp->base + ISP5_CTL_MISC);
	writel(v | ISP5_CTL_MISC_DB_EN, isp->base + ISP5_CTL_MISC);
}

static void mtk_isp5_camsys_halt(struct mtk_isp5 *isp)
{
	if (!isp->camsys)
		return;

	/* Vendor ISP_ConfigDMAControl(): CAMSYS HALT*_EN. */
	regmap_write(isp->camsys, ISP5_CAMSYS_HALT_0, ISP5_CAMSYS_HALT_VAL);
	regmap_write(isp->camsys, ISP5_CAMSYS_HALT_1, ISP5_CAMSYS_HALT_VAL);
	regmap_write(isp->camsys, ISP5_CAMSYS_HALT_2, ISP5_CAMSYS_HALT_VAL);
	regmap_write(isp->camsys, ISP5_CAMSYS_HALT_3, ISP5_CAMSYS_HALT_VAL_W);
	regmap_write(isp->camsys, ISP5_CAMSYS_HALT_4, ISP5_CAMSYS_HALT_VAL);
	regmap_write(isp->camsys, ISP5_CAMSYS_HALT_5, ISP5_CAMSYS_HALT_VAL);
	regmap_write(isp->camsys, ISP5_CAMSYS_HALT_6, ISP5_CAMSYS_HALT_VAL);
	regmap_write(isp->camsys, ISP5_CAMSYS_HALT_7, ISP5_CAMSYS_HALT_VAL_W);
	regmap_write(isp->camsys, ISP5_CAMSYS_HALT_8, ISP5_CAMSYS_HALT_VAL_W);
}

static void mtk_isp5_larb_sleep_protect_off(void __iomem *larb)
{
	u32 v = readl(larb + LARB_SLP_CON);
	int i;

	if (!(v & BIT(0)))
		return;
	writel(v & ~BIT(0), larb + LARB_SLP_CON);
	for (i = 0; i < 500; i++) {
		if (!(readl(larb + LARB_SLP_CON) & BIT(16)))
			break;
		udelay(100);
	}
}

static void mtk_isp5_smi_configure(struct mtk_isp5 *isp)
{
	u32 v, m;
	int i;

	/* LARB13: shared SENINF / ISP master port. */
	mtk_isp5_larb_sleep_protect_off(isp->larb13);
	v = readl(isp->larb13 + LARB_CMD_THRT_CON);
	v &= ~(0xf << 4);
	v |= (5 << 4);
	writel(v, isp->larb13 + LARB_CMD_THRT_CON);
	writel(1, isp->larb13 + LARB_SW_FLAG);
	for (i = 0; i < ARRAY_SIZE(mtk_isp5_larb13_ostdl); i++)
		writel(mtk_isp5_larb13_ostdl[i],
		       isp->larb13 + LARB_OSTDL_PORT + i * 4);
	for (i = 0; i < 12; i++) {
		m = readl(isp->larb13 + LARB_NONSEC_CON + i * 4);
		m &= ~BIT(0);		/* physical address mode */
		m &= ~(0x1f << 4);
		m |= (2 << 4);		/* vendor m4u domain 2 */
		writel(m, isp->larb13 + LARB_NONSEC_CON + i * 4);
	}

	/* LARB16: CAM_RAWA IMGO DMA port. */
	mtk_isp5_larb_sleep_protect_off(isp->larb16);
	writel(0x00370256, isp->larb16 + LARB_CMD_THRT_CON);
	writel(0x00008000, isp->larb16 + 0x78);
	writel(1, isp->larb16 + LARB_SW_FLAG);
	for (i = 0; i < ARRAY_SIZE(mtk_isp5_larb16_ostdl); i++)
		writel(mtk_isp5_larb16_ostdl[i],
		       isp->larb16 + LARB_OSTDL_PORT + i * 4);
	for (i = 0; i < 17; i++) {
		m = readl(isp->larb16 + LARB_NONSEC_CON + i * 4);
		m &= ~BIT(0);
		m &= ~(0x1f << 4);
		m |= (2 << 4);
		writel(m, isp->larb16 + LARB_NONSEC_CON + i * 4);
	}

	mtk_isp5_write_table(isp->seninf + ISP5_SMI_SUBCOM,
			      mtk_isp5_smi_subcom,
			      ARRAY_SIZE(mtk_isp5_smi_subcom));
}

static void mtk_isp5_dump(struct mtk_isp5 *isp, const char *tag)
{
	dev_info(isp->dev,
		 "%s: CTL_EN=0x%08x DMA_EN=0x%08x MISC=0x%08x INT=0x%08x INT2=0x%08x\n",
		 tag,
		 readl(isp->base + ISP5_CTL_EN),
		 readl(isp->base + ISP5_CTL_DMA_EN),
		 readl(isp->base + ISP5_CTL_MISC),
		 readl(isp->base + ISP5_CTL_RAW_INT_STATUS),
		 readl(isp->base + ISP5_CTL_RAW_INT2_STATUS));
	dev_info(isp->dev,
		 "%s: FBC1 out=0x%08x in=0x%08x FBC2 out=0x%08x in=0x%08x base in=0x%08x\n",
		 tag,
		 readl(isp->base + ISP5_FBC_IMGO_CTL1),
		 readl(isp->inner + ISP5_FBC_IMGO_CTL1),
		 readl(isp->base + ISP5_FBC_IMGO_CTL2),
		 readl(isp->inner + ISP5_FBC_IMGO_CTL2),
		 readl(isp->inner + ISP5_IMGO_BASE_ADDR));
	dev_info(isp->dev,
		 "%s: TG_SEN=0x%08x TG_VF=0x%08x FRM=0x%08x INTER=0x%08x IMGO base=0x%08x xs=0x%x ys=0x%x str=0x%x\n",
		 tag,
		 readl(isp->base + ISP5_TG_SEN_MODE),
		 readl(isp->base + ISP5_TG_VF_CON),
		 readl(isp->base + ISP5_TG_FRMSIZE_ST),
		 readl(isp->base + ISP5_TG_INTER_ST),
		 readl(isp->base + ISP5_IMGO_BASE_ADDR),
		 readl(isp->base + ISP5_IMGO_XSIZE),
		 readl(isp->base + ISP5_IMGO_YSIZE),
		 readl(isp->base + ISP5_IMGO_STRIDE));
	dev_info(isp->dev,
		 "%s: RRZO base=0x%08x xs=0x%x ys=0x%x str=0x%x FBC_RRZO=0x%08x\n",
		 tag,
		 readl(isp->base + ISP5_RRZO_BASE_ADDR),
		 readl(isp->base + ISP5_RRZO_BASE_ADDR + 0x0c),
		 readl(isp->base + ISP5_RRZO_BASE_ADDR + 0x10),
		 readl(isp->base + ISP5_RRZO_BASE_ADDR + 0x14),
		 readl(isp->base + ISP5_FBC_RRZO_CTL1));
	dev_info(isp->dev,
		 "%s: YUVO base=0x%08x xs=0x%x ys=0x%x str=0x%x CON=0x%08x CON2=0x%08x CON3=0x%08x DRS=0x%08x FBC_YUVO=0x%08x INT2_EN=0x%08x\n",
		 tag,
		 readl(isp->base + ISP5_YUVO_BASE_ADDR),
		 readl(isp->base + ISP5_YUVO_BASE_ADDR + 0x0c),
		 readl(isp->base + ISP5_YUVO_BASE_ADDR + 0x10),
		 readl(isp->base + ISP5_YUVO_BASE_ADDR + 0x14),
		 readl(isp->base + 0x49f8),
		 readl(isp->base + 0x49fc),
		 readl(isp->base + 0x4a00),
		 readl(isp->base + 0x49e8),
		 readl(isp->base + ISP5_FBC_YUVO_CTL1),
		 readl(isp->base + ISP5_CTL_RAW_INT2_EN));
	dev_info(isp->dev,
		 "%s: CTL_EN2=0x%08x AFO base=0x%08x sec=0x%08x fh=0x%08x xs=0x%x ys=0x%x str=0x%x fbc=0x%08x err=0x%08x\n",
		 tag,
		 readl(isp->base + ISP5_CTL_EN2),
		 readl(isp->base + ISP5_AFO_BASE_ADDR),
		 readl(isp->base + ISP5_AFO_SEC_BASE_ADDR),
		 readl(isp->base + ISP5_AFO_FH_BASE_ADDR),
		 readl(isp->base + ISP5_AFO_XSIZE),
		 readl(isp->base + ISP5_AFO_YSIZE),
		 readl(isp->base + ISP5_AFO_STRIDE),
		 readl(isp->base + ISP5_FBC_AFO_CTL1),
		 readl(isp->base + ISP5_AFO_ERR_STAT));
	dev_info(isp->dev,
		 "%s: CTL_EN3=0x%08x INT2_EN=0x%08x FH_EN0=0x%08x FH_EN1=0x%08x\n",
		 tag,
		 readl(isp->base + ISP5_CTL_EN3),
		 readl(isp->base + ISP5_CTL_RAW_INT2_EN),
		 readl(isp->base + ISP5_DMA_FH_EN0),
		 readl(isp->base + ISP5_DMA_FH_EN1));
	dev_info(isp->dev,
		 "%s: CRZO base=0x%08x ofst=0x%08x xs=0x%x ys=0x%x str=0x%x fh=0x%08x sec=0x%08x hdr9=0x%08x FBC1=0x%08x FBC2=0x%08x\n",
		 tag,
		 readl(isp->base + ISP5_CRZO_BASE_ADDR),
		 readl(isp->base + ISP5_CRZO_OFST_ADDR),
		 readl(isp->base + ISP5_CRZO_XSIZE),
		 readl(isp->base + ISP5_CRZO_YSIZE),
		 readl(isp->base + ISP5_CRZO_STRIDE),
		 readl(isp->base + ISP5_PORT_FH_BASE(ISP5_CRZO_BASE_ADDR)),
		 readl(isp->base + ISP5_PORT_SEC_BASE(ISP5_CRZO_BASE_ADDR)),
		 readl(isp->base + ISP5_CRZO_HEADER_TAG9),
		 readl(isp->base + ISP5_FBC_CRZO_CTL1),
		 readl(isp->base + ISP5_FBC_CRZO_CTL2));
	dev_info(isp->dev,
		 "%s: CRZ ctl=0x%08x in=0x%08x out=0x%08x coef=0x%08x/0x%08x MRG=0x%08x/0x%08x/0x%08x 0x%08x/0x%08x/0x%08x RRZ_OUT=0x%08x\n",
		 tag,
		 readl(isp->base + 0x028c0),
		 readl(isp->base + 0x028c4),
		 readl(isp->base + 0x028c8),
		 readl(isp->base + 0x028cc),
		 readl(isp->base + 0x028d0),
		 readl(isp->base + 0x02bc0),
		 readl(isp->base + 0x02bc4),
		 readl(isp->base + 0x02bc8),
		 readl(isp->base + 0x02c00),
		 readl(isp->base + 0x02c04),
		 readl(isp->base + 0x02c08),
		 readl(isp->base + 0x01108));
}

static void mtk_isp5_tg_stop(struct mtk_isp5 *isp, bool block_db_load)
{
	u32 v;
	int i;

	if (block_db_load)
		writel(readl(isp->base + ISP5_TG_PATH_CFG) |
		       ISP5_TG_PATH_DB_LOAD_DIS,
		       isp->base + ISP5_TG_PATH_CFG);

	v = readl(isp->base + ISP5_TG_VF_CON) & ~ISP5_TG_VF_EN;
	writel(v, isp->base + ISP5_TG_VF_CON);
	for (i = 0; i < 200; i++) {
		if (!(readl(isp->base + ISP5_TG_VF_CON) & ISP5_TG_VF_EN))
			break;
		usleep_range(50, 100);
	}
	v = readl(isp->base + ISP5_TG_SEN_MODE) & ~ISP5_TG_CMOS_EN;
	writel(v, isp->base + ISP5_TG_SEN_MODE);
	usleep_range(1000, 2000);
}

static void mtk_isp5_tg_start(struct mtk_isp5 *isp)
{
	u32 v;

	v = readl(isp->base + ISP5_TG_SEN_MODE) | ISP5_TG_CMOS_EN;
	writel(v, isp->base + ISP5_TG_SEN_MODE);
	v = readl(isp->base + ISP5_TG_VF_CON) | ISP5_TG_VF_EN;
	writel(v, isp->base + ISP5_TG_VF_CON);
}

/*
 * Point one DMA port at a buffer (direct register mode).  Besides the base
 * register the frame-handler base (+0x2c) and the "sec" base (+0x58) also
 * hold Android physical addresses from the replay snapshot; keep all three
 * in sync whenever the base moves (FH/FBC are off, but stale addresses must
 * never be left behind).
 */
static void mtk_isp5_port_set_base(struct mtk_isp5_port *port,
				   dma_addr_t dma_addr)
{
	struct mtk_isp5 *isp = port->isp;
	u32 requested = lower_32_bits(dma_addr);
	u32 addr;
	u32 fh_addr;
	const bool afo = port->id == MTK_ISP5_PORT_AFO;
	const bool crzo = port->id == MTK_ISP5_PORT_CRZO;
	const bool crzo_no_fh = crzo && (mtk_isp5_crzo_mode & CRZO_MODE_NO_FH);
	const bool crzo_tag9_toggle = crzo &&
		(mtk_isp5_crzo_mode & CRZO_MODE_TAG9_TOGGLE);

	/* The AFO DMA ignores base rewrites after start; keep it on the
	 * coherent drop buffer and relay the stats into vb2 buffers. */
	if (afo && isp->afo_relay)
		dma_addr = port->drop_dma;
	addr = lower_32_bits(dma_addr);
	if (port->fh_zero || crzo_no_fh)
		fh_addr = 0;
	else if (port->fh_buf)
		fh_addr = lower_32_bits(port->fh_dma);
	else
		fh_addr = addr;

	if (afo && (mtk_isp5_afo_mode & AFO_MODE_DMA_TOGGLE))
		writel(readl(isp->base + ISP5_CTL_DMA_EN) & ~port->dma_en_bit,
		       isp->base + ISP5_CTL_DMA_EN);
	if (afo && (mtk_isp5_afo_mode & AFO_MODE_EN2_TOGGLE))
		writel(readl(isp->base + ISP5_CTL_EN2) & ~ISP5_CTL_EN2_AF_STAT,
		       isp->base + ISP5_CTL_EN2);
	if (afo && (mtk_isp5_afo_mode & AFO_MODE_DB_OFF))
		writel(readl(isp->base + ISP5_CTL_MISC) & ~ISP5_CTL_MISC_DB_EN,
		       isp->base + ISP5_CTL_MISC);
	if (crzo_tag9_toggle)
		writel(readl(isp->base + ISP5_CRZO_HEADER_TAG9) & ~BIT(0),
		       isp->base + ISP5_CRZO_HEADER_TAG9);

	if (crzo && (mtk_isp5_crzo_mode & CRZO_MODE_VENDOR_ORDER)) {
		writel(addr, isp->base + port->sec_reg);
		writel(0, isp->base + port->base_reg + 0x04);
		writel(addr, isp->base + port->base_reg);
		if (!(mtk_isp5_crzo_mode & CRZO_MODE_SKIP_FH) || crzo_no_fh)
			writel(fh_addr, isp->base + port->fh_reg);
		if (mtk_isp5_base_both) {
			writel(addr, isp->inner + port->sec_reg);
			writel(0, isp->inner + port->base_reg + 0x04);
			writel(addr, isp->inner + port->base_reg);
			if (!(mtk_isp5_crzo_mode & CRZO_MODE_SKIP_FH) ||
			    crzo_no_fh)
				writel(fh_addr, isp->inner + port->fh_reg);
		}
	} else {
		if (crzo && (mtk_isp5_crzo_mode & CRZO_MODE_DMA_TOGGLE))
			writel(readl(isp->base + ISP5_CTL_DMA_EN) & ~port->dma_en_bit,
			       isp->base + ISP5_CTL_DMA_EN);
		if ((!afo || !(mtk_isp5_afo_mode & AFO_MODE_SKIP_BASE)) &&
		    !(crzo && (mtk_isp5_crzo_mode & CRZO_MODE_SKIP_MAIN) &&
		      port->n_done))
			writel(addr, isp->base + port->base_reg);
		if (crzo)
			writel(0, isp->base + port->base_reg + 0x04);
		if (!(crzo && (mtk_isp5_crzo_mode & CRZO_MODE_SKIP_FH)) ||
		    crzo_no_fh)
			writel(fh_addr, isp->base + port->fh_reg);
		if ((!afo || !(mtk_isp5_afo_mode & AFO_MODE_SKIP_SEC)) &&
		    !(crzo && (mtk_isp5_crzo_mode & CRZO_MODE_SKIP_SEC)))
			writel(addr, isp->base + port->sec_reg);
		if (mtk_isp5_base_both ||
		    (afo && (mtk_isp5_afo_mode & AFO_MODE_INNER))) {
			writel(addr, isp->inner + port->base_reg);
			writel(fh_addr, isp->inner + port->fh_reg);
			writel(addr, isp->inner + port->sec_reg);
		}
		if (crzo && (mtk_isp5_crzo_mode & CRZO_MODE_DMA_TOGGLE))
			writel(readl(isp->base + ISP5_CTL_DMA_EN) | port->dma_en_bit,
			       isp->base + ISP5_CTL_DMA_EN);
		}
	if (crzo_tag9_toggle)
		writel(readl(isp->base + ISP5_CRZO_HEADER_TAG9) | BIT(0),
		       isp->base + ISP5_CRZO_HEADER_TAG9);

	if (afo && (mtk_isp5_afo_mode & AFO_MODE_DMA_TOGGLE))
		writel(readl(isp->base + ISP5_CTL_DMA_EN) | port->dma_en_bit,
		       isp->base + ISP5_CTL_DMA_EN);
	if (afo && (mtk_isp5_afo_mode & AFO_MODE_EN2_TOGGLE))
		writel(readl(isp->base + ISP5_CTL_EN2) | ISP5_CTL_EN2_AF_STAT,
		       isp->base + ISP5_CTL_EN2);
	if (afo && (mtk_isp5_afo_mode & AFO_MODE_DB_COMMIT))
		mtk_isp5_db_toggle(isp);

	if (afo && mtk_isp5_afo_dbg)
		dev_info(isp->dev,
			 "afo set_base req=0x%08x addr=0x%08x done=%u mode=0x%x base=0x%08x sec=0x%08x fh=0x%08x inner=%08x/%08x/0x%08x misc=0x%08x en2=0x%08x dma=0x%08x int2=0x%08x\n",
			 requested, addr, port->n_done, mtk_isp5_afo_mode,
			 readl(isp->base + port->base_reg),
			 readl(isp->base + port->sec_reg),
			 readl(isp->base + port->fh_reg),
			 readl(isp->inner + port->base_reg),
			 readl(isp->inner + port->sec_reg),
			 readl(isp->inner + port->fh_reg),
			 readl(isp->base + ISP5_CTL_MISC),
			 readl(isp->base + ISP5_CTL_EN2),
			 readl(isp->base + ISP5_CTL_DMA_EN),
			 readl(isp->base + ISP5_CTL_RAW_INT2_EN));
}

static bool mtk_isp5_port_always_armed(const struct mtk_isp5_port *port)
{
	if (!port->isp->arm_idle)
		return false;
	if (port->id == MTK_ISP5_PORT_AFO)
		return port->isp->afo_relay;
	return port->id == MTK_ISP5_PORT_IMGO ||
	       port->id == MTK_ISP5_PORT_RRZO ||
	       port->id == MTK_ISP5_PORT_YUVO ||
	       port->id == MTK_ISP5_PORT_AAO ||
	       port->id == MTK_ISP5_PORT_CRZO;
}

static bool mtk_isp5_fixed_afo(const struct mtk_isp5_port *port)
{
	return port->id == MTK_ISP5_PORT_AFO && !mtk_isp5_afo_mode &&
	       mtk_isp5_port_always_armed(port);
}

static bool mtk_isp5_port_arm_at_start(const struct mtk_isp5_port *port)
{
	struct mtk_isp5 *isp = port->isp;

	if (!port->registered)
		return false;
	if (!(port->profile_mask & BIT(isp->active_profile)))
		return false;
	if (isp->full_frame)
		return port->id == MTK_ISP5_PORT_IMGO;
	if (isp->binned && port->id != MTK_ISP5_PORT_RRZO &&
	    port->id != MTK_ISP5_PORT_IMGO && port->id != MTK_ISP5_PORT_AFO)
		return false;
	if (mtk_isp5_port_always_armed(port))
		return true;
	if (port->streaming)
		return true;
	/* AFO has no done IRQ of its own and syncs on IMGO_DONE, so keep
	 * IMGO armed when AFO is streaming (legacy arm_idle=0 path). */
	return port->id == MTK_ISP5_PORT_IMGO &&
	       isp->ports[MTK_ISP5_PORT_AFO].streaming;
}

static void mtk_isp5_port_dynamic_prepare(struct mtk_isp5_port *port)
{
	struct mtk_isp5 *isp = port->isp;

	if (port->id == MTK_ISP5_PORT_CRZO) {
		mtk_isp5_port_geometry(port);
		mtk_isp5_crzo_fbc_disable(isp, port);
		return;
	}

	if (port->id != MTK_ISP5_PORT_AFO) {
		if (!port->keep_geometry)
			mtk_isp5_port_geometry(port);
		if (port->fbc_reg)
			writel(0, isp->base + port->fbc_reg);
		return;
	}

	if (port->fbc_reg &&
	    !(port->id == MTK_ISP5_PORT_AFO &&
	      (mtk_isp5_afo_mode & AFO_MODE_KEEP_FBC)))
		writel(0, isp->base + port->fbc_reg);
}

static void mtk_isp5_port_dynamic_commit(struct mtk_isp5_port *port)
{
	struct mtk_isp5 *isp = port->isp;
	unsigned long flags;
	u32 v;

	spin_lock_irqsave(&isp->buflock, flags);
	port->prearm_ready = true;
	port->streaming = true;
	spin_unlock_irqrestore(&isp->buflock, flags);

	if (mtk_isp5_port_always_armed(port))
		return;

	if (port->id == MTK_ISP5_PORT_CRZO) {
		mtk_isp5_crzo_apply_dyuv(isp);
		mtk_isp5_crzo_enable_ctl(isp);
		v = readl(isp->base + ISP5_CRZO_HEADER_TAG9) | BIT(0);
		writel(v, isp->base + ISP5_CRZO_HEADER_TAG9);
		if (!(mtk_isp5_crzo_mode & CRZO_MODE_NO_FH)) {
			v = readl(isp->base + ISP5_DMA_FH_EN0) |
			    ISP5_DMA_FH_CRZO_EN;
			writel(v, isp->base + ISP5_DMA_FH_EN0);
			v = readl(isp->base + ISP5_DMA_FH_EN1) |
			    ISP5_DMA_FH_CRZO_EN;
			writel(v, isp->base + ISP5_DMA_FH_EN1);
		} else {
			v = readl(isp->base + ISP5_DMA_FH_EN0) &
			    ~ISP5_DMA_FH_CRZO_EN;
			writel(v, isp->base + ISP5_DMA_FH_EN0);
			v = readl(isp->base + ISP5_DMA_FH_EN1) &
			    ~ISP5_DMA_FH_CRZO_EN;
			writel(v, isp->base + ISP5_DMA_FH_EN1);
		}
		v = readl(isp->base + ISP5_CTL_DMA_EN) | port->dma_en_bit;
		writel(v, isp->base + ISP5_CTL_DMA_EN);
		v = readl(isp->base + ISP5_CTL_RAW_INT2_EN) | port->done_bit;
		writel(v, isp->base + ISP5_CTL_RAW_INT2_EN);
		return;
	}

	if (port->id != MTK_ISP5_PORT_AFO) {
		if (port->id == MTK_ISP5_PORT_IMGO) {
			writel(readl(isp->base + ISP5_DMA_FH_EN0) |
			       ISP5_DMA_FH_IMGO_EN,
			       isp->base + ISP5_DMA_FH_EN0);
			writel(readl(isp->base + ISP5_DMA_FH_EN1) |
			       ISP5_DMA_FH_IMGO_EN,
			       isp->base + ISP5_DMA_FH_EN1);
		}
		v = readl(isp->base + ISP5_CTL_DMA_EN) | port->dma_en_bit;
		writel(v, isp->base + ISP5_CTL_DMA_EN);
		v = readl(isp->base + ISP5_CTL_RAW_INT2_EN) | port->done_bit;
		writel(v, isp->base + ISP5_CTL_RAW_INT2_EN);
		return;
	}

	v = readl(isp->base + ISP5_CTL_EN2) | ISP5_CTL_EN2_AF_STAT;
	writel(v, isp->base + ISP5_CTL_EN2);
	if (!(mtk_isp5_afo_mode & AFO_MODE_NO_FH)) {
		writel(readl(isp->base + ISP5_DMA_FH_EN0) |
		       ISP5_DMA_FH_AFO_EN, isp->base + ISP5_DMA_FH_EN0);
		writel(readl(isp->base + ISP5_DMA_FH_EN1) |
		       ISP5_DMA_FH_AFO_EN, isp->base + ISP5_DMA_FH_EN1);
	}
	v = readl(isp->base + ISP5_CTL_DMA_EN) | port->dma_en_bit;
	writel(v, isp->base + ISP5_CTL_DMA_EN);
	v = readl(isp->base + ISP5_CTL_RAW_INT2_EN) | port->done_bit;
	writel(v, isp->base + ISP5_CTL_RAW_INT2_EN);
}

static void mtk_isp5_port_dynamic_disable(struct mtk_isp5_port *port)
{
	struct mtk_isp5 *isp = port->isp;
	u32 v;

	if (mtk_isp5_port_always_armed(port))
		return;

	if (port->id == MTK_ISP5_PORT_CRZO) {
		v = readl(isp->base + ISP5_CTL_DMA_EN) & ~port->dma_en_bit;
		writel(v, isp->base + ISP5_CTL_DMA_EN);
		v = readl(isp->base + ISP5_CTL_RAW_INT2_EN) & ~port->done_bit;
		writel(v, isp->base + ISP5_CTL_RAW_INT2_EN);
		v = readl(isp->base + ISP5_CRZO_HEADER_TAG9) & ~BIT(0);
		writel(v, isp->base + ISP5_CRZO_HEADER_TAG9);
		v = readl(isp->base + ISP5_DMA_FH_EN0) & ~ISP5_DMA_FH_CRZO_EN;
		writel(v, isp->base + ISP5_DMA_FH_EN0);
		v = readl(isp->base + ISP5_DMA_FH_EN1) & ~ISP5_DMA_FH_CRZO_EN;
		writel(v, isp->base + ISP5_DMA_FH_EN1);
		v = readl(isp->base + ISP5_CTL_EN) & ~ISP5_CTL_CRZO_EN;
		writel(v, isp->base + ISP5_CTL_EN);
		return;
	}

	if (port->id != MTK_ISP5_PORT_AFO) {
		/* AFO syncs its completion on IMGO_DONE, so keep IMGO's
		 * DMA armed (it is parked on its drop buffer by the caller)
		 * while AFO keeps streaming. */
		if (port->id == MTK_ISP5_PORT_IMGO &&
		    isp->ports[MTK_ISP5_PORT_AFO].registered &&
		    isp->ports[MTK_ISP5_PORT_AFO].streaming)
			return;
		if (port->id == MTK_ISP5_PORT_IMGO) {
			writel(readl(isp->base + ISP5_DMA_FH_EN0) &
			       ~ISP5_DMA_FH_IMGO_EN,
			       isp->base + ISP5_DMA_FH_EN0);
			writel(readl(isp->base + ISP5_DMA_FH_EN1) &
			       ~ISP5_DMA_FH_IMGO_EN,
			       isp->base + ISP5_DMA_FH_EN1);
		}
		v = readl(isp->base + ISP5_CTL_DMA_EN) & ~port->dma_en_bit;
		writel(v, isp->base + ISP5_CTL_DMA_EN);
		v = readl(isp->base + ISP5_CTL_RAW_INT2_EN) & ~port->done_bit;
		writel(v, isp->base + ISP5_CTL_RAW_INT2_EN);
		return;
	}

	v = readl(isp->base + ISP5_CTL_DMA_EN) & ~port->dma_en_bit;
	writel(v, isp->base + ISP5_CTL_DMA_EN);
	v = readl(isp->base + ISP5_CTL_RAW_INT2_EN) & ~port->done_bit;
	writel(v, isp->base + ISP5_CTL_RAW_INT2_EN);
	v = readl(isp->base + ISP5_CTL_EN2) & ~ISP5_CTL_EN2_AF_STAT;
	writel(v, isp->base + ISP5_CTL_EN2);
	writel(readl(isp->base + ISP5_DMA_FH_EN0) & ~ISP5_DMA_FH_AFO_EN,
	       isp->base + ISP5_DMA_FH_EN0);
	writel(readl(isp->base + ISP5_DMA_FH_EN1) & ~ISP5_DMA_FH_AFO_EN,
	       isp->base + ISP5_DMA_FH_EN1);
}

/*
 * Program the DMA line/frame size registers from the port format.  For the
 * IMGO/RRZO/YUVO block the four size registers sit at +0x0c..+0x14 from the
 * base address register (as IMGO: 0x482c..0x4834), and XSIZE is "bytes per
 * line - 1".  RRZO keeps the geometry of the replayed table (front 2128x1200
 * stride 4000, rear 1600x1200 stride 3008; its XSIZE is packed FG_BAYER10
 * line bytes minus one) so it sets keep_geometry.
 */
/* Program the P1 white-balance gains (see ISP5_WB_GAIN_* above). */
static void mtk_isp5_wb_apply(struct mtk_isp5 *isp)
{
	const struct mtk_isp5_profile *profile =
		&mtk_isp5_profiles[isp->active_profile];
	u32 r = isp->wb_r ? isp->wb_r->val : profile->wb_r_default;
	u32 b = isp->wb_b ? isp->wb_b->val : profile->wb_b_default;
	u32 gb = (ISP5_WB_GAIN_1X << 16) | b;
	u32 rg = (r << 16) | ISP5_WB_GAIN_1X;

	writel(gb, isp->base + ISP5_WB_GAIN_GB);
	writel(rg, isp->base + ISP5_WB_GAIN_RG);
	writel(gb, isp->inner + ISP5_WB_GAIN_GB);
	writel(rg, isp->inner + ISP5_WB_GAIN_RG);
}

/* Live WB gain update while streaming; otherwise hw_start applies it. */
static int mtk_isp5_wb_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct mtk_isp5 *isp =
		container_of(ctrl->handler, struct mtk_isp5, ctrl_handler);

	if (isp->streaming && pm_runtime_get_if_in_use(isp->dev)) {
		mtk_isp5_wb_apply(isp);
		pm_runtime_put(isp->dev);
	}
	return 0;
}

static const struct v4l2_ctrl_ops mtk_isp5_ctrl_ops = {
	.s_ctrl = mtk_isp5_wb_s_ctrl,
};

static const struct v4l2_ctrl_config mtk_isp5_rb_black = {
	.id = V4L2_CID_MTK_ISP5_RB_BLACK,
	.name = ISP5_RB_BLACK_NAME,
	.type = V4L2_CTRL_TYPE_INTEGER,
	.min = ISP5_BLACK_Q2,
	.max = ISP5_BLACK_Q2,
	.def = ISP5_BLACK_Q2,
	.step = 1,
	.flags = V4L2_CTRL_FLAG_READ_ONLY,
};

static int mtk_isp5_ctrls_init(struct mtk_isp5 *isp)
{
	v4l2_ctrl_handler_init(&isp->ctrl_handler, 3);
	v4l2_ctrl_new_custom(&isp->ctrl_handler, &mtk_isp5_rb_black, NULL);
	isp->wb_r = v4l2_ctrl_new_std(&isp->ctrl_handler, &mtk_isp5_ctrl_ops,
				      V4L2_CID_RED_BALANCE, 0x100, 0x800, 1,
				      ISP5_WB_R_DEFAULT);
	isp->wb_b = v4l2_ctrl_new_std(&isp->ctrl_handler, &mtk_isp5_ctrl_ops,
				      V4L2_CID_BLUE_BALANCE, 0x100, 0x800, 1,
				      ISP5_WB_B_DEFAULT);
	if (isp->ctrl_handler.error) {
		int ret = isp->ctrl_handler.error;

		v4l2_ctrl_handler_free(&isp->ctrl_handler);
		isp->wb_r = NULL;
		isp->wb_b = NULL;
		return ret;
	}
	isp->v4l2_dev.ctrl_handler = &isp->ctrl_handler;
	return 0;
}

static void mtk_isp5_port_geometry(struct mtk_isp5_port *port)
{
	struct mtk_isp5 *isp = port->isp;
	const struct mtk_isp5_profile *profile;
	unsigned int width = port->pix.width;
	unsigned int height = port->pix.height;
	unsigned int stride = port->pix.bytesperline;
	u32 xsize;

	/*
	 * IMGO stays armed on its drop buffer even when only RRZO or a stats
	 * port is streaming.  Its V4L2 format is still the boot default
	 * (3264x1840), which does not match the 1600x1200 GC02 pipeline and
	 * raises IMGO DMA_ERR + TG_INT1 on every frame.  Keep the idle IMGO
	 * geometry in sync with the active sensor profile instead.
	 */
	if (port->id == MTK_ISP5_PORT_IMGO && !port->streaming) {
		profile = &mtk_isp5_profiles[isp->active_profile];
		if (isp->binned) {
			if (profile->sensor_width == profile->still_width &&
			    profile->sensor_height == profile->still_height) {
				width = profile->still_width;
				height = profile->still_height;
			} else {
				width = profile->still_width / 2;
				height = profile->still_height / 2;
			}
		} else {
			width = profile->imgo_width;
			height = profile->imgo_height;
		}
		stride = mtk_isp5_unpacked ? width * 2 : width * 10 / 8;
	}

	if (port->id == MTK_ISP5_PORT_CRZO)
		xsize = width * 2 - 1;	/* YUYV line bytes - 1 */
	else
		xsize = stride - 1;

	writel(0, isp->base + port->base_reg + 0x04);
	writel(xsize, isp->base + port->base_reg + 0x0c);
	writel(height - 1, isp->base + port->base_reg + 0x10);
	writel(stride, isp->base + port->base_reg + 0x14);
}

/*
 * Vendor ISP_Reset() for CAM_A: write CTL_SW_CTL 0 -> 1 (start), wait for
 * bit 1 (idle/reset done), then 4 -> 0.  Without this the block can stay
 * wedged across a driver reload / after an aborted stream: the TG runs
 * (TG_VF_CON VF_EN=1) but no VS/SOF ever reaches it, so no interrupt and
 * no frame regardless of the replayed register state.
 */
static void mtk_isp5_sw_reset(struct mtk_isp5 *isp)
{
	u32 v;
	int i;

	writel(0, isp->base + ISP5_CTL_SW_CTL);
	writel(1, isp->base + ISP5_CTL_SW_CTL);
	for (i = 0; i < 100; i++) {
		v = readl(isp->base + ISP5_CTL_SW_CTL);
		if ((v & 0x2) == 0x2)
			break;
		usleep_range(100, 200);
	}
	if (i == 100)
		dev_warn(isp->dev, "CAM_A soft reset timeout (SW_CTL=0x%x)\n",
			 v);
	writel(4, isp->base + ISP5_CTL_SW_CTL);
	writel(0, isp->base + ISP5_CTL_SW_CTL);
}

/*
 * Program the pipeline (IMX355 -> SENINF3 -> mux 0 -> CAM_A for the front
 * profile, OV16A10 -> SENINF5 -> mux 0 -> CAM_A for the rear profile) and
 * start the TG.  The sequence mirrors the verified diagnostic `fsp-1`:
 *  - SMI (larb13/larb16/sub-common)
 *  - SENINF + CSI-2 PHY replay
 *  - CAM_A soft reset + replay with CTL_EN bit 6 cleared (front)
 *  - direct mode: CQ off, CTL_MISC DB off, DMA2/FH disarmed
 *  - TG stop -> IMGO setup -> DB commit -> TG start
 */
#define MTK_ISP5_SENINF3_OFF	0x2000	/* front: seninf3 + its CSI-2 */
#define MTK_ISP5_SENINF5_OFF	0x4000	/* rear:  seninf5 + its CSI-2 */
#define MTK_ISP5_SENINF_CSI2_CTRL	0x0210
#define MTK_ISP5_SENINF_CSI2_EN		0x0a00
#define MTK_ISP5_SENINF_CSI2_IRQ_ST	0x0ac8
#define MTK_ISP5_SENINF_CSI2_PKT_CNT	0x0adc
#define MTK_ISP5_CAM_MUX_SIZE		0x0504
#define MTK_ISP5_SENINF_MUX_SIZE	0x0d20

static inline u32 mtk_isp5_seninf_off(struct mtk_isp5 *isp)
{
	return mtk_isp5_profiles[isp->active_profile].seninf_off;
}

static inline u32 mtk_isp5_seninf_read(struct mtk_isp5 *isp, u32 off)
{
	return readl(isp->seninf + mtk_isp5_seninf_off(isp) + off);
}

/*
 * Vendor SeninfDrvImp::reset() runs on every stream start: it pulses the
 * CSI-2 controller soft reset (SENINF_CSI2_CTRL bit 4) and the software
 * reset of the SENINF mux routed to this instance (SENINF_MUX_CTRL_0
 * bit 2).  Without it the CSI-2 receiver occasionally comes up with
 * ERR_FRAME_SYNC (0xac8 bit 0, frame-sync error bits 16..23) and never
 * reports FE_RECEIVE: the packet counter keeps running but the TG never
 * sees a frame end (TG_FRMSIZE_ST stalls at 0x0cc03fff) until the sensor
 * is restarted.
 */
static void mtk_isp5_seninf_sw_reset(struct mtk_isp5 *isp)
{
	u32 v;

	v = mtk_isp5_seninf_read(isp, MTK_ISP5_SENINF_CSI2_CTRL);
	writel(v | BIT(4), isp->seninf + mtk_isp5_seninf_off(isp) +
	       MTK_ISP5_SENINF_CSI2_CTRL);
	udelay(1);
	writel(v & ~BIT(4), isp->seninf + mtk_isp5_seninf_off(isp) +
	       MTK_ISP5_SENINF_CSI2_CTRL);

	/* SENINF mux 0 lives at +0xd00 (global mux block 0); both profiles
	 * route through it (the front via seninf3, the rear via seninf5). */
	v = readl(isp->seninf + 0x0d00);	/* SENINF_MUX_CTRL_0 */
	writel(v | BIT(2), isp->seninf + 0x0d00);
	udelay(1);
	writel(v & ~BIT(2), isp->seninf + 0x0d00);
}

/*
 * Replay the SENINF + CSI-2 PHY state of the active profile.  The shared
 * registers are written field-wise so the other camera path survives:
 * SENINF_TOP_MUX_CTRL_0 byte 0 = SENINF mux 0 source (block 2 = seninf3
 * for the front, block 4 = seninf5 for the rear; byte 1 belongs to
 * SENINF mux 1), then enable cam mux 0 (both profiles feed CAM_A
 * through it).
 */
static void mtk_isp5_replay_seninf(struct mtk_isp5 *isp)
{
	const struct mtk_isp5_profile *profile =
		&mtk_isp5_profiles[isp->active_profile];
	u32 v;

	mtk_isp5_write_table_skip(isp->seninf, profile->seninf_table,
				  profile->seninf_len, mtk_isp5_seninf_skip,
				  isp->active_profile);
	mtk_isp5_write_table_skip(isp->phy, profile->phy_table,
				  profile->phy_len, mtk_isp5_phy_skip,
				  isp->active_profile);

	v = readl(isp->seninf + 0x0010);
	v = (v & ~0x0fU) | profile->top_mux_src;
	writel(v, isp->seninf + 0x0010);

	v = readl(isp->seninf + 0x0410);
	v |= BIT(0);
	writel(v, isp->seninf + 0x0410);

	if (profile->csi2_lanes)
		writel((1U << profile->csi2_lanes) - 1,
		       isp->seninf + profile->seninf_off +
		       MTK_ISP5_SENINF_CSI2_EN);
}

static void mtk_isp5_binned_size(const struct mtk_isp5_profile *profile,
				 unsigned int *width, unsigned int *height)
{
	if (profile->sensor_width == profile->still_width &&
	    profile->sensor_height == profile->still_height) {
		*width = profile->still_width;
		*height = profile->still_height;
	} else {
		*width = profile->still_width / 2;
		*height = profile->still_height / 2;
	}
}

static void mtk_isp5_lsc_setup(struct mtk_isp5 *isp)
{
	const struct mtk_isp5_profile *profile = &mtk_isp5_profiles[isp->active_profile];
	unsigned int width = profile->imgo_width / 2;
	unsigned int height = profile->imgo_height / 2;
	unsigned int block_width;
	unsigned int block_height;
	unsigned int last = ISP5_LSC_BLOCKS - 1;
	unsigned int stride = ISP5_LSC_BLOCKS * sizeof(isp->lsc->blocks[0]);
	u32 enable;

	if (isp->binned) {
		mtk_isp5_binned_size(profile, &width, &height);
		width /= 2;
		height /= 2;
	}
	block_width = width / ISP5_LSC_BLOCKS;
	block_height = height / ISP5_LSC_BLOCKS;

	enable = readl(isp->base + ISP5_CTL_EN) & ~ISP5_CTL_LSC_EN;
	writel(enable, isp->base + ISP5_CTL_EN);
	if (!isp->lsc || !READ_ONCE(mtk_isp5_lsc))
		return;

	mtk_isp5_lsc_fill(isp->lsc->blocks, ISP5_LSC_BLOCKS, width, height,
			  isp->binned ? profile->bin_edge_x : profile->lsc_edge_x,
			  isp->binned ? profile->bin_edge_y : profile->lsc_edge_y);

	writel(0x70400000, isp->base + ISP5_LSC_CTL1);
	writel(last << 13 | block_width, isp->base + ISP5_LSC_CTL2);
	writel(last << 13 | block_height, isp->base + ISP5_LSC_CTL3);
	writel((width - last * block_width) << 16 | (height - last * block_height),
	       isp->base + ISP5_LSC_LAST_BLOCK);
	writel(0, isp->base + ISP5_LSC_OFFSET);
	writel(ISP5_LSC_FULL_RATIO, isp->base + ISP5_LSC_RATIO);
	writel(ISP5_LSC_FULL_RATIO, isp->base + ISP5_LSC_RATIO_2);
	writel(lower_32_bits(isp->lsc_dma), isp->base + ISP5_LSCI_BASE_ADDR);
	writel(0, isp->base + ISP5_LSCI_OFST_ADDR);
	writel(stride - 1, isp->base + ISP5_LSCI_XSIZE);
	writel(last, isp->base + ISP5_LSCI_YSIZE);
	writel(stride, isp->base + ISP5_LSCI_STRIDE);
	writel(ISP5_DMA2_LSCI_EN, isp->base + ISP5_CTL_DMA2_EN);
	writel(enable | ISP5_CTL_LSC_EN, isp->base + ISP5_CTL_EN);
}

static void mtk_isp5_full_window(struct mtk_isp5 *isp, u32 width, u32 height)
{
	u32 size = height << 16 | width;

	writel(size, isp->seninf + MTK_ISP5_CAM_MUX_SIZE);
	writel(size, isp->seninf + MTK_ISP5_SENINF_MUX_SIZE);
	writel(width << 16, isp->base + ISP5_TG_GRAB_PXL);
	writel(height << 16, isp->base + ISP5_TG_GRAB_LIN);
	writel((width - 1) << 16, isp->base + ISP5_SEP_R1_CROP);
	writel(height, isp->base + ISP5_SEP_R1_VSIZE);
	writel((width - 1) << 16, isp->base + ISP5_CRP_R5_X);
	writel((height - 1) << 16, isp->base + ISP5_CRP_R5_Y);
	writel((width - 1) << 16, isp->base + ISP5_MRG_R3_CROP);
	writel(height, isp->base + ISP5_MRG_R3_VSIZE);
	writel((width - 1) << 16, isp->base + ISP5_MRG_R12_CROP);
	writel(height, isp->base + ISP5_MRG_R12_VSIZE);
}

static void mtk_isp5_binned_preview(struct mtk_isp5 *isp)
{
	const struct mtk_isp5_profile *profile = &mtk_isp5_profiles[isp->active_profile];
	unsigned int width, height;
	u32 out_width = MTK_ISP5_RRZO_REAR_WIDTH, out_height = MTK_ISP5_RRZO_REAR_HEIGHT;
	u32 filter = profile->bin_filter * 0x0101;
	u32 taps = filter + 0x2020;
	u32 crop = (out_width - 1) << 16;

	mtk_isp5_binned_size(profile, &width, &height);

	mtk_isp5_full_window(isp, width, height);
	writel((width - 1) << 16, isp->base + ISP5_SEP_R2_CROP);
	writel(height, isp->base + ISP5_SEP_R2_VSIZE);
	writel(crop, isp->base + ISP5_RRZ_CROP_X);
	writel(out_height, isp->base + ISP5_RRZ_VSIZE);
	writel(filter << 16 | 0x0183, isp->base + ISP5_RRZ_CTL);
	writel(height << 16 | width, isp->base + ISP5_RRZ_INPUT);
	writel(out_height << 16 | out_width, isp->base + ISP5_RRZ_OUTPUT);
	writel(((width - 1) << 15) / (out_width - 1), isp->base + ISP5_RRZ_H_STEP);
	writel(((height - 1) << 15) / (out_height - 1), isp->base + ISP5_RRZ_V_STEP);
	writel(taps, isp->base + ISP5_RRZ_FILTER);
	writel(filter << 16 | taps, isp->base + ISP5_RRZ_FILTER_EXT);
	writel(crop, isp->base + ISP5_MRG_RRZ_CROP);
	writel(crop, isp->base + ISP5_MRG_RRZO_CROP);
	writel(out_width * 15 / 8 - 1, isp->base + ISP5_RRZO_BASE_ADDR + 0x0c);
	writel(out_height - 1, isp->base + ISP5_RRZO_BASE_ADDR + 0x10);
	writel(MTK_ISP5_RRZO_REAR_STRIDE, isp->base + ISP5_RRZO_BASE_ADDR + 0x14);

	if (!profile->has_afo)
		return;
	{
		u32 af_bw = (width / MTK_ISP5_AFO_WIDTH) & ~1U;
		u32 af_bh = (height / MTK_ISP5_AFO_HEIGHT) & ~1U;
		u32 af_left = ((width - af_bw * MTK_ISP5_AFO_WIDTH) / 2) & ~1U;
		u32 af_top = ((height - af_bh * MTK_ISP5_AFO_HEIGHT) / 2) & ~1U;

		writel((width - 1) << 16, isp->base + ISP5_AF_CROP_X);
		writel((height - 1) << 16, isp->base + ISP5_AF_CROP_Y);
		writel(width, isp->base + ISP5_AF_WIDTH);
		writel(af_top << 16 | af_left, isp->base + ISP5_AF_OFFSET);
		writel(af_bh << 16 | af_bw, isp->base + ISP5_AF_BLOCK);
	}
}

static void mtk_isp5_hw_start(struct mtk_isp5 *isp)
{
	const struct mtk_isp5_profile *profile =
		&mtk_isp5_profiles[isp->active_profile];
	size_t i;
	u32 v;

	isp->arm_idle = READ_ONCE(mtk_isp5_arm_idle);
	isp->afo_relay = READ_ONCE(mtk_isp5_afo_relay);
	mtk_isp5_smi_configure(isp);

	/* Stop the receiver, then apply the vendor per-start resets before
	 * the snapshot replay reconfigures it. */
	writel(0, isp->seninf + mtk_isp5_seninf_off(isp) +
	       MTK_ISP5_SENINF_CSI2_EN);
	mtk_isp5_seninf_sw_reset(isp);

	mtk_isp5_replay_seninf(isp);

	mtk_isp5_sw_reset(isp);

	for (i = 0; i < profile->isp_len; i++) {
		u32 val = profile->isp_table[i].val;

		if (profile->isp_table[i].off == ISP5_CTL_EN)
			val &= ~ISP5_CTL_LSC_EN;
		if (profile->isp_table[i].off == ISP5_CTL_DMA2_EN ||
		    profile->isp_table[i].off == ISP5_LSCI_BASE_ADDR)
			val = 0;
		if (profile->isp_table[i].off == ISP5_CTL_FMT_SEL) {
			u32 phase = 0;

			switch (profile->mbus_code) {
			case MEDIA_BUS_FMT_SGBRG10_1X10:
				phase = 1;
				break;
			case MEDIA_BUS_FMT_SGRBG10_1X10:
				phase = 2;
				break;
			case MEDIA_BUS_FMT_SRGGB10_1X10:
				phase = 3;
				break;
			default:
				phase = 0;
				break;
			}
			val = (val & ~ISP5_CTL_FMT_PIXEL_ID) | phase;
		}
		writel(val, isp->base + profile->isp_table[i].off);
	}

	/*
	 * Both sensor snapshots were captured with the CRZO_R1 engine
	 * enabled.  Leaving that gate on while CRZO is not streaming makes
	 * the CRZO engine overrun its unconfigured DMA state and raises
	 * IMGO DMA_ERR on every frame (reproduced on the rear path).  Keep
	 * the engine off at start; the port loop below enables it only for
	 * an actual CRZO stream.
	 */
	v = readl(isp->base + ISP5_CTL_EN) &
	    ~(ISP5_CTL_CRZO_EN | ISP5_CTL_LTM_EN);
	writel(v, isp->base + ISP5_CTL_EN);

	if (isp->active_profile == MTK_ISP5_SENSOR_OV16A10) {
		u32 gain = isp5_obc_gain(ISP5_BLACK_Q2);
		u32 offset = isp5_obc_offset(ISP5_BLACK_Q2);

		writel(gain * 0x10001, isp->base + ISP5_OBC_GAIN_RB);
		writel(offset, isp->base + ISP5_OBC_OFFSET_B);
		writel(offset, isp->base + ISP5_OBC_OFFSET_R);
	}

	mtk_isp5_apply_overrides(isp);

	if (mtk_isp5_misc_ovr >= 0)
		writel(mtk_isp5_misc_ovr, isp->base + ISP5_CTL_MISC);

	/* The replay carries the snapshot WB gains: overwrite with the
	 * current control values (defaults == snapshot). */
	mtk_isp5_wb_apply(isp);

	/* The snapshot still carries Android physical addresses in the
	 * other DMA ports: disarm everything before any DMA is enabled. */
	writel(0, isp->base + ISP5_CTL_DMA2_EN);
	writel(0, isp->base + ISP5_DMA_FH_EN1);
	v = readl(isp->base + ISP5_DMA_FH_EN0) &
	    ~(ISP5_DMA_FH_CRZO_EN | ISP5_DMA_FH_AFO_EN |
	      ISP5_DMA_FH_IMGO_EN);
	writel(v, isp->base + ISP5_DMA_FH_EN0);
	v = readl(isp->base + ISP5_CTL_MISC);
	writel(v & ~ISP5_CTL_MISC_DB_EN, isp->base + ISP5_CTL_MISC);
	mtk_isp5_cq_disarm(isp->base);

	/* TG off while the DMA is programmed (verified diagnostic order). */
	mtk_isp5_tg_stop(isp, false);
	if (isp->full_frame) {
		mtk_isp5_full_window(isp, profile->still_width, profile->still_height);
	} else {
		if (isp->binned)
			mtk_isp5_binned_preview(isp);
		mtk_isp5_lsc_setup(isp);
	}

	if (mtk_isp5_unpacked) {
		u32 fmt = readl(isp->base + ISP5_CTL_FMT_SEL);

		writel((fmt & ~(0x1f << 4)) |
		       (ISP5_IMGO_FMT_UNPACKED_10 << 4),
		       isp->base + ISP5_CTL_FMT_SEL);
	}

	/*
	 * Program geometry and arm every DMA port; a port without a queued
	 * buffer lands in its drop buffer.
	 */
	v = 0;
	for (i = 0; i < MTK_ISP5_PORT_COUNT; i++) {
		struct mtk_isp5_port *p = &isp->ports[i];

		if (!mtk_isp5_port_arm_at_start(p))
			continue;
		if (!p->keep_geometry)
			mtk_isp5_port_geometry(p);
		mtk_isp5_port_set_base(p, mtk_isp5_port_dma(p));
		v |= p->dma_en_bit;
		if (p->id == MTK_ISP5_PORT_IMGO) {
			writel(readl(isp->base + ISP5_DMA_FH_EN0) |
			       ISP5_DMA_FH_IMGO_EN,
			       isp->base + ISP5_DMA_FH_EN0);
			writel(readl(isp->base + ISP5_DMA_FH_EN1) |
			       ISP5_DMA_FH_IMGO_EN,
			       isp->base + ISP5_DMA_FH_EN1);
		}
		if (p->id == MTK_ISP5_PORT_AFO &&
		    !(mtk_isp5_afo_mode & AFO_MODE_NO_FH)) {
			writel(readl(isp->base + ISP5_DMA_FH_EN0) |
			       ISP5_DMA_FH_AFO_EN,
			       isp->base + ISP5_DMA_FH_EN0);
			writel(readl(isp->base + ISP5_DMA_FH_EN1) |
			       ISP5_DMA_FH_AFO_EN,
			       isp->base + ISP5_DMA_FH_EN1);
		}
		if (p->id == MTK_ISP5_PORT_CRZO) {
			mtk_isp5_crzo_apply_dyuv(isp);
			mtk_isp5_crzo_enable_ctl(isp);
			writel(readl(isp->base + ISP5_CRZO_HEADER_TAG9) |
			       BIT(0), isp->base + ISP5_CRZO_HEADER_TAG9);
			if (!(mtk_isp5_crzo_mode & CRZO_MODE_NO_FH)) {
				writel(readl(isp->base + ISP5_DMA_FH_EN0) |
				       ISP5_DMA_FH_CRZO_EN,
				       isp->base + ISP5_DMA_FH_EN0);
				writel(readl(isp->base + ISP5_DMA_FH_EN1) |
				       ISP5_DMA_FH_CRZO_EN,
				       isp->base + ISP5_DMA_FH_EN1);
			} else {
				writel(readl(isp->base + ISP5_DMA_FH_EN0) &
				       ~ISP5_DMA_FH_CRZO_EN,
				       isp->base + ISP5_DMA_FH_EN0);
				writel(readl(isp->base + ISP5_DMA_FH_EN1) &
				       ~ISP5_DMA_FH_CRZO_EN,
				       isp->base + ISP5_DMA_FH_EN1);
			}
		}
	}
	writel(v, isp->base + ISP5_CTL_DMA_EN);

	/*
	 * Disable the FBC blocks.  The Android snapshot has them in queue
	 * mode (FBC_MODE=1, FBC_CNT=1): the hardware only advances WCNT up to
	 * RCNT, so it completes exactly one frame and then drops every
	 * following one (WCNT stops at RCNT=0x33, no more *_DONE).  The
	 * vendor HAL replenishes the count per frame through its
	 * "STT_FBC_CNT" CQ path (CAM_A+0x64); we run in direct mode and
	 * re-arm the base address from the IRQ handler instead, so clearing
	 * FBC_EN makes the DMA write every SOF again.  RRZO (0x0e08) is in
	 * the same queue mode; with FBC_EN left set the RRZO output is an
	 * undecodable compressed stream.
	 */
	for (i = 0; i < MTK_ISP5_PORT_COUNT; i++) {
		if (!mtk_isp5_port_arm_at_start(&isp->ports[i]) ||
		    !isp->ports[i].fbc_reg)
			continue;
		if (isp->ports[i].id == MTK_ISP5_PORT_AFO &&
		    (mtk_isp5_afo_mode & AFO_MODE_KEEP_FBC))
			continue;
		if (isp->ports[i].id == MTK_ISP5_PORT_CRZO)
			mtk_isp5_crzo_fbc_disable(isp, &isp->ports[i]);
		else
			writel(0, isp->base + isp->ports[i].fbc_reg);
	}

	/* The rear AF block table is already in the replay.  With afo_relay=1
	 * the AFO DMA stays armed on its drop buffer for the whole pipeline
	 * lifetime, so keep AF_STAT enabled whenever AFO is armed; enabling
	 * the DMA without AF_STAT raises an AFO DMA error that disturbs AAO. */
	v = readl(isp->base + ISP5_CTL_EN2);
	if (profile->has_afo &&
	    isp->ports[MTK_ISP5_PORT_AFO].registered &&
	    mtk_isp5_port_arm_at_start(&isp->ports[MTK_ISP5_PORT_AFO]))
		v |= ISP5_CTL_EN2_AF_STAT;
	else
		v &= ~ISP5_CTL_EN2_AF_STAT;
	writel(v, isp->base + ISP5_CTL_EN2);

	/*
	 * RAW_INT2 is the DMA-done status/enable bank.  The Android snapshot
	 * enables IMGO_DONE (bit 0) and RRZO_DONE (bit 2) only; YUVO_DONE
	 * (bit 4) is masked there and the status bit is never latched, so
	 * enable the done bit of every port we arm.
	 */
	v = readl(isp->base + ISP5_CTL_RAW_INT2_EN);
	for (i = 0; i < MTK_ISP5_PORT_COUNT; i++) {
		if (!isp->ports[i].registered ||
		    !(isp->ports[i].profile_mask & BIT(isp->active_profile)))
			continue;
		v |= isp->ports[i].done_bit;
	}
	writel(v, isp->base + ISP5_CTL_RAW_INT2_EN);

	/* Commit the shadow bank, then start the TG. */
	if (!(mtk_isp5_afo_mode & AFO_MODE_NO_START_DB))
		mtk_isp5_db_toggle(isp);
	mtk_isp5_tg_start(isp);
	/* From here on, runtime updates (buffer bases, dynamic ports) are
	 * written directly to the active register view.  Leaving the global
	 * shadow bank enabled makes outer writes invisible until another
	 * toggle, which would disturb already-running ports. */
	writel(readl(isp->base + ISP5_CTL_MISC) & ~ISP5_CTL_MISC_DB_EN,
	       isp->base + ISP5_CTL_MISC);

	for (i = 0; i < MTK_ISP5_PORT_COUNT; i++) {
		struct mtk_isp5_port *p = &isp->ports[i];

		if (p->registered) {
			p->prearm_ready = p->streaming;
			p->skip_frame = false;
		}
	}

	/* Clear latched CSI-2 error status, then snapshot the rx counter. */
	writel(0xffffffff, isp->seninf + mtk_isp5_seninf_off(isp) +
	       MTK_ISP5_SENINF_CSI2_IRQ_ST);
	isp->csi2_irq_start = mtk_isp5_seninf_read(isp,
						   MTK_ISP5_SENINF_CSI2_IRQ_ST);
	isp->csi2_pkt_start = mtk_isp5_seninf_read(isp,
						   MTK_ISP5_SENINF_CSI2_PKT_CNT);
}

static void mtk_isp5_mon_work(struct work_struct *work)
{
	struct mtk_isp5 *isp = container_of(work, struct mtk_isp5, mon.work);

	if (!isp->streaming)
		return;
	dev_info(isp->dev,
		 "mon: pkt=%08x csi2irq=%08x tg_sz=%08x tg_inter=%08x | csi2en=%08x csi2ctl=%08x mux0=%08x/%08x irq=%08x sz=%08x top=%08x cam=%08x\n",
		 mtk_isp5_seninf_read(isp, MTK_ISP5_SENINF_CSI2_PKT_CNT),
		 mtk_isp5_seninf_read(isp, MTK_ISP5_SENINF_CSI2_IRQ_ST),
		 readl(isp->base + ISP5_TG_FRMSIZE_ST),
		 readl(isp->base + ISP5_TG_INTER_ST),
		 mtk_isp5_seninf_read(isp, 0x0a00),
		 mtk_isp5_seninf_read(isp, 0x0210),
		 readl(isp->seninf + 0x0d00),
		 readl(isp->seninf + 0x0d04),
		 mtk_isp5_seninf_read(isp, 0x0d18),
		 mtk_isp5_seninf_read(isp, 0x0d30),
		 readl(isp->seninf + 0x0010),
		 readl(isp->seninf + 0x0404));
	if (isp->streaming && mtk_isp5_mon_enable)
		schedule_delayed_work(&isp->mon, msecs_to_jiffies(250));
}

static void mtk_isp5_hw_stop(struct mtk_isp5 *isp)
{
	u32 v;
	int i;

	mtk_isp5_tg_stop(isp, true);

	writel(0, isp->base + ISP5_CTL_DMA_EN);
	writel(0, isp->base + ISP5_CTL_DMA2_EN);
	v = readl(isp->base + ISP5_CTL_EN2) & ~ISP5_CTL_EN2_AF_STAT;
	writel(v, isp->base + ISP5_CTL_EN2);
	v = readl(isp->base + ISP5_CTL_EN) & ~(ISP5_CTL_CRZO_EN | ISP5_CTL_LSC_EN);
	writel(v, isp->base + ISP5_CTL_EN);
	writel(0, isp->base + ISP5_DMA_FH_EN1);
	v = readl(isp->base + ISP5_DMA_FH_EN0) &
	    ~(ISP5_DMA_FH_CRZO_EN | ISP5_DMA_FH_AFO_EN |
	      ISP5_DMA_FH_IMGO_EN);
	writel(v, isp->base + ISP5_DMA_FH_EN0);
	v = readl(isp->base + ISP5_CRZO_HEADER_TAG9) & ~BIT(0);
	writel(v, isp->base + ISP5_CRZO_HEADER_TAG9);

	/* Let outstanding LARB16 transactions drain before gating clocks. */
	for (i = 0; i < 200; i++) {
		if (!readl(isp->larb16 + LARB_BUSY))
			break;
		usleep_range(100, 200);
	}
	if (i == 200)
		dev_warn(isp->dev, "larb16 still busy after DMA disarm\n");

	/*
	 * Stop the front CSI-2 receiver and its SENINF mux explicitly.  The
	 * clocks are gated right after this and the replay at the next start
	 * only rewrites configuration registers, so leaving the receiver
	 * enabled across the stop leaves its packet state machine wedged and
	 * the occasional restart comes up with CSI-2 frame-sync errors
	 * (ERR_FRAME_SYNC / no FE_RECEIVE -> the TG never sees a frame end).
	 */
	writel(0, isp->seninf + mtk_isp5_seninf_off(isp) +
	       MTK_ISP5_SENINF_CSI2_EN);
	writel(0, isp->seninf + 0x0d00);		/* SENINF mux 0 CTRL_0 */
	v = readl(isp->seninf + 0x0410);
	writel(v & ~BIT(0), isp->seninf + 0x0410);

	dev_info(isp->dev,
		 "csi2: irq=%08x pkt=%u delta=%u (start irq=%08x)\n",
		 mtk_isp5_seninf_read(isp, MTK_ISP5_SENINF_CSI2_IRQ_ST),
		 mtk_isp5_seninf_read(isp, MTK_ISP5_SENINF_CSI2_PKT_CNT),
		 mtk_isp5_seninf_read(isp, MTK_ISP5_SENINF_CSI2_PKT_CNT) -
		 isp->csi2_pkt_start,
		 isp->csi2_irq_start);
}

/* ---------------------------------------------------------------------- */
/* IRQ                                                                    */
/* ---------------------------------------------------------------------- */

/*
 * The raw interrupt status registers are read-to-clear on this hardware
 * (the vendor ISR also only reads them).  There are six status banks
 * 0x10 apart; all of them must be read or a stale event in an unread bank
 * keeps the level-triggered IRQ asserted ("nobody cared" -> IRQ disabled).
 * IMGO_DONE (RAW_INT2 bit 0) fires when the frame in the active buffer has
 * landed.
 */
static void mtk_isp5_clear_irq_status(struct mtk_isp5 *isp)
{
	int i;

	for (i = 0; i < ISP5_INT_BANKS; i++)
		readl(isp->base + ISP5_INT_BANK(i));
}

struct mtk_isp5_done {
	struct mtk_isp5_port *port;
	struct mtk_isp5_buffer *done;
	struct mtk_isp5_buffer *next;
	dma_addr_t addr;
};

/*
 * Arm the hardware base for the frame after the one currently in flight.
 * The caller has verified that this port is streaming and prearm_ready.
 * buflock serializes the decision with buf_queue()'s late-arm path and with
 * port_rotate(); holding it across the few MMIO writes prevents two writers
 * from racing to different addresses for the same frame.
 */
static void mtk_isp5_port_prearm_next(struct mtk_isp5_port *port)
{
	struct mtk_isp5 *isp = port->isp;
	struct mtk_isp5_buffer *next;
	dma_addr_t addr;
	unsigned long flags;

	spin_lock_irqsave(&isp->buflock, flags);
	if (!port->streaming || !port->prearm_ready) {
		spin_unlock_irqrestore(&isp->buflock, flags);
		return;
	}
	next = list_first_entry_or_null(&port->buffers,
					struct mtk_isp5_buffer, list);
	port->armed_next = next;
	port->armed_valid = true;
	addr = next ? vb2_dma_contig_plane_dma_addr(&next->vbuf.vb2_buf, 0) :
		      port->drop_dma;
	if (!(port->id == MTK_ISP5_PORT_CRZO &&
	      (mtk_isp5_crzo_mode & CRZO_MODE_SKIP_BASE_UPD)))
		mtk_isp5_port_set_base(port, addr);
	spin_unlock_irqrestore(&isp->buflock, flags);
	port->n_prearm++;
	if (mtk_isp5_debug && port->n_prearm <= 24)
		dev_info(isp->dev,
			 "prearm %s #%u active=%d next=%d addr=0x%08x base=0x%08x\n",
			 port->name, port->n_prearm,
			 port->active ? port->active->vbuf.vb2_buf.index : -1,
			 next ? next->vbuf.vb2_buf.index : -1,
			 lower_32_bits(addr),
			 readl(isp->base + port->base_reg));
}

/*
 * Rotate one DMA port to its next buffer and update the hardware base.
 * This runs in hard IRQ context before any printk or vb2 wakeups so the
 * next frame sees the new address even with the short MT6853 frame gap.
 */
static bool mtk_isp5_port_rotate(struct mtk_isp5_port *port,
				 struct mtk_isp5_done *entry)
{
	struct mtk_isp5 *isp = port->isp;
	struct mtk_isp5_buffer *done, *next;
	dma_addr_t addr;
	unsigned long flags;
	bool used_prearm = false;

	if (!port->streaming)
		return false;

	if (port->skip_frame) {
		/*
		 * TG grabbed a partial frame (TG_GBERR): the DMA wrote
		 * nothing into the active buffer.  Keep that buffer armed for
		 * the next frame instead of handing up zeros.
		 */
		spin_lock_irqsave(&isp->buflock, flags);
		port->armed_next = NULL;
		port->armed_valid = false;
		spin_unlock_irqrestore(&isp->buflock, flags);
		port->skip_frame = false;
		port->n_skip++;
		mtk_isp5_port_set_base(port, mtk_isp5_port_dma(port));
		return false;
	}

	spin_lock_irqsave(&isp->buflock, flags);
	done = port->active;
	if (mtk_isp5_prearm && port->armed_valid) {
		next = port->armed_next;
		port->armed_next = NULL;
		port->armed_valid = false;
		used_prearm = true;
	} else {
		next = list_first_entry_or_null(&port->buffers,
						struct mtk_isp5_buffer, list);
	}
	if (next)
		list_del(&next->list);
	port->active = next;
	spin_unlock_irqrestore(&isp->buflock, flags);

	addr = next ? vb2_dma_contig_plane_dma_addr(&next->vbuf.vb2_buf, 0) :
		      port->drop_dma;
	if (!used_prearm &&
	    !(port->id == MTK_ISP5_PORT_CRZO &&
	      (mtk_isp5_crzo_mode & CRZO_MODE_SKIP_BASE_UPD)))
		mtk_isp5_port_set_base(port, addr);

	if (mtk_isp5_debug && port->n_done <= 24)
		dev_info(isp->dev,
			 "rotate %s #%u done=%d next=%d prearm=%d addr=0x%08x base=0x%08x\n",
			 port->name, port->n_done,
			 done ? done->vbuf.vb2_buf.index : -1,
			 next ? next->vbuf.vb2_buf.index : -1, used_prearm,
			 lower_32_bits(addr),
			 readl(isp->base + port->base_reg));

	if (!next)
		port->n_starve++;

	entry->port = port;
	entry->done = done;
	entry->next = next;
	entry->addr = addr;
	return true;
}

static void mtk_isp5_port_copy_afo(struct mtk_isp5_done *entry)
{
	struct mtk_isp5_port *port = entry->port;

	if (port->id != MTK_ISP5_PORT_AFO || !entry->done ||
	    !port->isp->afo_relay || !port->drop_buf)
		return;

	{
		void *dst = vb2_plane_vaddr(&entry->done->vbuf.vb2_buf, 0);

		if (dst)
			memcpy(dst, port->drop_buf, port->pix.sizeimage);
	}
}

static void mtk_isp5_port_deliver(struct mtk_isp5_done *entry)
{
	struct mtk_isp5_port *port = entry->port;
	struct mtk_isp5 *isp = port->isp;
	struct mtk_isp5_buffer *done = entry->done;
	struct mtk_isp5_buffer *next = entry->next;
	dma_addr_t addr = entry->addr;

	if (port->id == MTK_ISP5_PORT_CRZO && mtk_isp5_debug &&
	    port->n_done < 20)
		dev_info(isp->dev,
			 "crzo done #%u done_idx=%d next_idx=%d next=0x%08x base o=0x%08x i=0x%08x sec o=0x%08x i=0x%08x fh o=0x%08x err=0x%08x\n",
			 port->n_done, done ? done->vbuf.vb2_buf.index : -1,
			 next ? next->vbuf.vb2_buf.index : -1, lower_32_bits(addr),
			 readl(isp->base + port->base_reg),
			 readl(isp->inner + port->base_reg),
			 readl(isp->base + port->sec_reg),
			 readl(isp->inner + port->sec_reg),
			 readl(isp->base + port->fh_reg),
			 readl(isp->base + ISP5_CRZO_ERR_STAT));

	if (port->id == MTK_ISP5_PORT_CRZO && mtk_isp5_debug &&
	    port->n_done < 8 && port->fh_buf) {
		u32 *fh = port->fh_buf;

		dev_info(isp->dev,
			 "crzo fh #%u: %08x %08x %08x %08x %08x %08x %08x %08x\n",
			 port->n_done, fh[0], fh[1], fh[2], fh[3],
			 fh[4], fh[5], fh[6], fh[7]);
	}

	if (port->id == MTK_ISP5_PORT_AFO && mtk_isp5_afo_dbg &&
	    port->n_done < 32)
		dev_info(isp->dev,
			 "afo rotate #%u done_idx=%d next_idx=%d next_dma=0x%08llx\n",
			 port->n_done, done ? done->vbuf.vb2_buf.index : -1,
			 next ? next->vbuf.vb2_buf.index : -1,
			 (unsigned long long)addr);

	if (done) {
		struct vb2_v4l2_buffer *vbuf = &done->vbuf;

		port->n_delivered++;
		vbuf->vb2_buf.planes[0].bytesused = port->pix.sizeimage;
		vbuf->vb2_buf.timestamp = ktime_get_ns();
		vbuf->sequence = port->sequence++;
		vbuf->field = V4L2_FIELD_NONE;
		vb2_buffer_done(&vbuf->vb2_buf, VB2_BUF_STATE_DONE);
	}
}

static void mtk_isp5_irq_debug(struct mtk_isp5 *isp, const u32 *st)
{
	if (!mtk_isp5_debug || isp->dbg_irqs >= 64)
		return;

	dev_info(isp->dev,
		 "irq st: %x %x %x %x %x %x fbc1 o=%x i=%x fbc2 o=%x i=%x base o=%x i=%x\n",
		 st[0], st[1], st[2], st[3], st[4], st[5],
		 readl(isp->base + ISP5_FBC_IMGO_CTL1),
		 readl(isp->inner + ISP5_FBC_IMGO_CTL1),
		 readl(isp->base + ISP5_FBC_IMGO_CTL2),
		 readl(isp->inner + ISP5_FBC_IMGO_CTL2),
		 readl(isp->base + ISP5_IMGO_BASE_ADDR),
		 readl(isp->inner + ISP5_IMGO_BASE_ADDR));
	isp->dbg_irqs++;
}

static irqreturn_t mtk_isp5_irq(int irq, void *data)
{
	struct mtk_isp5 *isp = data;
	struct mtk_isp5_done entries[MTK_ISP5_PORT_COUNT];
	struct mtk_isp5_port *commit_port = NULL;
	u32 st[ISP5_INT_BANKS];
	u32 frame_events;
	u32 any = 0;
	bool complete_wait = false;
	bool afo_vs_rotate;
	unsigned long flags;
	int ndone = 0;
	int i;

	for (i = 0; i < ISP5_INT_BANKS; i++) {
		st[i] = readl(isp->base + ISP5_INT_BANK(i));
		any |= st[i];
	}

	if (!any)
		return IRQ_NONE;

	if (!isp->streaming && mtk_isp5_debug && isp->dbg_irqs < 64) {
		dev_info(isp->dev,
			 "irq st: %x %x %x %x %x %x fbc1 o=%x i=%x fbc2 o=%x i=%x base o=%x i=%x\n",
			 st[0], st[1], st[2], st[3], st[4], st[5],
			 readl(isp->base + ISP5_FBC_IMGO_CTL1),
			 readl(isp->inner + ISP5_FBC_IMGO_CTL1),
			 readl(isp->base + ISP5_FBC_IMGO_CTL2),
			 readl(isp->inner + ISP5_FBC_IMGO_CTL2),
			 readl(isp->base + ISP5_IMGO_BASE_ADDR),
			 readl(isp->inner + ISP5_IMGO_BASE_ADDR));
		isp->dbg_irqs++;
	}

	if (st[0] & ISP5_INT_ERR_MASK)
		dev_err_ratelimited(isp->dev,
				    "isp error status 0x%08x (TG_FRM 0x%08x)\n",
				    st[0],
				    readl(isp->base + ISP5_TG_FRMSIZE_ST));
	if (mtk_isp5_debug && (st[0] & ISP5_INT_DMA_ERR)) {
		dev_info(isp->dev,
			 "dma err: IMGO=0x%08x RRZO=0x%08x AAO=0x%08x CRZO=0x%08x AFO=0x%08x\n",
			 readl(isp->base + ISP5_IMGO_ERR_STAT),
			 readl(isp->base + ISP5_RRZO_ERR_STAT),
			 readl(isp->base + ISP5_AAO_ERR_STAT),
			 readl(isp->base + ISP5_CRZO_ERR_STAT),
			 readl(isp->base + ISP5_AFO_ERR_STAT));
		dev_info(isp->dev,
			 "afo state: base o=0x%08x i=0x%08x sec o=0x%08x i=0x%08x fh o=0x%08x i=0x%08x xs=0x%x ys=0x%x str=0x%x\n",
			 readl(isp->base + ISP5_AFO_BASE_ADDR),
			 readl(isp->inner + ISP5_AFO_BASE_ADDR),
			 readl(isp->base + ISP5_AFO_SEC_BASE_ADDR),
			 readl(isp->inner + ISP5_AFO_SEC_BASE_ADDR),
			 readl(isp->base + ISP5_AFO_FH_BASE_ADDR),
			 readl(isp->inner + ISP5_AFO_FH_BASE_ADDR),
			 readl(isp->base + ISP5_AFO_XSIZE),
			 readl(isp->base + ISP5_AFO_YSIZE),
			 readl(isp->base + ISP5_AFO_STRIDE));
		dev_info(isp->dev,
			 "port state: EN2=0x%08x DMA_EN=0x%08x INT2_EN=0x%08x MISC=0x%08x FBC_AFO=0x%08x CRZO base o=0x%08x i=0x%08x sec o=0x%08x i=0x%08x fh o=0x%08x i=0x%08x fbc1=0x%08x fbc2=0x%08x\n",
			 readl(isp->base + ISP5_CTL_EN2),
			 readl(isp->base + ISP5_CTL_DMA_EN),
			 readl(isp->base + ISP5_CTL_RAW_INT2_EN),
			 readl(isp->base + ISP5_CTL_MISC),
			 readl(isp->base + ISP5_FBC_AFO_CTL1),
			 readl(isp->base + ISP5_CRZO_BASE_ADDR),
			 readl(isp->inner + ISP5_CRZO_BASE_ADDR),
			 readl(isp->base + ISP5_PORT_SEC_BASE(ISP5_CRZO_BASE_ADDR)),
			 readl(isp->inner + ISP5_PORT_SEC_BASE(ISP5_CRZO_BASE_ADDR)),
			 readl(isp->base + ISP5_PORT_FH_BASE(ISP5_CRZO_BASE_ADDR)),
			 readl(isp->inner + ISP5_PORT_FH_BASE(ISP5_CRZO_BASE_ADDR)),
			 readl(isp->base + ISP5_FBC_CRZO_CTL1),
			 readl(isp->base + ISP5_FBC_CRZO_CTL2));
	}

	if (!isp->streaming)
		return IRQ_HANDLED;

	if (st[0] & BIT(0))
		isp->ports[MTK_ISP5_PORT_IMGO].n_vs++;

	if (st[0] & ISP5_INT_TG_GBERR)
		for (i = 0; i < MTK_ISP5_PORT_COUNT; i++)
			isp->ports[i].skip_frame = true;

	for (i = 0; i < MTK_ISP5_PORT_COUNT; i++)
		if (isp->ports[i].registered &&
		    !isp->ports[i].sync_on_imgo_done &&
		    (st[1] & isp->ports[i].done_bit)) {
			isp->ports[i].n_done++;
			if (mtk_isp5_port_rotate(&isp->ports[i],
						 &entries[ndone]))
				ndone++;
		}

	/*
	 * MT6853 AFO DMA writes complete statistics rows, but RAW_INT2 bit10
	 * never latches in this direct-mode configuration (observed with the
	 * snapshot FBC queue mode and with FBC disabled).  IMGO_DONE is the
	 * last DMA completion of the P1 frame, so use it to hand the armed AFO
	 * buffer to userspace and re-arm the next one.
	 */
	afo_vs_rotate = !!(mtk_isp5_afo_mode &
			   (AFO_MODE_ROTATE_VS0 | AFO_MODE_ROTATE_VS1));
	if (isp->ports[MTK_ISP5_PORT_AFO].registered &&
	    isp->ports[MTK_ISP5_PORT_AFO].streaming) {
		bool rotate = false;

		if (afo_vs_rotate) {
			if ((mtk_isp5_afo_mode & AFO_MODE_ROTATE_VS0) &&
			    (st[0] & BIT(0)))
				rotate = true;
			if ((mtk_isp5_afo_mode & AFO_MODE_ROTATE_VS1) &&
			    (st[0] & BIT(1)))
				rotate = true;
		} else if (st[1] &
			   isp->ports[MTK_ISP5_PORT_IMGO].done_bit) {
			rotate = true;
		}
		if (rotate) {
			isp->ports[MTK_ISP5_PORT_AFO].n_done++;
			if (mtk_isp5_port_rotate(
				    &isp->ports[MTK_ISP5_PORT_AFO],
				    &entries[ndone]))
				ndone++;
		}
	}

	/*
	 * The current frame has just started and the hardware has already
	 * latched its active base.  Point every running DMA port at the
	 * buffer for the next frame now, instead of waiting for the port's
	 * DONE interrupt which can land just tens of microseconds before
	 * the next SOF.
	 */
	if (mtk_isp5_prearm && (st[0] & MTK_ISP5_PREARM_EVENT)) {
		u32 prearm_mask = 0;

		for (i = 0; i < MTK_ISP5_PORT_COUNT; i++) {
			struct mtk_isp5_port *p = &isp->ports[i];

			if (!p->registered || !p->streaming ||
			    p->sync_on_imgo_done || !p->prearm_ready ||
			    p->skip_frame)
				continue;
			prearm_mask |= BIT(i);
		}
		if (prearm_mask) {
			for (i = 0; i < MTK_ISP5_PORT_COUNT; i++) {
				if (prearm_mask & BIT(i))
					mtk_isp5_port_prearm_next(
						&isp->ports[i]);
			}
		}
	}

	frame_events = st[1];
	if (st[0] & BIT(0))
		frame_events |= MTK_ISP5_FRAME_WAIT_VS;

	spin_lock_irqsave(&isp->buflock, flags);
	if (isp->frame_wait_mask) {
		isp->frame_wait_mask &= ~frame_events;
		if (!isp->frame_wait_mask) {
			commit_port = isp->attach_port;
			isp->attach_port = NULL;
			complete_wait = true;
		}
	}
	spin_unlock_irqrestore(&isp->buflock, flags);
	if (commit_port)
		mtk_isp5_port_dynamic_commit(commit_port);
	if (complete_wait)
		complete(&isp->frame_done);

	for (i = 0; i < ndone; i++)
		mtk_isp5_port_copy_afo(&entries[i]);
	for (i = 0; i < ndone; i++)
		mtk_isp5_port_deliver(&entries[i]);

	mtk_isp5_irq_debug(isp, st);

	if (mtk_isp5_afo_dbg &&
	    isp->ports[MTK_ISP5_PORT_AFO].streaming &&
	    (st[1] & isp->ports[MTK_ISP5_PORT_AFO].done_bit) &&
	    isp->ports[MTK_ISP5_PORT_AFO].n_done < 16)
		dev_info(isp->dev, "afo done bit10 observed st0=0x%x st1=0x%x n_done=%u\n",
			 st[0], st[1],
			 isp->ports[MTK_ISP5_PORT_AFO].n_done);

	return IRQ_HANDLED;
}

/* ---------------------------------------------------------------------- */
/* vb2                                                                    */
/* ---------------------------------------------------------------------- */

static int mtk_isp5_queue_setup(struct vb2_queue *q,
				unsigned int *num_buffers,
				unsigned int *num_planes,
				unsigned int sizes[],
				struct device *alloc_devs[])
{
	struct mtk_isp5_port *port = vb2_get_drv_priv(q);

	if (*num_planes) {
		if (*num_planes != 1 || sizes[0] < port->pix.sizeimage)
			return -EINVAL;
		return 0;
	}

	*num_planes = 1;
	sizes[0] = port->pix.sizeimage;
	alloc_devs[0] = port->isp->dev;

	return 0;
}

static int mtk_isp5_buf_prepare(struct vb2_buffer *vb)
{
	struct mtk_isp5_port *port = vb2_get_drv_priv(vb->vb2_queue);

	if (vb2_plane_size(vb, 0) < port->pix.sizeimage)
		return -EINVAL;

	vb2_set_plane_payload(vb, 0, port->pix.sizeimage);

	return 0;
}

static void mtk_isp5_buf_queue(struct vb2_buffer *vb)
{
	struct mtk_isp5_port *port = vb2_get_drv_priv(vb->vb2_queue);
	struct mtk_isp5_buffer *buf =
		container_of(vb, struct mtk_isp5_buffer, vbuf.vb2_buf);
	unsigned long flags;

	spin_lock_irqsave(&port->isp->buflock, flags);
	list_add_tail(&buf->list, &port->buffers);
	if (mtk_isp5_prearm && port->streaming && port->prearm_ready &&
	    port->armed_valid && !port->armed_next) {
		port->armed_next = buf;
		if (!(port->id == MTK_ISP5_PORT_CRZO &&
		      (mtk_isp5_crzo_mode & CRZO_MODE_SKIP_BASE_UPD)))
			mtk_isp5_port_set_base(
				port,
				vb2_dma_contig_plane_dma_addr(&buf->vbuf.vb2_buf,
							      0));
	}
	spin_unlock_irqrestore(&port->isp->buflock, flags);

	if (mtk_isp5_debug)
		dev_info(port->isp->dev, "%s: qbuf idx=%u dma=0x%08llx\n",
			 port->name, vb->index,
			 (unsigned long long)
			 vb2_dma_contig_plane_dma_addr(vb, 0));
}

static void mtk_isp5_return_buffers(struct mtk_isp5_port *port,
				    enum vb2_buffer_state state)
{
	struct mtk_isp5 *isp = port->isp;
	struct mtk_isp5_buffer *buf, *tmp;
	unsigned long flags;
	LIST_HEAD(done);

	spin_lock_irqsave(&isp->buflock, flags);
	if (port->active) {
		list_add_tail(&port->active->list, &done);
		port->active = NULL;
	}
	port->armed_next = NULL;
	port->armed_valid = false;
	port->prearm_ready = false;
	list_for_each_entry_safe(buf, tmp, &port->buffers, list) {
		list_del(&buf->list);
		list_add_tail(&buf->list, &done);
	}
	spin_unlock_irqrestore(&isp->buflock, flags);

	list_for_each_entry_safe(buf, tmp, &done, list) {
		list_del(&buf->list);
		vb2_buffer_done(&buf->vbuf.vb2_buf, state);
	}
}

static int mtk_isp5_alloc_drop(struct mtk_isp5_port *port)
{
	size_t size = port->pix.sizeimage;
	dma_addr_t dma;
	void *buffer;

	if (port->id == MTK_ISP5_PORT_IMGO)
		size = max_t(size_t, size, 3264 * 2448 * 2);
	if (port->id == MTK_ISP5_PORT_RRZO)
		size = max_t(size_t, size, MTK_ISP5_RRZO_FRONT_STRIDE * MTK_ISP5_RRZO_FRONT_HEIGHT);
	if (port->drop_buf && port->drop_size >= size)
		return 0;
	if (port->isp->streaming)
		return -EBUSY;
	buffer = dma_alloc_coherent(port->isp->dev, size, &dma, GFP_KERNEL);
	if (!buffer)
		return -ENOMEM;
	if (port->drop_buf)
		dma_free_coherent(port->isp->dev, port->drop_size,
				  port->drop_buf, port->drop_dma);
	port->drop_buf = buffer;
	port->drop_dma = dma;
	port->drop_size = size;
	return 0;
}

static int mtk_isp5_alloc_fh(struct mtk_isp5_port *port)
{
	struct device *dev = port->isp->dev;

	if (port->fh_buf)
		return 0;
	port->fh_size = MTK_ISP5_CRZO_HEADER_SIZE;
	port->fh_buf = dma_alloc_coherent(dev, port->fh_size,
					  &port->fh_dma, GFP_KERNEL);
	if (!port->fh_buf) {
		port->fh_size = 0;
		return -ENOMEM;
	}
	memset(port->fh_buf, 0, port->fh_size);
	return 0;
}

static void mtk_isp5_free_dma_buffers(struct mtk_isp5 *isp)
{
	int i;

	for (i = 0; i < MTK_ISP5_PORT_COUNT; i++) {
		struct mtk_isp5_port *port = &isp->ports[i];

		if (port->drop_buf) {
			dma_free_coherent(isp->dev, port->drop_size,
					  port->drop_buf, port->drop_dma);
			port->drop_buf = NULL;
			port->drop_size = 0;
		}
		if (port->fh_buf) {
			dma_free_coherent(isp->dev, port->fh_size,
					  port->fh_buf, port->fh_dma);
			port->fh_buf = NULL;
			port->fh_size = 0;
		}
	}
}

/* Take the first queued buffer for a port (or none -> drop buffer). */
static void mtk_isp5_port_take_first(struct mtk_isp5_port *port)
{
	struct mtk_isp5 *isp = port->isp;
	struct mtk_isp5_buffer *first;
	unsigned long flags;

	spin_lock_irqsave(&isp->buflock, flags);
	first = list_first_entry_or_null(&port->buffers,
					 struct mtk_isp5_buffer, list);
	if (first)
		list_del(&first->list);
	port->active = first;
	spin_unlock_irqrestore(&isp->buflock, flags);

	port->prearm_ready = false;
	port->armed_next = NULL;
	port->armed_valid = false;
	port->skip_frame = false;
	port->sequence = 0;
	port->n_prearm = 0;
}

static int mtk_isp5_wait_frame_events(struct mtk_isp5 *isp,
				      struct mtk_isp5_port *attach_port,
				      u32 wait_mask)
{
	unsigned long flags;
	int ret;

	if (!wait_mask)
		wait_mask = MTK_ISP5_FRAME_WAIT_VS;

	spin_lock_irqsave(&isp->buflock, flags);
	reinit_completion(&isp->frame_done);
	isp->attach_port = attach_port;
	isp->frame_wait_mask = wait_mask;
	spin_unlock_irqrestore(&isp->buflock, flags);

	ret = wait_for_completion_timeout(&isp->frame_done,
					  msecs_to_jiffies(
						  MTK_ISP5_FRAME_SYNC_TIMEOUT_MS));
	if (ret)
		return 0;

	spin_lock_irqsave(&isp->buflock, flags);
	if (isp->attach_port == attach_port && isp->frame_wait_mask) {
		isp->attach_port = NULL;
		isp->frame_wait_mask = 0;
		ret = -ETIMEDOUT;
	} else {
		ret = 0;
	}
	spin_unlock_irqrestore(&isp->buflock, flags);
	return ret;
}

static int mtk_isp5_attach_always_armed(struct mtk_isp5_port *port)
{
	struct mtk_isp5 *isp = port->isp;
	struct mtk_isp5_buffer *first, *next;
	dma_addr_t next_addr;
	unsigned long flags;
	u32 wait_mask = 0;
	int ret, i;

	for (i = 0; i < MTK_ISP5_PORT_COUNT; i++) {
		struct mtk_isp5_port *p = &isp->ports[i];

		if (p != port && p->streaming && !p->sync_on_imgo_done)
			wait_mask |= p->done_bit;
	}
	if (isp->ports[MTK_ISP5_PORT_AFO].streaming &&
	    port->id != MTK_ISP5_PORT_IMGO)
		wait_mask |= isp->ports[MTK_ISP5_PORT_IMGO].done_bit;

	ret = mtk_isp5_wait_frame_events(isp, NULL, wait_mask);
	if (ret) {
		dev_warn(isp->dev, "dynamic %s attach frame-sync timeout\n",
			 port->name);
		goto err_return;
	}

	/*
	 * The port has been running on its drop buffer.  Reconfigure its
	 * geometry only after a frame boundary, then arm the first real
	 * buffer while the port is still marked non-streaming so an old
	 * DONE cannot rotate an unwritten buffer.
	 */
	mtk_isp5_port_dynamic_prepare(port);

	spin_lock_irqsave(&isp->buflock, flags);
	first = list_first_entry_or_null(&port->buffers,
					 struct mtk_isp5_buffer, list);
	if (first)
		list_del(&first->list);
	port->active = first;
	port->streaming = false;
	port->prearm_ready = false;
	port->armed_next = NULL;
	port->armed_valid = false;
	port->skip_frame = false;
	port->sequence = 0;
	port->n_prearm = 0;
	mtk_isp5_port_set_base(port, first ?
		vb2_dma_contig_plane_dma_addr(&first->vbuf.vb2_buf, 0) :
		port->drop_dma);
	spin_unlock_irqrestore(&isp->buflock, flags);

	/* Wait for VS so the hardware has latched the first real buffer. */
	ret = mtk_isp5_wait_frame_events(isp, NULL, MTK_ISP5_FRAME_WAIT_VS);
	if (ret) {
		dev_warn(isp->dev, "dynamic %s attach VS-sync timeout\n",
			 port->name);
		spin_lock_irqsave(&isp->buflock, flags);
		port->streaming = false;
		port->prearm_ready = false;
		port->armed_next = NULL;
		port->armed_valid = false;
		port->skip_frame = false;
		mtk_isp5_port_set_base(port, port->drop_dma);
		spin_unlock_irqrestore(&isp->buflock, flags);
		if (mtk_isp5_wait_frame_events(isp, NULL,
					       MTK_ISP5_FRAME_WAIT_VS))
			dev_warn(isp->dev, "dynamic %s park sync timeout\n",
				 port->name);
		goto err_return;
	}

	spin_lock_irqsave(&isp->buflock, flags);
	next = list_first_entry_or_null(&port->buffers,
					struct mtk_isp5_buffer, list);
	port->armed_next = next;
	port->armed_valid = true;
	next_addr = next ?
		vb2_dma_contig_plane_dma_addr(&next->vbuf.vb2_buf, 0) :
		port->drop_dma;
	mtk_isp5_port_set_base(port, next_addr);
	port->prearm_ready = true;
	port->streaming = true;
	port->n_prearm++;
	spin_unlock_irqrestore(&isp->buflock, flags);
	mtk_isp5_port_dynamic_commit(port);
	return 0;

err_return:
	spin_lock_irqsave(&isp->buflock, flags);
	port->streaming = false;
	port->prearm_ready = false;
	port->armed_next = NULL;
	port->armed_valid = false;
	port->skip_frame = false;
	mtk_isp5_port_set_base(port, port->drop_dma);
	spin_unlock_irqrestore(&isp->buflock, flags);
	mtk_isp5_return_buffers(port, VB2_BUF_STATE_QUEUED);
	return ret;
}

static bool mtk_isp5_port_matches_profile(struct mtk_isp5 *isp,
					  struct mtk_isp5_port *port,
					  enum mtk_isp5_sensor_id id)
{
	const struct mtk_isp5_profile *profile = &mtk_isp5_profiles[id];
	unsigned int width, height, stride;
	bool preview = port->id == MTK_ISP5_PORT_RRZO || port->id == MTK_ISP5_PORT_AFO;

	if (!(port->profile_mask & BIT(id)))
		return false;
	if (isp->streaming && mtk_isp5_rrzo_primary && profile->still_width &&
	    isp->binned != preview)
		return false;
	if (port->id == MTK_ISP5_PORT_IMGO)
		return port->pix.pixelformat == mtk_isp5_imgo_fourcc(id) &&
		       ((port->pix.width == profile->imgo_width &&
			 port->pix.height == profile->imgo_height) ||
			(!isp->streaming && port->pix.width == profile->still_width &&
			 port->pix.height == profile->still_height));
	if (port->id == MTK_ISP5_PORT_RRZO) {
		mtk_isp5_rrzo_geometry(id, &width, &height, &stride);
		return port->pix.pixelformat == profile->rrzo_fourcc &&
		       port->pix.width == width && port->pix.height == height &&
		       port->pix.bytesperline == stride;
	}
	if (port->id == MTK_ISP5_PORT_AFO)
		return profile->has_afo;
	return true;
}

static int mtk_isp5_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct mtk_isp5_port *port = vb2_get_drv_priv(q);
	struct mtk_isp5 *isp = port->isp;
	struct v4l2_subdev_state *sd_state;
	struct v4l2_subdev_format fmt = {
		.which = V4L2_SUBDEV_FORMAT_ACTIVE,
		.pad = 0,
	};
	const struct mtk_isp5_profile *profile;
	enum mtk_isp5_sensor_id id;
	unsigned int sensor_width, sensor_height;
	unsigned long flags;
	int ret;

	/*
	 * The other node already runs the pipeline: just give this port its
	 * first buffer and let it stream.
	 */
	if (isp->streaming) {
		id = isp->active_profile;
		if (isp->full_frame) {
			mtk_isp5_return_buffers(port, VB2_BUF_STATE_QUEUED);
			return -EBUSY;
		}
		if (!mtk_isp5_port_matches_profile(isp, port, id)) {
			dev_err(isp->dev,
				"%s does not match active profile %s\n",
				port->name, mtk_isp5_profiles[id].name);
			mtk_isp5_return_buffers(port, VB2_BUF_STATE_QUEUED);
			return -EINVAL;
		}
		if (port->id == MTK_ISP5_PORT_CRZO)
			mtk_isp5_crzo_update_pix(port, id);
		if (mtk_isp5_fixed_afo(port)) {
			mtk_isp5_port_take_first(port);
			mtk_isp5_port_dynamic_commit(port);
		} else if (mtk_isp5_port_always_armed(port)) {
			ret = mtk_isp5_attach_always_armed(port);
			if (ret)
				return ret;
		} else {
			u32 wait_mask = 0;
			int i;

			mtk_isp5_port_take_first(port);
			mtk_isp5_port_dynamic_prepare(port);
			mtk_isp5_port_set_base(port, mtk_isp5_port_dma(port));
			for (i = 0; i < MTK_ISP5_PORT_COUNT; i++) {
				struct mtk_isp5_port *p = &isp->ports[i];

				if (p != port && p->streaming &&
				    !p->sync_on_imgo_done)
					wait_mask |= p->done_bit;
			}
			if (isp->ports[MTK_ISP5_PORT_AFO].streaming &&
			    port->id != MTK_ISP5_PORT_IMGO)
				wait_mask |= isp->ports[MTK_ISP5_PORT_IMGO].done_bit;
			ret = mtk_isp5_wait_frame_events(isp, port, wait_mask);
			if (ret) {
				dev_warn(isp->dev,
					 "dynamic %s attach frame-sync timeout\n",
					 port->name);
				spin_lock_irqsave(&isp->buflock, flags);
				port->streaming = false;
				port->prearm_ready = false;
				port->armed_next = NULL;
				port->armed_valid = false;
				port->skip_frame = false;
				mtk_isp5_port_set_base(port, port->drop_dma);
				spin_unlock_irqrestore(&isp->buflock, flags);
				mtk_isp5_return_buffers(port,
							VB2_BUF_STATE_QUEUED);
				return ret;
			}
		}
		if (mtk_isp5_debug)
			dev_info(isp->dev,
				 "%s attach: active=%s dma=0x%08llx base=0x%08x sec=0x%08x fh=0x%08x CTL_EN2=0x%08x DMA_EN=0x%08x INT2_EN=0x%08x inner base=0x%08x EN2=0x%08x DMA_EN=0x%08x\n",
				 port->name, port->active ? "yes" : "no",
				 (unsigned long long)mtk_isp5_port_dma(port),
				 readl(isp->base + port->base_reg),
				 readl(isp->base + port->sec_reg),
				 readl(isp->base + port->fh_reg),
				 readl(isp->base + ISP5_CTL_EN2),
				 readl(isp->base + ISP5_CTL_DMA_EN),
				 readl(isp->base + ISP5_CTL_RAW_INT2_EN),
				 readl(isp->inner + port->base_reg),
				 readl(isp->inner + ISP5_CTL_EN2),
				 readl(isp->inner + ISP5_CTL_DMA_EN));
		return 0;
	}

	/* The enabled media link selects which sensor owns the single CAM_A
	 * pipeline.  Reject ambiguous configurations instead of silently
	 * streaming the wrong sensor/route. */
	ret = mtk_isp5_enabled_profile(isp, &id);
	if (ret == -ENOENT) {
		dev_err(isp->dev, "no sensor link enabled\n");
		ret = -ENODEV;
		goto err_buffers;
	}
	if (ret == -EBUSY) {
		dev_err(isp->dev, "multiple sensor links enabled\n");
		goto err_buffers;
	}
	if (!mtk_isp5_port_matches_profile(isp, port, id)) {
		dev_err(isp->dev,
			"%s format does not match %s profile\n",
			port->name, mtk_isp5_profiles[id].name);
		ret = -EINVAL;
		goto err_buffers;
	}

	isp->active_profile = id;
	profile = &mtk_isp5_profiles[id];
	isp->full_frame = port->id == MTK_ISP5_PORT_IMGO &&
			  port->pix.height == profile->still_height;
	isp->binned = profile->still_width && !isp->full_frame &&
		      ((mtk_isp5_rrzo_primary &&
			(port->id == MTK_ISP5_PORT_RRZO || port->id == MTK_ISP5_PORT_AFO)) ||
		       profile->sensor_width == profile->still_width / 2);

	if (isp->ports[MTK_ISP5_PORT_CRZO].registered)
		mtk_isp5_crzo_update_pix(&isp->ports[MTK_ISP5_PORT_CRZO],
					 id);
	isp->sensor = isp->sensors[id];
	/*
	 * Each snapshot carries its own WB gains: switch the controls when
	 * the profile changes.  User adjustments persist while the same
	 * profile keeps streaming.
	 */
	if (isp->wb_profile != (int)id) {
		if (isp->wb_r)
			v4l2_ctrl_s_ctrl(isp->wb_r, profile->wb_r_default);
		if (isp->wb_b)
			v4l2_ctrl_s_ctrl(isp->wb_b, profile->wb_b_default);
		isp->wb_profile = id;
	}
	if (!isp->sensor) {
		dev_err(isp->dev, "no %s sensor bound\n", profile->name);
		ret = -ENODEV;
		goto err_buffers;
	}

	ret = pm_runtime_resume_and_get(isp->dev);
	if (ret)
		goto err_buffers;

	ret = clk_bulk_prepare_enable(ARRAY_SIZE(isp->clks), isp->clks);
	if (ret)
		goto err_pm;

	/* Program the sensor with its native full-resolution mode.  Never
	 * pass the RRZO output size to the sensor. */
	if (isp->full_frame) {
		sensor_width = profile->still_width;
		sensor_height = profile->still_height;
	} else if (isp->binned) {
		mtk_isp5_binned_size(profile, &sensor_width, &sensor_height);
	} else {
		sensor_width = profile->sensor_width;
		sensor_height = profile->sensor_height;
	}
	fmt.format.width = sensor_width;
	fmt.format.height = sensor_height;
	fmt.format.code = profile->mbus_code;
	sd_state = v4l2_subdev_lock_and_get_active_state(isp->sensor);
	ret = v4l2_subdev_call(isp->sensor, pad, set_fmt, sd_state, &fmt);
	v4l2_subdev_unlock_state(sd_state);
	if (!ret && (fmt.format.width != sensor_width ||
		     fmt.format.height != sensor_height || fmt.format.code != profile->mbus_code))
		ret = -EINVAL;
	if (ret) {
		dev_err(isp->dev, "failed to set sensor format: %d\n", ret);
		goto err_clk;
	}
	dev_info(isp->dev, "sensor format %ux%u code 0x%x (%s)\n",
		 fmt.format.width, fmt.format.height, fmt.format.code,
		 profile->name);

	mtk_isp5_port_take_first(port);
	port->streaming = true;

	isp->streaming = true;
	isp->dbg_irqs = 0;
	for (int i = 0; i < MTK_ISP5_PORT_COUNT; i++) {
		isp->ports[i].n_vs = 0;
		isp->ports[i].n_done = 0;
		isp->ports[i].n_delivered = 0;
		isp->ports[i].n_skip = 0;
		isp->ports[i].n_starve = 0;
	}

	if (isp->mipi_switch && profile->mipi_switch_mode) {
		gpiod_set_value_cansleep(isp->mipi_switch,
					 profile->mipi_switch_mode == 2 ? 1 : 0);
		usleep_range(3000, 4000);
	}

	mtk_isp5_camsys_halt(isp);
	mtk_isp5_hw_start(isp);

	/* Drop any status latched while the pipeline was set up, then arm
	 * the interrupt line (the replay table enables the raw IRQ masks). */
	mtk_isp5_clear_irq_status(isp);
	enable_irq(isp->irq);

	/*
	 * Start the sensor only after the TG is running.  Enabling the TG
	 * while the sensor is already outputting a frame makes it grab a
	 * partial frame: TG_GBERR (RAW_INT bit 5) fires and that first
	 * buffer stays all zero (IMGO_DONE is still raised).  With the TG
	 * armed first it locks to the sensor's first vsync instead.
	 */
	dev_info(isp->dev, "sensor rpm before s_stream: %s usage=%d\n",
		 pm_runtime_status_suspended(isp->sensor->dev) ? "suspended" : "active",
		 atomic_read(&isp->sensor->dev->power.usage_count));
	ret = v4l2_subdev_call(isp->sensor, video, s_stream, 1);
	if (ret) {
		dev_err(isp->dev, "failed to start sensor: %d\n", ret);
		goto err_stream;
	}

	if (mtk_isp5_debug)
		mtk_isp5_dump(isp, "start");

	if (mtk_isp5_mon_enable)
		schedule_delayed_work(&isp->mon, msecs_to_jiffies(250));

	dev_info(isp->dev, "%s: streaming %ux%u (stride %u) dma=0x%08llx\n",
		 port->name, port->pix.width, port->pix.height,
		 port->pix.bytesperline,
		 (unsigned long long)mtk_isp5_port_dma(port));
	return 0;

err_stream:
	port->streaming = false;
	port->prearm_ready = false;
	isp->streaming = false;
	disable_irq(isp->irq);
	mtk_isp5_hw_stop(isp);
	mtk_isp5_clear_irq_status(isp);
err_clk:
	clk_bulk_disable_unprepare(ARRAY_SIZE(isp->clks), isp->clks);
err_pm:
	pm_runtime_put(isp->dev);
err_buffers:
	mtk_isp5_return_buffers(port, VB2_BUF_STATE_QUEUED);
	return ret;
}

static bool mtk_isp5_any_port_streaming(struct mtk_isp5 *isp)
{
	int i;

	for (i = 0; i < MTK_ISP5_PORT_COUNT; i++)
		if (isp->ports[i].streaming)
			return true;
	return false;
}

static void mtk_isp5_stop_streaming(struct vb2_queue *q)
{
	struct mtk_isp5_port *port = vb2_get_drv_priv(q);
	struct mtk_isp5 *isp = port->isp;
	unsigned long flags;
	int i;

	spin_lock_irqsave(&isp->buflock, flags);
	port->streaming = false;
	spin_unlock_irqrestore(&isp->buflock, flags);

	if (isp->streaming && mtk_isp5_any_port_streaming(isp)) {
		if (mtk_isp5_fixed_afo(port)) {
			synchronize_irq(isp->irq);
			mtk_isp5_return_buffers(port, VB2_BUF_STATE_ERROR);
			return;
		}

		/*
		 * The other nodes keep the pipeline running.  Park this port
		 * on its drop buffer and wait for one VS boundary *after* the
		 * base write: the frame already in flight finishes before VS,
		 * and the next frame latches the drop buffer.  Only then may
		 * the active/armed vb2 buffers be returned to userspace.
		 * CRZO/AFO are additionally gated off after that boundary;
		 * always-armed ports stay enabled on their drop buffers.
		 */
		spin_lock_irqsave(&isp->buflock, flags);
		port->prearm_ready = false;
		port->armed_next = NULL;
		port->armed_valid = false;
		port->skip_frame = false;
		mtk_isp5_port_set_base(port, port->drop_dma);
		spin_unlock_irqrestore(&isp->buflock, flags);
		if (mtk_isp5_wait_frame_events(isp, NULL,
					       MTK_ISP5_FRAME_WAIT_VS))
			dev_warn(isp->dev, "%s stop frame-sync timeout\n",
				 port->name);
		{
			u32 drain_mask = 0;

			if (port->id == MTK_ISP5_PORT_CRZO)
				drain_mask = port->done_bit;
			else if (port->id == MTK_ISP5_PORT_AFO)
				drain_mask =
					isp->ports[MTK_ISP5_PORT_IMGO].done_bit;
			if (drain_mask && mtk_isp5_wait_frame_events(
					    isp, NULL, drain_mask))
				dev_warn(isp->dev,
					 "%s stop drain-sync timeout\n",
					 port->name);
		}
		mtk_isp5_port_dynamic_disable(port);
		mtk_isp5_return_buffers(port, VB2_BUF_STATE_ERROR);
		return;
	}

	dev_info(isp->dev, "sensor rpm at stop: %s usage=%d\n",
		 pm_runtime_status_suspended(isp->sensor->dev) ? "suspended" : "active",
		 atomic_read(&isp->sensor->dev->power.usage_count));
	isp->streaming = false;
	cancel_delayed_work_sync(&isp->mon);
	disable_irq(isp->irq);
	if (isp->sensor)
		v4l2_subdev_call(isp->sensor, video, s_stream, 0);

	mtk_isp5_hw_stop(isp);
	mtk_isp5_clear_irq_status(isp);

	for (i = 0; i < MTK_ISP5_PORT_COUNT; i++) {
		struct mtk_isp5_port *p = &isp->ports[i];

		if (!p->registered)
			continue;
		dev_info(isp->dev,
			 "stop stats: %s vs=%u done=%u delivered=%u skip=%u starve=%u\n",
			 p->name, p->n_vs, p->n_done, p->n_delivered,
			 p->n_skip, p->n_starve);
	}

	if (mtk_isp5_debug)
		mtk_isp5_dump(isp, "stop");

	mtk_isp5_return_buffers(port, VB2_BUF_STATE_ERROR);

	clk_bulk_disable_unprepare(ARRAY_SIZE(isp->clks), isp->clks);
	pm_runtime_put(isp->dev);
}

static const struct vb2_ops mtk_isp5_vb2_ops = {
	.queue_setup	= mtk_isp5_queue_setup,
	.buf_prepare	= mtk_isp5_buf_prepare,
	.buf_queue	= mtk_isp5_buf_queue,
	.start_streaming = mtk_isp5_start_streaming,
	.stop_streaming	= mtk_isp5_stop_streaming,
};

/* ---------------------------------------------------------------------- */
/* V4L2 ioctls                                                            */
/* ---------------------------------------------------------------------- */

static int mtk_isp5_querycap(struct file *file, void *fh,
			     struct v4l2_capability *cap)
{
	struct mtk_isp5_port *port = video_drvdata(file);

	strscpy(cap->driver, MTK_ISP5_DRV_NAME, sizeof(cap->driver));
	snprintf(cap->card, sizeof(cap->card), "MT6853 ISP5.0%s",
		 port->id == MTK_ISP5_PORT_RRZO ? " RRZO" :
		 port->id == MTK_ISP5_PORT_YUVO ? " YUVO" :
		 port->id == MTK_ISP5_PORT_AAO ? " AAO" :
		 port->id == MTK_ISP5_PORT_AFO ? " AFO" :
		 port->id == MTK_ISP5_PORT_CRZO ? " CRZO" : "");
	strscpy(cap->bus_info, "platform:mtk-isp5", sizeof(cap->bus_info));
	cap->device_caps = V4L2_CAP_VIDEO_CAPTURE | V4L2_CAP_STREAMING |
			   V4L2_CAP_IO_MC;
	cap->capabilities = cap->device_caps | V4L2_CAP_DEVICE_CAPS;

	return 0;
}

static int mtk_isp5_enum_unique_fourccs(bool rrzo, u32 *fmts,
					unsigned int max)
{
	unsigned int n = 0;
	int i, j;

	for (i = 0; i < MTK_ISP5_SENSOR_MAX && n < max; i++) {
		u32 fmt = rrzo ? mtk_isp5_profiles[i].rrzo_fourcc :
				 mtk_isp5_imgo_fourcc(i);

		for (j = 0; j < n; j++)
			if (fmts[j] == fmt)
				break;
		if (j == n)
			fmts[n++] = fmt;
	}
	return n;
}

static bool mtk_isp5_mbus_code_supported(u32 code)
{
	return !code || mtk_isp5_profile_by_mbus_code(code) >= 0;
}

static int mtk_isp5_enum_fmt(struct file *file, void *fh,
			     struct v4l2_fmtdesc *f)
{
	struct mtk_isp5_port *port = video_drvdata(file);
	u32 fmts[MTK_ISP5_SENSOR_MAX];
	int n;

	if (!mtk_isp5_mbus_code_supported(f->mbus_code))
		return -EINVAL;

	if (port->id == MTK_ISP5_PORT_IMGO) {
		if (f->mbus_code) {
			int id = mtk_isp5_profile_by_mbus_code(f->mbus_code);

			if (id < 0 || f->index)
				return -EINVAL;
			f->pixelformat = mtk_isp5_imgo_fourcc(id);
		} else {
			n = mtk_isp5_enum_unique_fourccs(false, fmts,
							 ARRAY_SIZE(fmts));
			if (f->index >= n)
				return -EINVAL;
			f->pixelformat = fmts[f->index];
		}
	} else if (port->id == MTK_ISP5_PORT_RRZO) {
		if (f->mbus_code) {
			int id = mtk_isp5_profile_by_mbus_code(f->mbus_code);

			if (id < 0 || f->index)
				return -EINVAL;
			f->pixelformat = mtk_isp5_profiles[id].rrzo_fourcc;
		} else {
			n = mtk_isp5_enum_unique_fourccs(true, fmts,
							 ARRAY_SIZE(fmts));
			if (f->index >= n)
				return -EINVAL;
			f->pixelformat = fmts[f->index];
		}
	} else {
		if (f->index)
			return -EINVAL;
		if (port->id == MTK_ISP5_PORT_AFO && f->mbus_code &&
		    f->mbus_code != MEDIA_BUS_FMT_SBGGR10_1X10 &&
		    f->mbus_code != MEDIA_BUS_FMT_SGRBG10_1X10)
			return -EINVAL;
		f->pixelformat = port->pix.pixelformat;
	}
	f->flags = 0;
	/* Driver-private fourccs need a description or v4l_enum_fmt() WARNs. */
	if (port->id == MTK_ISP5_PORT_AAO)
		strscpy(f->description, "AAO 3A statistics",
			sizeof(f->description));
	else if (port->id == MTK_ISP5_PORT_AFO)
		strscpy(f->description, "AFO AF statistics",
			sizeof(f->description));
	else if (port->id == MTK_ISP5_PORT_CRZO)
		strscpy(f->description, "CRZO YUYV 4:2:2",
			sizeof(f->description));
	else if (f->pixelformat == V4L2_PIX_FMT_SBGGR10_FGBAYER10)
		strscpy(f->description, "MTK ISP5 FG_BAYER10 15bpp Bayer BGGR",
			sizeof(f->description));
	else if (f->pixelformat == V4L2_PIX_FMT_SRGGB10_FGBAYER10)
		strscpy(f->description, "MTK ISP5 FG_BAYER10 15bpp Bayer RGGB",
			sizeof(f->description));
	else if (f->pixelformat == V4L2_PIX_FMT_SGRBG10_FGBAYER10)
		strscpy(f->description, "MTK ISP5 FG_BAYER10 15bpp Bayer GRBG",
			sizeof(f->description));
	else if (f->pixelformat == V4L2_PIX_FMT_SGBRG10_FGBAYER10)
		strscpy(f->description, "MTK ISP5 FG_BAYER10 15bpp Bayer GBRG",
			sizeof(f->description));
	else if (f->pixelformat == V4L2_PIX_FMT_Y10_FGBAYER10)
		strscpy(f->description, "MTK ISP5 FG_BAYER10 15bpp mono",
			sizeof(f->description));
	return 0;
}

static int mtk_isp5_imgo_size(struct mtk_isp5 *isp, u32 fmt, unsigned int index,
			      unsigned int *width, unsigned int *height)
{
	enum mtk_isp5_sensor_id active;
	unsigned int seen = 0;
	int i;

	if (mtk_isp5_enabled_profile(isp, &active) == 1) {
		const struct mtk_isp5_profile *profile = &mtk_isp5_profiles[active];

		if (mtk_isp5_imgo_fourcc(active) != fmt)
			return -EINVAL;
		if (seen++ == index) {
			*width = profile->imgo_width;
			*height = profile->imgo_height;
			return 0;
		}
		if (mtk_isp5_unpacked && profile->still_height &&
		    (profile->still_width != profile->imgo_width ||
		     profile->still_height != profile->imgo_height) &&
		    seen++ == index) {
			*width = profile->still_width;
			*height = profile->still_height;
			return 0;
		}
		return -EINVAL;
	}

	for (i = 0; i < MTK_ISP5_SENSOR_MAX; i++) {
		const struct mtk_isp5_profile *profile = &mtk_isp5_profiles[i];

		if (mtk_isp5_imgo_fourcc(i) != fmt)
			continue;
		if (seen++ == index) {
			*width = profile->imgo_width;
			*height = profile->imgo_height;
			return 0;
		}
		if (mtk_isp5_unpacked && profile->still_height &&
		    (profile->still_width != profile->imgo_width ||
		     profile->still_height != profile->imgo_height) &&
		    seen++ == index) {
			*width = profile->still_width;
			*height = profile->still_height;
			return 0;
		}
	}
	return -EINVAL;
}

static int mtk_isp5_profile_for_rrzo_idx(struct mtk_isp5 *isp, u32 fmt,
					 unsigned int index,
					 enum mtk_isp5_sensor_id *id)
{
	enum mtk_isp5_sensor_id active;
	unsigned int seen = 0;
	int i;

	if (mtk_isp5_enabled_profile(isp, &active) == 1) {
		if (!index && mtk_isp5_profiles[active].rrzo_fourcc == fmt) {
			*id = active;
			return 0;
		}
		return -EINVAL;
	}

	for (i = 0; i < MTK_ISP5_SENSOR_MAX; i++) {
		if (mtk_isp5_profiles[i].rrzo_fourcc != fmt)
			continue;
		if (seen == index) {
			*id = i;
			return 0;
		}
		seen++;
	}
	return -EINVAL;
}

static int mtk_isp5_enum_framesizes(struct file *file, void *fh,
				    struct v4l2_frmsizeenum *fsize)
{
	struct mtk_isp5_port *port = video_drvdata(file);
	enum mtk_isp5_sensor_id id;
	unsigned int width = port->width;
	unsigned int height = port->height;
	unsigned int stride;

	if (port->id == MTK_ISP5_PORT_IMGO) {
		if (mtk_isp5_imgo_size(port->isp, fsize->pixel_format,
				       fsize->index, &width, &height))
			return -EINVAL;
	} else if (port->id == MTK_ISP5_PORT_RRZO) {
		if (mtk_isp5_profile_for_rrzo_idx(port->isp, fsize->pixel_format,
						  fsize->index, &id))
			return -EINVAL;
		mtk_isp5_rrzo_geometry(id, &width, &height, &stride);
	} else if (port->id == MTK_ISP5_PORT_CRZO) {
		if (fsize->index || fsize->pixel_format != V4L2_PIX_FMT_YUYV)
			return -EINVAL;
		mtk_isp5_crzo_geometry(mtk_isp5_current_profile(port->isp, port),
				       &width, &height, &stride);
	} else if (fsize->pixel_format != port->pix.pixelformat) {
		return -EINVAL;
	}
	if (port->id != MTK_ISP5_PORT_IMGO &&
	    port->id != MTK_ISP5_PORT_RRZO && fsize->index)
		return -EINVAL;

	fsize->type = V4L2_FRMSIZE_TYPE_DISCRETE;
	fsize->discrete.width = width;
	fsize->discrete.height = height;
	return 0;
}

static enum mtk_isp5_sensor_id
mtk_isp5_fill_profile(struct mtk_isp5 *isp, struct mtk_isp5_port *port,
		      u32 want, bool rrzo)
{
	enum mtk_isp5_sensor_id cur = mtk_isp5_current_profile(isp, port);
	u32 cur_fmt = rrzo ? mtk_isp5_profiles[cur].rrzo_fourcc :
			     mtk_isp5_imgo_fourcc(cur);
	int i;

	if (cur_fmt == want)
		return cur;

	for (i = 0; i < MTK_ISP5_SENSOR_MAX; i++) {
		u32 fmt = rrzo ? mtk_isp5_profiles[i].rrzo_fourcc :
				 mtk_isp5_imgo_fourcc(i);

		if (fmt == want)
			return i;
	}
	return cur;
}

static void mtk_isp5_fill_fmt(struct mtk_isp5_port *port,
			      struct v4l2_pix_format *pix)
{
	struct mtk_isp5 *isp = port->isp;
	enum mtk_isp5_sensor_id id;
	u32 want = pix->pixelformat;
	u32 fmt = port->pix.pixelformat;
	unsigned int width = port->width;
	unsigned int height = port->height;
	unsigned int stride = port->bytesperline;

	if (port->id == MTK_ISP5_PORT_IMGO) {
		if (mtk_isp5_imgo_fourcc_supported(want))
			id = mtk_isp5_fill_profile(isp, port, want, false);
		else if (mtk_isp5_imgo_fourcc_supported(fmt))
			id = mtk_isp5_fill_profile(isp, port, fmt, false);
		else
			id = mtk_isp5_first_sensor_id(isp);
		fmt = mtk_isp5_imgo_fourcc(id);
		width = mtk_isp5_profiles[id].imgo_width;
		height = mtk_isp5_profiles[id].imgo_height;
		if (mtk_isp5_unpacked && mtk_isp5_profiles[id].still_height &&
		    pix->width == mtk_isp5_profiles[id].still_width &&
		    pix->height == mtk_isp5_profiles[id].still_height) {
			width = pix->width;
			height = pix->height;
		}
		stride = mtk_isp5_unpacked ? width * 2 : width * 10 / 8;
	} else if (port->id == MTK_ISP5_PORT_RRZO) {
		if (mtk_isp5_profile_by_rrzo_fourcc(want) >= 0)
			id = mtk_isp5_fill_profile(isp, port, want, true);
		else if (mtk_isp5_profile_by_rrzo_fourcc(fmt) >= 0)
			id = mtk_isp5_fill_profile(isp, port, fmt, true);
		else
			id = mtk_isp5_first_sensor_id(isp);
		fmt = mtk_isp5_profiles[id].rrzo_fourcc;
		mtk_isp5_rrzo_geometry(id, &width, &height, &stride);
	} else if (port->id == MTK_ISP5_PORT_CRZO) {
		fmt = V4L2_PIX_FMT_YUYV;
		mtk_isp5_crzo_geometry(mtk_isp5_current_profile(isp, port),
				       &width, &height, &stride);
	}

	pix->width = width;
	pix->height = height;
	pix->pixelformat = fmt;
	pix->field = V4L2_FIELD_NONE;
	pix->bytesperline = stride;
	pix->sizeimage = stride * height +
		(port->id == MTK_ISP5_PORT_CRZO && !port->fh_buf ?
		 MTK_ISP5_CRZO_HEADER_SIZE : 0);
	pix->colorspace = (fmt == V4L2_PIX_FMT_YUYV ||
			   fmt == V4L2_PIX_FMT_UYVY) ?
		V4L2_COLORSPACE_SRGB : V4L2_COLORSPACE_RAW;
	pix->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	pix->quantization = V4L2_QUANTIZATION_DEFAULT;
	pix->xfer_func = V4L2_XFER_FUNC_DEFAULT;
}

static int mtk_isp5_g_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct mtk_isp5_port *port = video_drvdata(file);

	f->fmt.pix = port->pix;
	return 0;
}

static int mtk_isp5_g_selection(struct file *file, void *fh,
				struct v4l2_selection *sel)
{
	struct mtk_isp5_port *port = video_drvdata(file);
	struct mtk_isp5 *isp = port->isp;
	enum mtk_isp5_sensor_id id = isp->sensors[MTK_ISP5_SENSOR_OV16A10] ?
		MTK_ISP5_SENSOR_OV16A10 :
		(isp->sensors[MTK_ISP5_SENSOR_S5KGM1ST] ?
		 MTK_ISP5_SENSOR_S5KGM1ST : isp->active_profile);
	const struct mtk_isp5_profile *profile = &mtk_isp5_profiles[id];

	if (port->id != MTK_ISP5_PORT_AFO ||
	    sel->type != V4L2_BUF_TYPE_VIDEO_CAPTURE)
		return -EINVAL;

	switch (sel->target) {
	case V4L2_SEL_TGT_CROP_BOUNDS:
		sel->r = (struct v4l2_rect) {
			.width = mtk_isp5_rrzo_primary ? profile->still_width : MTK_ISP5_DEF_WIDTH,
			.height = mtk_isp5_rrzo_primary ? profile->still_height : MTK_ISP5_DEF_HEIGHT,
		};
		return 0;
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP:
		if (mtk_isp5_rrzo_primary) {
			u32 hw = profile->still_width / 2;
			u32 hh = profile->still_height / 2;
			u32 af_bw = (hw / MTK_ISP5_AFO_WIDTH) & ~1U;
			u32 af_bh = (hh / MTK_ISP5_AFO_HEIGHT) & ~1U;
			u32 af_left = ((hw - af_bw * MTK_ISP5_AFO_WIDTH) / 2) & ~1U;
			u32 af_top = ((hh - af_bh * MTK_ISP5_AFO_HEIGHT) / 2) & ~1U;

			sel->r = (struct v4l2_rect) {
				.left = 2 * af_left,
				.top = 2 * af_top,
				.width = 2 * af_bw * MTK_ISP5_AFO_WIDTH,
				.height = 2 * af_bh * MTK_ISP5_AFO_HEIGHT,
			};
			return 0;
		}
		sel->r = (struct v4l2_rect) {
			.left = MTK_ISP5_AFO_LEFT,
			.top = MTK_ISP5_AFO_TOP,
			.width = MTK_ISP5_AFO_BLOCK_WIDTH * MTK_ISP5_AFO_WIDTH,
			.height = MTK_ISP5_AFO_BLOCK_HEIGHT * MTK_ISP5_AFO_HEIGHT,
		};
		return 0;
	default:
		return -EINVAL;
	}
}

static int mtk_isp5_try_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct mtk_isp5_port *port = video_drvdata(file);

	mtk_isp5_fill_fmt(port, &f->fmt.pix);
	return 0;
}

static int mtk_isp5_s_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct mtk_isp5_port *port = video_drvdata(file);
	struct v4l2_pix_format old = port->pix;
	int ret;

	if (vb2_is_busy(&port->queue))
		return -EBUSY;

	/* IMGO/RRZO encode the sensor profile in the Bayer-order fourcc. */
	mtk_isp5_fill_fmt(port, &f->fmt.pix);
	port->pix = f->fmt.pix;

	ret = mtk_isp5_alloc_drop(port);
	if (ret) {
		port->pix = old;
		return ret;
	}

	return 0;
}

static int mtk_isp5_reqbufs(struct file *file, void *priv,
			    struct v4l2_requestbuffers *req)
{
	if (req->memory == V4L2_MEMORY_MMAP)
		req->flags |= V4L2_MEMORY_FLAG_NON_COHERENT;
	return vb2_ioctl_reqbufs(file, priv, req);
}

static int mtk_isp5_create_bufs(struct file *file, void *priv,
				struct v4l2_create_buffers *create)
{
	if (create->memory == V4L2_MEMORY_MMAP)
		create->flags |= V4L2_MEMORY_FLAG_NON_COHERENT;
	return vb2_ioctl_create_bufs(file, priv, create);
}

static const struct v4l2_ioctl_ops mtk_isp5_ioctl_ops = {
	.vidioc_querycap	= mtk_isp5_querycap,
	.vidioc_enum_fmt_vid_cap = mtk_isp5_enum_fmt,
	.vidioc_enum_framesizes	= mtk_isp5_enum_framesizes,
	.vidioc_g_fmt_vid_cap	= mtk_isp5_g_fmt,
	.vidioc_g_selection	= mtk_isp5_g_selection,
	.vidioc_try_fmt_vid_cap	= mtk_isp5_try_fmt,
	.vidioc_s_fmt_vid_cap	= mtk_isp5_s_fmt,
	.vidioc_reqbufs		= mtk_isp5_reqbufs,
	.vidioc_querybuf	= vb2_ioctl_querybuf,
	.vidioc_qbuf		= vb2_ioctl_qbuf,
	.vidioc_expbuf		= vb2_ioctl_expbuf,
	.vidioc_dqbuf		= vb2_ioctl_dqbuf,
	.vidioc_create_bufs	= mtk_isp5_create_bufs,
	.vidioc_prepare_buf	= vb2_ioctl_prepare_buf,
	.vidioc_streamon	= vb2_ioctl_streamon,
	.vidioc_streamoff	= vb2_ioctl_streamoff,
};

static const struct v4l2_file_operations mtk_isp5_fops = {
	.owner		= THIS_MODULE,
	.open		= v4l2_fh_open,
	.release	= vb2_fop_release,
	.poll		= vb2_fop_poll,
	.mmap		= vb2_fop_mmap,
	.unlocked_ioctl = video_ioctl2,
};

/* ---------------------------------------------------------------------- */
/* async / probe                                                          */
/* ---------------------------------------------------------------------- */

static int mtk_isp5_sensor_id_from_node(struct device_node *np)
{
	int i;

	if (!np)
		return -1;
	for (i = 0; i < MTK_ISP5_SENSOR_MAX; i++)
		if (of_device_is_compatible(np,
					    mtk_isp5_profiles[i].compatible))
			return i;
	return -1;
}

static int mtk_isp5_sensor_id_from_subdev(struct v4l2_subdev *sd)
{
	struct device_node *np = sd->dev ? sd->dev->of_node : NULL;
	int id;
	int i;

	id = mtk_isp5_sensor_id_from_node(np);
	if (id >= 0)
		return id;

	for (i = 0; i < MTK_ISP5_SENSOR_MAX; i++)
		if (strstr(sd->name, mtk_isp5_profiles[i].name))
			return i;
	return -1;
}

static int mtk_isp5_notifier_bound(struct v4l2_async_notifier *notifier,
				   struct v4l2_subdev *sd,
				   struct v4l2_async_connection *asc)
{
	struct mtk_isp5 *isp =
		container_of(notifier, struct mtk_isp5, notifier);
	struct media_entity *sen = &sd->entity;
	int id;
	int ret;

	if (sen->function == MEDIA_ENT_F_LENS) {
		isp->legacy_lens = sd;
		return 0;
	}

	if (sen->function != MEDIA_ENT_F_CAM_SENSOR) {
		dev_info(isp->dev, "bound non-sensor subdev %s (function 0x%x)\n",
			 sd->name, sen->function);
		return 0;
	}

	id = mtk_isp5_sensor_id_from_subdev(sd);
	if (id < 0) {
		dev_err(isp->dev, "unrecognized sensor subdev %s\n", sd->name);
		return 0;
	}

	/*
	 * The sensor subdev is normally registered first by the CAMSV driver:
	 * that v4l2_device owns the /dev/v4l-subdevN node and the CAMSV media
	 * device owns the entity (the interface link to the subdev node lives
	 * there too).  Userspace (libcamera simple pipeline) needs the sensor
	 * entity *and* a subdev device-node interface in the same media graph
	 * as the ISP5 capture node, and a media entity can only live in one
	 * media device.  Re-register the subdev with the ISP5 v4l2_device:
	 * v4l2_device_unregister_subdev() removes the entity and the old
	 * subdev node from the CAMSV graph, v4l2_device_register_subdev() puts
	 * the entity into the ISP5 graph, and
	 * v4l2_device_register_subdev_nodes() creates a fresh subdev node with
	 * its interface link inside the ISP5 media device.
	 */
	if (sd->v4l2_dev != &isp->v4l2_dev) {
		if (sd->v4l2_dev) {
			dev_info(isp->dev,
				 "moving sensor %s from v4l2_dev %s to the ISP5 graph\n",
				 sd->name, sd->v4l2_dev->name);
			v4l2_device_unregister_subdev(sd);
		}
		/*
		 * Pass sd->owner (not THIS_MODULE): the async core uses the
		 * subdev's own owner when it (re)registers a subdev, and
		 * storing our module pointer in sd->owner would dangle once
		 * this module is unloaded.
		 */
		ret = __v4l2_device_register_subdev(&isp->v4l2_dev, sd,
						    sd->owner);
		if (ret) {
			dev_err(isp->dev,
				"failed to register sensor subdev %s: %d\n",
				sd->name, ret);
			return ret;
		}
	}

	/*
	 * Make sure the sensor has a /dev/v4l-subdevN node (and its interface
	 * link) in the ISP5 media device, whichever notifier bound first.
	 * This is a no-op once the node exists.
	 */
	ret = v4l2_device_register_subdev_nodes(&isp->v4l2_dev);
	if (ret)
		dev_warn(isp->dev, "failed to register subdev node: %d\n", ret);

	/*
	 * Link sensor pad 0 to the primary capture node so libcamera's BFS
	 * from the sensor lands on IMGO by default, or on RRZO when the
	 * module is loaded with rrzo_primary=1.
	 */
	{
		struct mtk_isp5_port *primary = mtk_isp5_primary_port(isp);
		u32 flags = id == MTK_ISP5_SENSOR_IMX355 ?
			    MEDIA_LNK_FL_ENABLED : 0;

		ret = media_create_pad_link(sen, 0, &primary->vdev.entity, 0,
					    flags);
		if (ret)
			dev_warn(isp->dev, "failed to link sensor to %s: %d\n",
				 primary->name, ret);
	}

	isp->sensors[id] = sd;
	if (!isp->sensor)
		isp->sensor = sd;
	dev_info(isp->dev, "bound %s sensor %s\n",
		 mtk_isp5_profiles[id].name, sd->name);
	return 0;
}

static int mtk_isp5_notifier_complete(struct v4l2_async_notifier *notifier)
{
	struct mtk_isp5 *isp = container_of(notifier, struct mtk_isp5, notifier);
	struct v4l2_subdev *rear = isp->sensors[MTK_ISP5_SENSOR_OV16A10];
	struct v4l2_subdev *lens = isp->legacy_lens;
	enum mtk_isp5_sensor_id id;
	struct media_link *link;
	int ret;

	ret = v4l2_device_register_subdev_nodes(&isp->v4l2_dev);
	if (ret)
		return ret;

	if (mtk_isp5_enabled_profile(isp, &id) == -ENOENT) {
		struct mtk_isp5_port *primary = mtk_isp5_primary_port(isp);
		enum mtk_isp5_sensor_id first = mtk_isp5_first_sensor_id(isp);

		if (isp->sensors[first]) {
			link = media_entity_find_link(
				&isp->sensors[first]->entity.pads[0],
				&primary->vdev.entity.pads[0]);
			if (link)
				media_entity_setup_link(link,
							MEDIA_LNK_FL_ENABLED);
		}
	}

	if (!rear)
		rear = isp->sensors[MTK_ISP5_SENSOR_S5KGM1ST];
	if (!rear || !lens || lens->v4l2_dev != &isp->v4l2_dev)
		return 0;

	if (__media_entity_next_link(&rear->entity, NULL, MEDIA_LNK_FL_ANCILLARY_LINK))
		return 0;

	link = media_create_ancillary_link(&rear->entity, &lens->entity);
	return PTR_ERR_OR_ZERO(link);
}

static int mtk_isp5_add_legacy_lens(struct mtk_isp5 *isp, struct device_node *sensor)
{
	struct device_node *camsv __free(device_node) = NULL;
	struct device_node *lens __free(device_node) = NULL;
	struct v4l2_async_connection *asc;

	if (of_property_present(sensor, "lens-focus"))
		return 0;

	camsv = of_graph_get_remote_node(sensor, 0, 0);
	if (!camsv)
		return 0;
	lens = of_parse_phandle(camsv, "lens", 0);
	if (!lens || !of_device_is_available(lens))
		return 0;

	asc = v4l2_async_nf_add_fwnode(&isp->notifier, of_fwnode_handle(lens),
				       struct v4l2_async_connection);
	return PTR_ERR_OR_ZERO(asc);
}

static const struct v4l2_async_notifier_operations mtk_isp5_notifier_ops = {
	.bound = mtk_isp5_notifier_bound,
	.complete = mtk_isp5_notifier_complete,
};

static void __iomem *mtk_isp5_map_shared(struct platform_device *pdev,
					 const char *name)
{
	struct resource *res;

	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, name);
	if (!res)
		return ERR_PTR(-ENODEV);

	return devm_ioremap(&pdev->dev, res->start, resource_size(res));
}

static const struct media_device_ops mtk_isp5_media_ops = {
	.link_notify = v4l2_pipeline_link_notify,
};

static int mtk_isp5_register_port(struct mtk_isp5 *isp,
				  struct mtk_isp5_port *port,
				  unsigned int id, const char *name,
				  u32 base_reg, u32 fbc_reg, u32 dma_en_bit,
				  bool keep_geometry,
				  unsigned int width, unsigned int height,
				  unsigned int bytesperline, u32 fourcc)
{
	struct device *dev = isp->dev;
	struct vb2_queue *q = &port->queue;
	int ret;

	port->isp = isp;
	port->id = id;
	port->name = name;
	port->base_reg = base_reg;
	port->fbc_reg = fbc_reg;
	port->sec_reg = ISP5_PORT_SEC_BASE(base_reg);
	port->fh_reg = ISP5_PORT_FH_BASE(base_reg);
	port->fh_zero = false;
	port->dma_en_bit = dma_en_bit;
	port->done_bit = dma_en_bit;	/* RAW_INT2 bit == DMA_EN bit */
	port->keep_geometry = keep_geometry;
	port->profile_mask = GENMASK(MTK_ISP5_SENSOR_MAX - 1, 0);
	port->width = width;
	port->height = height;
	port->bytesperline = bytesperline;

	port->pix.width = width;
	port->pix.height = height;
	port->pix.pixelformat = fourcc;
	port->pix.field = V4L2_FIELD_NONE;
	port->pix.bytesperline = bytesperline;
	port->pix.sizeimage = bytesperline * height;
	port->pix.colorspace = (fourcc == V4L2_PIX_FMT_YUYV ||
				fourcc == V4L2_PIX_FMT_UYVY) ?
		V4L2_COLORSPACE_SRGB : V4L2_COLORSPACE_RAW;

	if (id == MTK_ISP5_PORT_IMGO) {
		ret = mtk_isp5_alloc_fh(port);
		if (ret)
			return ret;
	}

	if (id == MTK_ISP5_PORT_CRZO) {
		if (mtk_isp5_crzo_fh_sep) {
			ret = mtk_isp5_alloc_fh(port);
			if (ret)
				return dev_err_probe(dev, ret,
						     "%s: FH buffer alloc\n",
						     name);
		}
		if (!port->fh_buf)
			port->pix.sizeimage += MTK_ISP5_CRZO_HEADER_SIZE;
	}

	ret = mtk_isp5_alloc_drop(port);
	if (ret)
		return dev_err_probe(dev, ret, "%s: drop buffer alloc\n", name);

	q->drv_priv = port;
	q->type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	q->io_modes = VB2_MMAP | VB2_DMABUF;
	q->allow_cache_hints = 1;
	q->dev = dev;
	q->ops = &mtk_isp5_vb2_ops;
	q->mem_ops = &vb2_dma_contig_memops;
	q->buf_struct_size = sizeof(struct mtk_isp5_buffer);
	q->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
	q->lock = &isp->lock;
	q->min_queued_buffers = 1;
	ret = vb2_queue_init(q);
	if (ret)
		return dev_err_probe(dev, ret, "%s: vb2_queue_init\n", name);

	port->pad.flags = MEDIA_PAD_FL_SINK;
	ret = media_entity_pads_init(&port->vdev.entity, 1, &port->pad);
	if (ret)
		return dev_err_probe(dev, ret, "%s: pads init\n", name);

	strscpy(port->vdev.name, name, sizeof(port->vdev.name));
	port->vdev.v4l2_dev = &isp->v4l2_dev;
	port->vdev.fops = &mtk_isp5_fops;
	port->vdev.ioctl_ops = &mtk_isp5_ioctl_ops;
	port->vdev.lock = &isp->lock;
	port->vdev.vfl_dir = VFL_DIR_RX;
	port->vdev.release = video_device_release_empty;
	port->vdev.device_caps = V4L2_CAP_VIDEO_CAPTURE |
				 V4L2_CAP_STREAMING | V4L2_CAP_IO_MC;
	port->vdev.queue = q;
	video_set_drvdata(&port->vdev, port);

	ret = video_register_device(&port->vdev, VFL_TYPE_VIDEO, -1);
	if (ret)
		return dev_err_probe(dev, ret, "%s: video_register_device\n",
				     name);

	port->registered = true;
	dev_info(dev, "MT6853 ISP5.0 %s registered (/dev/video%d, %ux%u stride %u)\n",
		 name, port->vdev.num, width, height, bytesperline);
	return 0;
}

static int mtk_isp5_runtime_resume(struct device *dev)
{
	struct mtk_isp5 *isp = dev_get_drvdata(dev);
	struct device **domains = isp->pds->pd_devs;
	int ret;

	ret = pm_runtime_resume_and_get(domains[0]);
	if (ret)
		return ret;

	ret = pm_runtime_resume_and_get(domains[1]);
	if (ret)
		pm_runtime_put_sync(domains[0]);

	return ret;
}

static int mtk_isp5_runtime_suspend(struct device *dev)
{
	struct mtk_isp5 *isp = dev_get_drvdata(dev);
	struct device **domains = isp->pds->pd_devs;

	pm_runtime_put_sync(domains[1]);
	pm_runtime_put_sync(domains[0]);

	return 0;
}

static const struct dev_pm_ops mtk_isp5_pm_ops = {
	RUNTIME_PM_OPS(mtk_isp5_runtime_suspend, mtk_isp5_runtime_resume, NULL)
};

static int mtk_isp5_probe(struct platform_device *pdev)
{
	const struct dev_pm_domain_attach_data domains = {
		.pd_flags = PD_FLAG_NO_DEV_LINK,
	};
	static const struct clk_bulk_data clks[] = {
		{ .id = "larb13" },
		{ .id = "cam" },
		{ .id = "camtg" },
		{ .id = "seninf" },
		{ .id = "gals" },
		{ .id = "raw_larbx" },
		{ .id = "raw_cam" },
		{ .id = "raw_camtg" },
	};
	struct device *dev = &pdev->dev;
	struct device_node *ep, *camsys_np;
	struct mtk_isp5 *isp;
	unsigned int width, height, stride;
	struct v4l2_async_connection *asc;
	int neps = 0;
	int ret, i;

	isp = devm_kzalloc(dev, sizeof(*isp), GFP_KERNEL);
	if (!isp)
		return -ENOMEM;

	isp->dev = dev;
	isp->base = devm_platform_ioremap_resource_byname(pdev, "cam");
	if (IS_ERR(isp->base))
		return dev_err_probe(dev, PTR_ERR(isp->base),
				     "failed to map ISP registers\n");
	isp->inner = isp->base + MTK_ISP5_INNER_OFFSET;
	/*
	 * SENINF, CSI-2 PHY and the SMI LARBs are shared with the CAMSV
	 * driver, which has already claimed those memory regions: map them
	 * without requesting the region exclusively.
	 */
	isp->seninf = mtk_isp5_map_shared(pdev, "seninf");
	if (IS_ERR(isp->seninf))
		return dev_err_probe(dev, PTR_ERR(isp->seninf),
				     "failed to map seninf registers\n");
	isp->phy = mtk_isp5_map_shared(pdev, "csi-phy");
	if (IS_ERR(isp->phy))
		return dev_err_probe(dev, PTR_ERR(isp->phy),
				     "failed to map csi-phy registers\n");
	isp->larb13 = mtk_isp5_map_shared(pdev, "larb13");
	if (IS_ERR(isp->larb13))
		return dev_err_probe(dev, PTR_ERR(isp->larb13),
				     "failed to map larb13 registers\n");
	isp->larb16 = mtk_isp5_map_shared(pdev, "larb16");
	if (IS_ERR(isp->larb16))
		return dev_err_probe(dev, PTR_ERR(isp->larb16),
				     "failed to map larb16 registers\n");

	camsys_np = of_parse_phandle(dev->of_node, "mediatek,camsys", 0);
	if (camsys_np) {
		isp->camsys = syscon_node_to_regmap(camsys_np);
		of_node_put(camsys_np);
		if (IS_ERR(isp->camsys))
			return dev_err_probe(dev, PTR_ERR(isp->camsys),
					     "failed to get camsys regmap\n");
	}

	memcpy(isp->clks, clks, sizeof(clks));
	ret = devm_clk_bulk_get(dev, ARRAY_SIZE(isp->clks), isp->clks);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get clocks\n");

	isp->irq = platform_get_irq(pdev, 0);
	if (isp->irq < 0)
		return isp->irq;

	isp->mipi_switch = devm_gpiod_get_optional(dev, "mipi-switch",
						   GPIOD_OUT_HIGH);
	if (IS_ERR(isp->mipi_switch))
		return dev_err_probe(dev, PTR_ERR(isp->mipi_switch),
				     "failed to get mipi-switch gpio\n");

	ret = devm_request_irq(dev, isp->irq, mtk_isp5_irq, IRQF_NO_AUTOEN,
			       dev_name(dev), isp);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request irq\n");

	mutex_init(&isp->lock);
	isp->wb_profile = -1;
	spin_lock_init(&isp->buflock);
	init_completion(&isp->frame_done);
	INIT_DELAYED_WORK(&isp->mon, mtk_isp5_mon_work);
	for (i = 0; i < MTK_ISP5_PORT_COUNT; i++)
		INIT_LIST_HEAD(&isp->ports[i].buffers);

	platform_set_drvdata(pdev, isp);

	/*
	 * The node lists CAM plus the matching CAM_RAWA/B domain.  The
	 * sibling ISP/ISP2 domains are ImgSys1/ImgSys2 (DIP/WPE), not
	 * ISP5 CAM_A/B; attaching them here leaves ImgSys clocks off and
	 * makes scpsys time out on their bus-protect ACK when powering
	 * down.
	 */
	ret = devm_pm_domain_attach_list(dev, &domains, &isp->pds);
	if (ret != 2)
		return dev_err_probe(dev, ret < 0 ? ret : -EINVAL,
				     "failed to attach CAM and RAW domains\n");
	dev_info(dev, "attached %d power domains\n", ret);

	/*
	 * Do not fake the device as active here: pm_runtime_set_active()
	 * only flips the software state, it does not power the genpd.  If
	 * the CAM power domains happen to be off (e.g. after the module was
	 * reloaded once the domains had been suspended) the probe register
	 * reads return 0 and later hw_start() cannot bring CAM_A out of
	 * reset.  Leave the device suspended so the first
	 * pm_runtime_resume_and_get() really calls the power domain.
	 */
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to enable runtime PM\n");

	/*
	 * A node with an OF-graph endpoint gets the V4L2 capture device and
	 * the sensor notifier; CAM_B (no sensor port yet) only proves the
	 * power/clock plumbing.
	 */
	ep = of_graph_get_endpoint_by_regs(dev->of_node, 0, 0);
	if (ep) {
		of_node_put(ep);
		isp->has_port = true;
	}

	if (isp->has_port) {
		/*
		 * Allocate capture buffers from the camera CMA pool (cam0_cma,
		 * 256 MiB) shared with the CAMSV driver.  Four 3264x1840
		 * 16-bit buffers plus the drop buffers need ~70 MiB, which
		 * the global CMA area cannot serve reliably.  Prefer an
		 * explicit memory-region on this node and fall back to the
		 * CAMSV node's pool until the DT carries one.
		 */
		ret = of_reserved_mem_device_init(dev);
		if (ret == -ENODEV) {
			struct device_node *camsv_np;

			camsv_np = of_find_compatible_node(NULL, NULL,
							   "mediatek,mt6853-camsv");
			if (camsv_np) {
				ret = of_reserved_mem_device_init_by_idx(dev,
									 camsv_np,
									 0);
				of_node_put(camsv_np);
			}
		}
		if (ret && ret != -ENODEV)
			dev_warn(dev, "camera CMA pool init failed: %d\n", ret);

		if (mtk_isp5_rrzo_primary) {
			isp->lsc = dmam_alloc_coherent(dev, sizeof(*isp->lsc),
						       &isp->lsc_dma, GFP_KERNEL);
			if (!isp->lsc || upper_32_bits(isp->lsc_dma + sizeof(*isp->lsc) - 1)) {
				dev_warn(dev, "no addressable LSC table, using bypass\n");
				isp->lsc = NULL;
			}
		}

		isp->mdev.dev = dev;
		isp->mdev.ops = &mtk_isp5_media_ops;
		strscpy(isp->mdev.model, "MT6853 ISP5.0", sizeof(isp->mdev.model));
		media_device_init(&isp->mdev);
		ret = media_device_register(&isp->mdev);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to register media device\n");

		isp->v4l2_dev.mdev = &isp->mdev;
		ret = v4l2_device_register(dev, &isp->v4l2_dev);
		if (ret)
			goto err_media;

		ret = mtk_isp5_ctrls_init(isp);
		if (ret) {
			dev_err(dev, "failed to init V4L2 controls: %d\n", ret);
			goto err_v4l2;
		}

		ret = mtk_isp5_register_port(isp,
					     &isp->ports[MTK_ISP5_PORT_IMGO],
					     MTK_ISP5_PORT_IMGO,
					     MTK_ISP5_DRV_NAME,
					     ISP5_IMGO_BASE_ADDR,
					     ISP5_FBC_IMGO_CTL1,
					     ISP5_DMA_IMGO_EN, false,
					     MTK_ISP5_DEF_WIDTH,
					     MTK_ISP5_DEF_HEIGHT,
					     mtk_isp5_unpacked ?
						MTK_ISP5_DEF_WIDTH * 2 :
						MTK_ISP5_DEF_WIDTH * 10 / 8,
					     mtk_isp5_unpacked ?
						V4L2_PIX_FMT_SRGGB10 :
						V4L2_PIX_FMT_SRGGB10P);
		if (ret)
			goto err_v4l2;
		mtk_isp5_rrzo_geometry(MTK_ISP5_SENSOR_IMX355, &width, &height, &stride);
		ret = mtk_isp5_register_port(isp,
					     &isp->ports[MTK_ISP5_PORT_RRZO],
					     MTK_ISP5_PORT_RRZO,
					     "mtk-isp5-rrzo",
					     ISP5_RRZO_BASE_ADDR,
					     ISP5_FBC_RRZO_CTL1,
					     ISP5_DMA_RRZO_EN, true,
					     width, height, stride,
					     V4L2_PIX_FMT_SRGGB10_FGBAYER10);
		if (ret)
			goto err_v4l2;
		if (mtk_isp5_aao) {
			ret = mtk_isp5_register_port(isp,
						     &isp->ports[MTK_ISP5_PORT_AAO],
						     MTK_ISP5_PORT_AAO,
						     "mtk-isp5-aao",
						     ISP5_AAO_BASE_ADDR,
						     ISP5_FBC_AAO_CTL1,
						     ISP5_DMA_AAO_EN, true,
						     MTK_ISP5_AAO_WIDTH,
						     MTK_ISP5_AAO_HEIGHT,
						     MTK_ISP5_AAO_STRIDE,
						     MTK_ISP5_AAO_FMT);
			if (ret)
				goto err_v4l2;
			isp->ports[MTK_ISP5_PORT_AAO].sec_reg =
				ISP5_AAO_SEC_BASE_ADDR;
			isp->ports[MTK_ISP5_PORT_AAO].fh_reg =
				ISP5_AAO_FH_BASE_ADDR;
			isp->ports[MTK_ISP5_PORT_AAO].fh_zero = true;
		}
		if (mtk_isp5_afo) {
			ret = mtk_isp5_register_port(isp,
						     &isp->ports[MTK_ISP5_PORT_AFO],
						     MTK_ISP5_PORT_AFO,
						     "mtk-isp5-afo",
						     ISP5_AFO_BASE_ADDR,
						     ISP5_FBC_AFO_CTL1,
						     ISP5_DMA_AFO_EN, true,
						     MTK_ISP5_AFO_WIDTH,
						     MTK_ISP5_AFO_HEIGHT,
						     MTK_ISP5_AFO_STRIDE,
						     MTK_ISP5_AFO_FMT);
			if (ret)
				goto err_v4l2;
			isp->ports[MTK_ISP5_PORT_AFO].sec_reg =
				ISP5_AFO_SEC_BASE_ADDR;
			isp->ports[MTK_ISP5_PORT_AFO].fh_reg =
				ISP5_AFO_FH_BASE_ADDR;
			isp->ports[MTK_ISP5_PORT_AFO].fh_zero = true;
			isp->ports[MTK_ISP5_PORT_AFO].profile_mask =
				BIT(MTK_ISP5_SENSOR_OV16A10) |
				BIT(MTK_ISP5_SENSOR_S5KGM1ST);
			isp->ports[MTK_ISP5_PORT_AFO].sync_on_imgo_done = true;
		}
		if (mtk_isp5_yuvo) {
			ret = mtk_isp5_register_port(isp,
						     &isp->ports[MTK_ISP5_PORT_YUVO],
						     MTK_ISP5_PORT_YUVO,
						     "mtk-isp5-yuvo",
						     ISP5_YUVO_BASE_ADDR,
						     ISP5_FBC_YUVO_CTL1,
						     ISP5_DMA_YUVO_EN, false,
						     MTK_ISP5_YUVO_WIDTH,
						     MTK_ISP5_YUVO_HEIGHT,
						     MTK_ISP5_YUVO_STRIDE,
						     V4L2_PIX_FMT_UYVY);
			if (ret)
				goto err_v4l2;
		}
		if (mtk_isp5_crzo) {
			ret = mtk_isp5_register_port(isp,
						     &isp->ports[MTK_ISP5_PORT_CRZO],
						     MTK_ISP5_PORT_CRZO,
						     "mtk-isp5-crzo",
						     ISP5_CRZO_BASE_ADDR,
						     ISP5_FBC_CRZO_CTL1,
						     ISP5_DMA_CRZO_EN, false,
					     MTK_ISP5_CRZO_FRONT_WIDTH,
					     MTK_ISP5_CRZO_HEIGHT,
					     MTK_ISP5_CRZO_STRIDE,
					     V4L2_PIX_FMT_YUYV);
			if (ret)
				goto err_v4l2;
		}

		v4l2_async_nf_init(&isp->notifier, &isp->v4l2_dev);
		isp->notifier.ops = &mtk_isp5_notifier_ops;

		{
			bool seen[MTK_ISP5_SENSOR_MAX] = {};

			ep = NULL;
			while ((ep = of_graph_get_next_endpoint(dev->of_node,
								ep))) {
				struct device_node *remote;
				int id;

				neps++;
				remote = of_graph_get_remote_port_parent(ep);
				id = mtk_isp5_sensor_id_from_node(remote);
				if ((id == MTK_ISP5_SENSOR_OV16A10 ||
				     id == MTK_ISP5_SENSOR_S5KGM1ST) &&
				    !seen[id]) {
					ret = mtk_isp5_add_legacy_lens(isp, remote);
					if (ret) {
						of_node_put(remote);
						of_node_put(ep);
						goto err_notifier;
					}
				}
				if (id >= 0)
					seen[id] = true;
				of_node_put(remote);
				asc = v4l2_async_nf_add_fwnode_remote(
					&isp->notifier, of_fwnode_handle(ep),
					struct v4l2_async_connection);
				if (IS_ERR(asc)) {
					ret = PTR_ERR(asc);
					of_node_put(ep);
					dev_err_probe(dev, ret,
						      "failed to add async connection\n");
					goto err_notifier;
				}
			}

			/* Older DTBs only wire IMX355/OV16A10 into the ISP5
			 * port.  Add the remaining sensors by compatible so all
			 * four still appear in the ISP5 media graph. */
			for (i = 0; i < MTK_ISP5_SENSOR_MAX; i++) {
				struct device_node *np;

				if (seen[i])
					continue;
				np = of_find_compatible_node(NULL, NULL,
					mtk_isp5_profiles[i].compatible);
				if (!np)
					continue;
				asc = v4l2_async_nf_add_fwnode(
					&isp->notifier, of_fwnode_handle(np),
					struct v4l2_async_connection);
				of_node_put(np);
				if (IS_ERR(asc)) {
					ret = PTR_ERR(asc);
					dev_err_probe(dev, ret,
						"failed to add %s async connection\n",
						mtk_isp5_profiles[i].name);
					goto err_notifier;
				}
				dev_info(dev,
					 "added %s sensor outside ISP endpoint graph\n",
					 mtk_isp5_profiles[i].name);
			}
		}

		ret = v4l2_async_nf_register(&isp->notifier);
		if (ret) {
			dev_err_probe(dev, ret,
				      "failed to register async notifier\n");
			goto err_notifier;
		}

		dev_info(dev,
			 "MT6853 ISP5.0 capture registered (%d endpoint%s)\n",
			 neps, neps == 1 ? "" : "s");
	} else {
		dev_info(dev, "no sensor endpoint; capture node not registered\n");
	}

	/* Bring the block up once to prove the clock/power-domain plumbing. */
	ret = pm_runtime_resume_and_get(dev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to power up ISP\n");
	ret = clk_bulk_prepare_enable(ARRAY_SIZE(isp->clks), isp->clks);
	if (ret) {
		pm_runtime_put(dev);
		return dev_err_probe(dev, ret, "failed to enable clocks\n");
	}
	mtk_isp5_dump(isp, "probe");
	clk_bulk_disable_unprepare(ARRAY_SIZE(isp->clks), isp->clks);
	pm_runtime_put(dev);

	if (isp->has_port)
		mtk_isp5_diag_isp = isp;

	dev_info(dev, "MT6853 ISP5.0 core registered (irq %d)\n", isp->irq);
	return 0;

err_notifier:
	v4l2_async_nf_unregister(&isp->notifier);
	v4l2_async_nf_cleanup(&isp->notifier);
	for (i = 0; i < MTK_ISP5_PORT_COUNT; i++) {
		if (video_is_registered(&isp->ports[i].vdev))
			video_unregister_device(&isp->ports[i].vdev);
	}
err_v4l2:
	for (i = 0; i < MTK_ISP5_PORT_COUNT; i++) {
		if (isp->ports[i].vdev.entity.pads)
			media_entity_cleanup(&isp->ports[i].vdev.entity);
	}
	v4l2_ctrl_handler_free(&isp->ctrl_handler);
	v4l2_device_unregister(&isp->v4l2_dev);
err_media:
	media_device_unregister(&isp->mdev);
	media_device_cleanup(&isp->mdev);
	mtk_isp5_free_dma_buffers(isp);
	return ret;
}

static void mtk_isp5_remove(struct platform_device *pdev)
{
	struct mtk_isp5 *isp = platform_get_drvdata(pdev);
	int i;

	if (!isp->has_port)
		return;

	v4l2_async_nf_unregister(&isp->notifier);
	v4l2_async_nf_cleanup(&isp->notifier);
	for (i = 0; i < MTK_ISP5_PORT_COUNT; i++) {
		video_unregister_device(&isp->ports[i].vdev);
		media_entity_cleanup(&isp->ports[i].vdev.entity);
	}
	v4l2_ctrl_handler_free(&isp->ctrl_handler);
	v4l2_device_unregister(&isp->v4l2_dev);
	media_device_unregister(&isp->mdev);
	media_device_cleanup(&isp->mdev);
	mtk_isp5_free_dma_buffers(isp);
}

static int mtk_isp5_diag_set(const char *val, const struct kernel_param *kp)
{
	struct mtk_isp5 *isp = mtk_isp5_diag_isp;
	int act;

	if (!isp)
		return -ENODEV;
	if (kstrtoint(val, 0, &act))
		return -EIO;
	if (!isp->streaming || !isp->sensor) {
		dev_info(isp->dev, "diag rejected: streaming=%d sensor=%d\n",
			 isp->streaming, !!isp->sensor);
		return -EBUSY;
	}
	dev_info(isp->dev, "diag action %d\n", act);
	switch (act) {
	case 1:	/* sensor s_stream off/on */
		v4l2_subdev_call(isp->sensor, video, s_stream, 0);
		msleep(20);
		v4l2_subdev_call(isp->sensor, video, s_stream, 1);
		break;
	case 2:	/* TG VF/CMOS toggle */
		mtk_isp5_tg_stop(isp, false);
		usleep_range(5000, 6000);
		mtk_isp5_tg_start(isp);
		break;
	case 3:	/* replay SENINF + PHY + muxes */
		mtk_isp5_replay_seninf(isp);
		break;
	case 4:	/* CAM_A soft reset */
		mtk_isp5_sw_reset(isp);
		break;
	case 5:	/* full hw_start replay */
		mtk_isp5_hw_start(isp);
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static const struct kernel_param_ops mtk_isp5_diag_ops = {
	.set = mtk_isp5_diag_set,
};
module_param_cb(diag, &mtk_isp5_diag_ops, NULL, 0200);

static const struct of_device_id mtk_isp5_of_match[] = {
	{ .compatible = "mediatek,mt6853-isp5" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mtk_isp5_of_match);

static struct platform_driver mtk_isp5_driver = {
	.probe = mtk_isp5_probe,
	.remove = mtk_isp5_remove,
	.driver = {
		.name = MTK_ISP5_DRV_NAME,
		.of_match_table = mtk_isp5_of_match,
		.pm = &mtk_isp5_pm_ops,
	},
};
module_platform_driver(mtk_isp5_driver);

MODULE_DESCRIPTION("Mediatek MT6853 ISP5.0 camera ISP core driver");
MODULE_LICENSE("GPL");
