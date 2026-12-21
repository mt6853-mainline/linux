// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6853 CAMSV (camera sub video) V4L2 capture driver.
 *
 * Bring-up status (M4-2d, 2026-12-17):
 *  - CAMSV3 @ 0x1a092000, IRQ GIC_SPI 327, fed from seninf3 (0x1a006000)
 *    through the SENINF cam mux 5, which is mapped to the front IMX355.
 *  - The SENINF / CSI-2 RX PHY / CAMSV register programming is still
 *    replay based: mt6853-camsv-tables.h holds snapshots of the vendor
 *    (Android) state taken while the front sensor was streaming.  This is
 *    a bring-up stepping stone; a proper driver should compute those
 *    values from the media bus configuration.
 *  - Output pixel format: RAW10 unpacked, one 16-bit word per pixel (the
 *    10-bit sample sits in the low bits), stride = width * 2.  The CAMSV
 *    PAK block is bypassed (TGB path) so libcamera's software ISP can
 *    consume the format directly (BayerFormat Packing::None).
 *  - Multi-frame capture: after each HW_PASS1_DON the next buffer is fed
 *    by writing IMGO_BASE_ADDR and then IMGO_FBC = 0x11 (the FBC enqueue
 *    write; without it the new base is not picked up).
 *  - The sensor subdev node (/dev/v4l-subdevN) is registered so userspace
 *    can set exposure/gain controls.
 *
 * Hardware notes (see docs/pecm30-camera-plan-20261214.md):
 *  - CAMSV interrupts: bit 11 is HW_PASS1_DON (frame done), bit 0 VS1,
 *    bit 6 SOF, bits 4/5/16/17 are errors.  IMGO_ERR/IMGO_OVERRUN (16/17)
 *    are masked after start: the vendor snapshot enables them but they
 *    stay asserted and storm the IRQ line (the mainline isp6s camsv does
 *    not enable them either).
 *  - MODULE_EN bit 30 is DB_EN: the shadow bank is committed by the 0 -> 1
 *    transition on DB_EN plus a TG_PATH_CFG bit 8 pulse at stream start.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/err.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/ktime.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_graph.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/string.h>

#include <media/media-device.h>
#include <media/media-entity.h>
#include <media/v4l2-async.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fh.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mc.h>
#include <media/v4l2-mediabus.h>
#include <media/videobuf2-dma-contig.h>
#include <media/videobuf2-v4l2.h>

#include "mt6853-camsv-tables.h"
#include "mt6853-camsv-gc02-tables.h"

#define MTK_CAMSV_DRV_NAME	"mtk-camsv"

/* CAMSV register offsets (single block view, 0x1000). */
#define CAMSV_MODULE_EN		0x0010
#define CAMSV_INT_EN		0x0018
#define CAMSV_INT_STATUS	0x001c
#define CAMSV_SW_CTL		0x0020
#define CAMSV_TG_SEN_MODE	0x0130
#define CAMSV_TG_VF_CON		0x0134
#define CAMSV_TG_GRAB_PXL	0x0138
#define CAMSV_TG_GRAB_LIN	0x013c
#define CAMSV_TG_PATH_CFG	0x0140
#define CAMSV_TG_FRMSIZE_ST	0x0168
#define CAMSV_TG_INTER_ST	0x016c
#define CAMSV_IMGO_BASE_ADDR	0x0420
#define CAMSV_IMGO_FBC		0x002c	/* frame buffer control / enqueue */
#define CAMSV_IMGO_FH_BASE_ADDR	0x0804	/* frame header buffer */
#define CAMSV_IMGO_XSIZE	0x0430
#define CAMSV_IMGO_YSIZE	0x0434
#define CAMSV_IMGO_STRIDE	0x0438
#define CAMSV_FBC_IMGO_CTL1	0x0a00
#define CAMSV_FMT_SEL		0x0014
#define CAMSV_PAK		0x004c
#define CAMSV_PAK_CON		0x02d0

#define CAMSV_MODULE_EN_DB_EN		BIT(30)
#define CAMSV_TG_PATH_CFG_DB_LOAD_DIS	BIT(8)

/* CAMSV interrupt status bits (vendor mt6853_inc_cam_regs.h). */
#define CAMSV_INT_VS1		BIT(0)
#define CAMSV_INT_TG_ERR	BIT(4)
#define CAMSV_INT_TG_GBERR	BIT(5)
#define CAMSV_INT_SOF		BIT(6)
#define CAMSV_INT_PASS1_DON	BIT(11)
#define CAMSV_INT_SW_PASS1_DON	BIT(12)
#define CAMSV_INT_IMGO_ERR	BIT(16)
#define CAMSV_INT_IMGO_OVERRUN	BIT(17)
#define CAMSV_INT_ERR_MASK	(CAMSV_INT_TG_ERR | CAMSV_INT_TG_GBERR | \
				 CAMSV_INT_IMGO_ERR | CAMSV_INT_IMGO_OVERRUN)

/* SENINF top / seninf3 register offsets. */
#define SENINF_TOP_MUX_CTRL_0	0x0010	/* 4 bit SENINF block per SENINF mux */
#define SENINF_CAM_MUX_SRC_SEL	0x0404	/* 8 bit source per cam mux */
#define SENINF_CAM_MUX_EN	0x0410
#define SENINF_CAM_MUX5_OPT	0x0434	/* cam mux 5 VC/DT option */
#define SENINF_MUX0_CHK_SIZE	0x0504
#define SENINF_MUX1_CHK_SIZE	0x0508
#define SENINF_CAM_MUX5_CHK_SIZE 0x0554
#define SENINF_MUX1_CTRL_1	0x1d04	/* SENINF mux 1: source select */
#define SENINF_MUX1_SRC_MIPI	8	/* MIPI_SENSOR source group 0 */
#define SENINF_SMI_SUBCOM	0x8000

/* SENINF3 instance (front sensor), offsets from the SENINF top base. */
#define SENINF3_OFF		0x2000
#define SENINF_CSI2_EN		0x0a00	/* relative to the instance */
#define SENINF_CSI2_CTRL	0x0210	/* relative to the instance */
#define SENINF_CSI2_IRQ_ST	0x0ac8
#define SENINF_CSI2_PKT_CNT	0x0adc

/* SMI larb13 register offsets. */
#define LARB_SLP_CON		0x000c
#define LARB_CMD_THRT_CON	0x0024
#define LARB_SW_FLAG		0x0040
#define LARB_OSTDL_PORT		0x0200
#define LARB_NONSEC_CON		0x0380
#define LARB_NONSEC_PORTS	12

#define MTK_CAMSV_MAX_WIDTH	4608
#define MTK_CAMSV_MAX_HEIGHT	2992
#define MTK_CAMSV_DEF_WIDTH	3264
#define MTK_CAMSV_DEF_HEIGHT	2448
#define MTK_CAMSV_MIN_WIDTH	32
#define MTK_CAMSV_MIN_HEIGHT	32

struct mtk_camsv_buffer {
	struct vb2_v4l2_buffer vbuf;
	struct list_head list;
};

struct mtk_camsv {
	struct device *dev;
	void __iomem *base;	/* CAMSV3 */
	void __iomem *seninf;	/* SENINF top + seninf1..6 */
	void __iomem *phy;	/* CSI-2 RX PHY */
	void __iomem *larb;	/* SMI larb13 */
	int irq;

	struct clk_bulk_data clks[6];

	struct v4l2_device v4l2_dev;
	struct media_device mdev;
	struct video_device vdev;
	struct media_pad pad;		/* sink pad of our video entity */
	struct vb2_queue queue;

	struct v4l2_async_notifier notifier;
	struct v4l2_subdev *sensor;	/* sensor currently streaming */
	struct v4l2_subdev *sensors[4];
	int nsensors;
	int path;		/* enum mtk_camsv_path of the streaming sensor */

	struct mutex lock;		/* protects the queue and the format */
	struct v4l2_pix_format pix;
	unsigned int sequence;

	spinlock_t buflock;		/* protects buffers/active */
	struct list_head buffers;	/* buffers queued to the driver */
	struct mtk_camsv_buffer *active;	/* buffer the DMA is writing */
	struct mtk_camsv_buffer *done_pending;	/* write finished at next PASS1 */

	void *drop_buf;			/* DMA sink when no buffer is queued */
	dma_addr_t drop_dma;
	size_t drop_size;
	bool streaming;
};

static int mtk_camsv_debug;
module_param_named(debug, mtk_camsv_debug, int, 0644);
MODULE_PARM_DESC(debug, "dump hardware state around stream start/stop");

static char *sensor_name = "imx355";
module_param(sensor_name, charp, 0644);
MODULE_PARM_DESC(sensor_name, "subdev name substring of the sensor to stream (imx355 / ov16a10 / gc02m1b / gc02k0)");

/* Bring-up debug: force the SoC-side path (SENINF instance, replay tables)
 * regardless of which sensor was picked.  Test only. */
static char *force_path;
module_param(force_path, charp, 0644);
MODULE_PARM_DESC(force_path, "force camsv path name for the replay tables");



/* Unpacked Bayer RAW10: one 16-bit word per pixel, 10-bit value in the low
 * bits.  This is what libcamera's software ISP expects for the
 * SRGGB10/SBGGR10 fourcc (BayerFormat packing "None"). */
static const struct v4l2_pix_format mtk_camsv_fmt = {
	.width		= MTK_CAMSV_DEF_WIDTH,
	.height		= MTK_CAMSV_DEF_HEIGHT,
	.pixelformat	= V4L2_PIX_FMT_SRGGB10,
	.field		= V4L2_FIELD_NONE,
	.bytesperline	= MTK_CAMSV_DEF_WIDTH * 2,
	.sizeimage	= MTK_CAMSV_DEF_WIDTH * 2 * MTK_CAMSV_DEF_HEIGHT,
	.colorspace	= V4L2_COLORSPACE_RAW,
};

/* Bayer order of the captured RAW.  Front IMX355 is RGGB, rear OV16A10 is
 * BGGR; the video node reports the matching fourcc and the sensor subdev gets
 * the matching mbus code in start_streaming(). */
static const u32 mtk_camsv_pixfmts[] = {
	V4L2_PIX_FMT_SRGGB10,
	V4L2_PIX_FMT_SBGGR10,
	V4L2_PIX_FMT_Y10,
};

static u32 mtk_camsv_fmt_mbus_code(u32 fourcc)
{
	if (fourcc == V4L2_PIX_FMT_SBGGR10)
		return MEDIA_BUS_FMT_SBGGR10_1X10;
	if (fourcc == V4L2_PIX_FMT_Y10)
		return MEDIA_BUS_FMT_Y10_1X10;
	return MEDIA_BUS_FMT_SRGGB10_1X10;
}

static void mtk_camsv_fill_fmt(struct v4l2_pix_format *pix)
{
	pix->width = clamp(pix->width, MTK_CAMSV_MIN_WIDTH, MTK_CAMSV_MAX_WIDTH);
	pix->height = clamp(pix->height, MTK_CAMSV_MIN_HEIGHT,
			    MTK_CAMSV_MAX_HEIGHT);
	if (pix->pixelformat != V4L2_PIX_FMT_SBGGR10 &&
	    pix->pixelformat != V4L2_PIX_FMT_Y10)
		pix->pixelformat = V4L2_PIX_FMT_SRGGB10;
	pix->field = V4L2_FIELD_NONE;
	/* Unpacked RAW10: 2 bytes per pixel, 16-byte aligned stride. */
	pix->bytesperline = ALIGN(pix->width * 2, 16);
	pix->sizeimage = pix->bytesperline * pix->height;
	pix->colorspace = V4L2_COLORSPACE_RAW;
	pix->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	pix->quantization = V4L2_QUANTIZATION_DEFAULT;
	pix->xfer_func = V4L2_XFER_FUNC_DEFAULT;
}

static void mtk_camsv_write_table(void __iomem *base,
				  const struct mtk_camsv_reg *t, size_t n)
{
	size_t i;

	for (i = 0; i < n; i++)
		writel(t[i].val, base + t[i].off);
}

/*
 * Commit the CAMSV shadow bank: DB_EN 0 -> 1 plus a TG_PATH_CFG bit 8 pulse.
 * Same sequence the vendor driver uses (see ispcap camcapture).
 */
static void mtk_camsv_dma_db_toggle(struct mtk_camsv *camsv)
{
	u32 v;

	v = readl(camsv->base + CAMSV_MODULE_EN);
	writel(v & ~CAMSV_MODULE_EN_DB_EN, camsv->base + CAMSV_MODULE_EN);
	writel(v | CAMSV_MODULE_EN_DB_EN, camsv->base + CAMSV_MODULE_EN);

	v = readl(camsv->base + CAMSV_TG_PATH_CFG);
	writel(v | CAMSV_TG_PATH_CFG_DB_LOAD_DIS, camsv->base + CAMSV_TG_PATH_CFG);
	writel(v & ~CAMSV_TG_PATH_CFG_DB_LOAD_DIS, camsv->base + CAMSV_TG_PATH_CFG);
}

static void mtk_camsv_smi_configure(struct mtk_camsv *camsv)
{
	u32 v;
	int i;

	/* Dissolve larb13 sleep protect. */
	v = readl(camsv->larb + LARB_SLP_CON);
	if (v & BIT(0)) {
		writel(v & ~BIT(0), camsv->larb + LARB_SLP_CON);
		for (i = 0; i < 500; i++) {
			if (!(readl(camsv->larb + LARB_SLP_CON) & BIT(16)))
				break;
			udelay(100);
		}
	}

	v = readl(camsv->larb + LARB_CMD_THRT_CON);
	v &= ~(0xf << 4);
	v |= (5 << 4);
	writel(v, camsv->larb + LARB_CMD_THRT_CON);
	writel(1, camsv->larb + LARB_SW_FLAG);

	for (i = 0; i < ARRAY_SIZE(mt6853_larb13_ostdl); i++)
		writel(mt6853_larb13_ostdl[i],
		       camsv->larb + LARB_OSTDL_PORT + i * 4);

	/* Physical address mode: clear F_MMU_EN on every larb13 port and
	 * match the vendor m4u domain (2) in NON_SEC_CON[8:4]. */
	for (i = 0; i < LARB_NONSEC_PORTS; i++) {
		u32 m = readl(camsv->larb + LARB_NONSEC_CON + i * 4);

		m &= ~BIT(0);
		m &= ~(0x1f << 4);
		m |= (2 << 4);
		writel(m, camsv->larb + LARB_NONSEC_CON + i * 4);
	}

	mtk_camsv_write_table(camsv->seninf + SENINF_SMI_SUBCOM,
			      mt6853_smi_subcom_replay,
			      ARRAY_SIZE(mt6853_smi_subcom_replay));
}

/*
 * The SENINF / CSI-2 PHY replay tables are vendor snapshots taken with a
 * single sensor streaming, so each table also carries idle values for the
 * *other* camera paths.  Writing those over a live stream corrupts it:
 * starting a CAMSV camera while the ISP5 camera streams drops the front
 * to ~32 fps and raises SENINF TG_FRM errors.  Replay only the entries
 * that belong to the path being started.
 *
 *   imx355 (ISP5 CAM_A): seninf3 (0x2000), CSI-2 port 0 (0xd00), cam mux 0,
 *                        PHY 0x4000..0x7fff
 *   ov16a10 (ISP5/CAMSV):seninf5 (0x4000), CSI-2 port 1 (0x1d00),
 *                        cam mux 5, PHY 0x8000..0xbfff
 *   gc02m1b (CAMSV3):    seninf1 (0x0000), CSI-2 port 0 (0xd00),
 *                        vendor cam mux 0 -> routed to cam mux 5, PHY 0x0000..0x3fff
 *   gc02k0  (CAMSV3):    seninf2 (0x1000), CSI-2 port 0 (0xd00),
 *                        vendor cam mux 0 -> routed to cam mux 5, PHY 0x0000..0x3fff
 *
 * 0x0010 (SENINF_TOP_MUX_CTRL_0), 0x0404 (CAM_MUX_SRC_SEL) and 0x0410
 * (CAM_MUX_EN) are shared by all paths and are written field-wise.
 */
enum mtk_camsv_path {
	MTK_CAMSV_PATH_IMX355 = 0,
	MTK_CAMSV_PATH_OV16A10,
	MTK_CAMSV_PATH_GC02M1B,
	MTK_CAMSV_PATH_GC02K0,
};

static int mtk_camsv_path_of(const char *name)
{
	if (strstr(name, "gc02m1b"))
		return MTK_CAMSV_PATH_GC02M1B;
	if (strstr(name, "gc02k0"))
		return MTK_CAMSV_PATH_GC02K0;
	if (strstr(name, "ov16a10"))
		return MTK_CAMSV_PATH_OV16A10;
	return MTK_CAMSV_PATH_IMX355;
}

static const char *mtk_camsv_path_name(int path)
{
	switch (path) {
	case MTK_CAMSV_PATH_OV16A10:
		return "ov16a10";
	case MTK_CAMSV_PATH_GC02M1B:
		return "gc02m1b";
	case MTK_CAMSV_PATH_GC02K0:
		return "gc02k0";
	default:
		return "imx355";
	}
}

static bool mtk_camsv_is_gc02(int path)
{
	return path == MTK_CAMSV_PATH_GC02M1B ||
	       path == MTK_CAMSV_PATH_GC02K0;
}

/* SENINF instance block offset of the streaming sensor. */
static u32 mtk_camsv_seninf_off(int path)
{
	switch (path) {
	case MTK_CAMSV_PATH_OV16A10:
		return 0x4000;	/* seninf5 */
	case MTK_CAMSV_PATH_GC02M1B:
		return 0x0000;	/* seninf1 */
	case MTK_CAMSV_PATH_GC02K0:
		return 0x1000;	/* seninf2 */
	default:
		return SENINF3_OFF;	/* seninf3 */
	}
}

static bool mtk_camsv_seninf_skip(u32 off, int path)
{
	if (off == 0x0010 || off == 0x0404 || off == 0x0410)
		return true;

	if (mtk_camsv_is_gc02(path)) {
		/* gc02 snapshots carry default values for every SENINF
		 * block; keep the 1-lane blocks (0x0000/0x1000 + the
		 * shared top) and drop the 4-lane ISP/CAMSV blocks. */
		return off >= 0x2000 && off < 0x8000;
	}

	if (path == MTK_CAMSV_PATH_OV16A10) {
		switch (off) {
		case 0x0064:	/* front path top-setting */
		case 0x0420:	/* cam mux 0 VC/DT */
		case 0x0504:	/* cam mux 0 check size */
		case 0x0508:
		case 0x0d20:	/* front CSI-2 port 0 */
		case 0x0d28:
		case 0x0d30:
		case 0x0d40:
		case 0x0da4:
			return true;
		}
		return off >= 0x2000 && off < 0x3000;	/* seninf3 (front) */
	}

	/* imx355 front */
	switch (off) {
	case 0x0068:	/* rear path top-setting */
	case 0x0434:	/* cam mux 5 VC/DT */
	case 0x0554:	/* cam mux 5 check size */
	case 0x0558:
		return true;
	}
	if (off >= 0x1d00 && off < 0x1e00)	/* rear CSI-2 port 1 */
		return true;
	return off >= 0x4000 && off < 0x5000;	/* seninf5 (rear) */
}

static bool mtk_camsv_phy_skip(u32 off, int path)
{
	/* The 4-lane ports are 0x4000 (front) and 0x8000 (rear OV16A10);
	 * both gc02 sensors use the 1-lane PHY at 0x0000..0x3fff. */
	if (mtk_camsv_is_gc02(path))
		return off >= 0x4000;
	if (path == MTK_CAMSV_PATH_OV16A10)
		return off >= 0x4000 && off < 0x8000;
	return off >= 0x8000 && off < 0xc000;
}

static void mtk_camsv_write_table_skip(void __iomem *base,
				       const struct mtk_camsv_reg *t, size_t n,
				       bool (*skip)(u32 off, int path),
				       int path)
{
	size_t i;

	for (i = 0; i < n; i++)
		if (!skip(t[i].off, path))
			writel(t[i].val, base + t[i].off);
}

static void mtk_camsv_replay(struct mtk_camsv *camsv, int path)
{
	switch (path) {
	case MTK_CAMSV_PATH_OV16A10:
		mtk_camsv_write_table_skip(camsv->seninf,
					   mt6853_seninf_rear_replay,
					   ARRAY_SIZE(mt6853_seninf_rear_replay),
					   mtk_camsv_seninf_skip, path);
		mtk_camsv_write_table_skip(camsv->phy,
					   mt6853_phy_rear_replay,
					   ARRAY_SIZE(mt6853_phy_rear_replay),
					   mtk_camsv_phy_skip, path);
		break;
	case MTK_CAMSV_PATH_GC02M1B:
		mtk_camsv_write_table_skip(camsv->seninf,
					   mt6853_seninf_gc02m1b_replay,
					   ARRAY_SIZE(mt6853_seninf_gc02m1b_replay),
					   mtk_camsv_seninf_skip, path);
		mtk_camsv_write_table_skip(camsv->phy,
					   mt6853_phy_gc02m1b_replay,
					   ARRAY_SIZE(mt6853_phy_gc02m1b_replay),
					   mtk_camsv_phy_skip, path);
		break;
	case MTK_CAMSV_PATH_GC02K0:
		mtk_camsv_write_table_skip(camsv->seninf,
					   mt6853_seninf_gc02k0_replay,
					   ARRAY_SIZE(mt6853_seninf_gc02k0_replay),
					   mtk_camsv_seninf_skip, path);
		mtk_camsv_write_table_skip(camsv->phy,
					   mt6853_phy_gc02k0_replay,
					   ARRAY_SIZE(mt6853_phy_gc02k0_replay),
					   mtk_camsv_phy_skip, path);
		break;
	default:
		mtk_camsv_write_table_skip(camsv->seninf,
					   mt6853_seninf_front_replay,
					   ARRAY_SIZE(mt6853_seninf_front_replay),
					   mtk_camsv_seninf_skip, path);
		mtk_camsv_write_table_skip(camsv->phy,
					   mt6853_phy_front_replay,
					   ARRAY_SIZE(mt6853_phy_front_replay),
					   mtk_camsv_phy_skip, path);
		break;
	}
}

/*
 * Vendor SeninfDrvImp::reset() pulses the CSI-2 controller soft reset
 * (CSI2_CTRL bit 4) and the SENINF mux 0 software reset (MUX_CTRL_0
 * bit 2) before every stream start.  The CAMSV path needs the same for
 * the GC02 sensors: only the first GC02 sensor started after boot saw
 * packets, the second one never raised a CSI-2 interrupt until the
 * receiver was reset.
 */
static void mtk_camsv_seninf_sw_reset(struct mtk_camsv *camsv, int path)
{
	u32 soff = mtk_camsv_seninf_off(path);
	u32 v;

	writel(0, camsv->seninf + soff + SENINF_CSI2_EN);

	v = readl(camsv->seninf + soff + SENINF_CSI2_CTRL);
	writel(v | BIT(4), camsv->seninf + soff + SENINF_CSI2_CTRL);
	udelay(1);
	writel(v & ~BIT(4), camsv->seninf + soff + SENINF_CSI2_CTRL);

	/* SENINF mux 0 (shared by the GC02 routes) lives at +0xd00. */
	v = readl(camsv->seninf + 0xd00);
	writel(v | BIT(2), camsv->seninf + 0xd00);
	udelay(1);
	writel(v & ~BIT(2), camsv->seninf + 0xd00);
}

static void mtk_camsv_seninf_start(struct mtk_camsv *camsv, u32 w, u32 h,
				   int path)
{
	u32 size = (h << 16) | w;
	u32 v;

	if (mtk_camsv_is_gc02(path))
		mtk_camsv_seninf_sw_reset(camsv, path);

	mtk_camsv_replay(camsv, path);

	if (path == MTK_CAMSV_PATH_IMX355) {
		/* cam mux 0 check sizes + CSI-2 port 0 geometry (front). */
		writel(size, camsv->seninf + SENINF_MUX0_CHK_SIZE);
		writel(size, camsv->seninf + SENINF_MUX1_CHK_SIZE);
		writel(size, camsv->seninf + 0xd20);
		writel(size, camsv->seninf + 0xd30);
	}

	if (mtk_camsv_is_gc02(path)) {
		/* The vendor route for the 2 MP aux sensors is cam mux 0
		 * -> SENINF mux 0 -> ISP CAM_A; CAMSV3 is fed from cam mux
		 * 5, so point cam mux 5 at SENINF mux 0 and select the
		 * gc02 SENINF instance in SENINF_TOP_MUX_CTRL_0 nibble 0
		 * (gc02m1b -> seninf1 block 0, gc02k0 -> seninf2 block 1).
		 * SENINF mux 0's own registers (0xd00 block) come straight
		 * from the vendor snapshot. */
		u32 blk = path == MTK_CAMSV_PATH_GC02M1B ? 0 : 1;

		v = readl(camsv->seninf + SENINF_TOP_MUX_CTRL_0);
		v = (v & ~0x0000000fU) | blk;
		writel(v, camsv->seninf + SENINF_TOP_MUX_CTRL_0);

		v = readl(camsv->seninf + SENINF_CAM_MUX_SRC_SEL);
		v &= ~0xff00;	/* cam mux 5 source = SENINF mux 0 */
		writel(v, camsv->seninf + SENINF_CAM_MUX_SRC_SEL);

		writel(0x002b0003, camsv->seninf + SENINF_CAM_MUX5_OPT);
		writel(size, camsv->seninf + SENINF_CAM_MUX5_CHK_SIZE);

		/* geometry for the gc02 CSI-2 receiver (1600x1200) */
		writel(size, camsv->seninf + SENINF_MUX0_CHK_SIZE);
		writel(size, camsv->seninf + SENINF_MUX1_CHK_SIZE);
		writel(size, camsv->seninf + 0xd20);
		writel(size, camsv->seninf + 0xd30);

		v = readl(camsv->seninf + SENINF_CAM_MUX_EN);
		v |= BIT(5);	/* enable cam mux 5 (-> CAMSV3) */
		writel(v, camsv->seninf + SENINF_CAM_MUX_EN);
	}

	if (path == MTK_CAMSV_PATH_OV16A10) {
		/* The two camera paths must not share one SENINF mux: the
		 * ISP5 front path uses SENINF mux 0 (seninf3), so the CAMSV3
		 * rear path uses SENINF mux 1 (seninf5), exactly as the
		 * vendor snapshot programs it.  cam mux 5 source = SENINF
		 * mux 1, VC0/DT 0x2b RAW10. */
		v = readl(camsv->seninf + SENINF_CAM_MUX_SRC_SEL);
		v &= ~0xff00;
		v |= 0x0100;
		writel(v, camsv->seninf + SENINF_CAM_MUX_SRC_SEL);

		/* SENINF mux 1 -> seninf5 (block 4) in SENINF_TOP_MUX_CTRL_0;
		 * nibble 0 (SENINF mux 0 -> seninf3) belongs to the front
		 * path and must be preserved. */
		v = readl(camsv->seninf + SENINF_TOP_MUX_CTRL_0);
		v = (v & 0x0000000f) | 0x03020400;
		writel(v, camsv->seninf + SENINF_TOP_MUX_CTRL_0);

		/* SENINF mux 1 source: MIPI_SENSOR group 0 (8), like the
		 * vendor's mux 0 setup.  The snapshot's mux 1 entry carries
		 * 9 (virtual-channel group 1) which is a second-sensor VC
		 * setup and yields no data on this single CSI port. */
		v = readl(camsv->seninf + SENINF_MUX1_CTRL_1);
		v = (v & ~0xfU) | SENINF_MUX1_SRC_MIPI;
		writel(v, camsv->seninf + SENINF_MUX1_CTRL_1);

		writel(0x002b0003, camsv->seninf + SENINF_CAM_MUX5_OPT);
		writel(size, camsv->seninf + SENINF_CAM_MUX5_CHK_SIZE);

		/* Enable cam mux 5 (-> CAMSV3).  Do not touch cam mux 0: it
		 * belongs to the ISP5 CAM_A path (front IMX355). */
		v = readl(camsv->seninf + SENINF_CAM_MUX_EN);
		v |= BIT(5);
		writel(v, camsv->seninf + SENINF_CAM_MUX_EN);
	}
}

static void mtk_camsv_hw_start(struct mtk_camsv *camsv, dma_addr_t dma_addr)
{
	struct v4l2_pix_format *pix = &camsv->pix;
	u32 w = pix->width, h = pix->height, stride = pix->bytesperline;
	size_t i;

	mtk_camsv_smi_configure(camsv);

	/* Replay the vendor CAMSV3 state, patching the geometry and keeping
	 * DB_EN (bit 30) clear so that the shadow bank is committed by
	 * mtk_camsv_dma_db_toggle() below. */
	for (i = 0; i < ARRAY_SIZE(mt6853_camsv_replay); i++) {
		u32 off = mt6853_camsv_replay[i].off;
		u32 val = mt6853_camsv_replay[i].val;

		switch (off) {
		case CAMSV_TG_GRAB_PXL:
			val = w << 16;
			break;
		case CAMSV_TG_GRAB_LIN:
			val = h << 16;
			break;
		case CAMSV_IMGO_XSIZE:
			/* Bytes actually written per line; IMGO_STRIDE below
			 * carries the (16-byte aligned) line-to-line distance.
			 * For widths that are not a multiple of 8 these differ,
			 * and XSIZE must be the real payload size or the DMA
			 * never completes a line. */
			val = w * 2 - 1;
			break;
		case CAMSV_IMGO_STRIDE:
			val = (val & 0xffff0000) | (stride & 0xffff);
			break;
		case CAMSV_MODULE_EN:
			val &= ~CAMSV_MODULE_EN_DB_EN;
			/* Unpacked RAW10: take the TGB path instead of the PAK
			 * packer (PAK_EN=0, PAK_SEL=1).  The isp6s camsv
			 * driver programs module_en_pak 0x4 for packed and
			 * 0x8 for unpacked output. */
			val &= ~BIT(2);
			val |= BIT(3);
			break;
		case CAMSV_PAK:
			/* PAK_MODE: packed 0x49 -> unpacked 0x41
			 * (isp6s: 0x29 -> 0x21, i.e. clear bit 3). */
			val &= ~BIT(3);
			break;
		case CAMSV_PAK_CON:
			/* no PAK bit packing / input bit depth for the
			 * unpacked path (isp6s: 0xe0000 -> 0x0). */
			val = 0;
			break;
		}
		writel(val, camsv->base + off);
	}

	writel(h - 1, camsv->base + CAMSV_IMGO_YSIZE);
	writel(lower_32_bits(dma_addr), camsv->base + CAMSV_IMGO_BASE_ADDR);
	writel(lower_32_bits(dma_addr), camsv->base + CAMSV_IMGO_FH_BASE_ADDR);

	writel(0xffffffff, camsv->base + CAMSV_INT_STATUS);
	udelay(2000);

	mtk_camsv_dma_db_toggle(camsv);
	writel(0xffffffff, camsv->base + CAMSV_INT_STATUS);
}

static void mtk_camsv_dump(struct mtk_camsv *camsv, const char *tag)
{
	if (!mtk_camsv_debug)
		return;

	dev_info(camsv->dev,
		 "%s: CAMSV INT_ST=0x%08x INT_EN=0x%08x MOD_EN=0x%08x SEN_MODE=0x%08x VF_CON=0x%08x FRMSIZE=0x%08x INTER=0x%08x\n",
		 tag,
		 readl(camsv->base + CAMSV_INT_STATUS),
		 readl(camsv->base + CAMSV_INT_EN),
		 readl(camsv->base + CAMSV_MODULE_EN),
		 readl(camsv->base + CAMSV_TG_SEN_MODE),
		 readl(camsv->base + CAMSV_TG_VF_CON),
		 readl(camsv->base + CAMSV_TG_FRMSIZE_ST),
		 readl(camsv->base + CAMSV_TG_INTER_ST));
	dev_info(camsv->dev,
		 "%s: CAMSV BASE=0x%08x XSIZE=0x%x YSIZE=0x%x STRIDE=0x%x FBC1=0x%08x FBC2=0x%08x FBC=0x%x ERR=0x%08x\n",
		 tag,
		 readl(camsv->base + CAMSV_IMGO_BASE_ADDR),
		 readl(camsv->base + CAMSV_IMGO_XSIZE),
		 readl(camsv->base + CAMSV_IMGO_YSIZE),
		 readl(camsv->base + CAMSV_IMGO_STRIDE),
		 readl(camsv->base + CAMSV_FBC_IMGO_CTL1),
		 readl(camsv->base + 0xa04),
		 readl(camsv->base + CAMSV_IMGO_FBC),
		 readl(camsv->base + 0x760));
	dev_info(camsv->dev,
		 "%s: SENINF mux_src=0x%08x mux_en=0x%08x opt5=0x%08x size5=0x%08x sz0=0x%08x sz1=0x%08x\n",
		 tag,
		 readl(camsv->seninf + SENINF_CAM_MUX_SRC_SEL),
		 readl(camsv->seninf + SENINF_CAM_MUX_EN),
		 readl(camsv->seninf + SENINF_CAM_MUX5_OPT),
		 readl(camsv->seninf + SENINF_CAM_MUX5_CHK_SIZE),
		 readl(camsv->seninf + SENINF_MUX0_CHK_SIZE),
		 readl(camsv->seninf + SENINF_MUX1_CHK_SIZE));
	dev_info(camsv->dev,
		 "%s: SENINF3 ctrl=0x%08x csi2_ctrl=0x%08x csi2_en=0x%08x irq=0x%08x pkt=0x%08x\n",
		 tag,
		 readl(camsv->seninf + SENINF3_OFF + 0x200),
		 readl(camsv->seninf + SENINF3_OFF + 0x210),
		 readl(camsv->seninf + SENINF3_OFF + SENINF_CSI2_EN),
		 readl(camsv->seninf + SENINF3_OFF + SENINF_CSI2_IRQ_ST),
		 readl(camsv->seninf + SENINF3_OFF + SENINF_CSI2_PKT_CNT));
}

/* ---------------------------------------------------------------------- */
/* vb2                                                                    */
/* ---------------------------------------------------------------------- */

static int mtk_camsv_queue_setup(struct vb2_queue *q,
				 unsigned int *num_buffers,
				 unsigned int *num_planes,
				 unsigned int sizes[],
				 struct device *alloc_devs[])
{
	struct mtk_camsv *camsv = vb2_get_drv_priv(q);

	if (*num_planes) {
		if (*num_planes != 1 || sizes[0] < camsv->pix.sizeimage)
			return -EINVAL;
		return 0;
	}

	*num_planes = 1;
	sizes[0] = camsv->pix.sizeimage;
	alloc_devs[0] = camsv->dev;

	return 0;
}

static int mtk_camsv_buf_prepare(struct vb2_buffer *vb)
{
	struct mtk_camsv *camsv = vb2_get_drv_priv(vb->vb2_queue);

	if (vb2_plane_size(vb, 0) < camsv->pix.sizeimage)
		return -EINVAL;

	vb2_set_plane_payload(vb, 0, camsv->pix.sizeimage);

	return 0;
}

static void mtk_camsv_buf_queue(struct vb2_buffer *vb)
{
	struct mtk_camsv *camsv = vb2_get_drv_priv(vb->vb2_queue);
	struct mtk_camsv_buffer *buf =
		container_of(vb, struct mtk_camsv_buffer, vbuf.vb2_buf);
	unsigned long flags;

	spin_lock_irqsave(&camsv->buflock, flags);
	list_add_tail(&buf->list, &camsv->buffers);
	spin_unlock_irqrestore(&camsv->buflock, flags);

	if (mtk_camsv_debug)
		dev_info(camsv->dev, "qbuf idx=%u dma=0x%08llx\n",
			 vb->index,
			 (unsigned long long)vb2_dma_contig_plane_dma_addr(vb, 0));
}

static void mtk_camsv_return_buffers(struct mtk_camsv *camsv,
				     enum vb2_buffer_state state)
{
	struct mtk_camsv_buffer *buf, *tmp;
	unsigned long flags;
	LIST_HEAD(done);

	spin_lock_irqsave(&camsv->buflock, flags);
	if (camsv->active) {
		list_add_tail(&camsv->active->list, &done);
		camsv->active = NULL;
	}
	if (camsv->done_pending) {
		list_add_tail(&camsv->done_pending->list, &done);
		camsv->done_pending = NULL;
	}
	list_for_each_entry_safe(buf, tmp, &camsv->buffers, list) {
		list_del(&buf->list);
		list_add_tail(&buf->list, &done);
	}
	spin_unlock_irqrestore(&camsv->buflock, flags);

	list_for_each_entry_safe(buf, tmp, &done, list) {
		list_del(&buf->list);
		vb2_buffer_done(&buf->vbuf.vb2_buf, state);
	}
}

/* The sensor to stream is the one whose media link to our sink pad is
 * enabled: libcamera enables exactly one sensor link and toggles them when
 * switching cameras. */
static struct v4l2_subdev *mtk_camsv_active_sensor(struct mtk_camsv *camsv,
						   unsigned int *enabled)
{
	struct media_link *link;
	struct v4l2_subdev *first = NULL;

	*enabled = 0;

	list_for_each_entry(link, &camsv->vdev.entity.links, list) {
		struct media_pad *remote = link->source;

		if (!(link->flags & MEDIA_LNK_FL_ENABLED))
			continue;
		if (!remote || remote->entity == &camsv->vdev.entity)
			continue;
		if (remote->entity->function != MEDIA_ENT_F_CAM_SENSOR)
			continue;
		if (!first)
			first = media_entity_to_v4l2_subdev(remote->entity);
		(*enabled)++;
	}

	return first;
}

static int mtk_camsv_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct mtk_camsv *camsv = vb2_get_drv_priv(q);
	struct v4l2_subdev_state *sd_state;
	struct v4l2_subdev_format fmt = {
		.which = V4L2_SUBDEV_FORMAT_ACTIVE,
		.pad = 0,
	};
	dma_addr_t addr;
	unsigned long flags;
	u32 pkt;
	int ret;

	{
		unsigned int enabled;
		struct v4l2_subdev *pick =
			mtk_camsv_active_sensor(camsv, &enabled);
		int k;

		/*
		 * A single enabled link is an explicit userspace choice
		 * (libcamera toggles one sensor link at a time).  Multiple
		 * enabled links are the boot default or a direct V4L2 test:
		 * in that case honour sensor_name instead of always using
		 * the first link.
		 */
		if (enabled != 1 && sensor_name && *sensor_name) {
			for (k = 0; k < camsv->nsensors; k++) {
				if (strstr(camsv->sensors[k]->name, sensor_name)) {
					pick = camsv->sensors[k];
					break;
				}
			}
		}
		if (!pick && camsv->nsensors)
			pick = camsv->sensors[0];
		if (!pick) {
			dev_err(camsv->dev, "no sensor bound\n");
			ret = -ENODEV;
			goto err_buffers;
		}
		camsv->sensor = pick;
		camsv->path = mtk_camsv_path_of(pick->name);
		if (force_path && *force_path) {
			if (!strcmp(force_path, "gc02m1b"))
				camsv->path = MTK_CAMSV_PATH_GC02M1B;
			else if (!strcmp(force_path, "gc02k0"))
				camsv->path = MTK_CAMSV_PATH_GC02K0;
			else if (!strcmp(force_path, "ov16a10"))
				camsv->path = MTK_CAMSV_PATH_OV16A10;
			else if (!strcmp(force_path, "imx355"))
				camsv->path = MTK_CAMSV_PATH_IMX355;
		}
		dev_info(camsv->dev, "using sensor %s (path=%s)\n", pick->name,
			 mtk_camsv_path_name(camsv->path));
	}

	dev_info(camsv->dev, "runtime PM before start: %s\n",
		 pm_runtime_status_suspended(camsv->dev) ? "suspended" : "active");

	ret = pm_runtime_resume_and_get(camsv->dev);
	if (ret)
		goto err_buffers;

	dev_info(camsv->dev, "runtime PM after resume: %s\n",
		 pm_runtime_status_suspended(camsv->dev) ? "suspended" : "active");

	ret = clk_bulk_prepare_enable(ARRAY_SIZE(camsv->clks), camsv->clks);
	if (ret)
		goto err_pm;

	/* Ask the sensor for the matching format, then start it. */
	fmt.format.width = camsv->pix.width;
	fmt.format.height = camsv->pix.height;
	fmt.format.code = mtk_camsv_fmt_mbus_code(camsv->pix.pixelformat);
	sd_state = v4l2_subdev_lock_and_get_active_state(camsv->sensor);
	ret = v4l2_subdev_call(camsv->sensor, pad, set_fmt, sd_state, &fmt);
	v4l2_subdev_unlock_state(sd_state);
	if (ret) {
		dev_err(camsv->dev, "failed to set sensor format: %d\n", ret);
		goto err_clk;
	}
	dev_info(camsv->dev, "sensor format %ux%u code 0x%x\n",
		 fmt.format.width, fmt.format.height, fmt.format.code);

	mtk_camsv_seninf_start(camsv, camsv->pix.width, camsv->pix.height,
			       camsv->path);

	ret = v4l2_subdev_call(camsv->sensor, video, s_stream, 1);
	if (ret) {
		dev_err(camsv->dev, "failed to start sensor: %d\n", ret);
		goto err_clk;
	}
	msleep(20);
	{
		u32 soff = mtk_camsv_seninf_off(camsv->path);

		pkt = readl(camsv->seninf + soff + SENINF_CSI2_PKT_CNT);
		dev_info(camsv->dev,
			 "seninf@0x%x csi2 pktcnt=0x%08x irq=0x%08x\n",
			 soff, pkt,
			 readl(camsv->seninf + soff + SENINF_CSI2_IRQ_ST));
	}

	spin_lock_irqsave(&camsv->buflock, flags);
	{
		struct mtk_camsv_buffer *first =
			list_first_entry_or_null(&camsv->buffers,
						 struct mtk_camsv_buffer, list);

		if (first) {
			list_del(&first->list);
			camsv->active = first;
		}
		camsv->done_pending = NULL;
	}
	spin_unlock_irqrestore(&camsv->buflock, flags);

	addr = camsv->active ?
	       vb2_dma_contig_plane_dma_addr(&camsv->active->vbuf.vb2_buf, 0) :
	       camsv->drop_dma;

	camsv->sequence = 0;
	camsv->streaming = true;

	mtk_camsv_hw_start(camsv, addr);

	/* The vendor snapshot leaves the IMGO error interrupts enabled.  A
	 * pending IMGO_ERR bit storms the IRQ line and locks the box out, so
	 * keep those two masked; the capture path itself logs no errors. */
	{
		u32 ie = readl(camsv->base + CAMSV_INT_EN);

		writel(ie & ~(CAMSV_INT_IMGO_ERR | CAMSV_INT_IMGO_OVERRUN),
		       camsv->base + CAMSV_INT_EN);
	}
	/* Leave the register shadow bank disabled while streaming.  With
	 * DB_EN=1 a write to IMGO_BASE_ADDR only reaches the shadow copy and
	 * is committed later by a DB_LOAD event (DB_LOAD_SRC=0 -> P1_DONE),
	 * which does not line up with the per-frame buffer switch: measured
	 * on 2026-12-17, buffer 0 got every frame and buffers 1..3 stayed
	 * zero.  With DB_EN=0 the PASS1_DON base write is direct and the
	 * 4-buffer ring fills correctly (60/60 frames, 3 streamon cycles). */
	{
		u32 v = readl(camsv->base + CAMSV_MODULE_EN);

		writel(v & ~CAMSV_MODULE_EN_DB_EN,
		       camsv->base + CAMSV_MODULE_EN);
	}
	enable_irq(camsv->irq);

	mtk_camsv_dump(camsv, "start");
	msleep(100);
	mtk_camsv_dump(camsv, "start+100ms");

	dev_info(camsv->dev, "streaming %ux%u (stride %u) dma=0x%08llx\n",
		 camsv->pix.width, camsv->pix.height, camsv->pix.bytesperline,
		 (unsigned long long)addr);
	return 0;

err_clk:
	clk_bulk_disable_unprepare(ARRAY_SIZE(camsv->clks), camsv->clks);
err_pm:
	pm_runtime_put(camsv->dev);
err_buffers:
	mtk_camsv_return_buffers(camsv, VB2_BUF_STATE_QUEUED);
	return ret;
}

static void mtk_camsv_stop_streaming(struct vb2_queue *q)
{
	struct mtk_camsv *camsv = vb2_get_drv_priv(q);

	disable_irq(camsv->irq);
	camsv->streaming = false;

	if (camsv->sensor)
		v4l2_subdev_call(camsv->sensor, video, s_stream, 0);

	/* Stop the TG and commit the change (shadow bank). */
	writel(0, camsv->base + CAMSV_TG_VF_CON);
	mtk_camsv_dma_db_toggle(camsv);
	writel(0, camsv->base + CAMSV_INT_EN);
	writel(0xffffffff, camsv->base + CAMSV_INT_STATUS);

	mtk_camsv_return_buffers(camsv, VB2_BUF_STATE_ERROR);

	clk_bulk_disable_unprepare(ARRAY_SIZE(camsv->clks), camsv->clks);
	pm_runtime_put(camsv->dev);
}

/* The CAMSV "unpacked" RAW10 path (PAK bypassed) stores each 10-bit sample
 * left-aligned by 4 bits in its 16-bit word (measured on the OV16A10
 * 4608x2992 stream: every word is pixel << 4).  libcamera's Packing::None
 * expects the sample in the low bits, so normalise the finished frame just
 * before userspace dequeues it (buf_finish runs in process context). */
static void mtk_camsv_buf_finish(struct vb2_buffer *vb)
{
	struct mtk_camsv *camsv = vb2_get_drv_priv(vb->vb2_queue);
	u64 *words;
	size_t index, count;

	if (!camsv->streaming || vb->state != VB2_BUF_STATE_DONE ||
	    vb2_get_plane_payload(vb, 0) < camsv->pix.sizeimage)
		return;
	words = vb2_plane_vaddr(vb, 0);
	if (!words)
		return;

	count = camsv->pix.sizeimage / sizeof(*words);
	for (index = 0; index < count; index++)
		words[index] = (words[index] >> 4) & 0x03ff03ff03ff03ffULL;

	/*
	 * The queue uses non-coherent (cached) MMAP buffers; vb2 only syncs
	 * those around queue operations.  The CPU writes above must be
	 * cleaned to RAM before a non-CPU consumer (the EGL/GPU import of the
	 * dma-buf) reads the frame, otherwise the GPU sees stale data (the
	 * 1.8 MB front frames stay in cache and came out corrupted).
	 */
	dma_sync_single_for_device(camsv->dev,
				   vb2_dma_contig_plane_dma_addr(vb, 0),
				   camsv->pix.sizeimage, DMA_FROM_DEVICE);
}

static const struct vb2_ops mtk_camsv_vb2_ops = {
	.queue_setup	= mtk_camsv_queue_setup,
	.buf_prepare	= mtk_camsv_buf_prepare,
	.buf_queue	= mtk_camsv_buf_queue,
	.start_streaming = mtk_camsv_start_streaming,
	.stop_streaming	= mtk_camsv_stop_streaming,
	.buf_finish	= mtk_camsv_buf_finish,
};

/* ---------------------------------------------------------------------- */
/* V4L2 ioctls                                                            */
/* ---------------------------------------------------------------------- */

static int mtk_camsv_querycap(struct file *file, void *fh,
			      struct v4l2_capability *cap)
{
	strscpy(cap->driver, MTK_CAMSV_DRV_NAME, sizeof(cap->driver));
	strscpy(cap->card, "MT6853 CAMSV", sizeof(cap->card));
	strscpy(cap->bus_info, "platform:mtk-camsv", sizeof(cap->bus_info));
	cap->device_caps = V4L2_CAP_VIDEO_CAPTURE | V4L2_CAP_STREAMING |
			   V4L2_CAP_IO_MC;
	cap->capabilities = cap->device_caps | V4L2_CAP_DEVICE_CAPS;

	return 0;
}

static int mtk_camsv_enum_fmt(struct file *file, void *fh,
			      struct v4l2_fmtdesc *f)
{
	unsigned int i, n = 0;

	/* With V4L2_CAP_IO_MC the caller may filter by media bus code (the
	 * libcamera simple pipeline does). */
	for (i = 0; i < ARRAY_SIZE(mtk_camsv_pixfmts); i++) {
		if (f->mbus_code &&
		    mtk_camsv_fmt_mbus_code(mtk_camsv_pixfmts[i]) != f->mbus_code)
			continue;
		if (f->index == n++) {
			f->pixelformat = mtk_camsv_pixfmts[i];
			f->flags = 0;
			return 0;
		}
	}

	return -EINVAL;
}

/* Size list reported to VIDIOC_ENUM_FRAMESIZES.  The hardware itself takes
 * any size inside the sensor's mode; the two entries are the rear (4608x2992)
 * and front (3264x2448) full resolutions.  libcamera only requires the call
 * to succeed and return at least one discrete size. */
static const struct v4l2_frmsize_discrete mtk_camsv_frmsizes[] = {
	{ MTK_CAMSV_MAX_WIDTH, MTK_CAMSV_MAX_HEIGHT },
	{ MTK_CAMSV_DEF_WIDTH, MTK_CAMSV_DEF_HEIGHT },
};

static int mtk_camsv_enum_framesizes(struct file *file, void *fh,
				     struct v4l2_frmsizeenum *fsize)
{
	if (fsize->pixel_format != V4L2_PIX_FMT_SRGGB10 &&
	    fsize->pixel_format != V4L2_PIX_FMT_SBGGR10 &&
	    fsize->pixel_format != V4L2_PIX_FMT_Y10)
		return -EINVAL;
	if (fsize->index >= ARRAY_SIZE(mtk_camsv_frmsizes))
		return -EINVAL;

	fsize->type = V4L2_FRMSIZE_TYPE_DISCRETE;
	fsize->discrete = mtk_camsv_frmsizes[fsize->index];
	return 0;
}

static int mtk_camsv_g_fmt(struct file *file, void *fh,
			   struct v4l2_format *f)
{
	struct mtk_camsv *camsv = video_drvdata(file);

	f->fmt.pix = camsv->pix;

	return 0;
}

static int mtk_camsv_try_fmt(struct file *file, void *fh,
			     struct v4l2_format *f)
{
	mtk_camsv_fill_fmt(&f->fmt.pix);

	return 0;
}

static int mtk_camsv_alloc_drop(struct mtk_camsv *camsv)
{
	size_t size = camsv->pix.sizeimage;

	if (camsv->drop_buf && camsv->drop_size == size)
		return 0;
	if (camsv->drop_buf) {
		dma_free_coherent(camsv->dev, camsv->drop_size, camsv->drop_buf,
				  camsv->drop_dma);
		camsv->drop_buf = NULL;
		camsv->drop_size = 0;
	}
	camsv->drop_buf = dma_alloc_coherent(camsv->dev, size, &camsv->drop_dma,
					     GFP_KERNEL);
	if (!camsv->drop_buf) {
		dev_err(camsv->dev, "failed to allocate %zu byte drop buffer\n",
			size);
		return -ENOMEM;
	}
	camsv->drop_size = size;
	return 0;
}

static int mtk_camsv_s_fmt(struct file *file, void *fh,
			   struct v4l2_format *f)
{
	struct mtk_camsv *camsv = video_drvdata(file);
	int ret;

	if (vb2_is_busy(&camsv->queue))
		return -EBUSY;

	mtk_camsv_fill_fmt(&f->fmt.pix);
	camsv->pix = f->fmt.pix;

	ret = mtk_camsv_alloc_drop(camsv);
	if (ret)
		return ret;

	return 0;
}

static int mtk_camsv_reqbufs(struct file *file, void *priv,
			     struct v4l2_requestbuffers *req)
{
	if (req->memory == V4L2_MEMORY_MMAP)
		req->flags |= V4L2_MEMORY_FLAG_NON_COHERENT;
	return vb2_ioctl_reqbufs(file, priv, req);
}

static int mtk_camsv_create_bufs(struct file *file, void *priv,
				 struct v4l2_create_buffers *create)
{
	if (create->memory == V4L2_MEMORY_MMAP)
		create->flags |= V4L2_MEMORY_FLAG_NON_COHERENT;
	return vb2_ioctl_create_bufs(file, priv, create);
}

static const struct v4l2_ioctl_ops mtk_camsv_ioctl_ops = {
	.vidioc_querycap	= mtk_camsv_querycap,
	.vidioc_enum_fmt_vid_cap = mtk_camsv_enum_fmt,
	.vidioc_enum_framesizes	= mtk_camsv_enum_framesizes,
	.vidioc_g_fmt_vid_cap	= mtk_camsv_g_fmt,
	.vidioc_try_fmt_vid_cap	= mtk_camsv_try_fmt,
	.vidioc_s_fmt_vid_cap	= mtk_camsv_s_fmt,
	.vidioc_reqbufs		= mtk_camsv_reqbufs,
	.vidioc_querybuf	= vb2_ioctl_querybuf,
	.vidioc_qbuf		= vb2_ioctl_qbuf,
	.vidioc_expbuf		= vb2_ioctl_expbuf,
	.vidioc_dqbuf		= vb2_ioctl_dqbuf,
	.vidioc_create_bufs	= mtk_camsv_create_bufs,
	.vidioc_prepare_buf	= vb2_ioctl_prepare_buf,
	.vidioc_streamon	= vb2_ioctl_streamon,
	.vidioc_streamoff	= vb2_ioctl_streamoff,
};

static const struct v4l2_file_operations mtk_camsv_fops = {
	.owner		= THIS_MODULE,
	.open		= v4l2_fh_open,
	.release	= vb2_fop_release,
	.poll		= vb2_fop_poll,
	.mmap		= vb2_fop_mmap,
	.unlocked_ioctl = video_ioctl2,
};

/* ---------------------------------------------------------------------- */
/* IRQ                                                                    */
/* ---------------------------------------------------------------------- */

/* SW_PASS1_DON: the buffer the DMA wrote during the past frame period is
 * now fully landed; complete it.  The base address written at PASS1_DON
 * only starts a write that finishes at the *next* PASS1_DON (measured:
 * a buffer handed back at event N is still filling until ~N+33 ms), so
 * completion lags the assignment by one event period. */
static void mtk_camsv_frame_done(struct mtk_camsv *camsv)
{
	struct mtk_camsv_buffer *done;

	spin_lock(&camsv->buflock);
	done = camsv->done_pending;
	camsv->done_pending = camsv->active;
	camsv->active = NULL;
	spin_unlock(&camsv->buflock);

	if (mtk_camsv_debug) {
		dev_info(camsv->dev, "frame_done: done=%d pending=%d\n",
			 done ? done->vbuf.vb2_buf.index : -1,
			 camsv->done_pending ?
			 camsv->done_pending->vbuf.vb2_buf.index : -1);
		if (done) {
			u8 *v = vb2_plane_vaddr(&done->vbuf.vb2_buf, 0);
			u64 sum = 0;
			int i, nz = 0;

			if (v) {
				for (i = 0; i < 65536; i += 64) {
					sum += v[i];
					nz += !!v[i];
				}
			}
			dev_info(camsv->dev,
				 "frame_done: idx=%d dma=0x%08llx v=%px nz=%d sum=%llu\n",
				 done->vbuf.vb2_buf.index,
				 (unsigned long long)vb2_dma_contig_plane_dma_addr(&done->vbuf.vb2_buf, 0),
				 v, nz, sum);
		}
	}

	if (done) {
		struct vb2_v4l2_buffer *vbuf = &done->vbuf;

		vbuf->vb2_buf.planes[0].bytesused = camsv->pix.sizeimage;
		vbuf->vb2_buf.timestamp = ktime_get_ns();
		vbuf->sequence = camsv->sequence++;
		vbuf->field = V4L2_FIELD_NONE;
		vb2_buffer_done(&vbuf->vb2_buf, VB2_BUF_STATE_DONE);
	}
}

/* PASS1_DON: frame boundary; hand the next queued buffer to the DMA.
 * Same sequence as the mainline isp6s camsv driver
 * (mtk_camsv_update_buffers_add): the base address write alone is not
 * enough on mt6853, the FBC enqueue write (IMGO_FBC=0x11) is what makes
 * the hardware pick up the new base on the next frame. */
static void mtk_camsv_enqueue_next(struct mtk_camsv *camsv)
{
	struct mtk_camsv_buffer *next = NULL;
	dma_addr_t addr;

	spin_lock(&camsv->buflock);
	if (camsv->active) {
		/* buffer from the previous PASS1_DON is still in flight */
		spin_unlock(&camsv->buflock);
		return;
	}
	next = list_first_entry_or_null(&camsv->buffers,
					struct mtk_camsv_buffer, list);
	if (next) {
		list_del(&next->list);
		camsv->active = next;
	}
	addr = next ?
	       vb2_dma_contig_plane_dma_addr(&next->vbuf.vb2_buf, 0) :
	       camsv->drop_dma;
	spin_unlock(&camsv->buflock);

	if (mtk_camsv_debug)
		dev_info(camsv->dev,
			 "enqueue: next=%d addr=0x%08llx base_read=0x%08x fbc2=0x%08x\n",
			 next ? next->vbuf.vb2_buf.index : -1,
			 (unsigned long long)addr,
			 readl(camsv->base + CAMSV_IMGO_BASE_ADDR),
			 readl(camsv->base + 0xa04));

	writel(lower_32_bits(addr), camsv->base + CAMSV_IMGO_BASE_ADDR);
	writel(lower_32_bits(addr), camsv->base + CAMSV_IMGO_FH_BASE_ADDR);
	writel(0x11, camsv->base + CAMSV_IMGO_FBC);
}

static irqreturn_t mtk_camsv_irq(int irq, void *private)
{
	struct mtk_camsv *camsv = private;
	u32 status = readl(camsv->base + CAMSV_INT_STATUS);

	if (!status)
		return IRQ_NONE;

	writel(status, camsv->base + CAMSV_INT_STATUS);

	if (mtk_camsv_debug)
		dev_info(camsv->dev, "irq status 0x%08x\n", status);

	if (status & CAMSV_INT_ERR_MASK)
		dev_err_ratelimited(camsv->dev,
				    "error status 0x%08x (frmsize 0x%08x)\n",
				    status,
				    readl(camsv->base + CAMSV_TG_FRMSIZE_ST));

	if (status & CAMSV_INT_SW_PASS1_DON)
		mtk_camsv_frame_done(camsv);
	if (status & CAMSV_INT_PASS1_DON)
		mtk_camsv_enqueue_next(camsv);

	return IRQ_HANDLED;
}

/* ---------------------------------------------------------------------- */
/* async / probe                                                          */
/* ---------------------------------------------------------------------- */

static int mtk_camsv_notifier_bound(struct v4l2_async_notifier *notifier,
				    struct v4l2_subdev *sd,
				    struct v4l2_async_connection *asc)
{
	struct mtk_camsv *camsv =
		container_of(notifier, struct mtk_camsv, notifier);
	int ret;

	/* VCM / lens subdev (MEDIA_ENT_F_LENS): not a sensor, just give it a
	 * devnode so userspace can drive V4L2_CID_FOCUS_ABSOLUTE. */
	if (sd->entity.function == MEDIA_ENT_F_LENS) {
		dev_info(camsv->dev, "bound lens %s\n", sd->name);
		if (sd->flags & V4L2_SUBDEV_FL_HAS_DEVNODE) {
			ret = v4l2_device_register_subdev_nodes(&camsv->v4l2_dev);
			if (ret)
				dev_warn(camsv->dev,
					 "failed to register subdev nodes: %d\n", ret);
		}
		return 0;
	}

	if (camsv->nsensors < ARRAY_SIZE(camsv->sensors))
		camsv->sensors[camsv->nsensors++] = sd;
	if (!camsv->sensor)
		camsv->sensor = sd;
	dev_info(camsv->dev, "bound sensor %s\n", sd->name);

	/* Link the sensor's source pad to our video entity's sink pad.  The
	 * link is enabled by default and left toggleable so that userspace
	 * (libcamera) can pick the active sensor.  A media link may not cross
	 * media devices: if the entity was moved into another graph (the
	 * mtk-isp5 driver takes the sensor over when it binds), skip it. */
	if (sd->entity.graph_obj.mdev == &camsv->mdev) {
		ret = media_create_pad_link(&sd->entity, 0, &camsv->vdev.entity,
					    0, MEDIA_LNK_FL_ENABLED);
		if (ret)
			dev_warn(camsv->dev, "failed to link %s: %d\n",
				 sd->name, ret);
	} else {
		dev_info(camsv->dev,
			 "%s: entity is not in the CAMSV media device, not linking\n",
			 sd->name);
	}

	/* Expose the sensor subdev (/dev/v4l-subdevN) so that userspace can
	 * program the sensor controls (exposure, analogue gain, ...). */
	if (sd->flags & V4L2_SUBDEV_FL_HAS_DEVNODE) {
		ret = v4l2_device_register_subdev_nodes(&camsv->v4l2_dev);
		if (ret)
			dev_warn(camsv->dev,
				 "failed to register subdev nodes: %d\n", ret);
	}

	return 0;
}

static const struct v4l2_async_notifier_operations mtk_camsv_notifier_ops = {
	.bound = mtk_camsv_notifier_bound,
};

static const struct media_device_ops mtk_camsv_media_ops = {
	.link_notify = v4l2_pipeline_link_notify,
};

static int mtk_camsv_probe(struct platform_device *pdev)
{
	static const struct clk_bulk_data clks[] = {
		{ .id = "camsv" },
		{ .id = "cam" },
		{ .id = "camtg" },
		{ .id = "seninf" },
		{ .id = "larb" },
		{ .id = "gals" },
	};
	struct device *dev = &pdev->dev;
	struct device_node *ep;
	struct mtk_camsv *camsv;
	struct vb2_queue *q;
	struct v4l2_async_connection *asc;
	int neps = 0;
	int ret;

	camsv = devm_kzalloc(dev, sizeof(*camsv), GFP_KERNEL);
	if (!camsv)
		return -ENOMEM;

	camsv->dev = dev;
	camsv->base = devm_platform_ioremap_resource_byname(pdev, "camsv");
	if (IS_ERR(camsv->base))
		return dev_err_probe(dev, PTR_ERR(camsv->base),
				     "failed to map camsv registers\n");
	camsv->seninf = devm_platform_ioremap_resource_byname(pdev, "seninf");
	if (IS_ERR(camsv->seninf))
		return dev_err_probe(dev, PTR_ERR(camsv->seninf),
				     "failed to map seninf registers\n");
	camsv->phy = devm_platform_ioremap_resource_byname(pdev, "csi-phy");
	if (IS_ERR(camsv->phy))
		return dev_err_probe(dev, PTR_ERR(camsv->phy),
				     "failed to map csi-phy registers\n");
	camsv->larb = devm_platform_ioremap_resource_byname(pdev, "larb13");
	if (IS_ERR(camsv->larb))
		return dev_err_probe(dev, PTR_ERR(camsv->larb),
				     "failed to map larb13 registers\n");

	memcpy(camsv->clks, clks, sizeof(clks));
	ret = devm_clk_bulk_get(dev, ARRAY_SIZE(camsv->clks), camsv->clks);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get clocks\n");

	camsv->irq = platform_get_irq(pdev, 0);
	if (camsv->irq < 0)
		return camsv->irq;

	ret = devm_request_irq(dev, camsv->irq, mtk_camsv_irq, IRQF_NO_AUTOEN,
			       dev_name(dev), camsv);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request irq\n");

	platform_set_drvdata(pdev, camsv);

	/* Use the board's dedicated DMA pool if it has one (camera CMA). */
	ret = devm_of_reserved_mem_device_init(dev);
	if (ret && ret != -ENODEV)
		dev_warn(dev, "reserved memory init failed: %d\n", ret);

	pm_runtime_set_suspended(dev);
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	dev_info(dev, "runtime PM enabled: %s\n",
		 pm_runtime_status_suspended(dev) ? "suspended" : "active");

	camsv->mdev.dev = dev;
	camsv->mdev.ops = &mtk_camsv_media_ops;
	strscpy(camsv->mdev.model, "MT6853 CAMSV", sizeof(camsv->mdev.model));
	media_device_init(&camsv->mdev);
	ret = media_device_register(&camsv->mdev);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to register media device\n");

	camsv->v4l2_dev.mdev = &camsv->mdev;
	ret = v4l2_device_register(dev, &camsv->v4l2_dev);
	if (ret)
		goto err_media;

	mutex_init(&camsv->lock);
	spin_lock_init(&camsv->buflock);
	INIT_LIST_HEAD(&camsv->buffers);
	camsv->pix = mtk_camsv_fmt;

	ret = mtk_camsv_alloc_drop(camsv);
	if (ret)
		goto err_v4l2;

	q = &camsv->queue;
	q->drv_priv = camsv;
	q->type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	q->io_modes = VB2_MMAP | VB2_DMABUF;
	q->allow_cache_hints = 1;
	q->dev = dev;
	q->ops = &mtk_camsv_vb2_ops;
	q->mem_ops = &vb2_dma_contig_memops;
	q->buf_struct_size = sizeof(struct mtk_camsv_buffer);
	q->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
	q->lock = &camsv->lock;
	q->min_queued_buffers = 1;
	ret = vb2_queue_init(q);
	if (ret)
		goto err_drop;

	camsv->pad.flags = MEDIA_PAD_FL_SINK | MEDIA_PAD_FL_MUST_CONNECT;
	ret = media_entity_pads_init(&camsv->vdev.entity, 1, &camsv->pad);
	if (ret)
		goto err_drop;

	strscpy(camsv->vdev.name, MTK_CAMSV_DRV_NAME,
		sizeof(camsv->vdev.name));
	camsv->vdev.v4l2_dev = &camsv->v4l2_dev;
	camsv->vdev.fops = &mtk_camsv_fops;
	camsv->vdev.ioctl_ops = &mtk_camsv_ioctl_ops;
	camsv->vdev.lock = &camsv->lock;
	camsv->vdev.vfl_dir = VFL_DIR_RX;
	camsv->vdev.release = video_device_release_empty;
	camsv->vdev.device_caps = V4L2_CAP_VIDEO_CAPTURE | V4L2_CAP_STREAMING |
				  V4L2_CAP_IO_MC;
	camsv->vdev.queue = q;
	video_set_drvdata(&camsv->vdev, camsv);

	ret = video_register_device(&camsv->vdev, VFL_TYPE_VIDEO, -1);
	if (ret)
		goto err_entity;

	/* Bind the sensor subdev through the OF graph endpoint. */
	v4l2_async_nf_init(&camsv->notifier, &camsv->v4l2_dev);
	camsv->notifier.ops = &mtk_camsv_notifier_ops;

	{
		struct device_node *prev = NULL;

		/* of_graph_get_next_endpoint() drops the reference to prev
		 * (including when it returns NULL), so the loop must not put
		 * the last endpoint again. */
		while ((ep = of_graph_get_next_endpoint(dev->of_node, prev))) {
			neps++;
			asc = v4l2_async_nf_add_fwnode_remote(&camsv->notifier,
							      of_fwnode_handle(ep),
							      struct v4l2_async_connection);
			prev = ep;
			if (IS_ERR(asc)) {
				ret = PTR_ERR(asc);
				dev_err_probe(dev, ret,
					      "failed to add async connection\n");
				goto err_notifier;
			}
		}
	}
	if (!neps)
		dev_warn(dev, "no endpoint in DT, sensor will not be bound\n");

	/* Optional VCM lens (phandle in "lens"): add its device node to the
	 * notifier so the lens subdev joins our v4l2_device and gets a
	 * /dev/v4l-subdevN node (V4L2_CID_FOCUS_ABSOLUTE). */
	{
		struct device_node *lens = of_parse_phandle(dev->of_node, "lens", 0);

		if (lens) {
			asc = v4l2_async_nf_add_fwnode(&camsv->notifier,
						       of_fwnode_handle(lens),
						       struct v4l2_async_connection);
			of_node_put(lens);
			if (IS_ERR(asc)) {
				ret = PTR_ERR(asc);
				dev_err_probe(dev, ret,
					      "failed to add lens connection\n");
				goto err_notifier;
			}
		}
	}

	ret = v4l2_async_nf_register(&camsv->notifier);
	if (ret) {
		dev_err_probe(dev, ret, "failed to register async notifier\n");
		goto err_notifier;
	}

	dev_info(dev, "MT6853 CAMSV capture device registered (/dev/video%d)\n",
		 camsv->vdev.num);

	return 0;

err_notifier:
	v4l2_async_nf_unregister(&camsv->notifier);
	v4l2_async_nf_cleanup(&camsv->notifier);
	video_unregister_device(&camsv->vdev);
err_entity:
	media_entity_cleanup(&camsv->vdev.entity);
err_drop:
	if (camsv->drop_buf)
		dma_free_coherent(dev, camsv->drop_size, camsv->drop_buf,
				  camsv->drop_dma);
err_v4l2:
	v4l2_device_unregister(&camsv->v4l2_dev);
err_media:
	media_device_unregister(&camsv->mdev);
	media_device_cleanup(&camsv->mdev);
	return ret;
}

static void mtk_camsv_remove(struct platform_device *pdev)
{
	struct mtk_camsv *camsv = platform_get_drvdata(pdev);

	v4l2_async_nf_unregister(&camsv->notifier);
	v4l2_async_nf_cleanup(&camsv->notifier);
	video_unregister_device(&camsv->vdev);
	media_entity_cleanup(&camsv->vdev.entity);
	v4l2_device_unregister(&camsv->v4l2_dev);
	media_device_unregister(&camsv->mdev);
	media_device_cleanup(&camsv->mdev);
	if (camsv->drop_buf)
		dma_free_coherent(camsv->dev, camsv->drop_size, camsv->drop_buf,
				  camsv->drop_dma);
}

static const struct of_device_id mtk_camsv_of_match[] = {
	{ .compatible = "mediatek,mt6853-camsv" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mtk_camsv_of_match);

static struct platform_driver mtk_camsv_driver = {
	.probe = mtk_camsv_probe,
	.remove = mtk_camsv_remove,
	.driver = {
		.name = MTK_CAMSV_DRV_NAME,
		.of_match_table = mtk_camsv_of_match,
	},
};
module_platform_driver(mtk_camsv_driver);

MODULE_DESCRIPTION("Mediatek MT6853 CAMSV V4L2 capture driver");
MODULE_LICENSE("GPL");
