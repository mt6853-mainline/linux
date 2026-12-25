#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/iopoll.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>

#include <media/media-device.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>

#include "mtk-isp5-lsc.h"
#include "mtk-isp5-obc.h"

#define DIP_NAME "mtk-dip"
#define V4L2_CID_MTK_DIP_CCM		(V4L2_CID_USER_BASE + 0x1244)
#define V4L2_CID_MTK_DIP_TONE_LIFT	(V4L2_CID_USER_BASE + 0x1243)
#define V4L2_CID_MTK_DIP_LSC_X		(V4L2_CID_USER_BASE + 0x1241)
#define V4L2_CID_MTK_DIP_LSC_Y		(V4L2_CID_USER_BASE + 0x1242)
#define V4L2_CID_MTK_DIP_YNR_STRENGTH	(V4L2_CID_USER_BASE + 0x1240)
#define DIP_FG_RGGB v4l2_fourcc('p', 'R', 'M', 'T')
#define DIP_FG_BGGR v4l2_fourcc('p', 'B', 'M', 'T')
#define DIP_FG_GRBG v4l2_fourcc('p', 'G', 'M', 'T')
#define DIP_FG_GBRG v4l2_fourcc('p', 'g', 'M', 'T')
#define DIP_FG_MONO v4l2_fourcc('m', 'B', 'M', 'T')

#define DIP_IMGI		0x0200
#define DIP_IMGCI		0x0330
#define DIP_IMG3O		0x0890
#define DIP_IMG3BO		0x0900
#define DIP_IMG3CO		0x0970
#define DIP_START		0x1000
#define DIP_RESET		0x1004
#define DIP_RGB_EN		0x1010
#define DIP_RGB_EN_OBC		BIT(5)
#define DIP_RGB_EN_LSC		BIT(8)
#define DIP_RGB_EN_WB		BIT(9)
#define DIP_RGB2_EN		0x1014
#define DIP_YUV_EN		0x1018
#define DIP_YUV_EN_YNR		BIT(3)
#define DIP_YUV_EN_EE		BIT(16)
#define DIP_YUV2_EN		0x101c
#define DIP_YUV3_EN		0x1020
#define DIP_DMA_EN		0x1024
#define DIP_DMA_EN_IMGCI	BIT(2)
#define DIP_DMA2_EN		0x1028
#define DIP_IMG3_PLANAR		GENMASK(5, 3)
#define DIP_IMG3_SEMIPLANAR	GENMASK(4, 3)
#define DIP_FMT2_SEL		0x1054
#define DIP_FMT2_IMG3_YUV420	0x4000
#define DIP_FMT2_IMG3_NV12	0x3000
#define DIP_MISC		0x1058
#define DIP_TDR			0x1060
#define DIP_INT_STATUS		0x10a8
#define DIP_DMA_STATUS		0x10b8
#define DIP_CQ_STATUS		0x10d8
#define DIP_CQ_BASE		0x1208
#define DIP_OBC			0x2200
#define DIP_LSC			0x2340
#define DIP_LSC_PIXELS		64
#define DIP_GAIN_UNITY		4096
#define DIP_GAIN_MAX		8448
#define DIP_LSC_MAX_COLS	DIV_ROUND_UP(4640, DIP_LSC_PIXELS)
#define DIP_WB			0x2380
#define DIP_CCM			0x3040
#define DIP_CCM_COEFF		GENMASK(12, 0)
#define DIP_GGM1		0x30c0
#define DIP_YNR			0x4700
#define DIP_YNR_FRAME		GENMASK(19, 16)
#define DIP_YNR_CHROMA		12
#define DIP_YNR_LUT_START	26
#define DIP_YNR_LUT_END		36
#define DIP_IGGM		0x50c0
#define DIP_GGM3		0x5a80
#define DIP_TONE_MAX		16
#define DIP_EE			0x6200
#define DIP_EE_FRAME		GENMASK(3, 0)
#define DIP_EE_GAIN		17
#define DIP_CRSP		0x7680
#define DIP_CROP		0x7a80
#define DIP_LARB_BUSY		0x00c4
#define DIP_TILE_WIDTH		320
#define DIP_HALO		64
#define DIP_FG_ALIGN_PIXELS	128
#define IMGSYS_CG_CLR		0x8
#define IMGSYS_LARB9		BIT(0)
#define DIP_CQ_ENTRIES		150
#define DIP_CQ_SIZE		((DIP_CQ_ENTRIES + 1) * 8)

struct dip_mode {
	u32 fourcc;
	u16 width;
	u16 height;
	u8 phase;
	const s32 (*ccm)[3];
};

static const s32 dip_ccm_identity[3][3] = {
	{ 512,   0,   0 },
	{   0, 512,   0 },
	{   0,   0, 512 },
};

static const s32 dip_ccm_ov16a10[3][3] = {
	{ 608,  -88,  -8 },
	{ -14,  556, -30 },
	{  -1, -125, 638 },
};

static const s32 dip_ccm_imx355[3][3] = {
	{ 694, -172, -10 },
	{ -23,  557, -22 },
	{   4,  -98, 606 },
};

static const struct dip_mode dip_modes[] = {
	{ DIP_FG_BGGR, 1600, 1200, 0, dip_ccm_ov16a10 },
	{ DIP_FG_BGGR, 1280, 960, 0, dip_ccm_identity },
	{ DIP_FG_RGGB, 2128, 1200, 3, dip_ccm_imx355 },
	{ DIP_FG_RGGB, 1600, 1200, 3, dip_ccm_imx355 },
	{ DIP_FG_MONO, 1280, 960, 0, dip_ccm_identity },
	{ V4L2_PIX_FMT_SBGGR10, 3264, 1840, 0, dip_ccm_ov16a10 },
	{ V4L2_PIX_FMT_SRGGB10, 3264, 1840, 3, dip_ccm_imx355 },
	{ V4L2_PIX_FMT_SBGGR10, 4608, 3456, 0, dip_ccm_ov16a10 },
	{ V4L2_PIX_FMT_SRGGB10, 3264, 2448, 3, dip_ccm_imx355 },
	{ V4L2_PIX_FMT_SBGGR10, 1600, 1200, 0, dip_ccm_identity },
	{ V4L2_PIX_FMT_Y10, 1600, 1200, 0, dip_ccm_identity },
	{ DIP_FG_GRBG, 1600, 1200, 2, dip_ccm_identity },
	{ DIP_FG_GBRG, 1600, 1200, 1, dip_ccm_identity },
	{ V4L2_PIX_FMT_SGRBG10, 4000, 3000, 2, dip_ccm_identity },
	{ V4L2_PIX_FMT_SGRBG10, 2000, 1500, 2, dip_ccm_identity },
	{ V4L2_PIX_FMT_SGRBG10, 3264, 2448, 2, dip_ccm_identity },
	{ V4L2_PIX_FMT_SGRBG10, 1632, 1224, 2, dip_ccm_identity },
	{ V4L2_PIX_FMT_SGBRG10, 2320, 1744, 1, dip_ccm_identity },
	{ V4L2_PIX_FMT_SGBRG10, 4640, 3488, 1, dip_ccm_identity },
};

struct dip_device {
	struct device *dev;
	struct dev_pm_domain_list *domains;
	struct notifier_block isp_power;
	struct clk_bulk_data *clocks;
	int count;
	struct regmap *img;
	void __iomem *regs;
	void __iomem *larb[2];
	dma_addr_t cq_dma;
	struct mtk_isp5_lsc_block *lsc;
	dma_addr_t lsc_dma;
	struct media_device media;
	struct v4l2_device v4l2;
	struct video_device video;
	struct v4l2_m2m_dev *m2m;
	struct mutex lock;
	struct work_struct work;
};

struct dip_ctx {
	struct v4l2_fh fh;
	struct dip_device *dip;
	const struct dip_mode *mode;
	bool nv12;
	struct v4l2_ctrl_handler controls;
	struct v4l2_ctrl *strength;
	struct v4l2_ctrl *tone;
	struct v4l2_ctrl *ccm;
	struct v4l2_ctrl *rb_black;
	struct v4l2_ctrl *red;
	struct v4l2_ctrl *blue;
	struct v4l2_ctrl *gain;
	struct v4l2_ctrl *lsc_x;
	struct v4l2_ctrl *lsc_y;
	u32 sequence;
};

struct dip_buffer {
	struct v4l2_m2m_buffer m2m;
	u8 strength;
	u8 tone;
	s32 ccm[3][3];
	u16 rb_black;
	u16 red;
	u16 blue;
	u16 gain;
	u16 lsc_x;
	u16 lsc_y;
};

struct dip_filter_profile {
	u32 ynr_lut;
	u32 ynr_chroma;
	u32 ee_gain;
};

static const struct dip_filter_profile dip_filters[] = {
	{ 0x06040201, 0x0c0c0c0c, 0x00000606 },
	{ 0x07050302, 0x10101010, 0x00000505 },
	{ 0x09060403, 0x10101010, 0x00000505 },
};

static const struct v4l2_ctrl_config dip_ynr_control = {
	.id = V4L2_CID_MTK_DIP_YNR_STRENGTH,
	.name = "YNR Strength",
	.type = V4L2_CTRL_TYPE_INTEGER,
	.max = ARRAY_SIZE(dip_filters) - 1,
	.step = 1,
};

static const struct v4l2_ctrl_config dip_tone_control = {
	.id = V4L2_CID_MTK_DIP_TONE_LIFT,
	.name = "Tone Lift",
	.type = V4L2_CTRL_TYPE_INTEGER,
	.max = DIP_TONE_MAX,
	.step = 1,
};

static int dip_ccm_try(struct v4l2_ctrl *ctrl)
{
	const s32 *matrix = ctrl->p_new.p_s32;
	unsigned int row;

	if (!memchr_inv(matrix, 0, 9 * sizeof(*matrix)))
		return 0;
	for (row = 0; row < 3; row++, matrix += 3)
		if (matrix[0] + matrix[1] + matrix[2] != 512)
			return -ERANGE;

	return 0;
}

static const struct v4l2_ctrl_ops dip_ccm_ops = {
	.try_ctrl = dip_ccm_try,
};

static const struct v4l2_ctrl_config dip_ccm_control = {
	.ops = &dip_ccm_ops,
	.id = V4L2_CID_MTK_DIP_CCM,
	.name = "Color Correction Matrix Q9",
	.type = V4L2_CTRL_TYPE_INTEGER,
	.dims = { 3, 3 },
	.min = -4096,
	.max = 4095,
	.step = 1,
};

static const struct v4l2_ctrl_config dip_rb_black_control = {
	.id = V4L2_CID_MTK_ISP5_RB_BLACK,
	.name = ISP5_RB_BLACK_NAME,
	.type = V4L2_CTRL_TYPE_INTEGER,
	.min = ISP5_BLACK_Q2,
	.max = 262,
	.def = ISP5_BLACK_Q2,
	.step = 1,
};

static const struct v4l2_ctrl_config dip_lsc_x = {
	.id = V4L2_CID_MTK_DIP_LSC_X,
	.name = "LSC Horizontal Gain",
	.type = V4L2_CTRL_TYPE_INTEGER,
	.max = ISP5_LSC_UNITY,
	.step = 1,
};

static const struct v4l2_ctrl_config dip_lsc_y = {
	.id = V4L2_CID_MTK_DIP_LSC_Y,
	.name = "LSC Vertical Gain",
	.type = V4L2_CTRL_TYPE_INTEGER,
	.max = ISP5_LSC_UNITY,
	.step = 1,
};

static const u8 dip_ostdl[][29] = {
	{ 10, 7, 15, 8, 1, 8, 9, 3, 3, 6, 7, 4, 10, 3, 4, 14, 1, 7, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1 },
	{ 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 14, 1, 7, 8, 7, 7, 1, 6, 2, 15, 8, 1, 1, 1 },
};

static bool dip_mono(const struct dip_mode *mode)
{
	return mode->fourcc == DIP_FG_MONO || mode->fourcc == V4L2_PIX_FMT_Y10;
}

static bool dip_unpacked(const struct dip_mode *mode)
{
	return mode->fourcc == V4L2_PIX_FMT_SBGGR10 ||
	       mode->fourcc == V4L2_PIX_FMT_SRGGB10 ||
	       mode->fourcc == V4L2_PIX_FMT_SGRBG10 ||
	       mode->fourcc == V4L2_PIX_FMT_SGBRG10 ||
	       mode->fourcc == V4L2_PIX_FMT_Y10;
}

static unsigned int dip_stride(const struct dip_mode *mode, unsigned int width)
{
	return dip_unpacked(mode) ? width * 2 : ALIGN(width * 15 / 8, 16);
}

static int dip_init_larb(struct dip_device *dip, unsigned int index)
{
	void __iomem *regs = dip->larb[index];
	unsigned int port;
	u32 val;
	int ret;

	writel(readl(regs + 0xc) & ~BIT(0), regs + 0xc);
	ret = readl_poll_timeout(regs + 0xc, val, !(val & BIT(16)), 10, 10000);
	if (ret)
		return ret;

	writel(0x00370256, regs + 0x24);
	writel(1, regs + 0x40);
	for (port = 0; port < ARRAY_SIZE(dip_ostdl[index]); port++) {
		writel(dip_ostdl[index][port], regs + 0x200 + port * 4);
		val = readl(regs + 0x380 + port * 4);
		writel((val & ~0x1f1) | 0x20, regs + 0x380 + port * 4);
	}

	return 0;
}

static void dip_reset(struct dip_device *dip)
{
	writel(3, dip->regs + DIP_RESET);
	udelay(20);
	writel(2, dip->regs + DIP_RESET);
	udelay(20);
	writel(6, dip->regs + DIP_RESET);
	udelay(10);
	writel(2, dip->regs + DIP_RESET);
	udelay(10);
}

static int dip_runtime_resume(struct device *dev)
{
	struct dip_device *dip = dev_get_drvdata(dev);
	int ret, index;

	ret = clk_bulk_prepare_enable(dip->count, dip->clocks);
	if (ret)
		return ret;

	for (index = 0; index < ARRAY_SIZE(dip->larb); index++) {
		ret = dip_init_larb(dip, index);
		if (ret) {
			clk_bulk_disable_unprepare(dip->count, dip->clocks);
			return ret;
		}
	}

	return 0;
}

static int dip_runtime_suspend(struct device *dev)
{
	struct dip_device *dip = dev_get_drvdata(dev);

	dip_reset(dip);
	writel(0, dip->regs + DIP_DMA_EN);
	writel(0, dip->regs + DIP_DMA2_EN);
	clk_bulk_disable_unprepare(dip->count, dip->clocks);
	return 0;
}

static int dip_isp_power_event(struct notifier_block *nb, unsigned long event,
			       void *data)
{
	struct dip_device *dip = container_of(nb, struct dip_device, isp_power);
	int ret;

	if (event != GENPD_NOTIFY_PRE_OFF)
		return NOTIFY_DONE;

	ret = regmap_write(dip->img, IMGSYS_CG_CLR, IMGSYS_LARB9);
	return notifier_from_errno(ret);
}

static void dip_unregister_isp_notifier(void *data)
{
	dev_pm_genpd_remove_notifier(data);
}

static int dip_attach_domains(struct dip_device *dip)
{
	static const char * const names[] = { "isp", "isp2" };
	const struct dev_pm_domain_attach_data domains = {
		.pd_names = names,
		.num_pd_names = ARRAY_SIZE(names),
	};
	struct device *isp;
	int ret;

	ret = devm_pm_domain_attach_list(dip->dev, &domains, &dip->domains);
	if (ret != ARRAY_SIZE(names))
		return ret < 0 ? ret : -ENODEV;

	isp = dip->domains->pd_devs[0];
	dip->isp_power.notifier_call = dip_isp_power_event;
	ret = dev_pm_genpd_add_notifier(isp, &dip->isp_power);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dip->dev, dip_unregister_isp_notifier, isp);
	if (ret)
		return ret;

	ret = pm_runtime_resume_and_get(isp);
	if (ret)
		return ret;
	return pm_runtime_put_sync_suspend(isp);
}

static int dip_init_cq(struct dip_device *dip)
{
	unsigned int index;
	u32 *cmd;

	cmd = dmam_alloc_coherent(dip->dev, SZ_16K, &dip->cq_dma, GFP_KERNEL);
	if (!cmd)
		return -ENOMEM;

	for (index = 0; index < DIP_CQ_ENTRIES; index++)
		cmd[index * 2] = 0x04004184;
	cmd[2] = 0x40001010;
	cmd[3] = dip->cq_dma + SZ_8K;
	cmd[DIP_CQ_ENTRIES * 2] = 0x1c000000;
	dma_wmb();
	return 0;
}

static void dip_color_matrix(void __iomem *regs, const struct dip_buffer *frame)
{
	unsigned int row;

	for (row = 0; row < 3; row++) {
		const s32 *coeff = frame->ccm[row];
		void __iomem *base = regs + DIP_CCM + row * 8;

		writel((coeff[0] & DIP_CCM_COEFF) |
		       ((coeff[1] & DIP_CCM_COEFF) << 16), base);
		writel(coeff[2] & DIP_CCM_COEFF, base + 4);
	}
}

static void dip_tone_tables(void __iomem *regs, u8 tone)
{
	static const u16 gamma[] = {
		0, 32, 80, 144, 200, 252, 296, 332, 368, 432, 488, 540,
		580, 648, 704, 744, 784, 820, 856, 888, 916, 944, 972, 999, 1023
	};
	static const u16 inverse[] = {
		0, 107, 176, 248, 325, 424, 544, 672, 816, 1008, 1248, 1536,
		1920, 2176, 2368, 2624, 2880, 3040, 3200, 3328, 3456, 3632, 3776, 3968, 4095
	};
	static const u16 srgb[] = {
		0, 135, 199, 245, 284, 317, 346, 373, 398, 442, 481, 517,
		550, 609, 661, 709, 753, 793, 831, 867, 901, 934, 965, 995, 1023
	};
	static const u16 lifted[] = {
		0, 174, 248, 302, 346, 384, 416, 445, 473, 521, 561, 597,
		628, 680, 724, 762, 797, 830, 861, 890, 918, 945, 971, 997, 1023
	};
	u16 output[ARRAY_SIZE(srgb)];
	unsigned int index, slot, frac;
	u32 value;

	for (index = 0; index < ARRAY_SIZE(output); index++)
		output[index] = DIV_ROUND_CLOSEST(srgb[index] * (DIP_TONE_MAX - tone) +
						  lifted[index] * tone, DIP_TONE_MAX);

	for (index = 0; index < 192; index++) {
		slot = index / 8;
		frac = index % 8;
		value = (gamma[slot] * (8 - frac) + gamma[slot + 1] * frac) / 8;
		writel(value * 0x100401, regs + DIP_GGM1 + index * 4);
		value = (output[slot] * (8 - frac) + output[slot + 1] * frac) / 8;
		writel(value * 0x100401, regs + DIP_GGM3 + index * 4);
		value = (inverse[slot] * (8 - frac) + inverse[slot + 1] * frac) / 8;
		writel(value * 0x10001, regs + DIP_IGGM + index * 4);
		writel(value * 0x10001, regs + DIP_IGGM + 0x400 + index * 4);
	}
	writel(0xf07fe, regs + DIP_GGM1 + 0x300);
	writel(0xf07fe, regs + DIP_GGM3 + 0x300);
	writel(0x1ffe, regs + DIP_IGGM + 0x800);
}

static void dip_spatial_filters(void __iomem *regs, u8 strength)
{
	static const u32 ynr[] = {
		DIP_YNR_FRAME | 0x2e0b, 0x10101010, 0x10101010, 0x3003204b, 0x04081808,
		0x000410ff, 0x00000000, 0x04000007, 0xffc08040, 0x0c10100f,
		0x18180002, 0x00a07828,
		[DIP_YNR_CHROMA + 1] = 0x00000000, 0x00000000,
		0x00000000, 0x00c08040, 0x1c181410, 0x08080808, 0x00c08040,
		0x08080808, 0x00000000, 0x10401008, 0x00200020, 0x00180000,
		0x00000006,
		[DIP_YNR_LUT_END] = 0x080c1014, 0x3333fcc8, 0x1010050a, 0x81ff0200,
		0x1e19140f, 0x20200c0c, 0x08083000, 0x00000000, 0x0000000c,
		0x21001f00, 0x0000f0d0, 0x00010004, 0x00000000, 0x00000000,
		0x756b5400, 0xe7dda580, 0x7e745b00, 0xe7dda889, 0x01160115,
		0x01000100, 0x00f200d6, 0x00000100, 0xffffffff, 0x08080808,
		0x00000000, 0x00000008, 0x00a07828, 0x00102000, 0x00000000,
		0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
		0x00000000, 0x00000000, 0x00000000, 0x10101010, 0x10101010,
		0x00000010, 0x00000000,
	};
	static const u32 ee[] = {
		DIP_EE_FRAME, 0x00000001, 0x00000000, 0x030c0c0c, 0x08000000,
		0x2001040e, 0x10040100, 0x10040100, 0x03fdfeff, 0x00142309,
		0x02663c7f, 0x01336485, 0x0029dcdd, 0x00200000, 0x0000ffff,
		0x00068027, 0xff000040,
		[DIP_EE_GAIN + 1] = 0x0000040c, 0x64106410,
		0x223223ff, 0x000000a6, 0x018040ff, 0x00000004, 0x1e051000,
		0xffc882aa, 0xc80a55c8, 0x30132010, 0x00001000, 0xffc84664,
		0xc80a78c8, 0x004410ca, 0x00001000, 0xffc8c8fa, 0xc8145fc8,
		0x001320c6, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
		0x00000000,
	};
	const struct dip_filter_profile *profile = &dip_filters[strength];
	unsigned int index;

	for (index = 0; index < ARRAY_SIZE(ynr); index++) {
		u32 value = ynr[index];

		if (index == DIP_YNR_CHROMA)
			value = profile->ynr_chroma;
		else if (index >= DIP_YNR_LUT_START && index < DIP_YNR_LUT_END)
			value = profile->ynr_lut;
		writel(value, regs + DIP_YNR + index * 4);
	}
	for (index = 0; index < ARRAY_SIZE(ee); index++) {
		u32 value = index == DIP_EE_GAIN ? profile->ee_gain : ee[index];

		writel(value, regs + DIP_EE + index * 4);
	}
}

static u32 dip_obc_gain(u16 black_q2, u16 digital_gain)
{
	return DIV_ROUND_CLOSEST(isp5_obc_gain(black_q2) * digital_gain, DIP_GAIN_UNITY);
}

static void dip_raw_gains(void __iomem *regs, const struct dip_buffer *frame)
{
	u32 rb_gain = dip_obc_gain(frame->rb_black, frame->gain);
	u32 gain = dip_obc_gain(ISP5_BLACK_Q2, frame->gain);
	u32 rb_offset = isp5_obc_offset(frame->rb_black);
	u32 offset = isp5_obc_offset(ISP5_BLACK_Q2);
	const u32 obc[] = {
		0xf, 0x110, 0x64, 0x2ab10d00, 0x2ab10d00,
		[17] = 0x02000200, 0x200, 0x02000200, 0x200,
		rb_gain * 0x10001, gain * 0x10001,
		rb_offset, offset, offset, rb_offset,
	};
	unsigned int index;

	for (index = 0; index < ARRAY_SIZE(obc); index++)
		writel(obc[index], regs + DIP_OBC + index * 4);
	writel(0x02000000 | frame->blue, regs + DIP_WB);
	writel((frame->red << 16) | 0x200, regs + DIP_WB + 4);
	writel(0xffffff, regs + DIP_WB + 8);
}

static void dip_configure(struct dip_ctx *ctx, const struct dip_buffer *frame, bool lsc)
{
	const struct dip_mode *mode = ctx->mode;
	struct dip_device *dip = ctx->dip;
	void __iomem *regs = dip->regs;
	bool mono = dip_mono(mode);
	bool raw = dip_unpacked(mode);
	unsigned int index;

	dip_reset(dip);
	for (index = 0; index < 7; index++)
		writel(~0, regs + 0x1110 + index * 4);
	writel(1, regs + 0x112c);
	for (index = 0; index < 6; index++)
		writel(index ? 0 : BIT(31), regs + 0x10a0 + index * 16);
	writel(0x11, regs + 0x1204);
	writel(DIP_CQ_SIZE, regs + 0x1210);
	writel(dip->cq_dma, regs + DIP_CQ_BASE);
	writel(0, regs + 0x1c);
	writel(0x1001 | (raw ? DIP_RGB_EN_OBC | DIP_RGB_EN_WB : 0) |
	       (lsc ? DIP_RGB_EN_LSC : 0), regs + DIP_RGB_EN);
	writel(6, regs + DIP_RGB2_EN);
	writel(0x1000c9c3 | DIP_YUV_EN_YNR | DIP_YUV_EN_EE, regs + DIP_YUV_EN);
	writel(0x3e, regs + DIP_YUV2_EN);
	writel(0, regs + DIP_YUV3_EN);
	writel(1 | (lsc ? DIP_DMA_EN_IMGCI : 0), regs + DIP_DMA_EN);
	writel(ctx->nv12 ? DIP_IMG3_SEMIPLANAR : DIP_IMG3_PLANAR, regs + DIP_DMA2_EN);
	writel(0, regs + 0x1040);
	writel(0x14500, regs + 0x1044);
	writel(raw ? 0x400d : 0x4009, regs + 0x1050);
	writel(9 | (ctx->nv12 ? DIP_FMT2_IMG3_NV12 : DIP_FMT2_IMG3_YUV420), regs + DIP_FMT2_SEL);
	writel((raw ? 0x30000410 : 0x30004414) | mode->phase, regs + DIP_MISC);
	writel(0, regs + DIP_TDR);
	writel(0x0c0c, regs + 0x11ac);
	writel(0, regs + 0x2000);
	writel(0, regs + 0x2004);
	if (raw)
		dip_raw_gains(regs, frame);
	writel(0x06ab0000, regs + 0x25e4);
	writel(raw ? 0x210 : 0x610, regs + 0x25f4);
	writel(15, regs + 0x25f8);
	writel(0x7894, regs + 0x2620);
	dip_color_matrix(regs, frame);
	dip_tone_tables(regs, frame->tone);
	dip_spatial_filters(regs, frame->strength);
	for (index = 0; index < 7; index++)
		writel(0, regs + 0x4198 + index * 4);
	writel(15, regs + 0x41c4);
	writel(mono ? 0 : 0x075607aa, regs + 0x6188);
	writel(mono ? 0 : 0x00000100, regs + 0x618c);
	writel(mono ? 0 : 0x072a0100, regs + 0x6190);
	writel(mono ? 0 : 0x000007d6, regs + 0x6194);
	writel(1, regs + 0x61c0);
	writel(15, regs + 0x61c4);
	writel(0x80000002, regs + DIP_CRSP);
	writel(0x01040004, regs + DIP_CRSP + 8);
	writel(0xa0000, regs + 0x7980);
	writel(0xa0000, regs + 0x79c0);
	writel(0xa0000, regs + 0x7a00);
}

static void dip_dma(void __iomem *port, dma_addr_t dma, u32 offset,
		    u32 bytes, u32 height, u32 pitch, u32 burst)
{
	writel(dma, port);
	writel(offset, port + 4);
	writel(bytes - 1, port + 12);
	writel(height - 1, port + 16);
	writel(pitch, port + 20);
	writel(BIT(31) | burst, port + 24);
	writel(burst * 0x10001, port + 28);
	writel(burst == 256 ? 0xab008b : burst == 128 ? 0x550045 : 0x2b0023,
	       port + 32);
}

static void dip_lsc_tile(struct dip_device *dip, const struct dip_mode *mode,
			 u32 origin, u32 span)
{
	void __iomem *regs = dip->regs;
	u32 stride = mode->width / DIP_LSC_PIXELS * sizeof(*dip->lsc);
	u32 offset = origin / DIP_LSC_PIXELS * sizeof(*dip->lsc);
	u32 cols = span / DIP_LSC_PIXELS;
	u32 height = mode->height / 2;
	u32 rows = ISP5_LSC_BLOCKS;
	u32 step = height / rows;

	writel(0x70400000, regs + DIP_LSC);
	writel((cols - 1) << 13 | (DIP_LSC_PIXELS / 2), regs + DIP_LSC + 4);
	writel((rows - 1) << 13 | step, regs + DIP_LSC + 8);
	writel((DIP_LSC_PIXELS / 2) << 16 | (height - (rows - 1) * step),
	       regs + DIP_LSC + 12);
	writel(ISP5_LSC_FULL_RATIO, regs + DIP_LSC + 16);
	writel(0, regs + DIP_LSC + 24);
	writel(ISP5_LSC_FULL_RATIO, regs + DIP_LSC + 32);
	dip_dma(regs + DIP_IMGCI, dip->lsc_dma, offset, cols * sizeof(*dip->lsc),
		rows, stride, 128);
}

static int dip_tile(struct dip_ctx *ctx, dma_addr_t src, dma_addr_t dst,
		    u32 column, u32 width, bool lsc)
{
	const struct dip_mode *mode = ctx->mode;
	struct dip_device *dip = ctx->dip;
	void __iomem *regs = dip->regs;
	u32 mask = ctx->nv12 ? DIP_IMG3_SEMIPLANAR : DIP_IMG3_PLANAR;
	u32 pitch = mode->width, height = mode->height, plane = pitch * height;
	u32 origin = round_down(column - min_t(u32, column, DIP_HALO), DIP_FG_ALIGN_PIXELS);
	u32 left = column - origin;
	u32 right = min_t(u32, pitch - column - width, DIP_HALO);
	u32 span = left + width + right;
	u32 start, status, cq, index;
	int ret;

	if (lsc)
		dip_lsc_tile(dip, mode, origin, span);
	writel(((width + left - 1) << 16) | left, regs + DIP_CROP);
	writel((height - 1) << 16, regs + DIP_CROP + 4);
	writel(width | (height << 16), regs + DIP_CRSP + 4);
	writel((width - 1) << 16, regs + DIP_CRSP + 12);
	writel((height - 1) << 16, regs + DIP_CRSP + 16);
	dip_dma(regs + DIP_IMGI, src, dip_stride(mode, origin),
		dip_stride(mode, span), height, dip_stride(mode, pitch), 256);
	dip_dma(regs + DIP_IMG3O, dst, column, width, height, pitch, 128);
	if (ctx->nv12) {
		dip_dma(regs + DIP_IMG3BO, dst + plane, column,
			width, height / 2, pitch, 64);
	} else {
		dip_dma(regs + DIP_IMG3BO, dst + plane + plane / 4, column / 2,
			width / 2, height / 2, pitch / 2, 64);
		dip_dma(regs + DIP_IMG3CO, dst + plane, column / 2,
			width / 2, height / 2, pitch / 2, 64);
	}
	for (index = 0; index < 6; index++)
		writel(~0, regs + DIP_INT_STATUS + 16 * index);
	regmap_update_bits(dip->img, 0x210, 15, 15);
	regmap_update_bits(dip->img, 0x210, 15, 0);
	writel(1, regs + DIP_START);
	ret = readl_poll_timeout(regs + DIP_START, start, !start, 25, 60000);
	status = readl(regs + DIP_DMA_STATUS);
	cq = readl(regs + DIP_CQ_STATUS);
	if (ret || status != mask || !(cq & 1) ||
	    readl(regs + 0x10c8) != 0x80000001) {
		dev_err_ratelimited(dip->dev,
			"tile %u+%u: start=%x dma=%x cq=%x int=%x err=%x\n",
			column, width, start, status, cq,
			readl(regs + DIP_INT_STATUS), readl(regs + 0x10c8));
		dip_reset(dip);
		return ret ?: -EIO;
	}

	return 0;
}

static int dip_process(struct dip_ctx *ctx, dma_addr_t src, dma_addr_t dst,
		       const struct dip_buffer *frame)
{
	struct dip_device *dip = ctx->dip;
	const struct dip_mode *mode = ctx->mode;
	bool lsc = dip_unpacked(mode) && (frame->lsc_x || frame->lsc_y);
	u32 column, width, busy;
	int ret;

	if (lsc) {
		if (mode->width % DIP_LSC_PIXELS ||
		    mode->width / DIP_LSC_PIXELS > DIP_LSC_MAX_COLS)
			return -EINVAL;
		mtk_isp5_lsc_fill(dip->lsc, mode->width / DIP_LSC_PIXELS,
				  mode->width / 2, mode->height / 2, frame->lsc_x, frame->lsc_y);
	}
	dip_configure(ctx, frame, lsc);
	for (column = 0; column < mode->width; column += width) {
		width = min_t(u32, mode->width - column, DIP_TILE_WIDTH);
		ret = dip_tile(ctx, src, dst, column, width, lsc);
		if (ret)
			break;
	}

	if (readl_poll_timeout(dip->larb[0] + DIP_LARB_BUSY, busy, !busy, 10, 20000) ||
	    readl_poll_timeout(dip->larb[1] + DIP_LARB_BUSY, busy, !busy, 10, 20000)) {
		dev_err(dip->dev, "DMA not idle: %x\n", busy);
		return -ETIMEDOUT;
	}
	return ret;
}

static struct dip_ctx *dip_file_ctx(struct file *file)
{
	return container_of(file->private_data, struct dip_ctx, fh);
}

static int dip_querycap(struct file *file, void *priv, struct v4l2_capability *cap)
{
	strscpy(cap->driver, DIP_NAME);
	strscpy(cap->card, "MT6853 DIP");
	return 0;
}

static int dip_enum_fmt(struct file *file, void *priv, struct v4l2_fmtdesc *fmt)
{
	static const u32 formats[] = {
		DIP_FG_BGGR, DIP_FG_RGGB, DIP_FG_GRBG, DIP_FG_GBRG, DIP_FG_MONO,
		V4L2_PIX_FMT_SBGGR10, V4L2_PIX_FMT_SRGGB10,
		V4L2_PIX_FMT_SGRBG10, V4L2_PIX_FMT_SGBRG10,
		V4L2_PIX_FMT_Y10,
	};
	static const char * const names[] = {
		"MTK FG Bayer10 BGGR", "MTK FG Bayer10 RGGB",
		"MTK FG Bayer10 GRBG", "MTK FG Bayer10 GBRG",
		"MTK FG Mono10",
	};

	if (V4L2_TYPE_IS_OUTPUT(fmt->type)) {
		if (fmt->index >= ARRAY_SIZE(formats))
			return -EINVAL;
		fmt->pixelformat = formats[fmt->index];
		if (fmt->index < ARRAY_SIZE(names))
			strscpy(fmt->description, names[fmt->index]);
	} else {
		if (fmt->index > 1)
			return -EINVAL;
		fmt->pixelformat = fmt->index ? V4L2_PIX_FMT_NV12 : V4L2_PIX_FMT_YVU420;
	}

	return 0;
}

static int dip_enum_sizes(struct file *file, void *priv, struct v4l2_frmsizeenum *size)
{
	const struct dip_mode *mode = dip_file_ctx(file)->mode;
	unsigned int index, match = 0;

	if (size->pixel_format == V4L2_PIX_FMT_YVU420 || size->pixel_format == V4L2_PIX_FMT_NV12) {
		if (size->index)
			return -EINVAL;
	} else {
		for (index = 0; index < ARRAY_SIZE(dip_modes); index++) {
			mode = &dip_modes[index];
			if (mode->fourcc == size->pixel_format && match++ == size->index)
				break;
		}
		if (index == ARRAY_SIZE(dip_modes))
			return -EINVAL;
	}

	size->type = V4L2_FRMSIZE_TYPE_DISCRETE;
	size->discrete.width = mode->width;
	size->discrete.height = mode->height;
	return 0;
}

static const struct dip_mode *dip_find_mode(const struct v4l2_pix_format *pix)
{
	const struct dip_mode *best = NULL;
	unsigned int index;

	for (index = 0; index < ARRAY_SIZE(dip_modes); index++) {
		const struct dip_mode *mode = &dip_modes[index];

		if (pix->pixelformat && pix->pixelformat != mode->fourcc)
			continue;
		if (pix->width == mode->width && pix->height == mode->height)
			return mode;
		if (!best)
			best = mode;
	}
	return best ?: &dip_modes[0];
}

static void dip_format(const struct dip_mode *mode, bool src, bool nv12,
		       struct v4l2_pix_format *pix)
{
	*pix = (struct v4l2_pix_format) {
		.width = mode->width,
		.height = mode->height,
		.pixelformat = src ? mode->fourcc :
				(nv12 ? V4L2_PIX_FMT_NV12 : V4L2_PIX_FMT_YVU420),
		.field = V4L2_FIELD_NONE,
		.bytesperline = src ? dip_stride(mode, mode->width) : mode->width,
		.colorspace = src ? V4L2_COLORSPACE_RAW : V4L2_COLORSPACE_SRGB,
		.xfer_func = src ? V4L2_XFER_FUNC_NONE : V4L2_XFER_FUNC_SRGB,
		.ycbcr_enc = V4L2_YCBCR_ENC_601,
		.quantization = V4L2_QUANTIZATION_FULL_RANGE,
	};
	pix->sizeimage = pix->bytesperline * mode->height;
	if (!src)
		pix->sizeimage += pix->sizeimage / 2;
}

static int dip_get_fmt(struct file *file, void *priv, struct v4l2_format *fmt)
{
	struct dip_ctx *ctx = dip_file_ctx(file);

	dip_format(ctx->mode, V4L2_TYPE_IS_OUTPUT(fmt->type), ctx->nv12, &fmt->fmt.pix);
	return 0;
}

static int dip_try_fmt(struct file *file, void *priv, struct v4l2_format *fmt)
{
	bool src = V4L2_TYPE_IS_OUTPUT(fmt->type);
	const struct dip_mode *mode = src ? dip_find_mode(&fmt->fmt.pix) : dip_file_ctx(file)->mode;

	dip_format(mode, src, fmt->fmt.pix.pixelformat == V4L2_PIX_FMT_NV12, &fmt->fmt.pix);
	return 0;
}

static int dip_set_fmt(struct file *file, void *priv, struct v4l2_format *fmt)
{
	struct dip_ctx *ctx = dip_file_ctx(file);
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;

	if (vb2_is_busy(v4l2_m2m_get_vq(m2m, fmt->type)))
		return -EBUSY;
	if (V4L2_TYPE_IS_OUTPUT(fmt->type)) {
		if (vb2_is_busy(v4l2_m2m_get_dst_vq(m2m)))
			return -EBUSY;
		ctx->mode = dip_find_mode(&fmt->fmt.pix);
	} else {
		ctx->nv12 = fmt->fmt.pix.pixelformat == V4L2_PIX_FMT_NV12;
	}
	return dip_get_fmt(file, priv, fmt);
}

static int dip_get_selection(struct file *file, void *priv, struct v4l2_selection *sel)
{
	const struct dip_mode *mode = dip_file_ctx(file)->mode;

	if (sel->type != V4L2_BUF_TYPE_VIDEO_OUTPUT)
		return -EINVAL;
	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
		sel->r = (struct v4l2_rect) { 0, 0, mode->width, mode->height };
		return 0;
	default:
		return -EINVAL;
	}
}

static const struct v4l2_ioctl_ops dip_ioctl_ops = {
	.vidioc_querycap = dip_querycap,
	.vidioc_enum_fmt_vid_cap = dip_enum_fmt,
	.vidioc_enum_fmt_vid_out = dip_enum_fmt,
	.vidioc_enum_framesizes = dip_enum_sizes,
	.vidioc_g_fmt_vid_cap = dip_get_fmt,
	.vidioc_g_fmt_vid_out = dip_get_fmt,
	.vidioc_try_fmt_vid_cap = dip_try_fmt,
	.vidioc_try_fmt_vid_out = dip_try_fmt,
	.vidioc_s_fmt_vid_cap = dip_set_fmt,
	.vidioc_s_fmt_vid_out = dip_set_fmt,
	.vidioc_g_selection = dip_get_selection,
	.vidioc_reqbufs = v4l2_m2m_ioctl_reqbufs,
	.vidioc_create_bufs = v4l2_m2m_ioctl_create_bufs,
	.vidioc_querybuf = v4l2_m2m_ioctl_querybuf,
	.vidioc_prepare_buf = v4l2_m2m_ioctl_prepare_buf,
	.vidioc_qbuf = v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf = v4l2_m2m_ioctl_dqbuf,
	.vidioc_expbuf = v4l2_m2m_ioctl_expbuf,
	.vidioc_streamon = v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff = v4l2_m2m_ioctl_streamoff,
};

static int dip_queue_setup(struct vb2_queue *queue, unsigned int *buffers,
			   unsigned int *planes, unsigned int sizes[], struct device *alloc[])
{
	struct dip_ctx *ctx = vb2_get_drv_priv(queue);
	struct v4l2_pix_format pix;

	dip_format(ctx->mode, V4L2_TYPE_IS_OUTPUT(queue->type), ctx->nv12, &pix);
	if (*planes)
		return *planes == 1 && sizes[0] >= pix.sizeimage ? 0 : -EINVAL;
	*planes = 1;
	sizes[0] = pix.sizeimage;
	return 0;
}

static int dip_buf_prepare(struct vb2_buffer *buf)
{
	struct dip_ctx *ctx = vb2_get_drv_priv(buf->vb2_queue);
	struct dip_buffer *frame = container_of(buf, struct dip_buffer, m2m.vb.vb2_buf);
	bool src = V4L2_TYPE_IS_OUTPUT(buf->type);
	struct v4l2_pix_format pix;
	dma_addr_t addr = vb2_dma_contig_plane_dma_addr(buf, 0);

	dip_format(ctx->mode, src, ctx->nv12, &pix);
	if (vb2_plane_size(buf, 0) < pix.sizeimage || !IS_ALIGNED(addr, 16) ||
	    addr > U32_MAX - pix.sizeimage + 1 ||
	    (src && vb2_get_plane_payload(buf, 0) < pix.sizeimage))
		return -EINVAL;
	if (src) {
		v4l2_ctrl_lock(ctx->ccm);
		memcpy(frame->ccm, ctx->ccm->p_cur.p_s32, sizeof(frame->ccm));
		v4l2_ctrl_unlock(ctx->ccm);
		if (dip_mono(ctx->mode) || !memchr_inv(frame->ccm, 0, sizeof(frame->ccm)))
			memcpy(frame->ccm, ctx->mode->ccm, sizeof(frame->ccm));
		frame->strength = v4l2_ctrl_g_ctrl(ctx->strength);
		frame->tone = v4l2_ctrl_g_ctrl(ctx->tone);
		frame->rb_black = dip_mono(ctx->mode) ? ISP5_BLACK_Q2 :
				  v4l2_ctrl_g_ctrl(ctx->rb_black);
		frame->red = v4l2_ctrl_g_ctrl(ctx->red);
		frame->blue = v4l2_ctrl_g_ctrl(ctx->blue);
		frame->gain = v4l2_ctrl_g_ctrl(ctx->gain);
		frame->lsc_x = v4l2_ctrl_g_ctrl(ctx->lsc_x);
		frame->lsc_y = v4l2_ctrl_g_ctrl(ctx->lsc_y);
	}
	vb2_set_plane_payload(buf, 0, pix.sizeimage);
	to_vb2_v4l2_buffer(buf)->field = V4L2_FIELD_NONE;
	return 0;
}

static void dip_buf_queue(struct vb2_buffer *buf)
{
	struct dip_ctx *ctx = vb2_get_drv_priv(buf->vb2_queue);

	v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, to_vb2_v4l2_buffer(buf));
}

static void dip_return_buffers(struct vb2_queue *queue, enum vb2_buffer_state state)
{
	struct dip_ctx *ctx = vb2_get_drv_priv(queue);
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	struct vb2_v4l2_buffer *buf;

	for (;;) {
		buf = V4L2_TYPE_IS_OUTPUT(queue->type) ?
			v4l2_m2m_src_buf_remove(m2m) : v4l2_m2m_dst_buf_remove(m2m);
		if (!buf)
			break;
		v4l2_m2m_buf_done(buf, state);
	}
}

static int dip_start_streaming(struct vb2_queue *queue, unsigned int count)
{
	struct dip_ctx *ctx = vb2_get_drv_priv(queue);
	int ret;

	if (!V4L2_TYPE_IS_OUTPUT(queue->type))
		return 0;
	ctx->sequence = 0;
	ret = pm_runtime_resume_and_get(ctx->dip->dev);
	if (ret < 0)
		dip_return_buffers(queue, VB2_BUF_STATE_QUEUED);
	return ret;
}

static void dip_stop_streaming(struct vb2_queue *queue)
{
	struct dip_ctx *ctx = vb2_get_drv_priv(queue);

	dip_return_buffers(queue, VB2_BUF_STATE_ERROR);
	if (V4L2_TYPE_IS_OUTPUT(queue->type))
		pm_runtime_put_sync(ctx->dip->dev);
}

static const struct vb2_ops dip_queue_ops = {
	.queue_setup = dip_queue_setup,
	.buf_prepare = dip_buf_prepare,
	.buf_queue = dip_buf_queue,
	.start_streaming = dip_start_streaming,
	.stop_streaming = dip_stop_streaming,
};

static int dip_queue_init(void *priv, struct vb2_queue *src, struct vb2_queue *dst)
{
	struct dip_ctx *ctx = priv;
	struct vb2_queue *queues[] = { src, dst };
	unsigned int index;
	int ret;

	for (index = 0; index < ARRAY_SIZE(queues); index++) {
		struct vb2_queue *queue = queues[index];

		queue->type = index ? V4L2_BUF_TYPE_VIDEO_CAPTURE : V4L2_BUF_TYPE_VIDEO_OUTPUT;
		queue->io_modes = VB2_MMAP | VB2_DMABUF;
		queue->drv_priv = ctx;
		queue->buf_struct_size = sizeof(struct dip_buffer);
		queue->ops = &dip_queue_ops;
		queue->mem_ops = &vb2_dma_contig_memops;
		queue->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
		queue->lock = &ctx->dip->lock;
		queue->dev = ctx->dip->dev;
		ret = vb2_queue_init(queue);
		if (ret)
			return ret;
	}
	return 0;
}

static void dip_work(struct work_struct *work)
{
	struct dip_device *dip = container_of(work, struct dip_device, work);
	struct dip_ctx *ctx = v4l2_m2m_get_curr_priv(dip->m2m);
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	struct vb2_v4l2_buffer *src = v4l2_m2m_next_src_buf(m2m);
	struct vb2_v4l2_buffer *dst = v4l2_m2m_next_dst_buf(m2m);
	struct dip_buffer *frame = container_of(src, struct dip_buffer, m2m.vb);
	dma_addr_t input = vb2_dma_contig_plane_dma_addr(&src->vb2_buf, 0);
	dma_addr_t output = vb2_dma_contig_plane_dma_addr(&dst->vb2_buf, 0);
	int ret = -EINVAL;

	if (input + vb2_get_plane_payload(&src->vb2_buf, 0) <= output ||
	    output + vb2_get_plane_payload(&dst->vb2_buf, 0) <= input)
		ret = dip_process(ctx, input, output, frame);
	v4l2_m2m_buf_copy_metadata(src, dst);
	src->sequence = ctx->sequence++;
	dst->sequence = src->sequence;
	v4l2_m2m_buf_done_and_job_finish(dip->m2m, m2m,
					ret ? VB2_BUF_STATE_ERROR : VB2_BUF_STATE_DONE);
}

static void dip_device_run(void *priv)
{
	struct dip_ctx *ctx = priv;

	schedule_work(&ctx->dip->work);
}

static const struct v4l2_m2m_ops dip_m2m_ops = {
	.device_run = dip_device_run,
};

static int dip_open(struct file *file)
{
	struct dip_device *dip = video_drvdata(file);
	struct dip_ctx *ctx;
	int ret;

	ctx = kzalloc_obj(*ctx);
	if (!ctx)
		return -ENOMEM;
	ctx->dip = dip;
	ctx->mode = &dip_modes[0];
	v4l2_fh_init(&ctx->fh, &dip->video);
	v4l2_ctrl_handler_init(&ctx->controls, 9);
	ctx->gain = v4l2_ctrl_new_std(&ctx->controls, NULL, V4L2_CID_DIGITAL_GAIN,
				      DIP_GAIN_UNITY, DIP_GAIN_MAX, 1, DIP_GAIN_UNITY);
	ctx->lsc_x = v4l2_ctrl_new_custom(&ctx->controls, &dip_lsc_x, NULL);
	ctx->lsc_y = v4l2_ctrl_new_custom(&ctx->controls, &dip_lsc_y, NULL);
	ctx->red = v4l2_ctrl_new_std(&ctx->controls, NULL, V4L2_CID_RED_BALANCE,
				     256, 2048, 1, 512);
	ctx->blue = v4l2_ctrl_new_std(&ctx->controls, NULL, V4L2_CID_BLUE_BALANCE,
				      256, 2048, 1, 512);
	ctx->strength = v4l2_ctrl_new_custom(&ctx->controls, &dip_ynr_control, NULL);
	ctx->tone = v4l2_ctrl_new_custom(&ctx->controls, &dip_tone_control, NULL);
	ctx->ccm = v4l2_ctrl_new_custom(&ctx->controls, &dip_ccm_control, NULL);
	ctx->rb_black = v4l2_ctrl_new_custom(&ctx->controls, &dip_rb_black_control, NULL);
	if (ctx->controls.error) {
		ret = ctx->controls.error;
		goto err_free;
	}
	ctx->fh.ctrl_handler = &ctx->controls;
	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(dip->m2m, ctx, dip_queue_init);
	if (IS_ERR(ctx->fh.m2m_ctx)) {
		ret = PTR_ERR(ctx->fh.m2m_ctx);
		goto err_free;
	}
	v4l2_fh_add(&ctx->fh, file);
	return 0;

err_free:
	v4l2_fh_exit(&ctx->fh);
	v4l2_ctrl_handler_free(&ctx->controls);
	kfree(ctx);
	return ret;
}

static int dip_release(struct file *file)
{
	struct dip_ctx *ctx = dip_file_ctx(file);

	mutex_lock(&ctx->dip->lock);
	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
	mutex_unlock(&ctx->dip->lock);
	v4l2_fh_del(&ctx->fh, file);
	v4l2_fh_exit(&ctx->fh);
	v4l2_ctrl_handler_free(&ctx->controls);
	kfree(ctx);
	return 0;
}

static const struct v4l2_file_operations dip_fops = {
	.owner = THIS_MODULE,
	.open = dip_open,
	.release = dip_release,
	.unlocked_ioctl = video_ioctl2,
	.poll = v4l2_m2m_fop_poll,
	.mmap = v4l2_m2m_fop_mmap,
};

static void dip_release_mem(void *data)
{
	of_reserved_mem_device_release(data);
}

static int dip_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct dip_device *dip;
	struct video_device *video;
	unsigned int index;
	int ret;

	dip = devm_kzalloc(dev, sizeof(*dip), GFP_KERNEL);
	if (!dip)
		return -ENOMEM;
	platform_set_drvdata(pdev, dip);
	dip->dev = dev;
	mutex_init(&dip->lock);
	INIT_WORK(&dip->work, dip_work);
	dip->regs = devm_platform_ioremap_resource_byname(pdev, "dip");
	if (IS_ERR(dip->regs))
		return PTR_ERR(dip->regs);
	for (index = 0; index < ARRAY_SIZE(dip->larb); index++) {
		dip->larb[index] = devm_platform_ioremap_resource(pdev, index + 1);
		if (IS_ERR(dip->larb[index]))
			return PTR_ERR(dip->larb[index]);
	}
	dip->img = syscon_regmap_lookup_by_phandle(dev->of_node, "mediatek,imgsys");
	if (IS_ERR(dip->img))
		return PTR_ERR(dip->img);
	ret = dip_attach_domains(dip);
	if (ret < 0)
		return ret;
	dip->count = devm_clk_bulk_get_all(dev, &dip->clocks);
	if (dip->count != 7)
		return dip->count < 0 ? dip->count : -EINVAL;
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	ret = of_reserved_mem_device_init(dev);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, dip_release_mem, dev);
	if (ret)
		return ret;
	dip->lsc = dmam_alloc_coherent(dev, DIP_LSC_MAX_COLS * ISP5_LSC_BLOCKS * sizeof(*dip->lsc),
				       &dip->lsc_dma, GFP_KERNEL);
	if (!dip->lsc)
		return -ENOMEM;
	ret = dip_init_cq(dip);
	if (ret)
		return ret;
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	dip->media.dev = dev;
	strscpy(dip->media.model, "MT6853 DIP");
	strscpy(dip->media.driver_name, DIP_NAME);
	media_device_init(&dip->media);
	dip->v4l2.mdev = &dip->media;
	ret = v4l2_device_register(dev, &dip->v4l2);
	if (ret)
		goto cleanup;
	dip->m2m = v4l2_m2m_init(&dip_m2m_ops);
	if (IS_ERR(dip->m2m)) {
		ret = PTR_ERR(dip->m2m);
		goto unregister_v4l2;
	}
	video = &dip->video;
	strscpy(video->name, DIP_NAME);
	video->v4l2_dev = &dip->v4l2;
	video->vfl_dir = VFL_DIR_M2M;
	video->fops = &dip_fops;
	video->ioctl_ops = &dip_ioctl_ops;
	video->lock = &dip->lock;
	video->release = video_device_release_empty;
	video->device_caps = V4L2_CAP_VIDEO_M2M | V4L2_CAP_STREAMING;
	video_set_drvdata(video, dip);
	ret = video_register_device(video, VFL_TYPE_VIDEO, -1);
	if (ret)
		goto release_m2m;
	ret = v4l2_m2m_register_media_controller(dip->m2m, video, MEDIA_ENT_F_PROC_VIDEO_ISP);
	if (ret)
		goto unregister_video;
	ret = media_device_register(&dip->media);
	if (!ret)
		return 0;
	v4l2_m2m_unregister_media_controller(dip->m2m);
unregister_video:
	video_unregister_device(video);
release_m2m:
	v4l2_m2m_release(dip->m2m);
unregister_v4l2:
	v4l2_device_unregister(&dip->v4l2);
cleanup:
	media_device_cleanup(&dip->media);
	return ret;
}

static void dip_remove(struct platform_device *pdev)
{
	struct dip_device *dip = platform_get_drvdata(pdev);

	media_device_unregister(&dip->media);
	v4l2_m2m_unregister_media_controller(dip->m2m);
	video_unregister_device(&dip->video);
	cancel_work_sync(&dip->work);
	v4l2_m2m_release(dip->m2m);
	v4l2_device_unregister(&dip->v4l2);
	media_device_cleanup(&dip->media);
}

static const struct of_device_id dip_match[] = {
	{ .compatible = "mediatek,mt6853-dip" },
	{}
};
MODULE_DEVICE_TABLE(of, dip_match);

static const struct dev_pm_ops dip_pm_ops = {
	RUNTIME_PM_OPS(dip_runtime_suspend, dip_runtime_resume, NULL)
};

static struct platform_driver dip_driver = {
	.probe = dip_probe,
	.remove = dip_remove,
	.driver = {
		.name = DIP_NAME,
		.of_match_table = dip_match,
		.pm = &dip_pm_ops,
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(dip_driver);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("MediaTek MT6853 ISP5 DIP memory-to-memory processor");
