/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _MTK_VCODEC_PM_H_
#define _MTK_VCODEC_PM_H_

#include <linux/clk.h>
#include <linux/device.h>

enum mtk_dec_dtsi_reg_idx {
	VDEC_SYS = 0,
	VDEC_UFO,
	VDEC_VLD,
	VDEC_MC,
	VDEC_MV,
	VDEC_MISC,
	NUM_MAX_VDEC_REG_BASE,
};

enum mtk_enc_dtsi_reg_idx {
	VENC_SYS = 0,
	NUM_MAX_VENC_REG_BASE
};

struct mtk_vcodec_dev;

struct mtk_vcodec_pm {
	struct device *dev;
	struct device *larb;
	struct mtk_vcodec_dev *mtkdev;
	struct clk *clk_vdec_cken;
	struct clk *clk_vdec_active;
	struct clk *clk_venc_core;
};

int mtk_vcodec_init_dec_pm(struct mtk_vcodec_dev *mtkdev);
void mtk_vcodec_dec_clock_on(struct mtk_vcodec_pm *pm, int hw_id);
void mtk_vcodec_dec_clock_off(struct mtk_vcodec_pm *pm, int hw_id);
void mtk_vdec_hw_break(struct mtk_vcodec_dev *dev, int hw_id);

int mtk_vcodec_init_enc_pm(struct mtk_vcodec_dev *mtkdev);
void mtk_vcodec_enc_clock_on(struct mtk_vcodec_pm *pm, int core_id);
void mtk_vcodec_enc_clock_off(struct mtk_vcodec_pm *pm, int core_id);

#endif /* _MTK_VCODEC_PM_H_ */
