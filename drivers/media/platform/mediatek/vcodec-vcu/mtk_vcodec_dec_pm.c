// SPDX-License-Identifier: GPL-2.0
#include <linux/clk.h>
#include <linux/io.h>
#include <linux/of_platform.h>
#include <linux/pm_runtime.h>
#include <linux/ktime.h>
#include "mtk_vcodec_drv.h"
#include "mtk_vcodec_pm.h"

int mtk_vcodec_init_dec_pm(struct mtk_vcodec_dev *mtkdev)
{
	struct platform_device *pdev = mtkdev->plat_dev;
	struct device *dev = &pdev->dev;
	struct mtk_vcodec_pm *pm = &mtkdev->pm;
	struct device_node *node;
	struct platform_device *larb_pdev;

	pm->mtkdev = mtkdev;
	pm->dev = dev;

	node = of_parse_phandle(dev->of_node, "mediatek,larb", 0);
	if (!node)
		return -ENODEV;
	larb_pdev = of_find_device_by_node(node);
	of_node_put(node);
	if (!larb_pdev)
		return -EPROBE_DEFER;
	pm->larb = &larb_pdev->dev;

	pm->clk_vdec_cken = devm_clk_get(dev, "vdec_cken");
	if (IS_ERR(pm->clk_vdec_cken))
		return PTR_ERR(pm->clk_vdec_cken);
	pm->clk_vdec_active = devm_clk_get(dev, "vdec_active");
	if (IS_ERR(pm->clk_vdec_active))
		return PTR_ERR(pm->clk_vdec_active);

	pm_runtime_enable(dev);
	return 0;
}

void mtk_vdec_hw_break(struct mtk_vcodec_dev *dev, int hw_id)
{
	void __iomem *vdec_misc = dev->dec_reg_base[VDEC_MISC];
	void __iomem *vdec_vld = dev->dec_reg_base[VDEC_VLD];
	void __iomem *vdec_gcon = dev->dec_reg_base[VDEC_SYS];
	void __iomem *vdec_ufo = dev->dec_reg_base[VDEC_UFO];
	ktime_t start;
	u32 cg_status, ufo_cg = 0, is_ufo;

	if (!vdec_gcon || !vdec_misc || !vdec_vld || !vdec_ufo)
		return;
	if (readl(vdec_gcon) == 0)
		return;

	is_ufo = readl(vdec_ufo + 0x08C) & 0x1;
	writel(readl(vdec_misc + 0x0100) | 0x1, vdec_misc + 0x0100);
	if (is_ufo)
		writel(readl(vdec_ufo + 0x01C) & ~0x2U, vdec_ufo + 0x01C);

	start = ktime_get();
	do {
		cg_status = readl(vdec_misc + 0x0104);
		if (is_ufo)
			ufo_cg = readl(vdec_ufo + 0x08C);
		if ((cg_status & 0x11) == 0x11 &&
		    (!is_ufo || (ufo_cg & 0x11000) == 0x11000))
			break;
		if (ktime_us_delta(ktime_get(), start) > 20000) {
			mtk_v4l2_err("VDEC HW break timeout cg=0x%x ufo=0x%x",
				     cg_status, ufo_cg);
			break;
		}
		cpu_relax();
	} while (1);

	if (is_ufo)
		writel(readl(vdec_ufo + 0x01C) | 0x2, vdec_ufo + 0x01C);
	writel(0x1, vdec_vld + 0x0108);
	writel(0x0, vdec_vld + 0x0108);
}

void mtk_vcodec_dec_clock_on(struct mtk_vcodec_pm *pm, int hw_id)
{
	struct mtk_vcodec_dev *dev = pm->mtkdev;
	unsigned long flags;

	pm_runtime_resume_and_get(pm->dev);
	pm_runtime_resume_and_get(pm->larb);
	clk_prepare_enable(pm->clk_vdec_cken);
	clk_prepare_enable(pm->clk_vdec_active);

	spin_lock_irqsave(&dev->dec_power_lock[0], flags);
	dev->dec_is_power_on[0] = true;
	spin_unlock_irqrestore(&dev->dec_power_lock[0], flags);
}

void mtk_vcodec_dec_clock_off(struct mtk_vcodec_pm *pm, int hw_id)
{
	struct mtk_vcodec_dev *dev = pm->mtkdev;
	unsigned long flags;

	mtk_vdec_hw_break(dev, hw_id);

	spin_lock_irqsave(&dev->dec_power_lock[0], flags);
	dev->dec_is_power_on[0] = false;
	spin_unlock_irqrestore(&dev->dec_power_lock[0], flags);

	clk_disable_unprepare(pm->clk_vdec_active);
	clk_disable_unprepare(pm->clk_vdec_cken);
	pm_runtime_put_sync(pm->larb);
	pm_runtime_put_sync(pm->dev);
}
