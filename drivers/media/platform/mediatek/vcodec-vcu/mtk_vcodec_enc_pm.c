// SPDX-License-Identifier: GPL-2.0
#include <linux/clk.h>
#include <linux/of_platform.h>
#include <linux/pm_runtime.h>
#include "mtk_vcodec_drv.h"
#include "mtk_vcodec_pm.h"

int mtk_vcodec_init_enc_pm(struct mtk_vcodec_dev *mtkdev)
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

	pm->clk_venc_core = devm_clk_get(dev, "venc_core");
	if (IS_ERR(pm->clk_venc_core))
		return PTR_ERR(pm->clk_venc_core);

	pm_runtime_enable(dev);
	return 0;
}

void mtk_vcodec_enc_clock_on(struct mtk_vcodec_pm *pm, int core_id)
{
	pm_runtime_resume_and_get(pm->dev);
	pm_runtime_resume_and_get(pm->larb);
	clk_prepare_enable(pm->clk_venc_core);
}

void mtk_vcodec_enc_clock_off(struct mtk_vcodec_pm *pm, int core_id)
{
	clk_disable_unprepare(pm->clk_venc_core);
	pm_runtime_put_sync(pm->larb);
	pm_runtime_put_sync(pm->dev);
}
