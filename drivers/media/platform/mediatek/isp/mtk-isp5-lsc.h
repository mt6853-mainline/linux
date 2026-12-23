#ifndef __MTK_ISP5_LSC_H
#define __MTK_ISP5_LSC_H

#include <linux/kernel.h>
#include <linux/string.h>

#define ISP5_LSC_BLOCKS			16
#define ISP5_LSC_UNITY			4096
#define ISP5_LSC_FULL_RATIO		0x20202020

struct mtk_isp5_lsc_block {
	__le16 coeff[4][12];
};

static inline int mtk_isp5_lsc_gain(int pos, int size, int edge)
{
	int offset = pos - size / 2;

	return DIV_ROUND_CLOSEST_ULL((u64)edge * (offset * offset), 2 * (size / 2) * (size / 2));
}

static inline __le16 mtk_isp5_lsc_slope(int delta)
{
	return cpu_to_le16(delta < 0 ? BIT(15) | -delta : delta);
}

static inline void mtk_isp5_lsc_fill(struct mtk_isp5_lsc_block *blocks, unsigned int cols,
				     unsigned int width, unsigned int height,
				     unsigned int edge_x, unsigned int edge_y)
{
	unsigned int step_x = width / cols, step_y = height / ISP5_LSC_BLOCKS;
	unsigned int row, col, channel;
	int top = mtk_isp5_lsc_gain(0, height, edge_y);

	for (row = 1; row <= ISP5_LSC_BLOCKS; row++) {
		unsigned int end = row == ISP5_LSC_BLOCKS ? height : row * step_y;
		int bottom = mtk_isp5_lsc_gain(end, height, edge_y);
		int left = mtk_isp5_lsc_gain(0, width, edge_x);

		for (col = 1; col <= cols; col++) {
			unsigned int next = col == cols ? width : col * step_x;
			int right = mtk_isp5_lsc_gain(next, width, edge_x);
			__le16 coeff[12] = {
				[9] = mtk_isp5_lsc_slope(right - left),
				[10] = mtk_isp5_lsc_slope(bottom - top),
				[11] = cpu_to_le16(ISP5_LSC_UNITY + 2 * (left + top)),
			};

			for (channel = 0; channel < ARRAY_SIZE(blocks->coeff); channel++)
				memcpy(blocks->coeff[channel], coeff, sizeof(coeff));
			blocks++;
			left = right;
		}
		top = bottom;
	}
}

#endif
