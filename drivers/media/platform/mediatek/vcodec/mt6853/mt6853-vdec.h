#ifndef MT6853_VDEC_H
#define MT6853_VDEC_H

#include <linux/clk.h>
#include <linux/dma-mapping.h>
#include <linux/platform_device.h>
#include <linux/sizes.h>

#define MT6853_VDEC_PAYLOAD (SZ_4M + 64)

enum mt6853_window {
	VLD, TOP, MC, AVC, MV, MISC, UFO, LARB, WINDOWS
};

struct mt6853_dec {
	struct device *dev;
	void __iomem *regs[WINDOWS];
	struct regmap *sys;
	struct clk_bulk_data clocks[2];
	struct resource pool;
	void *cpu;
	dma_addr_t dma;
	u64 prefix;
	u32 width;
	u32 height;
	u32 coded_height;
	u32 luma_size;
	u32 mv_size;
	u32 mb_cols;
	u32 mb_rows;
	u32 slot;
	u32 next_num;
	u32 number;
	u32 nal_offset;
	u32 size;
	int delta;
	bool unsafe;
	u8 headers[32];
	u8 header_size;
};

int mt6853_dec_init(struct platform_device *pdev, struct mt6853_dec *dec);
int mt6853_dec_alloc(struct mt6853_dec *dec, u32 width, u32 height);
void mt6853_dec_free(struct mt6853_dec *dec);
int mt6853_decode(struct mt6853_dec *dec, const u8 *src, u32 size, u8 *dst);

#endif
