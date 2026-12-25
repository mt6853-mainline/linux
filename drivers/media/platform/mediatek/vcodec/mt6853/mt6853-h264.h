#ifndef MT6853_H264_H
#define MT6853_H264_H

#include <linux/completion.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/ioport.h>

enum mt6853_plane {
	STREAM, LUMA, CHROMA, REC, REC_AUX, REF, REF_AUX, MV_OUT, MV_IN, RC_CODE, RC_DATA,
	NUM_PLANES
};

struct mt6853_surface {
	void *cpu;
	dma_addr_t dma;
	size_t size;
};

struct mt6853_enc {
	struct device *dev;
	void __iomem *regs;
	struct regmap *larb;
	struct resource pool;
	int irq;
	struct completion done;
	struct mt6853_surface planes[NUM_PLANES];
	u32 width;
	u32 height;
	u32 config;
	u32 qp;
	u32 gop_pos;
	bool idr_id;
	u32 status;
	u32 bytes;
	bool unsafe;
};

int mt6853_alloc(struct mt6853_enc *enc, u32 width);
void mt6853_free(struct mt6853_enc *enc);
irqreturn_t mt6853_isr(int irq, void *data);
int mt6853_frame(struct mt6853_enc *enc);

#endif
