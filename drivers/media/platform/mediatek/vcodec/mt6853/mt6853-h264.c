#include <linux/iopoll.h>
#include <linux/sizes.h>

#include "../../mt6853-larb7.h"
#include "mt6853-h264.h"

#define REG_TRIGGER	0x058
#define REG_IRQ		0x05c
#define REG_ACK		0x060
#define REG_LIMIT	0x068
#define REG_COUNT	0x098
#define REG_RESET	0x0a8
#define IRQ_FRAME	BIT(2)
#define IRQ_DRAM	BIT(3)
#define GUARD		SZ_64K
#define GUARD_VALUE	0x5a

static const u8 ports[] = { 1, 3, 2, 1, 1, 5, 2, 18, 19 };

static const u16 addr_reg[NUM_PLANES] = {
	[STREAM] = 0x064, [LUMA] = 0x06c, [CHROMA] = 0x070,
	[REC] = 0x074, [REC_AUX] = 0x078, [REF] = 0x07c, [REF_AUX] = 0x080,
	[MV_OUT] = 0x084, [MV_IN] = 0x088, [RC_CODE] = 0x08c, [RC_DATA] = 0x090,
};

static int check_guards(struct mt6853_enc *enc, size_t length)
{
	unsigned int index;

	for (index = 0; index < NUM_PLANES; index++) {
		struct mt6853_surface *plane = &enc->planes[index];

		if (memchr_inv(plane->cpu - length, GUARD_VALUE, length) ||
		    memchr_inv(plane->cpu + plane->size, GUARD_VALUE, length)) {
			dev_err(enc->dev, "venc: guard changed on plane %u\n", index);
			enc->unsafe = true;
			return -EOVERFLOW;
		}
	}
	return 0;
}

void mt6853_free(struct mt6853_enc *enc)
{
	unsigned int index;

	if (enc->planes[RC_DATA].cpu && !enc->unsafe)
		check_guards(enc, GUARD);
	if (enc->unsafe) {
		dev_err(enc->dev, "venc: DMA not idle; quarantining allocations\n");
		return;
	}
	for (index = 0; index < NUM_PLANES; index++) {
		struct mt6853_surface *plane = &enc->planes[index];

		if (!plane->cpu)
			continue;
		dma_free_coherent(enc->dev, plane->size + 2 * GUARD, plane->cpu - GUARD,
				  plane->dma - GUARD);
		plane->cpu = NULL;
	}
}

int mt6853_alloc(struct mt6853_enc *enc, u32 width)
{
	struct mt6853_surface *planes = enc->planes;
	unsigned int index, pixels, aux, recon;
	int ret;

	if (enc->unsafe)
		return -EIO;

	switch (width) {
	case 640:
		enc->height = 480;
		enc->config = 0x007b005c;
		recon = 472832;
		break;
	case 1280:
		enc->height = 720;
		enc->config = 0x00f400b7;
		recon = 1437184;
		break;
	case 1920:
		enc->height = 1080;
		enc->config = 0x016e0112;
		recon = 3186176;
		break;
	default:
		return -EINVAL;
	}
	enc->width = width;
	pixels = width * ALIGN(enc->height, 16);
	aux = width * ALIGN(enc->height, 32) / 2;
	planes[STREAM].size = SZ_4M;
	planes[LUMA].size = pixels;
	planes[CHROMA].size = pixels / 2;
	planes[REC].size = planes[REF].size = recon;
	planes[REC_AUX].size = planes[REF_AUX].size = aux;
	planes[MV_OUT].size = planes[MV_IN].size = aux / 16;
	planes[RC_CODE].size = 0x8040;
	planes[RC_DATA].size = 2048;

	for (index = 0; index < NUM_PLANES; index++) {
		struct mt6853_surface *plane = &planes[index];
		size_t length = plane->size + 2 * GUARD;
		dma_addr_t dma;
		void *cpu;

		cpu = dma_alloc_coherent(enc->dev, length, &dma, GFP_KERNEL);
		if (!cpu) {
			ret = -ENOMEM;
			goto failed;
		}
		if (!IS_ALIGNED(dma, SZ_4K) || dma < enc->pool.start ||
		    dma > enc->pool.end || enc->pool.end - dma + 1 < length) {
			dma_free_coherent(enc->dev, length, cpu, dma);
			ret = -ERANGE;
			goto failed;
		}
		plane->cpu = cpu + GUARD;
		plane->dma = dma + GUARD;
		memset(cpu, GUARD_VALUE, GUARD);
		memset(plane->cpu, 0, plane->size);
		memset(plane->cpu + plane->size, GUARD_VALUE, GUARD);
	}
	return 0;
failed:
	mt6853_free(enc);
	return ret;
}

static int reset_core(struct mt6853_enc *enc, bool enable)
{
	u32 value;

	writel(enable, enc->regs + REG_RESET);
	value = readl(enc->regs + REG_RESET);
	if (value > enable) {
		dev_err(enc->dev, "venc: reset wanted=%u got=%#x\n", enable, value);
		return -ETIMEDOUT;
	}
	return 0;
}

static void program_frame(struct mt6853_enc *enc)
{
	void __iomem *base = enc->regs;
	u32 cols = enc->width / 16;
	u32 rows = DIV_ROUND_UP(enc->height, 16);
	unsigned int index;

	writel(0x0007801e | (enc->qp << 26), base + 0x004);
	writel(0x626e03af | (enc->qp << 10), base + 0x008);
	writel(0x102f8000, base + 0x00c);
	writel((rows << 16) | cols, base + 0x024);
	writel((cols << 20) | (cols << 11) | (rows * 16 - enc->height), base + 0x028);
	writel(rows * cols, base + 0x02c);
	writel(0x0a000000, base + 0x030);
	writel(0, base + 0x048);
	writel(0x001e0000, base + 0x04c);
	writel(0x03003300, base + 0x050);
	writel(6, base + 0x11c8);
	writel(0x808, base + 0x054);
	writel(0x200, base + 0x12c);
	writel(0x11, base + 0x1c0);
	writel(enc->config, base + 0x1c4);
	writel(0, base + 0x1204);
	writel(0, base + 0x1268);
	if (!enc->gop_pos)
		writel(0x0332b406 | (enc->idr_id ? BIT(3) : 0), base + 0x010);
	else
		writel(enc->gop_pos == 1 ? 0x03328400 : 0x03328500, base + 0x010);
	writel(0, base + 0x16c);
	writel(enc->gop_pos, base + 0x014);
	writel(enc->gop_pos, base + 0x018);
	writel(0, base + 0x01c);
	writel(0xff, base + 0x020);
	writel(0, base + 0x124);
	writel(0, base + 0x128);
	writel(enc->planes[RC_CODE].dma >> 4, base + addr_reg[RC_CODE]);
	writel(enc->planes[RC_DATA].dma >> 4, base + addr_reg[RC_DATA]);
	writel(enc->planes[STREAM].size >> 7, base + REG_LIMIT);
	for (index = STREAM; index <= CHROMA; index++)
		writel(enc->planes[index].dma >> 4, base + addr_reg[index]);
	writel(0, base + 0x094);
	for (index = REC; index <= MV_IN; index++)
		writel(enc->planes[index].dma >> 4, base + addr_reg[index]);
	writel(0x3f, base + 0x0a4);
	writel(0x0200bf60, base);
}

irqreturn_t mt6853_isr(int irq, void *data)
{
	struct mt6853_enc *enc = data;
	u32 status = readl(enc->regs + REG_IRQ);

	if (!status)
		return IRQ_NONE;
	writel(status, enc->regs + REG_ACK);
	if (status & ~IRQ_DRAM) {
		enc->status = status;
		complete(&enc->done);
	}
	return IRQ_HANDLED;
}

int mt6853_frame(struct mt6853_enc *enc)
{
	void __iomem *base = enc->regs;
	unsigned int index;
	u32 value;
	int ret;

	ret = mt6853_larb7_setup(enc->larb, 0, ports, ARRAY_SIZE(ports));
	if (ret)
		return ret;
	ret = regmap_read_poll_timeout(enc->larb, 0, value, !value, 10, 100000);
	if (ret)
		return ret;
	if (readl(base + REG_IRQ))
		return -EBUSY;

	enc->bytes = 0;
	enc->status = 0;
	reinit_completion(&enc->done);
	if (reset_core(enc, false) || reset_core(enc, true))
		return -ETIMEDOUT;

	program_frame(enc);
	ret = -EIO;
	for (index = 0; index < NUM_PLANES; index++) {
		if (readl(base + addr_reg[index]) != enc->planes[index].dma >> 4)
			goto stop;
	}
	if (readl(base + 0x024) != ((DIV_ROUND_UP(enc->height, 16) << 16) |
				    (enc->width / 16)) ||
	    readl(base + REG_LIMIT) != enc->planes[STREAM].size >> 7 ||
	    readl(base + REG_IRQ))
		goto stop;

	enable_irq(enc->irq);
	dma_wmb();
	writel(1, base + 0xec);
	writel(IRQ_FRAME, base + REG_TRIGGER);
	ret = wait_for_completion_timeout(&enc->done, msecs_to_jiffies(300)) ?
	      0 : -ETIMEDOUT;
	disable_irq(enc->irq);
	enc->bytes = readl(base + REG_COUNT);
	if (!ret && ((enc->status & ~IRQ_DRAM) != IRQ_FRAME ||
		     !enc->bytes || enc->bytes >= enc->planes[STREAM].size))
		ret = -EIO;
stop:
	if (reset_core(enc, false) || readl(base + 0x024) ||
	    regmap_read_poll_timeout(enc->larb, 0, value, !value, 10, 100000)) {
		enc->unsafe = true;
		return -ETIMEDOUT;
	}
	dma_rmb();
	if (check_guards(enc, SZ_4K))
		return -EOVERFLOW;
	return ret;
}
