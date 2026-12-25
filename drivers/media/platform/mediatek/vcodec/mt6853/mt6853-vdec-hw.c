#include <asm/barrier.h>
#include <linux/completion.h>
#include <linux/interrupt.h>
#include <linux/iopoll.h>
#include <linux/mfd/syscon.h>
#include <linux/of_reserved_mem.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/unaligned.h>

#include "mt6853-vdec.h"

#define GUARD SZ_256K
#define FIFO_PADDING 384
#define STREAM_SIZE ALIGN(MT6853_VDEC_PAYLOAD + FIFO_PADDING, SZ_64K)
#define SCRATCH_SIZE SZ_4M
#define FRAME_SIZE ALIGN(1920 * 1088 * 3 / 2, SZ_64K)
#define MV_SIZE ALIGN(120 * 68 * 64 + 512, SZ_64K)
#define WORK_SIZE SZ_64K
#define OFF_STREAM GUARD
#define OFF_SCRATCH (OFF_STREAM + STREAM_SIZE + GUARD)
#define OFF_FRAME (OFF_SCRATCH + SCRATCH_SIZE + GUARD)
#define OFF_MOTION (OFF_FRAME + FRAME_SIZE + GUARD)
#define SLOT_SIZE (FRAME_SIZE + GUARD + MV_SIZE + GUARD)
#define OFF_WORK0 (OFF_FRAME + 2 * SLOT_SIZE)
#define OFF_WORK1 (OFF_WORK0 + WORK_SIZE + GUARD)
#define ALLOC_SIZE (OFF_WORK1 + WORK_SIZE + GUARD)
#define FILL 0x5a
#define MC_LAYOUT 4

struct vdec_run {
	struct completion done;
};

static int map_windows(struct platform_device *pdev, struct mt6853_dec *dec)
{
	static const char * const names[] = {
		"vld", "vld-top", "mc", "avc-vld", "mv", "misc", "ufo", "larb4"
	};
	static const u32 starts[] = {
		0x0000, 0x0800, 0x1000, 0x2000, 0x3000, 0x5000, 0x9800, 0xe000
	};
	struct device *dev = &pdev->dev;
	struct device_node *provider;
	unsigned int index;

	if (!dev->pm_domain || !dev->of_node ||
	    !of_device_is_compatible(dev->of_node, "mediatek,mt6853-vcodec-dec"))
		return -ENODEV;

	for (index = 0; index < WINDOWS; index++) {
		struct resource *res;

		res = platform_get_resource_byname(pdev, IORESOURCE_MEM, names[index]);
		if (!res || res->start != 0x16020000 + starts[index] ||
		    resource_size(res) < (index == MC ? 0xbe0 : 0x400))
			return -EINVAL;
		dec->regs[index] = devm_ioremap_resource(dev, res);
		if (IS_ERR(dec->regs[index]))
			return PTR_ERR(dec->regs[index]);
	}

	provider = of_parse_phandle(dev->of_node, "clocks", 0);
	if (!provider)
		return -ENODEV;
	if (!of_device_is_compatible(provider, "mediatek,mt6853-vdecsys")) {
		of_node_put(provider);
		return -EINVAL;
	}
	dec->sys = device_node_to_regmap(provider);
	of_node_put(provider);
	return PTR_ERR_OR_ZERO(dec->sys);
}

static int prepare_larb(struct mt6853_dec *dec)
{
	static const u8 limits[] = { 40, 25, 11, 1, 1, 1, 1, 1, 1, 4, 1, 22 };
	void __iomem *larb = dec->regs[LARB];
	unsigned int port;
	u32 value;
	int ret;

	if (readl(larb))
		return -EBUSY;
	writel(readl(larb + 0xc) & ~BIT(0), larb + 0xc);
	ret = readl_poll_timeout(larb + 0xc, value, !(value & BIT(16)), 10, 10000);
	if (ret)
		return ret;
	for (port = 0; port < ARRAY_SIZE(limits); port++) {
		void __iomem *control = larb + 0x380 + port * 4;

		writel(limits[port], larb + 0x200 + port * 4);
		value = readl(control);
		writel((value & ~0x1f1) | 0x20, control);
		if ((readl(control) & 0x1f1) != 0x20)
			return -EIO;
	}
	return 0;
}

static int wait_vld(void __iomem *vld)
{
	u32 status;

	return readl_poll_timeout(vld + 0xf4, status,
				  status != U32_MAX && (!(status & BIT(15)) ||
				  (status & BIT(0))), 5, 20000);
}

static int reset_decoder(struct mt6853_dec *dec)
{
	void __iomem *misc = dec->regs[MISC], *vld = dec->regs[VLD];
	u32 value;
	int ret;

	ret = regmap_read(dec->sys, 0, &value);
	if (ret || value == U32_MAX || !(value & BIT(0)) ||
	    (readl(dec->regs[UFO] + 0x8c) & BIT(0)))
		return -EIO;

	writel(0, misc + 0xf4);
	ret = wait_vld(vld);
	if (ret)
		return ret;

	writel(0x101, vld + 0x108);
	writel(2, misc + 0x84);
	writel((readl(misc) & 0xff400000) | 0x801ff0, misc);
	readl(misc);
	writel(0xfff7, misc + 0xc8);
	writel(0x51e30182, misc + 0xcc);
	writel(0xfffffe60, misc + 0x178);
	writel(2, misc + 0x84);
	writel(0, vld + 0x108);
	ret = regmap_write(dec->sys, 0x18, 1);
	if (ret)
		return ret;
	writel(1, misc + 0xec);
	writel(0x10, misc + 4);
	writel(0x65ff10, misc + 0x160);
	return 0;
}

static int stop_decoder(struct mt6853_dec *dec)
{
	void __iomem *misc = dec->regs[MISC], *vld = dec->regs[VLD];
	u32 state = 0, busy = ~0;
	int ret;

	writel(readl(misc + 0x100) | BIT(0), misc + 0x100);
	ret = readl_poll_timeout(misc + 0x104, state,
				 state != U32_MAX && (state & 0x11) == 0x11, 10, 20000);
	if (!ret && readl_poll_timeout(dec->regs[LARB], busy, !busy, 10, 20000))
		ret = -EBUSY;
	if (ret) {
		writel(1, vld + 0x108);
		writel(0, vld + 0x108);
		readl(vld + 0x108);
		ret = readl_poll_timeout(misc + 0x104, state,
					 state != U32_MAX && (state & 0x11) == 0x11,
					 20, 1000000);
		if (readl_poll_timeout(dec->regs[LARB], busy, busy != U32_MAX && !busy,
				       20, 1000000))
			ret = -EBUSY;
	}
	if (!ret) {
		writel(1, vld + 0x108);
		writel(0, vld + 0x108);
		readl(vld + 0x108);
		ret = readl_poll_timeout(dec->regs[LARB], busy, !busy, 10, 20000);
	}
	dev_dbg(dec->dev, "break=%#x larb=%#x stop=%d\n", state, busy, ret);
	return ret;
}

static u32 frame_offset(const struct mt6853_dec *dec)
{
	return OFF_FRAME + dec->slot * SLOT_SIZE;
}

static u32 motion_offset(const struct mt6853_dec *dec)
{
	return OFF_MOTION + dec->slot * SLOT_SIZE;
}

static int validate_slice(struct mt6853_dec *dec, const u8 *data)
{
	u32 offset, index, zeros, code;
	u64 bits;

	if (dec->size < 13)
		return -EBADMSG;
	if (get_unaligned_be32(data) != 1)
		return -EBADMSG;
	if (data[4] == 0x41) {
		if (!dec->next_num || dec->next_num >= 30)
			return -EBADMSG;
		dec->number = dec->next_num;
		offset = 0;
	} else {
		offset = dec->header_size;
		if (dec->size < offset + 13 || memcmp(data, dec->headers, offset) ||
		    get_unaligned_be32(data + offset) != 1 || data[offset + 4] != 0x65)
			return -EBADMSG;
		dec->number = 0;
	}

	dec->nal_offset = offset + 1;
	dec->prefix = get_unaligned_be64(data + dec->nal_offset);
	offset += 5;
	for (index = offset + 2; index < dec->size; index++) {
		if (!data[index - 2] && !data[index - 1] &&
		    (data[index] < 3 || (index < offset + 8 && data[index] == 3)))
			return -EBADMSG;
	}
	bits = get_unaligned_be64(data + offset);
	if (dec->number) {
		if ((bits >> 57) != 0x4d || ((bits >> 41) & 0xffff) != dec->number ||
		    ((bits >> 25) & 0xffff) != 2 * dec->number || ((bits >> 21) & 15) != 12)
			return -EBADMSG;
		bits <<= 43;
	} else {
		if (bits >> 39 != 0x1110000)
			return -EBADMSG;
		bits <<= 25;
		if (bits >> 63)
			bits <<= 1;
		else if (bits >> 61 == 2)
			bits <<= 3;
		else
			return -EBADMSG;
		if (bits >> 46)
			return -EBADMSG;
		bits <<= 18;
	}

	for (zeros = 0; zeros <= 4 && !(bits >> 63); zeros++)
		bits <<= 1;
	if (zeros > 4)
		return -EBADMSG;
	code = (bits >> (63 - zeros)) - 1;
	dec->delta = code & 1 ? (int)(code + 1) / 2 : -(int)(code / 2);
	bits <<= zeros + 1;
	if (dec->delta < -8 || dec->delta > 12 || bits >> 61 != 7)
		return -EBADMSG;
	return 0;
}

static u32 read_bits(void __iomem *avc, unsigned int count)
{
	u32 value = readl(avc) >> (32 - count);

	readl(avc + 4 * count);
	return value;
}

static int parse_header(struct mt6853_dec *dec)
{
	void __iomem *avc = dec->regs[AVC];
	u32 done;

	if (readl(avc + 0x23c) || readl(avc + 0x23c) != (dec->number ? 5 : 7) ||
	    readl(avc + 0x23c) || read_bits(avc, 16) != dec->number)
		return -EBADMSG;
	if (!dec->number && readl(avc + 0x23c) > 1)
		return -EBADMSG;
	if (read_bits(avc, 16) != 2 * dec->number)
		return -EBADMSG;
	if (dec->number) {
		if (!read_bits(avc, 1) || readl(avc + 0x23c) || (readl(avc) & BIT(31)))
			return -EBADMSG;
		writel(1, avc + 0x22c);
		if (readl_poll_timeout(avc + 0x22c, done, done && done != U32_MAX, 1, 2000))
			return -ETIMEDOUT;
		if (read_bits(avc, 1))
			return -EBADMSG;
	} else if (read_bits(avc, 2)) {
		return -EBADMSG;
	}
	if ((int)readl(avc + 0x240) != dec->delta || readl(avc + 0x23c) ||
	    readl(avc + 0x240) || readl(avc + 0x240))
		return -EBADMSG;
	return 0;
}

static int fetch_slice(struct mt6853_dec *dec)
{
	void __iomem *vld = dec->regs[VLD], *avc = dec->regs[AVC];
	void __iomem *top = dec->regs[TOP];
	u32 stream = dec->dma + OFF_STREAM;
	u32 start = stream + dec->nal_offset, end = stream + dec->size + FIFO_PADDING;
	u32 scratch = dec->dma + OFF_SCRATCH;
	u32 ready, first, next, skip;
	int ret;

	writel(BIT(18), vld + 0xc0);
	writel(0x6600e007, avc + 0x84);
	writel(readl(top + 0x54) | BIT(0), top + 0x54);
	writel(6, dec->regs[MC] + 0x24);
	writel(start >> 6, vld + 0xb4);
	writel(end >> 6, vld + 0xb8);
	writel(readl(vld + 0xec) | BIT(28), vld + 0xec);
	writel(scratch, top + 0x28);
	writel(1, avc + 0x28c);
	writel(0, avc + 0x28c);
	ret = wait_vld(vld);
	if (ret)
		return ret;
	writel(readl(vld + 0x110) | BIT(0), vld + 0x110);
	writel(start, vld + 0xb0);
	writel(start, vld + 0xb0);
	writel(end, vld + 0x110);
	writel(1, avc + 0x28c);
	writel(BIT(8), vld + 0x108);
	writel(0, vld + 0x108);
	writel(0, vld + 0xcc);
	dma_wmb();
	writel(BIT(20), vld + 0x8c);
	ret = readl_poll_timeout(vld + 0xe8, ready,
				 ready != U32_MAX && (ready & BIT(0)), 5, 20000);
	if (ret)
		return ret;

	writel(BIT(23), vld + 0x8c);
	writel(0, avc + 0x28c);
	for (skip = start & 15; skip; skip--) {
		if ((readl(avc + 0x2c8) & BIT(11)) && skip > 1)
			return -EILSEQ;
		readl(avc + 0x20);
	}
	first = readl(avc);
	readl(avc + 0x80);
	next = readl(avc);
	if (first != upper_32_bits(dec->prefix) || next != lower_32_bits(dec->prefix))
		return -EBADMSG;
	return parse_header(dec);
}

static bool contained(struct mt6853_dec *dec, u32 addr, u32 size, u32 offset, u32 room)
{
	u32 start = dec->dma + offset;

	return addr >= start && size <= room && addr <= start + room - size;
}

static int program_reference(struct mt6853_dec *dec, u32 frame, u32 vectors)
{
	void __iomem *avc = dec->regs[AVC], *mc = dec->regs[MC];
	void __iomem *motion = dec->regs[MV];
	u32 number = dec->number;
	u32 ref_offset = OFF_FRAME + (dec->slot ^ 1) * SLOT_SIZE;
	u32 ref = dec->dma + ref_offset;
	u32 state, index;
	int ret;

	if (!number || number >= 30 || ref == frame || (ref & 511) ||
	    !contained(dec, ref, (dec->luma_size * 3 / 2), ref_offset, FRAME_SIZE))
		return -EINVAL;
	writel(0, mc + 0x564);
	writel(1, avc + 0x228);
	ret = readl_poll_timeout(avc + 0x228, state, !(state & BIT(0)), 1, 2000);
	if (ret)
		return ret;
	writel(0x10000, avc + 0xa0);
	writel(number, avc + 0xa4);
	for (index = 0; index < 32; index++) {
		writel(frame, mc + 0x3dc + index * 4);
		writel(frame + dec->luma_size, mc + 0xb60 + index * 4);
		writel(0, motion + index * 4);
	}
	for (index = 0; index < 32; index++) {
		writel(ref, mc + 0x3dc + index * 4);
		writel(ref + dec->luma_size, mc + 0xb60 + index * 4);
		writel(vectors >> 4, motion + 0x180 + index * 4);
	}
	writel(number - 1, avc + 0xa8);
	writel(0x200000 | ((number - 1) * 2), motion);
	writel(0x600000 | ((number - 1) * 2), motion + 4);
	writel(number * 2, motion + 0x204);
	writel(number * 2, motion + 0x208);
	writel(number * 2, motion + 0x200);
	for (index = 0; index < 32; index++) {
		if (readl(mc + 0x3dc + index * 4) != ref ||
		    readl(mc + 0xb60 + index * 4) != ref + dec->luma_size ||
		    readl(motion + 0x180 + index * 4) != vectors >> 4)
			return -EIO;
	}
	return 0;
}

static int arm_picture(struct mt6853_dec *dec)
{
	void __iomem *avc = dec->regs[AVC], *mc = dec->regs[MC];
	void __iomem *top = dec->regs[TOP], *misc = dec->regs[MISC];
	void __iomem *motion = dec->regs[MV];
	u32 frame = dec->dma + frame_offset(dec);
	u32 chroma = frame + dec->luma_size;
	u32 vectors = dec->dma + motion_offset(dec);
	u32 work0 = dec->dma + OFF_WORK0;
	u32 work1 = dec->dma + OFF_WORK1;
	u32 word;
	int ret;

	if (!contained(dec, frame, (dec->luma_size * 3 / 2), frame_offset(dec), FRAME_SIZE) ||
	    !contained(dec, vectors, dec->mv_size, motion_offset(dec), MV_SIZE) ||
	    !contained(dec, work0, WORK_SIZE, OFF_WORK0, WORK_SIZE) ||
	    !contained(dec, work1, WORK_SIZE, OFF_WORK1, WORK_SIZE) ||
	    (frame & 511) || (chroma & 255))
		return -ERANGE;

	writel(0x342c31, avc + 0x88);
	writel(((dec->mb_rows - 1) << 16) | (dec->mb_cols - 1), top + 0x68);
	writel(0, top + 0x100);
	writel(0x10000, avc + 0x90);
	writel(0x21, avc + 0x94);
	word = readl(avc + 0x8c);
	writel((word & ~0x1ffff), avc + 0x8c);
	word = readl(avc + 0x98);
	writel((dec->number ? 0xa000 : 0x10e000) | (word & 0x1fff), avc + 0x98);
	if (dec->number) {
		ret = program_reference(dec, frame, vectors);
		if (ret)
			return ret;
	}

	writel(readl(motion + 0x220) | BIT(5), motion + 0x220);
	writel(3, misc + 4);
	writel(MC_LAYOUT, mc + 0x90);
	writel(0xffffffff, top + 0x58);
	writel(dec->width, mc + 0x208);
	writel(dec->coded_height, mc + 0x20c);
	writel(0x10, misc + 4);
	writel((dec->coded_height << 16) | dec->width, top + 0x70);
	writel(0x7fffbcb7, avc + 0x280);
	writel(0x7fffbcb7, avc + 0x26c);
	writel(1, mc + 0x220);
	writel(frame >> 9, mc + 0x224);
	writel(chroma >> 8, mc + 0x228);
	writel(1, mc + 0x250);
	writel(3, mc + 0x238);
	writel(dec->mb_cols - 1, mc + 0x260);
	writel(dec->mb_rows - 1, mc + 0x264);
	writel(dec->mb_cols, mc + 0x22c);
	writel((frame + (dec->luma_size * 3 / 2)) >> 4, mc + 0x850);
	writel(frame >> 4, mc + 0x854);
	writel(1, mc + 0x858);
	writel(0x20000, mc + 0x5e4);
	writel(frame, mc + 0x560);
	writel(dec->luma_size, mc + 0x55c);
	writel(dec->mb_cols, mc + 0x980);
	writel(0xf900a03b, avc + 0x2c8);
	writel(0x8009101, avc + 0x2d0);
	writel(0xffffffff, avc + 0x2b4);
	writel(0xffffffff, avc + 0x2b8);
	writel(vectors >> 4, motion + 0x20c);
	writel((dec->number ? 0xc0000 : 0xe0000) |
	       (dec->delta & 0x7f), avc + 0x9c);
	ret = readl_poll_timeout(avc + 0x25c, word,
				 word != U32_MAX && !(word & BIT(30)), 5, 20000);
	if (ret)
		return ret;
	writel(readl(mc + 0x5e4) | 0x1000, mc + 0x5e4);
	writel(readl(mc + 0x920) | 0x1000000, mc + 0x920);
	writel((readl(mc + 0x768) & ~7) | MC_LAYOUT, mc + 0x768);
	writel(dec->mb_cols * dec->mb_rows, top + 0x6c);
	writel(0xffffffff, top + 0x50);
	writel(work0, mc + 0xa20);
	writel(work1, mc + 0xa24);
	writel(0x8001201, avc + 0x2d0);
	writel(0x204008, avc + 0x2d4);
	readl(avc);
	writel((readl(top + 0x9c) & ~0x1fff) | 0x800, top + 0x9c);
	writel(readl(misc + 0x28) | 1, misc + 0x28);
	writel(frame, misc + 0x3c);
	writel(frame + (dec->luma_size * 3 / 2), misc + 0x40);
	writel(vectors, misc + 0x54);
	writel(vectors + dec->mv_size, misc + 0x58);
	writel(0x6600e007, avc + 0x84);

	if (readl(mc + 0x224) != frame >> 9 || readl(mc + 0x228) != chroma >> 8 ||
	    readl(mc + 0x560) != frame || readl(misc + 0x3c) != frame ||
	    readl(misc + 0x40) != frame + (dec->luma_size * 3 / 2) ||
	    readl(mc + 0x55c) != dec->luma_size ||
	    readl(top + 0x70) != ((dec->coded_height << 16) | dec->width) ||
	    readl(misc + 0x54) != vectors || readl(motion + 0x20c) != vectors >> 4) {
		dev_err(dec->dev, "readback mc224=%#x mc228=%#x mc560=%#x misc3c=%#x misc54=%#x mv20c=%#x\n",
			readl(mc + 0x224), readl(mc + 0x228), readl(mc + 0x560),
			readl(misc + 0x3c), readl(misc + 0x54), readl(motion + 0x20c));
		return -EIO;
	}
	return 0;
}

static int check_ready(struct mt6853_dec *dec)
{
	u32 sys, status, picture, config;
	int ret;

	ret = regmap_read(dec->sys, 0, &sys);
	if (ret)
		return ret;
	status = readl(dec->regs[MISC] + 0xa4);
	picture = readl(dec->regs[AVC] + 0x278);
	config = readl(dec->regs[AVC] + 0x84);

	if (!(sys & BIT(0)) || (status & BIT(16)) || (picture & BIT(31)) ||
	    !config || readl(dec->regs[MC] + 0x560) != dec->dma + frame_offset(dec) ||
	    readl(dec->regs[LARB]))
		return -EIO;
	return 0;
}

static void ack_irq(void __iomem *misc)
{
	u32 status = readl(misc + 0xa4);

	writel(status | 0x11, misc + 0xa4);
	writel(readl(misc + 0xa4) & ~0x10, misc + 0xa4);
}

static irqreturn_t vdec_irq(int irq, void *data)
{
	struct vdec_run *run = data;

	disable_irq_nosync(irq);
	complete(&run->done);
	return IRQ_HANDLED;
}

static int finish_picture(struct mt6853_dec *dec, struct platform_device *pdev)
{
	struct vdec_run run;
	u32 status, sys, xmb, ymb, finish, picture;
	bool fired;
	int irq, ret;

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;
	init_completion(&run.done);
	ret = request_irq(irq, vdec_irq, IRQF_NO_AUTOEN, "mt6853-vdec", &run);
	if (ret)
		return ret;

	dma_wmb();
	writel(1, dec->regs[AVC] + 0x238);
	dsb(sy);
	enable_irq(irq);
	fired = wait_for_completion_timeout(&run.done, msecs_to_jiffies(500));
	disable_irq(irq);
	ret = regmap_read_poll_timeout(dec->sys, 0, sys, (sys & 0x11) == 1, 10, 20000);
	status = readl(dec->regs[MISC] + 0xa4);
	xmb = readl(dec->regs[MC] + 0x28);
	ymb = readl(dec->regs[MC] + 0x2c);
	finish = readl(dec->regs[AVC] + 0x274);
	picture = readl(dec->regs[AVC] + 0x278);
	dev_dbg(dec->dev, "irq=%d sys=%#x misc=%#x mb=%u/%u finish=%#x pic=%#x larb=%#x\n",
		 fired, sys, status, xmb, ymb, finish, picture, readl(dec->regs[LARB]));
	if (!ret && (status & BIT(16)))
		ack_irq(dec->regs[MISC]);
	if (!ret && (!fired || !(status & BIT(16))))
		ret = -ETIMEDOUT;
	if (!ret && (!(finish & 1) || !(picture & BIT(31)) ||
		     xmb != dec->mb_cols - 1 || ymb != dec->mb_rows - 1))
		ret = -EBADMSG;
	free_irq(irq, &run);
	return ret;
}

static int check_guards(struct mt6853_dec *dec)
{
	static const unsigned int guards[] = {
		0, OFF_STREAM + STREAM_SIZE, OFF_SCRATCH + SCRATCH_SIZE,
		OFF_FRAME + FRAME_SIZE, OFF_MOTION + MV_SIZE,
		OFF_FRAME + SLOT_SIZE + FRAME_SIZE, OFF_MOTION + SLOT_SIZE + MV_SIZE,
		OFF_WORK0 + WORK_SIZE, OFF_WORK1 + WORK_SIZE,
	};
	unsigned int index;

	dma_rmb();
	for (index = 0; index < ARRAY_SIZE(guards); index++) {
		if (memchr_inv(dec->cpu + guards[index], FILL, GUARD)) {
			dec->unsafe = true;
			dev_err(dec->dev, "guard %u corrupted\n", index);
			return -EOVERFLOW;
		}
	}
	return 0;
}

int mt6853_dec_init(struct platform_device *pdev, struct mt6853_dec *dec)
{
	struct device *dev = &pdev->dev;
	int ret;

	dec->dev = dev;
	ret = map_windows(pdev, dec);
	if (ret)
		return ret;
	ret = of_reserved_mem_region_to_resource(dev->of_node, 0, &dec->pool);
	if (ret)
		return ret;
	if (dec->pool.end > U32_MAX || resource_size(&dec->pool) < ALLOC_SIZE)
		return -ERANGE;
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	ret = devm_of_reserved_mem_device_init(dev);
	if (ret)
		return ret;
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;
	dec->clocks[0].id = "larb";
	dec->clocks[1].id = "vdec";
	return devm_clk_bulk_get(dev, ARRAY_SIZE(dec->clocks), dec->clocks);
}

void mt6853_dec_free(struct mt6853_dec *dec)
{
	if (!dec->cpu)
		return;
	if (dec->unsafe || check_guards(dec)) {
		dev_err(dec->dev, "DMA buffers quarantined until reboot\n");
		return;
	}
	dma_free_noncoherent(dec->dev, ALLOC_SIZE, dec->cpu, dec->dma, DMA_BIDIRECTIONAL);
	dec->cpu = NULL;
}

int mt6853_dec_alloc(struct mt6853_dec *dec, u32 width, u32 height)
{
	if (dec->unsafe || dec->cpu)
		return -EIO;
	if (!width || !height || width > 1920 || height > 1080 || width % 16 || height % 2)
		return -EINVAL;
	dec->width = width;
	dec->height = height;
	dec->coded_height = ALIGN(height, 16);
	dec->mb_cols = width / 16;
	dec->mb_rows = dec->coded_height / 16;
	dec->luma_size = width * ALIGN(height, 32);
	dec->mv_size = dec->mb_cols * dec->mb_rows * 64 + 512;
	dec->slot = 0;
	dec->next_num = 0;
	dec->cpu = dma_alloc_noncoherent(dec->dev, ALLOC_SIZE, &dec->dma,
					 DMA_BIDIRECTIONAL, GFP_KERNEL);
	if (!dec->cpu)
		return -ENOMEM;
	if (!IS_ALIGNED(dec->dma, SZ_4K) || dec->dma < dec->pool.start ||
	    dec->dma > dec->pool.end - ALLOC_SIZE + 1) {
		dma_free_noncoherent(dec->dev, ALLOC_SIZE, dec->cpu, dec->dma,
				     DMA_BIDIRECTIONAL);
		dec->cpu = NULL;
		return -ERANGE;
	}
	memset(dec->cpu, FILL, ALLOC_SIZE);
	return 0;
}

static void unpack_plane(u8 *dst, const u8 *src, u32 width, u32 height, u32 rows)
{
	u32 top, left, row;

	for (top = 0; top < height; top += rows) {
		for (left = 0; left < width; left += 16) {
			for (row = 0; row < min(rows, height - top); row++)
				memcpy(dst + (top + row) * width + left, src + row * 16, 16);
			src += rows * 16;
		}
	}
}

static int run_decoder(struct mt6853_dec *dec)
{
	struct device *dev = dec->dev;
	struct clk_bulk_data *clocks = dec->clocks;
	unsigned int count = ARRAY_SIZE(dec->clocks);
	bool reset_done = false;
	int ret, suspend;

	memset(dec->cpu + OFF_SCRATCH, 0, SCRATCH_SIZE);
	memset(dec->cpu + frame_offset(dec), 0, FRAME_SIZE);
	memset(dec->cpu + motion_offset(dec), 0, MV_SIZE);
	memset(dec->cpu + OFF_WORK0, 0, WORK_SIZE);
	memset(dec->cpu + OFF_WORK1, 0, WORK_SIZE);
	ret = pm_runtime_resume_and_get(dev);
	if (ret < 0)
		return ret;
	dma_sync_single_for_device(dev, dec->dma, ALLOC_SIZE, DMA_BIDIRECTIONAL);
	ret = clk_bulk_prepare_enable(count, clocks);
	if (!ret) {
		if (clk_get_rate(clocks[1].clk) != 218400000)
			ret = -ERANGE;
		if (!ret)
			ret = prepare_larb(dec);
		if (!ret)
			ret = reset_decoder(dec);
		if (!ret)
			reset_done = true;
		if (!ret)
			ret = fetch_slice(dec);
		if (!ret)
			ret = arm_picture(dec);
		if (!ret)
			ret = check_ready(dec);
		if (!ret)
			ret = finish_picture(dec, to_platform_device(dev));
		if (reset_done) {
			int stopped = stop_decoder(dec);

			if (stopped) {
				dec->unsafe = true;
				ret = stopped;
			}
		}
		clk_bulk_disable_unprepare(count, clocks);
	}
	suspend = pm_runtime_put_sync_suspend(dev);
	if (suspend < 0 || !pm_runtime_suspended(dev))
		ret = suspend < 0 ? suspend : -EBUSY;
	if (dec->unsafe)
		return ret;
	dma_sync_single_for_cpu(dev, dec->dma, ALLOC_SIZE, DMA_BIDIRECTIONAL);
	if (check_guards(dec))
		return -EOVERFLOW;
	return ret;
}

int mt6853_decode(struct mt6853_dec *dec, const u8 *src, u32 size, u8 *dst)
{
	void *stream;
	const u8 *frame;
	int ret;

	if (dec->unsafe || !dec->cpu || !src || !dst)
		return -EIO;
	if (!size || size > MT6853_VDEC_PAYLOAD)
		return -EINVAL;
	stream = dec->cpu + OFF_STREAM;
	dec->size = size;
	memcpy(stream, src, size);
	memset(stream + size, 0, FIFO_PADDING);
	ret = validate_slice(dec, stream);
	dec->next_num = 0;
	if (ret)
		return ret;
	ret = run_decoder(dec);
	if (ret)
		return ret;
	frame = dec->cpu + frame_offset(dec);
	unpack_plane(dst, frame, dec->width, dec->height, 32);
	unpack_plane(dst + dec->width * dec->height, frame + dec->luma_size,
		     dec->width, dec->height / 2, 16);
	dec->next_num = dec->number + 1;
	dec->slot ^= 1;
	return 0;
}
