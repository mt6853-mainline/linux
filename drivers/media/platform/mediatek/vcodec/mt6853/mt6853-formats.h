#ifndef MT6853_FORMATS_H
#define MT6853_FORMATS_H

#include <linux/unaligned.h>
#include <linux/videodev2.h>

struct mt6853_format {
	u32 width;
	u32 height;
	u8 vui_range_bit;
	u8 length;
	u8 headers[32];
};

static const struct mt6853_format formats[] = {
	{ 640, 480, 82, 30, {
		0, 0, 0, 1, 0x67, 0x42, 0, 0x28, 0x8d, 0x8d, 0x40, 0x50, 0x1e, 0xd3, 0x70,
		0x10, 0xd0, 0x60, 0x78, 0x44, 0x23, 0x70, 0, 0, 0, 1, 0x68, 0xca, 0x43, 0xc8,
	} },
	{ 1280, 720, 86, 30, {
		0, 0, 0, 1, 0x67, 0x42, 0, 0x28, 0x8d, 0x8d, 0x40, 0x28, 0x02, 0xdd, 0x37,
		0x01, 0x0d, 0x06, 0x07, 0x84, 0x42, 0x37, 0, 0, 0, 1, 0x68, 0xca, 0x43, 0xc8,
	} },
	{ 1920, 1080, 96, 32, {
		0, 0, 0, 1, 0x67, 0x42, 0, 0x28, 0x8d, 0x8d, 0x40, 0x3c, 1, 0x13, 0xf2, 0xcd,
		0xc0, 0x43, 0x41, 0x81, 0xe1, 0x10, 0x8d, 0xc0, 0, 0, 0, 1, 0x68, 0xca, 0x43, 0xc8,
	} },
};

struct mt6853_color {
	u32 space;
	u32 transfer;
	u32 matrix;
	u32 range;
	u32 vui;
};

static const struct mt6853_color colors[] = {
	{ V4L2_COLORSPACE_SRGB, V4L2_XFER_FUNC_SRGB, V4L2_YCBCR_ENC_601,
	  V4L2_QUANTIZATION_FULL_RANGE, 0x010d06 },
	{ V4L2_COLORSPACE_SMPTE170M, V4L2_XFER_FUNC_709, V4L2_YCBCR_ENC_601,
	  V4L2_QUANTIZATION_LIM_RANGE, 0x060606 },
	{ V4L2_COLORSPACE_REC709, V4L2_XFER_FUNC_709, V4L2_YCBCR_ENC_709,
	  V4L2_QUANTIZATION_LIM_RANGE, 0x010101 },
	{ V4L2_COLORSPACE_BT2020, V4L2_XFER_FUNC_709, V4L2_YCBCR_ENC_BT2020,
	  V4L2_QUANTIZATION_LIM_RANGE, 0x090e09 },
};

static struct mt6853_color select_color(const struct v4l2_pix_format *pix)
{
	static const u8 matrices[] = {
		[V4L2_YCBCR_ENC_601] = 6,
		[V4L2_YCBCR_ENC_709] = 1,
		[V4L2_YCBCR_ENC_XV601] = 6,
		[V4L2_YCBCR_ENC_XV709] = 1,
		[V4L2_YCBCR_ENC_BT2020] = 9,
		[V4L2_YCBCR_ENC_BT2020_CONST_LUM] = 10,
		[V4L2_YCBCR_ENC_SMPTE240M] = 7,
	};
	static const u8 transfers[] = {
		[V4L2_XFER_FUNC_709] = 1,
		[V4L2_XFER_FUNC_SRGB] = 13,
		[V4L2_XFER_FUNC_SMPTE240M] = 7,
		[V4L2_XFER_FUNC_NONE] = 8,
		[V4L2_XFER_FUNC_SMPTE2084] = 16,
	};
	struct mt6853_color color = colors[0];
	unsigned int index;

	for (index = 0; index < ARRAY_SIZE(colors); index++)
		if (pix->colorspace == colors[index].space)
			color = colors[index];

	if (pix->ycbcr_enc < ARRAY_SIZE(matrices) && matrices[pix->ycbcr_enc]) {
		color.matrix = pix->ycbcr_enc;
		color.vui = (color.vui & ~0xff) | matrices[color.matrix];
	}
	if (pix->xfer_func < ARRAY_SIZE(transfers) && transfers[pix->xfer_func] &&
	    pix->xfer_func != color.transfer) {
		color.transfer = pix->xfer_func;
		color.vui = (color.vui & ~0xff00) | (transfers[color.transfer] << 8);
	}
	if (pix->quantization == V4L2_QUANTIZATION_FULL_RANGE ||
	    pix->quantization == V4L2_QUANTIZATION_LIM_RANGE)
		color.range = pix->quantization;
	return color;
}

static inline void mt6853_write_headers(const struct mt6853_format *mode,
					const struct mt6853_color *color, u8 *output)
{
	u8 *field = output + 4 + mode->vui_range_bit / 8;
	unsigned int shift = 6 - mode->vui_range_bit % 8;
	u32 bits = BIT(24) | color->vui;
	u32 word;

	if (color->range == V4L2_QUANTIZATION_FULL_RANGE)
		bits |= BIT(25);
	memcpy(output, mode->headers, mode->length);
	word = get_unaligned_be32(field) & ~(GENMASK(25, 0) << shift);
	put_unaligned_be32(word | (bits << shift), field);
}

#endif
