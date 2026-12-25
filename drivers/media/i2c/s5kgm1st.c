// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung S5KGM1ST 48 MP Quad-Bayer MIPI CSI-2 sensor driver.
 *
 * realme V5 (RMX2111 / Project 20611) main rear camera (cam0 on i2c2,
 * 7-bit address 0x2d).  Modes: 4000x3000 and 2000x1500 @ 30 fps,
 * 4-lane MIPI, 24 MHz MCLK from CAMTG.
 *
 * Register tables extracted from the OPPO/realme 4.14 vendor driver
 * (s5kgm1st_mipi_raw_20611/s5kgm1stmipiraw_Sensor.c).
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>

#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>

#define S5KGM1ST_REG_CHIP_ID		CCI_REG16(0x0000)
#define S5KGM1ST_CHIP_ID		0xf8d1

#define S5KGM1ST_REG_FRAME_COUNT	CCI_REG8(0x0005)
#define S5KGM1ST_REG_MODE_SELECT	CCI_REG8(0x0100)
#define S5KGM1ST_MODE_STANDBY		0x00
#define S5KGM1ST_MODE_STREAMING		0x01

#define S5KGM1ST_REG_EXPOSURE		CCI_REG16(0x0202)
#define S5KGM1ST_EXPOSURE_MIN		4
#define S5KGM1ST_EXPOSURE_MARGIN	5
#define S5KGM1ST_EXPOSURE_DEFAULT	0x0400

#define S5KGM1ST_REG_ANALOG_GAIN	CCI_REG16(0x0204)
#define S5KGM1ST_ANA_GAIN_MIN		32
#define S5KGM1ST_ANA_GAIN_MAX		512
#define S5KGM1ST_ANA_GAIN_DEFAULT	32

#define S5KGM1ST_REG_FLL		CCI_REG16(0x0340)
#define S5KGM1ST_FLL_MAX		0xfff0

#define S5KGM1ST_LINK_FREQ		576000000ULL
#define S5KGM1ST_PIXEL_RATE		482000000ULL
#define S5KGM1ST_LINE_LENGTH_PRE	5024
#define S5KGM1ST_FRAME_LENGTH_PRE	3194
#define S5KGM1ST_LINE_LENGTH_C2		2512
#define S5KGM1ST_FRAME_LENGTH_C2	3184

#define S5KGM1ST_WIDTH			4000
#define S5KGM1ST_HEIGHT			3000
#define S5KGM1ST_BIN_WIDTH		2000
#define S5KGM1ST_BIN_HEIGHT		1500

#define S5KGM1ST_MBUS_CODE		MEDIA_BUS_FMT_SGRBG10_1X10
#define S5KGM1ST_TNP_CHUNK_WORDS	64

struct s5kgm1st_mode {
	unsigned int width;
	unsigned int height;
	unsigned int line_length;
	unsigned int frame_length;
	const struct cci_reg_sequence *regs;
	unsigned int num_regs;
};

struct s5kgm1st {
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct v4l2_ctrl_handler ctrl_handler;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *analogue_gain;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *pixel_rate;
	struct v4l2_ctrl *link_freq;
	s64 link_freq_val;

	struct i2c_client *client;
	struct regmap *regmap;
	struct device *dev;
	struct clk *xclk;
	struct regulator_bulk_data supplies[3];
	struct gpio_desc *reset;
	const struct s5kgm1st_mode *cur_mode;
	bool initialized;
	bool streaming;
};

static const struct regulator_bulk_data s5kgm1st_supplies[] = {
	{ .supply = "avdd" },
	{ .supply = "dvdd" },
	{ .supply = "dovdd" },
};

static const u16 s5kgm1st_tnp_init1[] = {
	0x126f, 0x0000, 0x0000, 0xf000, 0xbb9e, 0x0000, 0x0000, 0x0000,
	0x0000, 0x0000, 0x0000, 0xe92d, 0x5fff, 0x48ff, 0x468b, 0x4617,
	0x6800, 0x469a, 0xea4f, 0x4910, 0xb280, 0x4680, 0x4601, 0x2200,
	0x4648, 0xf000, 0xfb02, 0x4df9, 0xf895, 0x006d, 0x2802, 0xd035,
	0x2402, 0x4ef7, 0x4653, 0xf8b6, 0x02b8, 0xfbb0, 0xf0f4, 0xf8a6,
	0x02b8, 0xf8d5, 0x1114, 0xf506, 0x762e, 0x4361, 0xf8c5, 0x1114,
	0xf8b5, 0x118c, 0x1a41, 0xb289, 0xf825, 0x1b98, 0xf835, 0x2c14,
	0x4362, 0x1e52, 0xfb00, 0x1002, 0xf8b5, 0x10f2, 0xfb07, 0xf204,
	0x4408, 0xf8c5, 0x00f8, 0x4659, 0x9800, 0xf000, 0xfadb, 0x8830,
	0x4641, 0x4360, 0x8030, 0x6fe8, 0x2201, 0xfbb0, 0xf0f4, 0x67e8,
	0xb004, 0x4648, 0xe8bd, 0x5ff0, 0xf000, 0xbac7, 0x2401, 0xe7c8,
	0xe92d, 0x41f0, 0x4680, 0x48d8, 0x2200, 0x6841, 0x0c0d, 0xb28e,
	0x4631, 0x4628, 0xf000, 0xfab9, 0x4cd7, 0x4fd5, 0x7820, 0xf897,
	0x128b, 0xfb10, 0xf001, 0x7020, 0x4640, 0xf000, 0xfab8, 0x7820,
	0xf897, 0x128b, 0x2201, 0xfbb0, 0xf0f1, 0x7020, 0x4631, 0x4628,
	0xe8bd, 0x41f0, 0xf000, 0xbaa1, 0xe92d, 0x47ff, 0x4681, 0x48c6,
	0x4617, 0x4688, 0x6880, 0x461c, 0xb285, 0x0c06, 0x2200, 0x4629,
	0x4630, 0xf000, 0xfa92, 0x4623, 0x463a, 0x4641, 0x4648, 0xf000,
	0xfa9b, 0x4ac1, 0x8890, 0xb3f0, 0x48be, 0xf890, 0x10ba, 0xb3d1,
	0xf8d0, 0x0128, 0x6811, 0x4288, 0xd300, 0x4608, 0x0a01, 0xfab1,
	0xf081, 0xf1c0, 0x0017, 0x40c1, 0xeb02, 0x0040, 0xb2c9, 0x8903,
	0x88c2, 0x1a9b, 0x434b, 0x3380, 0xeb02, 0x2223, 0x9200, 0x8a43,
	0x8a02, 0x1a9b, 0x434b, 0x3380, 0xeb02, 0x2223, 0x9201, 0x8b83,
	0x8b42, 0x1a9b, 0x434b, 0x3380, 0xeb02, 0x2223, 0x9202, 0x8cc2,
	0x8c80, 0x1a12, 0x434a, 0x3280, 0xeb00, 0x2022, 0x9003, 0x2200,
	0x4668, 0xf854, 0x1022, 0xf850, 0x3022, 0x4359, 0x0b09, 0xf844,
	0x1022, 0x1c52, 0xe000, 0xe001, 0x2a04, 0xd3f2, 0xb004, 0x4629,
	0x4630, 0xe8bd, 0x47f0, 0x2201, 0xf000, 0xba3f, 0xe92d, 0x41f0,
	0xf44f, 0x717a, 0xfbb0, 0xf2f1, 0xfbb0, 0xf5f1, 0xfb01, 0x0712,
	0x2400, 0x4e93, 0xe006, 0xf248, 0x01e8, 0x4348, 0x0b40, 0xf000,
	0xfa40, 0x1c64, 0x6b70, 0x42ac, 0xea4f, 0x0090, 0xd3f3, 0x4378,
	0xe8bd, 0x41f0, 0xeb00, 0x1040, 0x0b40, 0xf000, 0xba32, 0xb570,
	0x2400, 0x4d8a, 0xe00c, 0xf5a0, 0x427f, 0x3afe, 0xd013, 0x1e52,
	0xd014, 0xf891, 0x110e, 0xf000, 0xfa29, 0x1c64, 0x2c14, 0xd205,
	0xeb05, 0x0184, 0xf8b1, 0x010c, 0x2800, 0xd1ec, 0x497d, 0x2004,
	0xf8a1, 0x06ca, 0xbd70, 0xf891, 0x010e, 0xe005, 0xf891, 0x010e,
	0xf44f, 0x717a, 0xfb10, 0xf001, 0xf000, 0xfa15, 0xe7e5, 0xb570,
	0x2400, 0x4d76, 0xe00c, 0xf5a0, 0x427f, 0x3afe, 0xd013, 0x1e52,
	0xd014, 0xf891, 0x115e, 0xf000, 0xfa01, 0x1c64, 0x2c14, 0xd205,
	0xeb05, 0x0184, 0xf8b1, 0x015c, 0x2800, 0xd1ec, 0x4969, 0x2002,
	0xf8a1, 0x06ca, 0xbd70, 0xf891, 0x015e, 0xe005, 0xf891, 0x015e,
	0xf44f, 0x717a, 0xfb10, 0xf001, 0xf000, 0xf9ed, 0xe7e5, 0xb5f8,
	0x4d60, 0xf8b5, 0x06ca, 0x2803, 0xd15b, 0x4e5f, 0xf896, 0x0038,
	0xb190, 0xf896, 0x0039, 0x280a, 0xd80e, 0x2400, 0xe008, 0xeb06,
	0x0044, 0x1932, 0x8f40, 0x2101, 0x324e, 0xf000, 0xf9d9, 0x1c64,
	0xf896, 0x0039, 0x42a0, 0xd8f2, 0xf8d5, 0x06dc, 0x4780, 0xf896,
	0x002e, 0xf44f, 0x717a, 0xfb10, 0xf001, 0xf000, 0xf9c4, 0x2002,
	0xf000, 0xf9cb, 0x2001, 0xf000, 0xf9cd, 0x494d, 0x2000, 0x8348,
	0x4c4b, 0xf894, 0x20fb, 0x834a, 0xf895, 0x10ac, 0xb1b1, 0xf885,
	0x0748, 0xf000, 0xf9c4, 0x4606, 0x4630, 0xf000, 0xf9c5, 0xf8d4,
	0x1264, 0x4281, 0xd201, 0x2101, 0xe000, 0x2100, 0xf895, 0x0748,
	0xf88d, 0x0000, 0xf89d, 0x0000, 0x4308, 0xd0ed, 0xf895, 0x0698,
	0x2800, 0xd00e, 0x2201, 0x0214, 0xf648, 0x25f8, 0x4621, 0x4628,
	0xf000, 0xf9af, 0x4621, 0x4628, 0xe8bd, 0x40f8, 0x2200, 0xf000,
	0xb9a8, 0xbdf8, 0xe92d, 0x41f0, 0x4c34, 0x4932, 0x4606, 0xf894,
	0x7069, 0x8889, 0xf894, 0x2081, 0x2000, 0xb1c1, 0x4621, 0xf8d1,
	0x1094, 0xb172, 0xb18f, 0x4608, 0xf000, 0xf998, 0x4605, 0x6fe0,
	0xf000, 0xf994, 0x4285, 0xd202, 0xf8d4, 0x0094, 0xe026, 0x6fe0,
	0xe024, 0x2f00, 0xd1fb, 0x2a00, 0xd024, 0x4608, 0xe01e, 0x491e,
	0x8e0d, 0x6b49, 0x424b, 0xb177, 0x4820, 0x6f80, 0xe010, 0x4242,
	0xe000, 0x4602, 0x2900, 0xdb0f, 0x428a, 0xdd0f, 0x4630, 0xe8bd,
	0x41f0, 0xf000, 0xb978, 0x2a00, 0xd00c, 0x4817, 0xf8d0, 0x008c,
	0xb125, 0x2800, 0xdaed, 0xe7ea, 0x4619, 0xe7ed, 0xf000, 0xf970,
	0x60e0, 0x2001, 0xe8bd, 0x81f0, 0xe92d, 0x5ff3, 0xf8df, 0xa024,
	0x460c, 0xf8ba, 0x04be, 0xb108, 0xf000, 0xf967, 0x4e0b, 0x8830,
	0x2801, 0xd119, 0x2c00, 0xd117, 0xe011, 0x0020, 0x9046, 0x0020,
	0x302c, 0x0020, 0x302e, 0x0020, 0x8025, 0x0020, 0x0060, 0x0020,
	0xe00d, 0x0040, 0x0070, 0x0020, 0xa02b, 0x0020, 0x0036, 0x4d6f,
	0x8928, 0xb118, 0x1e40, 0x8128, 0xe8bd, 0x9ffc, 0xf8df, 0x91b4,
	0xf8d9, 0x0000, 0xf8b0, 0x02d6, 0xb138, 0x8930, 0x1c40, 0xb280,
	0x8130, 0x28ff, 0xd901, 0x89e8, 0x8130, 0x4866, 0xf04f, 0x0800,
	0xf8c6, 0x800c, 0xf8b0, 0xb05e, 0xf240, 0x31ff, 0x200b, 0xf000,
	0xf931, 0xf8d9, 0x0000, 0x2700, 0x463c, 0xf8b0, 0x12d4, 0xb121,
	0x9800, 0xf000, 0xf918, 0x4607, 0xe00b, 0xf8b0, 0x02d6, 0xb140,
	0x8930, 0x89e9, 0x4288, 0xd304, 0x9800, 0xf7ff, 0xff5b, 0x4607,
	0x2401, 0x4638, 0xf000, 0xf91b, 0xf8d9, 0x0000, 0xf8b0, 0x02d6,
	0xb908, 0xf8a6, 0x8002, 0xb3c7, 0x4647, 0xf8a6, 0x8008, 0xf000,
	0xf913, 0x68f0, 0x6130, 0x8d68, 0xb350, 0x8da8, 0xbb50, 0xf000,
	0xf910, 0x89a8, 0xb320, 0xb31c, 0x6b70, 0x88aa, 0xf8da, 0x1508,
	0xb1ca, 0x4288, 0xdb0c, 0xfb90, 0xf3f1, 0xfb90, 0xf2f1, 0xfb01,
	0x0313, 0xebb3, 0x0f61, 0xdd00, 0x1c52, 0xfb01, 0x0012, 0xe00b,
	0xfb91, 0xf3f0, 0xfb91, 0xf2f0, 0xfb00, 0x1313, 0xebb3, 0x0f60,
	0xdd00, 0x1c52, 0x4350, 0x1a40, 0x68f1, 0xeb01, 0x0040, 0x60f0,
	0x8da8, 0xb110, 0x89f0, 0x8730, 0x85af, 0x4658, 0xe8bd, 0x5ffc,
	0xf000, 0xb8e4, 0xb570, 0x4930, 0x4604, 0x2000, 0xf8c1, 0x0530,
	0x482f, 0x2200, 0x68c1, 0x0c0d, 0xb28e, 0x4631, 0x4628, 0xf000,
	0xf86c, 0x4620, 0xf000, 0xf8d7, 0x4631, 0x4628, 0xe8bd, 0x4070,
	0x2201, 0xf000, 0xb862, 0xb510, 0x2200, 0xf2af, 0x5167, 0x4824,
	0xf000, 0xf8ce, 0x4c22, 0x2201, 0xf2af, 0x41d9, 0x6020, 0x4821,
	0xf000, 0xf8c6, 0x2200, 0xf2af, 0x41a1, 0x6060, 0x481f, 0xf000,
	0xf8bf, 0x2200, 0xf2af, 0x31e9, 0x60a0, 0x481c, 0xf000, 0xf8b8,
	0x2200, 0xf2af, 0x31b7, 0x481a, 0xf000, 0xf8b2, 0x2200, 0xf2af,
	0x3173, 0x4818, 0xf000, 0xf8ac, 0x2200, 0xf2af, 0x312f, 0x4816,
	0xf000, 0xf8a6, 0x2200, 0xf2af, 0x2175, 0x4814, 0xf000, 0xf8a0,
	0x2200, 0xf2af, 0x11ed, 0x4812, 0xf000, 0xf89a, 0x2200, 0xf2af,
	0x01ad, 0x4810, 0xf000, 0xf894, 0x60e0, 0xbd10, 0x0000, 0x0020,
	0xa02b, 0x0020, 0x9008, 0x0040, 0x0070, 0x0020, 0x302e, 0x0020,
	0x9046, 0x0000, 0xa724, 0x0100, 0xf31a, 0x0100, 0xbd09, 0x0000,
	0x43a9, 0x0000, 0xf171, 0x0000, 0x3972, 0x0000, 0x875d, 0x0000,
	0x6b57, 0x0000, 0xed57, 0x0000, 0x8dbf, 0xf64a, 0x3c29, 0xf2c0,
	0x0c00, 0x4760, 0xf242, 0x4ca7, 0xf2c0, 0x0c00, 0x4760, 0xf641,
	0x2cf3, 0xf2c0, 0x0c01, 0x4760, 0xf640, 0x1cbd, 0xf2c0, 0x0c01,
	0x4760, 0xf64a, 0x1c2d, 0xf2c0, 0x0c00, 0x4760, 0xf248, 0x3c0b,
	0xf2c0, 0x0c00, 0x4760, 0xf64a, 0x1c43, 0xf2c0, 0x0c00, 0x4760,
	0xf248, 0x2c6f, 0xf2c0, 0x0c00, 0x4760, 0xf647, 0x7ca5, 0xf2c0,
	0x0c00, 0x4760, 0xf645, 0x5c81, 0xf2c0, 0x0c00, 0x4760, 0xf64a,
	0x0ce7, 0xf2c0, 0x0c00, 0x4760, 0xf64a, 0x1c17, 0xf2c0, 0x0c00,
	0x4760, 0xf64a, 0x3c45, 0xf2c0, 0x0c00, 0x4760, 0xf64a, 0x2c53,
	0xf2c0, 0x0c00, 0x4760, 0xf245, 0x7c37, 0xf2c0, 0x0c00, 0x4760,
	0xf245, 0x6cd5, 0xf2c0, 0x0c00, 0x4760, 0xf245, 0x1cc9, 0xf2c0,
	0x0c00, 0x4760, 0xf240, 0x2cab, 0xf2c0, 0x0c00, 0x4760, 0xf644,
	0x7c89, 0xf2c0, 0x0c00, 0x4760, 0xf245, 0x6ca5, 0xf2c0, 0x0c00,
	0x4760, 0xf245, 0x6cef, 0xf2c0, 0x0c00, 0x4760, 0xf240, 0x7c6d,
	0xf2c0, 0x0c00, 0x4760, 0xf64b, 0x7c8d, 0xf2c0, 0x0c00, 0x4760,
	0xf24b, 0x4cab, 0xf2c0, 0x0c00, 0x4760,
};

static const u16 s5kgm1st_tnp_init2[] = {
	0x126f, 0x4905, 0x4804, 0x4a05, 0xf8c1, 0x0550, 0x1a10, 0xf8a1,
	0x0554, 0xf7ff, 0xbf0e, 0x0020, 0xd846, 0x0020, 0x302e, 0x0020,
	0x0060, 0x4770, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
	0x0000, 0xd108, 0xa600, 0x0000, 0xff00,
};

static const struct cci_reg_sequence s5kgm1st_mode_4000x3000[] = {
	{ CCI_REG16(0x6028), 0x4000 }, { CCI_REG16(0x6214), 0x7971 }, { CCI_REG16(0x6218), 0x7150 },
	{ CCI_REG16(0x0344), 0x0008 }, { CCI_REG16(0x0346), 0x0008 }, { CCI_REG16(0x0348), 0x0fa7 },
	{ CCI_REG16(0x034a), 0x0bbf }, { CCI_REG16(0x034c), 0x0fa0 }, { CCI_REG16(0x034e), 0x0bb8 },
	{ CCI_REG16(0x0350), 0x0000 }, { CCI_REG16(0x0352), 0x0000 }, { CCI_REG16(0x0340), 0x0c7a },
	{ CCI_REG16(0x0342), 0x13a0 }, { CCI_REG16(0x0900), 0x0111 }, { CCI_REG16(0x0380), 0x0001 },
	{ CCI_REG16(0x0382), 0x0001 }, { CCI_REG16(0x0384), 0x0001 }, { CCI_REG16(0x0386), 0x0001 },
	{ CCI_REG16(0x0404), 0x1000 }, { CCI_REG16(0x0402), 0x1010 }, { CCI_REG16(0x0136), 0x1800 },
	{ CCI_REG16(0x0304), 0x0006 }, { CCI_REG16(0x030c), 0x0000 }, { CCI_REG16(0x0306), 0x00f1 },
	{ CCI_REG16(0x0302), 0x0001 }, { CCI_REG16(0x0300), 0x0008 }, { CCI_REG16(0x030e), 0x0003 },
	{ CCI_REG16(0x0312), 0x0001 }, { CCI_REG16(0x0310), 0x0090 }, { CCI_REG16(0x6028), 0x2000 },
	{ CCI_REG16(0x602a), 0x1492 }, { CCI_REG16(0x6f12), 0x0078 }, { CCI_REG16(0x602a), 0x0e4e },
	{ CCI_REG16(0x6f12), 0x007a }, { CCI_REG16(0x6028), 0x4000 }, { CCI_REG16(0x0118), 0x0004 },
	{ CCI_REG16(0x021e), 0x0000 }, { CCI_REG16(0x6028), 0x2000 }, { CCI_REG16(0x602a), 0x2126 },
	{ CCI_REG16(0x6f12), 0x0100 }, { CCI_REG16(0x602a), 0x1168 }, { CCI_REG16(0x6f12), 0x0020 },
	{ CCI_REG16(0x602a), 0x2db6 }, { CCI_REG16(0x6f12), 0x0001 }, { CCI_REG16(0x602a), 0x1668 },
	{ CCI_REG16(0x6f12), 0xf0f0 }, { CCI_REG16(0x602a), 0x166a }, { CCI_REG16(0x6f12), 0xf0f0 },
	{ CCI_REG16(0x602a), 0x118a }, { CCI_REG16(0x6f12), 0x0802 }, { CCI_REG16(0x602a), 0x151e },
	{ CCI_REG16(0x6f12), 0x0001 }, { CCI_REG16(0x602a), 0x217e }, { CCI_REG16(0x6f12), 0x0001 },
	{ CCI_REG16(0x602a), 0x1520 }, { CCI_REG16(0x6f12), 0x0008 }, { CCI_REG16(0x602a), 0x2522 },
	{ CCI_REG16(0x6f12), 0x0804 }, { CCI_REG16(0x602a), 0x2524 }, { CCI_REG16(0x6f12), 0x0400 },
	{ CCI_REG16(0x602a), 0x2568 }, { CCI_REG16(0x6f12), 0x5500 }, { CCI_REG16(0x602a), 0x2588 },
	{ CCI_REG16(0x6f12), 0x1111 }, { CCI_REG16(0x602a), 0x258c }, { CCI_REG16(0x6f12), 0x1111 },
	{ CCI_REG16(0x602a), 0x25a6 }, { CCI_REG16(0x6f12), 0x0000 }, { CCI_REG16(0x602a), 0x252c },
	{ CCI_REG16(0x6f12), 0x0601 }, { CCI_REG16(0x602a), 0x252e }, { CCI_REG16(0x6f12), 0x0605 },
	{ CCI_REG16(0x602a), 0x25a8 }, { CCI_REG16(0x6f12), 0x1100 }, { CCI_REG16(0x602a), 0x25ac },
	{ CCI_REG16(0x6f12), 0x0011 }, { CCI_REG16(0x602a), 0x25b0 }, { CCI_REG16(0x6f12), 0x1100 },
	{ CCI_REG16(0x602a), 0x25b4 }, { CCI_REG16(0x6f12), 0x0011 }, { CCI_REG16(0x602a), 0x15a4 },
	{ CCI_REG16(0x6f12), 0x0141 }, { CCI_REG16(0x602a), 0x15a6 }, { CCI_REG16(0x6f12), 0x0545 },
	{ CCI_REG16(0x602a), 0x15a8 }, { CCI_REG16(0x6f12), 0x0649 }, { CCI_REG16(0x602a), 0x15aa },
	{ CCI_REG16(0x6f12), 0x024d }, { CCI_REG16(0x602a), 0x15ac }, { CCI_REG16(0x6f12), 0x0151 },
	{ CCI_REG16(0x602a), 0x15ae }, { CCI_REG16(0x6f12), 0x0555 }, { CCI_REG16(0x602a), 0x15b0 },
	{ CCI_REG16(0x6f12), 0x0659 }, { CCI_REG16(0x602a), 0x15b2 }, { CCI_REG16(0x6f12), 0x025d },
	{ CCI_REG16(0x602a), 0x15b4 }, { CCI_REG16(0x6f12), 0x0161 }, { CCI_REG16(0x602a), 0x15b6 },
	{ CCI_REG16(0x6f12), 0x0565 }, { CCI_REG16(0x602a), 0x15b8 }, { CCI_REG16(0x6f12), 0x0669 },
	{ CCI_REG16(0x602a), 0x15ba }, { CCI_REG16(0x6f12), 0x026d }, { CCI_REG16(0x602a), 0x15bc },
	{ CCI_REG16(0x6f12), 0x0171 }, { CCI_REG16(0x602a), 0x15be }, { CCI_REG16(0x6f12), 0x0575 },
	{ CCI_REG16(0x602a), 0x15c0 }, { CCI_REG16(0x6f12), 0x0679 }, { CCI_REG16(0x602a), 0x15c2 },
	{ CCI_REG16(0x6f12), 0x027d }, { CCI_REG16(0x602a), 0x15c4 }, { CCI_REG16(0x6f12), 0x0141 },
	{ CCI_REG16(0x602a), 0x15c6 }, { CCI_REG16(0x6f12), 0x0545 }, { CCI_REG16(0x602a), 0x15c8 },
	{ CCI_REG16(0x6f12), 0x0649 }, { CCI_REG16(0x602a), 0x15ca }, { CCI_REG16(0x6f12), 0x024d },
	{ CCI_REG16(0x602a), 0x15cc }, { CCI_REG16(0x6f12), 0x0151 }, { CCI_REG16(0x602a), 0x15ce },
	{ CCI_REG16(0x6f12), 0x0555 }, { CCI_REG16(0x602a), 0x15d0 }, { CCI_REG16(0x6f12), 0x0659 },
	{ CCI_REG16(0x602a), 0x15d2 }, { CCI_REG16(0x6f12), 0x025d }, { CCI_REG16(0x602a), 0x15d4 },
	{ CCI_REG16(0x6f12), 0x0161 }, { CCI_REG16(0x602a), 0x15d6 }, { CCI_REG16(0x6f12), 0x0565 },
	{ CCI_REG16(0x602a), 0x15d8 }, { CCI_REG16(0x6f12), 0x0669 }, { CCI_REG16(0x602a), 0x15da },
	{ CCI_REG16(0x6f12), 0x026d }, { CCI_REG16(0x602a), 0x15dc }, { CCI_REG16(0x6f12), 0x0171 },
	{ CCI_REG16(0x602a), 0x15de }, { CCI_REG16(0x6f12), 0x0575 }, { CCI_REG16(0x602a), 0x15e0 },
	{ CCI_REG16(0x6f12), 0x0679 }, { CCI_REG16(0x602a), 0x15e2 }, { CCI_REG16(0x6f12), 0x027d },
	{ CCI_REG16(0x602a), 0x1a50 }, { CCI_REG16(0x6f12), 0x0001 }, { CCI_REG16(0x602a), 0x1a54 },
	{ CCI_REG16(0x6f12), 0x0100 }, { CCI_REG16(0x6028), 0x4000 }, { CCI_REG16(0x0d00), 0x0101 },
	{ CCI_REG16(0x0d02), 0x0101 }, { CCI_REG16(0x0114), 0x0301 }, { CCI_REG16(0xf486), 0x0000 },
	{ CCI_REG16(0xf488), 0x0000 }, { CCI_REG16(0xf48a), 0x0000 }, { CCI_REG16(0xf48c), 0x0000 },
	{ CCI_REG16(0xf48e), 0x0000 }, { CCI_REG16(0xf490), 0x0000 }, { CCI_REG16(0xf492), 0x0000 },
	{ CCI_REG16(0xf494), 0x0000 }, { CCI_REG16(0xf496), 0x0000 }, { CCI_REG16(0xf498), 0x0000 },
	{ CCI_REG16(0xf49a), 0x0000 }, { CCI_REG16(0xf49c), 0x0000 }, { CCI_REG16(0xf49e), 0x0000 },
	{ CCI_REG16(0xf4a0), 0x0000 }, { CCI_REG16(0xf4a2), 0x0000 }, { CCI_REG16(0xf4a4), 0x0000 },
	{ CCI_REG16(0xf4a6), 0x0000 }, { CCI_REG16(0xf4a8), 0x0000 }, { CCI_REG16(0xf4aa), 0x0000 },
	{ CCI_REG16(0xf4ac), 0x0000 }, { CCI_REG16(0xf4ae), 0x0000 }, { CCI_REG16(0xf4b0), 0x0000 },
	{ CCI_REG16(0xf4b2), 0x0000 }, { CCI_REG16(0xf4b4), 0x0000 }, { CCI_REG16(0xf4b6), 0x0000 },
	{ CCI_REG16(0xf4b8), 0x0000 }, { CCI_REG16(0xf4ba), 0x0000 }, { CCI_REG16(0xf4bc), 0x0000 },
	{ CCI_REG16(0xf4be), 0x0000 }, { CCI_REG16(0xf4c0), 0x0000 }, { CCI_REG16(0xf4c2), 0x0000 },
	{ CCI_REG16(0xf4c4), 0x0000 }, { CCI_REG16(0x0202), 0x0010 }, { CCI_REG16(0x0226), 0x0010 },
	{ CCI_REG16(0x0204), 0x0020 }, { CCI_REG16(0x0b06), 0x0101 }, { CCI_REG16(0x6028), 0x2000 },
	{ CCI_REG16(0x602a), 0x107a }, { CCI_REG16(0x6f12), 0x1d00 }, { CCI_REG16(0x602a), 0x1074 },
	{ CCI_REG16(0x6f12), 0x1d00 }, { CCI_REG16(0x602a), 0x0e7c }, { CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x1120 }, { CCI_REG16(0x6f12), 0x0200 }, { CCI_REG16(0x602a), 0x1122 },
	{ CCI_REG16(0x6f12), 0x0028 }, { CCI_REG16(0x602a), 0x1128 }, { CCI_REG16(0x6f12), 0x0604 },
	{ CCI_REG16(0x602a), 0x1ac0 }, { CCI_REG16(0x6f12), 0x0200 }, { CCI_REG16(0x602a), 0x1ac2 },
	{ CCI_REG16(0x6f12), 0x0002 }, { CCI_REG16(0x602a), 0x1494 }, { CCI_REG16(0x6f12), 0x3d68 },
	{ CCI_REG16(0x602a), 0x1498 }, { CCI_REG16(0x6f12), 0xf10d }, { CCI_REG16(0x602a), 0x1488 },
	{ CCI_REG16(0x6f12), 0x0f04 }, { CCI_REG16(0x602a), 0x148a }, { CCI_REG16(0x6f12), 0x170b },
	{ CCI_REG16(0x602a), 0x150e }, { CCI_REG16(0x6f12), 0x40c2 }, { CCI_REG16(0x602a), 0x1510 },
	{ CCI_REG16(0x6f12), 0x80af }, { CCI_REG16(0x602a), 0x1512 }, { CCI_REG16(0x6f12), 0x00a0 },
	{ CCI_REG16(0x602a), 0x1486 }, { CCI_REG16(0x6f12), 0x1430 }, { CCI_REG16(0x602a), 0x1490 },
	{ CCI_REG16(0x6f12), 0x5009 }, { CCI_REG16(0x602a), 0x149e }, { CCI_REG16(0x6f12), 0x01c4 },
	{ CCI_REG16(0x602a), 0x11cc }, { CCI_REG16(0x6f12), 0x0008 }, { CCI_REG16(0x602a), 0x11ce },
	{ CCI_REG16(0x6f12), 0x000b }, { CCI_REG16(0x602a), 0x11d0 }, { CCI_REG16(0x6f12), 0x0006 },
	{ CCI_REG16(0x602a), 0x11da }, { CCI_REG16(0x6f12), 0x0012 }, { CCI_REG16(0x602a), 0x11e6 },
	{ CCI_REG16(0x6f12), 0x002a }, { CCI_REG16(0x602a), 0x125e }, { CCI_REG16(0x6f12), 0x0048 },
	{ CCI_REG16(0x602a), 0x11f4 }, { CCI_REG16(0x6f12), 0x0000 }, { CCI_REG16(0x602a), 0x11f8 },
	{ CCI_REG16(0x6f12), 0x0016 }, { CCI_REG16(0x6028), 0x4000 }, { CCI_REG16(0xf444), 0x05bf },
	{ CCI_REG16(0xf44a), 0x0016 }, { CCI_REG16(0xf44c), 0x1414 }, { CCI_REG16(0xf44e), 0x0014 },
	{ CCI_REG16(0xf458), 0x0008 }, { CCI_REG16(0xf46e), 0xc040 }, { CCI_REG16(0xf470), 0x0008 },
	{ CCI_REG16(0x6028), 0x2000 }, { CCI_REG16(0x602a), 0x1caa }, { CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x1cac }, { CCI_REG16(0x6f12), 0x0000 }, { CCI_REG16(0x602a), 0x1cae },
	{ CCI_REG16(0x6f12), 0x0000 }, { CCI_REG16(0x602a), 0x1cb0 }, { CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x1cb2 }, { CCI_REG16(0x6f12), 0x0000 }, { CCI_REG16(0x602a), 0x1cb4 },
	{ CCI_REG16(0x6f12), 0x0000 }, { CCI_REG16(0x602a), 0x1cb6 }, { CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x1cb8 }, { CCI_REG16(0x6f12), 0x0000 }, { CCI_REG16(0x602a), 0x1cba },
	{ CCI_REG16(0x6f12), 0x0000 }, { CCI_REG16(0x602a), 0x1cbc }, { CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x1cbe }, { CCI_REG16(0x6f12), 0x0000 }, { CCI_REG16(0x602a), 0x1cc0 },
	{ CCI_REG16(0x6f12), 0x0000 }, { CCI_REG16(0x602a), 0x1cc2 }, { CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x1cc4 }, { CCI_REG16(0x6f12), 0x0000 }, { CCI_REG16(0x602a), 0x1cc6 },
	{ CCI_REG16(0x6f12), 0x0000 }, { CCI_REG16(0x602a), 0x1cc8 }, { CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x6000 }, { CCI_REG16(0x6f12), 0x000f }, { CCI_REG16(0x602a), 0x6002 },
	{ CCI_REG16(0x6f12), 0xffff }, { CCI_REG16(0x602a), 0x6004 }, { CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x6006 }, { CCI_REG16(0x6f12), 0x1000 }, { CCI_REG16(0x602a), 0x6008 },
	{ CCI_REG16(0x6f12), 0x1000 }, { CCI_REG16(0x602a), 0x600a }, { CCI_REG16(0x6f12), 0x1000 },
	{ CCI_REG16(0x602a), 0x600c }, { CCI_REG16(0x6f12), 0x1000 }, { CCI_REG16(0x602a), 0x600e },
	{ CCI_REG16(0x6f12), 0x1000 }, { CCI_REG16(0x602a), 0x6010 }, { CCI_REG16(0x6f12), 0x1000 },
	{ CCI_REG16(0x602a), 0x6012 }, { CCI_REG16(0x6f12), 0x1000 }, { CCI_REG16(0x602a), 0x6014 },
	{ CCI_REG16(0x6f12), 0x1000 }, { CCI_REG16(0x602a), 0x6016 }, { CCI_REG16(0x6f12), 0x1000 },
	{ CCI_REG16(0x602a), 0x6018 }, { CCI_REG16(0x6f12), 0x1000 }, { CCI_REG16(0x602a), 0x601a },
	{ CCI_REG16(0x6f12), 0x1000 }, { CCI_REG16(0x602a), 0x601c }, { CCI_REG16(0x6f12), 0x1000 },
	{ CCI_REG16(0x602a), 0x601e }, { CCI_REG16(0x6f12), 0x1000 }, { CCI_REG16(0x602a), 0x6020 },
	{ CCI_REG16(0x6f12), 0x1000 }, { CCI_REG16(0x602a), 0x6022 }, { CCI_REG16(0x6f12), 0x1000 },
	{ CCI_REG16(0x602a), 0x6024 }, { CCI_REG16(0x6f12), 0x1000 }, { CCI_REG16(0x602a), 0x6026 },
	{ CCI_REG16(0x6f12), 0x1000 }, { CCI_REG16(0x602a), 0x6028 }, { CCI_REG16(0x6f12), 0x1000 },
	{ CCI_REG16(0x602a), 0x602a }, { CCI_REG16(0x6f12), 0x1000 }, { CCI_REG16(0x602a), 0x602c },
	{ CCI_REG16(0x6f12), 0x1000 }, { CCI_REG16(0x602a), 0x1144 }, { CCI_REG16(0x6f12), 0x0100 },
	{ CCI_REG16(0x602a), 0x1146 }, { CCI_REG16(0x6f12), 0x1b00 }, { CCI_REG16(0x602a), 0x1080 },
	{ CCI_REG16(0x6f12), 0x0100 }, { CCI_REG16(0x602a), 0x1084 }, { CCI_REG16(0x6f12), 0x00c0 },
	{ CCI_REG16(0x602a), 0x108a }, { CCI_REG16(0x6f12), 0x00c0 }, { CCI_REG16(0x602a), 0x1090 },
	{ CCI_REG16(0x6f12), 0x0001 }, { CCI_REG16(0x602a), 0x1092 }, { CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x1094 }, { CCI_REG16(0x6f12), 0xa32e }, { CCI_REG16(0x602a), 0x602e },
	{ CCI_REG16(0x6f12), 0x0000 }, { CCI_REG16(0x602a), 0x6038 }, { CCI_REG16(0x6f12), 0x0003 },
	{ CCI_REG16(0x602a), 0x603a }, { CCI_REG16(0x6f12), 0x005f }, { CCI_REG16(0x602a), 0x603c },
	{ CCI_REG16(0x6f12), 0x0060 }, { CCI_REG16(0x602a), 0x603e }, { CCI_REG16(0x6f12), 0x0061 },
	{ CCI_REG16(0x602a), 0x25d4 }, { CCI_REG16(0x6f12), 0x0020 }, { CCI_REG16(0x602a), 0x25d6 },
	{ CCI_REG16(0x6f12), 0x0020 }, { CCI_REG16(0x6028), 0x4000 }, { CCI_REG16(0xf45a), 0x0015 },
};

static const struct cci_reg_sequence s5kgm1st_mode_2000x1500[] = {
	{ CCI_REG16(0x6028), 0x4000 }, { CCI_REG16(0x6214), 0x7971 }, { CCI_REG16(0x6218), 0x7150 },
	{ CCI_REG16(0x0344), 0x0008 }, { CCI_REG16(0x0346), 0x0008 }, { CCI_REG16(0x0348), 0x0fa7 },
	{ CCI_REG16(0x034a), 0x0bbf }, { CCI_REG16(0x034c), 0x07d0 }, { CCI_REG16(0x034e), 0x05dc },
	{ CCI_REG16(0x0350), 0x0000 }, { CCI_REG16(0x0352), 0x0000 }, { CCI_REG16(0x0340), 0x0c70 },
	{ CCI_REG16(0x0342), 0x09d0 }, { CCI_REG16(0x0900), 0x0121 }, { CCI_REG16(0x0380), 0x0001 },
	{ CCI_REG16(0x0382), 0x0003 }, { CCI_REG16(0x0384), 0x0001 }, { CCI_REG16(0x0386), 0x0001 },
	{ CCI_REG16(0x0404), 0x1000 }, { CCI_REG16(0x0402), 0x1020 }, { CCI_REG16(0x0136), 0x1800 },
	{ CCI_REG16(0x0304), 0x0006 }, { CCI_REG16(0x030c), 0x0000 }, { CCI_REG16(0x0306), 0x00f1 },
	{ CCI_REG16(0x0302), 0x0001 }, { CCI_REG16(0x0300), 0x0008 }, { CCI_REG16(0x030e), 0x0003 },
	{ CCI_REG16(0x0312), 0x0001 }, { CCI_REG16(0x0310), 0x0095 }, { CCI_REG16(0x6028), 0x2000 },
	{ CCI_REG16(0x602a), 0x1492 }, { CCI_REG16(0x6f12), 0x0078 }, { CCI_REG16(0x602a), 0x0e4e },
	{ CCI_REG16(0x6f12), 0xffff }, { CCI_REG16(0x6028), 0x4000 }, { CCI_REG16(0x0118), 0x0004 },
	{ CCI_REG16(0x021e), 0x0000 }, { CCI_REG16(0x6028), 0x2000 }, { CCI_REG16(0x602a), 0x2126 },
	{ CCI_REG16(0x6f12), 0x0000 }, { CCI_REG16(0x602a), 0x1168 }, { CCI_REG16(0x6f12), 0x0020 },
	{ CCI_REG16(0x602a), 0x2db6 }, { CCI_REG16(0x6f12), 0x0001 }, { CCI_REG16(0x602a), 0x1668 },
	{ CCI_REG16(0x6f12), 0xff00 }, { CCI_REG16(0x602a), 0x166a }, { CCI_REG16(0x6f12), 0xff00 },
	{ CCI_REG16(0x602a), 0x118a }, { CCI_REG16(0x6f12), 0x0402 }, { CCI_REG16(0x602a), 0x151e },
	{ CCI_REG16(0x6f12), 0x0001 }, { CCI_REG16(0x602a), 0x217e }, { CCI_REG16(0x6f12), 0x0001 },
	{ CCI_REG16(0x602a), 0x1520 }, { CCI_REG16(0x6f12), 0x0100 }, { CCI_REG16(0x602a), 0x2522 },
	{ CCI_REG16(0x6f12), 0x0804 }, { CCI_REG16(0x602a), 0x2524 }, { CCI_REG16(0x6f12), 0x0400 },
	{ CCI_REG16(0x602a), 0x2568 }, { CCI_REG16(0x6f12), 0x5500 }, { CCI_REG16(0x602a), 0x2588 },
	{ CCI_REG16(0x6f12), 0x1111 }, { CCI_REG16(0x602a), 0x258c }, { CCI_REG16(0x6f12), 0x1111 },
	{ CCI_REG16(0x602a), 0x25a6 }, { CCI_REG16(0x6f12), 0x0000 }, { CCI_REG16(0x602a), 0x252c },
	{ CCI_REG16(0x6f12), 0x0601 }, { CCI_REG16(0x602a), 0x252e }, { CCI_REG16(0x6f12), 0x0605 },
	{ CCI_REG16(0x602a), 0x25a8 }, { CCI_REG16(0x6f12), 0x1100 }, { CCI_REG16(0x602a), 0x25ac },
	{ CCI_REG16(0x6f12), 0x0011 }, { CCI_REG16(0x602a), 0x25b0 }, { CCI_REG16(0x6f12), 0x1100 },
	{ CCI_REG16(0x602a), 0x25b4 }, { CCI_REG16(0x6f12), 0x0011 }, { CCI_REG16(0x602a), 0x15a4 },
	{ CCI_REG16(0x6f12), 0x0141 }, { CCI_REG16(0x602a), 0x15a6 }, { CCI_REG16(0x6f12), 0x0545 },
	{ CCI_REG16(0x602a), 0x15a8 }, { CCI_REG16(0x6f12), 0x0649 }, { CCI_REG16(0x602a), 0x15aa },
	{ CCI_REG16(0x6f12), 0x024d }, { CCI_REG16(0x602a), 0x15ac }, { CCI_REG16(0x6f12), 0x0151 },
	{ CCI_REG16(0x602a), 0x15ae }, { CCI_REG16(0x6f12), 0x0555 }, { CCI_REG16(0x602a), 0x15b0 },
	{ CCI_REG16(0x6f12), 0x0659 }, { CCI_REG16(0x602a), 0x15b2 }, { CCI_REG16(0x6f12), 0x025d },
	{ CCI_REG16(0x602a), 0x15b4 }, { CCI_REG16(0x6f12), 0x0161 }, { CCI_REG16(0x602a), 0x15b6 },
	{ CCI_REG16(0x6f12), 0x0565 }, { CCI_REG16(0x602a), 0x15b8 }, { CCI_REG16(0x6f12), 0x0669 },
	{ CCI_REG16(0x602a), 0x15ba }, { CCI_REG16(0x6f12), 0x026d }, { CCI_REG16(0x602a), 0x15bc },
	{ CCI_REG16(0x6f12), 0x0171 }, { CCI_REG16(0x602a), 0x15be }, { CCI_REG16(0x6f12), 0x0575 },
	{ CCI_REG16(0x602a), 0x15c0 }, { CCI_REG16(0x6f12), 0x0679 }, { CCI_REG16(0x602a), 0x15c2 },
	{ CCI_REG16(0x6f12), 0x027d }, { CCI_REG16(0x602a), 0x15c4 }, { CCI_REG16(0x6f12), 0x0141 },
	{ CCI_REG16(0x602a), 0x15c6 }, { CCI_REG16(0x6f12), 0x0545 }, { CCI_REG16(0x602a), 0x15c8 },
	{ CCI_REG16(0x6f12), 0x0649 }, { CCI_REG16(0x602a), 0x15ca }, { CCI_REG16(0x6f12), 0x024d },
	{ CCI_REG16(0x602a), 0x15cc }, { CCI_REG16(0x6f12), 0x0151 }, { CCI_REG16(0x602a), 0x15ce },
	{ CCI_REG16(0x6f12), 0x0555 }, { CCI_REG16(0x602a), 0x15d0 }, { CCI_REG16(0x6f12), 0x0659 },
	{ CCI_REG16(0x602a), 0x15d2 }, { CCI_REG16(0x6f12), 0x025d }, { CCI_REG16(0x602a), 0x15d4 },
	{ CCI_REG16(0x6f12), 0x0161 }, { CCI_REG16(0x602a), 0x15d6 }, { CCI_REG16(0x6f12), 0x0565 },
	{ CCI_REG16(0x602a), 0x15d8 }, { CCI_REG16(0x6f12), 0x0669 }, { CCI_REG16(0x602a), 0x15da },
	{ CCI_REG16(0x6f12), 0x026d }, { CCI_REG16(0x602a), 0x15dc }, { CCI_REG16(0x6f12), 0x0171 },
	{ CCI_REG16(0x602a), 0x15de }, { CCI_REG16(0x6f12), 0x0575 }, { CCI_REG16(0x602a), 0x15e0 },
	{ CCI_REG16(0x6f12), 0x0679 }, { CCI_REG16(0x602a), 0x15e2 }, { CCI_REG16(0x6f12), 0x027d },
	{ CCI_REG16(0x602a), 0x1a50 }, { CCI_REG16(0x6f12), 0x0001 }, { CCI_REG16(0x602a), 0x1a54 },
	{ CCI_REG16(0x6f12), 0x0100 }, { CCI_REG16(0x6028), 0x4000 }, { CCI_REG16(0x0d00), 0x0101 },
	{ CCI_REG16(0x0d02), 0x0101 }, { CCI_REG16(0x0114), 0x0301 }, { CCI_REG16(0xf486), 0x0641 },
	{ CCI_REG16(0xf488), 0x0a45 }, { CCI_REG16(0xf48a), 0x0a49 }, { CCI_REG16(0xf48c), 0x064d },
	{ CCI_REG16(0xf48e), 0x0651 }, { CCI_REG16(0xf490), 0x0a55 }, { CCI_REG16(0xf492), 0x0a59 },
	{ CCI_REG16(0xf494), 0x065d }, { CCI_REG16(0xf496), 0x0661 }, { CCI_REG16(0xf498), 0x0a65 },
	{ CCI_REG16(0xf49a), 0x0a69 }, { CCI_REG16(0xf49c), 0x066d }, { CCI_REG16(0xf49e), 0x0671 },
	{ CCI_REG16(0xf4a0), 0x0a75 }, { CCI_REG16(0xf4a2), 0x0a79 }, { CCI_REG16(0xf4a4), 0x067d },
	{ CCI_REG16(0xf4a6), 0x0641 }, { CCI_REG16(0xf4a8), 0x0a45 }, { CCI_REG16(0xf4aa), 0x0a49 },
	{ CCI_REG16(0xf4ac), 0x064d }, { CCI_REG16(0xf4ae), 0x0651 }, { CCI_REG16(0xf4b0), 0x0a55 },
	{ CCI_REG16(0xf4b2), 0x0a59 }, { CCI_REG16(0xf4b4), 0x065d }, { CCI_REG16(0xf4b6), 0x0661 },
	{ CCI_REG16(0xf4b8), 0x0a65 }, { CCI_REG16(0xf4ba), 0x0a69 }, { CCI_REG16(0xf4bc), 0x066d },
	{ CCI_REG16(0xf4be), 0x0671 }, { CCI_REG16(0xf4c0), 0x0a75 }, { CCI_REG16(0xf4c2), 0x0a79 },
	{ CCI_REG16(0xf4c4), 0x067d }, { CCI_REG16(0x0202), 0x0010 }, { CCI_REG16(0x0226), 0x0010 },
	{ CCI_REG16(0x0204), 0x0020 }, { CCI_REG16(0xf45a), 0x001a }, { CCI_REG16(0x0b06), 0x0101 },
	{ CCI_REG16(0x6028), 0x2000 }, { CCI_REG16(0x602a), 0x107a }, { CCI_REG16(0x6f12), 0x1d00 },
	{ CCI_REG16(0x602a), 0x1074 }, { CCI_REG16(0x6f12), 0x1d00 }, { CCI_REG16(0x602a), 0x0e7c },
	{ CCI_REG16(0x6f12), 0x0000 }, { CCI_REG16(0x602a), 0x1120 }, { CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x1122 }, { CCI_REG16(0x6f12), 0x0028 }, { CCI_REG16(0x602a), 0x1128 },
	{ CCI_REG16(0x6f12), 0x0601 }, { CCI_REG16(0x602a), 0x1ac0 }, { CCI_REG16(0x6f12), 0x0200 },
	{ CCI_REG16(0x602a), 0x1ac2 }, { CCI_REG16(0x6f12), 0x0002 }, { CCI_REG16(0x602a), 0x1494 },
	{ CCI_REG16(0x6f12), 0x3d68 }, { CCI_REG16(0x602a), 0x1498 }, { CCI_REG16(0x6f12), 0xf10d },
	{ CCI_REG16(0x602a), 0x1488 }, { CCI_REG16(0x6f12), 0x0f04 }, { CCI_REG16(0x602a), 0x148a },
	{ CCI_REG16(0x6f12), 0x170b }, { CCI_REG16(0x602a), 0x150e }, { CCI_REG16(0x6f12), 0x40c2 },
	{ CCI_REG16(0x602a), 0x1510 }, { CCI_REG16(0x6f12), 0x80af }, { CCI_REG16(0x602a), 0x1512 },
	{ CCI_REG16(0x6f12), 0x00a0 }, { CCI_REG16(0x602a), 0x1486 }, { CCI_REG16(0x6f12), 0x1430 },
	{ CCI_REG16(0x602a), 0x1490 }, { CCI_REG16(0x6f12), 0x5009 }, { CCI_REG16(0x602a), 0x149e },
	{ CCI_REG16(0x6f12), 0x01c4 }, { CCI_REG16(0x602a), 0x11cc }, { CCI_REG16(0x6f12), 0x0008 },
	{ CCI_REG16(0x602a), 0x11ce }, { CCI_REG16(0x6f12), 0x000b }, { CCI_REG16(0x602a), 0x11d0 },
	{ CCI_REG16(0x6f12), 0x0006 }, { CCI_REG16(0x602a), 0x11da }, { CCI_REG16(0x6f12), 0x0012 },
	{ CCI_REG16(0x602a), 0x11e6 }, { CCI_REG16(0x6f12), 0x002a }, { CCI_REG16(0x602a), 0x125e },
	{ CCI_REG16(0x6f12), 0x0048 }, { CCI_REG16(0x602a), 0x11f4 }, { CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x11f8 }, { CCI_REG16(0x6f12), 0x0016 }, { CCI_REG16(0x6028), 0x4000 },
	{ CCI_REG16(0xf444), 0x05bf }, { CCI_REG16(0xf44a), 0x0016 }, { CCI_REG16(0xf44c), 0x1414 },
	{ CCI_REG16(0xf44e), 0x0014 }, { CCI_REG16(0xf458), 0x0008 }, { CCI_REG16(0xf46e), 0xd040 },
	{ CCI_REG16(0xf470), 0x0008 }, { CCI_REG16(0x6028), 0x2000 }, { CCI_REG16(0x602a), 0x1caa },
	{ CCI_REG16(0x6f12), 0x0000 }, { CCI_REG16(0x602a), 0x1cac }, { CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x1cae }, { CCI_REG16(0x6f12), 0x0000 }, { CCI_REG16(0x602a), 0x1cb0 },
	{ CCI_REG16(0x6f12), 0x0000 }, { CCI_REG16(0x602a), 0x1cb2 }, { CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x1cb4 }, { CCI_REG16(0x6f12), 0x0000 }, { CCI_REG16(0x602a), 0x1cb6 },
	{ CCI_REG16(0x6f12), 0x0000 }, { CCI_REG16(0x602a), 0x1cb8 }, { CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x1cba }, { CCI_REG16(0x6f12), 0x0000 }, { CCI_REG16(0x602a), 0x1cbc },
	{ CCI_REG16(0x6f12), 0x0000 }, { CCI_REG16(0x602a), 0x1cbe }, { CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x1cc0 }, { CCI_REG16(0x6f12), 0x0000 }, { CCI_REG16(0x602a), 0x1cc2 },
	{ CCI_REG16(0x6f12), 0x0000 }, { CCI_REG16(0x602a), 0x1cc4 }, { CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x1cc6 }, { CCI_REG16(0x6f12), 0x0000 }, { CCI_REG16(0x602a), 0x1cc8 },
	{ CCI_REG16(0x6f12), 0x0000 }, { CCI_REG16(0x602a), 0x6000 }, { CCI_REG16(0x6f12), 0x000f },
	{ CCI_REG16(0x602a), 0x6002 }, { CCI_REG16(0x6f12), 0xffff }, { CCI_REG16(0x602a), 0x6004 },
	{ CCI_REG16(0x6f12), 0x0000 }, { CCI_REG16(0x602a), 0x6006 }, { CCI_REG16(0x6f12), 0x1000 },
	{ CCI_REG16(0x602a), 0x6008 }, { CCI_REG16(0x6f12), 0x1000 }, { CCI_REG16(0x602a), 0x600a },
	{ CCI_REG16(0x6f12), 0x1000 }, { CCI_REG16(0x602a), 0x600c }, { CCI_REG16(0x6f12), 0x1000 },
	{ CCI_REG16(0x602a), 0x600e }, { CCI_REG16(0x6f12), 0x1000 }, { CCI_REG16(0x602a), 0x6010 },
	{ CCI_REG16(0x6f12), 0x1000 }, { CCI_REG16(0x602a), 0x6012 }, { CCI_REG16(0x6f12), 0x1000 },
	{ CCI_REG16(0x602a), 0x6014 }, { CCI_REG16(0x6f12), 0x1000 }, { CCI_REG16(0x602a), 0x6016 },
	{ CCI_REG16(0x6f12), 0x1000 }, { CCI_REG16(0x602a), 0x6018 }, { CCI_REG16(0x6f12), 0x1000 },
	{ CCI_REG16(0x602a), 0x601a }, { CCI_REG16(0x6f12), 0x1000 }, { CCI_REG16(0x602a), 0x601c },
	{ CCI_REG16(0x6f12), 0x1000 }, { CCI_REG16(0x602a), 0x601e }, { CCI_REG16(0x6f12), 0x1000 },
	{ CCI_REG16(0x602a), 0x6020 }, { CCI_REG16(0x6f12), 0x1000 }, { CCI_REG16(0x602a), 0x6022 },
	{ CCI_REG16(0x6f12), 0x1000 }, { CCI_REG16(0x602a), 0x6024 }, { CCI_REG16(0x6f12), 0x1000 },
	{ CCI_REG16(0x602a), 0x6026 }, { CCI_REG16(0x6f12), 0x1000 }, { CCI_REG16(0x602a), 0x6028 },
	{ CCI_REG16(0x6f12), 0x1000 }, { CCI_REG16(0x602a), 0x602a }, { CCI_REG16(0x6f12), 0x1000 },
	{ CCI_REG16(0x602a), 0x602c }, { CCI_REG16(0x6f12), 0x1000 }, { CCI_REG16(0x602a), 0x1144 },
	{ CCI_REG16(0x6f12), 0x0100 }, { CCI_REG16(0x602a), 0x1146 }, { CCI_REG16(0x6f12), 0x1b00 },
	{ CCI_REG16(0x602a), 0x1080 }, { CCI_REG16(0x6f12), 0x0100 }, { CCI_REG16(0x602a), 0x1084 },
	{ CCI_REG16(0x6f12), 0x00c0 }, { CCI_REG16(0x602a), 0x108a }, { CCI_REG16(0x6f12), 0x00c0 },
	{ CCI_REG16(0x602a), 0x1090 }, { CCI_REG16(0x6f12), 0x0001 }, { CCI_REG16(0x602a), 0x1092 },
	{ CCI_REG16(0x6f12), 0x0000 }, { CCI_REG16(0x602a), 0x1094 }, { CCI_REG16(0x6f12), 0xa32e },
	{ CCI_REG16(0x602a), 0x602e }, { CCI_REG16(0x6f12), 0x0000 }, { CCI_REG16(0x602a), 0x6038 },
	{ CCI_REG16(0x6f12), 0x0003 }, { CCI_REG16(0x602a), 0x603a }, { CCI_REG16(0x6f12), 0x005f },
	{ CCI_REG16(0x602a), 0x603c }, { CCI_REG16(0x6f12), 0x0060 }, { CCI_REG16(0x602a), 0x603e },
	{ CCI_REG16(0x6f12), 0x0061 }, { CCI_REG16(0x602a), 0x25d4 }, { CCI_REG16(0x6f12), 0x0020 },
	{ CCI_REG16(0x602a), 0x25d6 }, { CCI_REG16(0x6f12), 0x0020 },
};

static const struct s5kgm1st_mode s5kgm1st_modes[] = {
	{
		.width = S5KGM1ST_WIDTH,
		.height = S5KGM1ST_HEIGHT,
		.line_length = S5KGM1ST_LINE_LENGTH_PRE,
		.frame_length = S5KGM1ST_FRAME_LENGTH_PRE,
		.regs = s5kgm1st_mode_4000x3000,
		.num_regs = ARRAY_SIZE(s5kgm1st_mode_4000x3000),
	},
	{
		.width = S5KGM1ST_BIN_WIDTH,
		.height = S5KGM1ST_BIN_HEIGHT,
		.line_length = S5KGM1ST_LINE_LENGTH_C2,
		.frame_length = S5KGM1ST_FRAME_LENGTH_C2,
		.regs = s5kgm1st_mode_2000x1500,
		.num_regs = ARRAY_SIZE(s5kgm1st_mode_2000x1500),
	},
};

#define to_s5kgm1st(__sd) container_of(__sd, struct s5kgm1st, sd)

static int s5kgm1st_read_chip_id(struct s5kgm1st *sensor, u32 *id)
{
	u64 val;
	int ret;

	ret = cci_read(sensor->regmap, S5KGM1ST_REG_CHIP_ID, &val, NULL);
	if (ret)
		return ret;
	*id = val;
	return 0;
}

/*
 * Vendor TNP arrays store 0x126f as element 0 (bytes 0x6f, 0x12 = reg
 * 0x6f12 on little-endian ARM64) followed by raw little-endian 16-bit
 * words written sequentially to the auto-incrementing 0x6f12 window.
 */
static int s5kgm1st_write_tnp_burst(struct i2c_client *client,
				     const u16 *arr, size_t count)
{
	u8 buf[2 + S5KGM1ST_TNP_CHUNK_WORDS * 2];
	size_t idx = 1;

	while (idx < count) {
		size_t words = min_t(size_t, S5KGM1ST_TNP_CHUNK_WORDS, count - idx);
		size_t i, p = 2;
		int ret;

		buf[0] = 0x6f;
		buf[1] = 0x12;
		for (i = 0; i < words; i++) {
			u16 w = arr[idx + i];

			buf[p++] = w & 0xff;
			buf[p++] = w >> 8;
		}
		ret = i2c_master_send(client, buf, p);
		if (ret < 0)
			return ret;
		if (ret != (int)p)
			return -EIO;
		idx += words;
	}
	return 0;
}

static int s5kgm1st_init_sensor(struct s5kgm1st *sensor)
{
	static const struct cci_reg_sequence pre_reset[] = {
		{ CCI_REG16(0x6028), 0x4000 },
		{ CCI_REG16(0x0000), 0x0002 },
		{ CCI_REG16(0x0000), 0xf8d1 },
		{ CCI_REG16(0x6010), 0x0001 },
	};
	static const struct cci_reg_sequence post_reset[] = {
		{ CCI_REG16(0x6214), 0x7971 },
		{ CCI_REG16(0x6218), 0x7150 },
		{ CCI_REG16(0x0a02), 0x0074 },
		{ CCI_REG16(0x6028), 0x2000 },
		{ CCI_REG16(0x602a), 0x3f5c },
	};
	static const struct cci_reg_sequence mid_ptr[] = {
		{ CCI_REG16(0x602a), 0x46a0 },
	};
	static const struct cci_reg_sequence finish[] = {
		{ CCI_REG16(0x6028), 0x4000 },
		{ CCI_REG16(0x0b14), 0x0080 },
	};
	int ret = 0;

	cci_multi_reg_write(sensor->regmap, pre_reset, ARRAY_SIZE(pre_reset), &ret);
	if (ret)
		return ret;
	msleep(6);

	cci_multi_reg_write(sensor->regmap, post_reset, ARRAY_SIZE(post_reset), &ret);
	if (ret)
		return ret;

	ret = s5kgm1st_write_tnp_burst(sensor->client, s5kgm1st_tnp_init1,
					ARRAY_SIZE(s5kgm1st_tnp_init1));
	if (ret)
		return ret;

	cci_multi_reg_write(sensor->regmap, mid_ptr, ARRAY_SIZE(mid_ptr), &ret);
	if (ret)
		return ret;

	ret = s5kgm1st_write_tnp_burst(sensor->client, s5kgm1st_tnp_init2,
					ARRAY_SIZE(s5kgm1st_tnp_init2));
	if (ret)
		return ret;

	cci_multi_reg_write(sensor->regmap, finish, ARRAY_SIZE(finish), &ret);
	return ret;
}

static int s5kgm1st_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct s5kgm1st *sensor = container_of(ctrl->handler, struct s5kgm1st,
					       ctrl_handler);
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		s64 vts = sensor->cur_mode->height + ctrl->val;
		s64 max_exp = vts - S5KGM1ST_EXPOSURE_MARGIN;

		__v4l2_ctrl_modify_range(sensor->exposure,
					 S5KGM1ST_EXPOSURE_MIN,
					 max_exp, 1,
					 min_t(s64, sensor->exposure->val,
					       max_exp));
	}

	if (!pm_runtime_get_if_in_use(sensor->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		cci_write(sensor->regmap, S5KGM1ST_REG_EXPOSURE, ctrl->val, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		cci_write(sensor->regmap, S5KGM1ST_REG_ANALOG_GAIN, ctrl->val, &ret);
		break;
	case V4L2_CID_VBLANK:
		cci_write(sensor->regmap, S5KGM1ST_REG_FLL,
			  sensor->cur_mode->height + ctrl->val, &ret);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	pm_runtime_put_autosuspend(sensor->dev);
	return ret;
}

static const struct v4l2_ctrl_ops s5kgm1st_ctrl_ops = {
	.s_ctrl = s5kgm1st_set_ctrl,
};

static int s5kgm1st_init_controls(struct s5kgm1st *sensor)
{
	const struct s5kgm1st_mode *mode = sensor->cur_mode;
	struct v4l2_ctrl_handler *hdl = &sensor->ctrl_handler;
	struct v4l2_fwnode_device_properties props;
	int ret;

	v4l2_ctrl_handler_init(hdl, 8);
	sensor->link_freq_val = S5KGM1ST_LINK_FREQ;
	sensor->link_freq = v4l2_ctrl_new_int_menu(hdl, &s5kgm1st_ctrl_ops,
						   V4L2_CID_LINK_FREQ, 0, 0,
						   &sensor->link_freq_val);
	if (sensor->link_freq)
		sensor->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	sensor->pixel_rate = v4l2_ctrl_new_std(hdl, &s5kgm1st_ctrl_ops,
					       V4L2_CID_PIXEL_RATE,
					       S5KGM1ST_PIXEL_RATE,
					       S5KGM1ST_PIXEL_RATE, 1,
					       S5KGM1ST_PIXEL_RATE);
	sensor->hblank = v4l2_ctrl_new_std(hdl, &s5kgm1st_ctrl_ops,
					   V4L2_CID_HBLANK,
					   mode->line_length - mode->width,
					   mode->line_length - mode->width, 1,
					   mode->line_length - mode->width);
	if (sensor->hblank)
		sensor->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	sensor->vblank = v4l2_ctrl_new_std(hdl, &s5kgm1st_ctrl_ops,
					   V4L2_CID_VBLANK,
					   mode->frame_length - mode->height,
					   S5KGM1ST_FLL_MAX - mode->height, 1,
					   mode->frame_length - mode->height);
	sensor->exposure = v4l2_ctrl_new_std(hdl, &s5kgm1st_ctrl_ops,
					     V4L2_CID_EXPOSURE,
					     S5KGM1ST_EXPOSURE_MIN,
					     mode->frame_length - S5KGM1ST_EXPOSURE_MARGIN,
					     1, S5KGM1ST_EXPOSURE_DEFAULT);
	sensor->analogue_gain = v4l2_ctrl_new_std(hdl, &s5kgm1st_ctrl_ops,
						  V4L2_CID_ANALOGUE_GAIN,
						  S5KGM1ST_ANA_GAIN_MIN,
						  S5KGM1ST_ANA_GAIN_MAX, 1,
						  S5KGM1ST_ANA_GAIN_DEFAULT);

	if (hdl->error) {
		ret = hdl->error;
		goto err_free;
	}

	ret = v4l2_fwnode_device_parse(sensor->dev, &props);
	if (ret)
		goto err_free;

	ret = v4l2_ctrl_new_fwnode_properties(hdl, &s5kgm1st_ctrl_ops, &props);
	if (ret)
		goto err_free;

	sensor->sd.ctrl_handler = hdl;
	return 0;

err_free:
	v4l2_ctrl_handler_free(hdl);
	return ret;
}

static int s5kgm1st_start_streaming(struct s5kgm1st *sensor)
{
	int ret = 0;

	if (!sensor->initialized) {
		ret = s5kgm1st_init_sensor(sensor);
		if (ret)
			return ret;
		sensor->initialized = true;
	}

	cci_multi_reg_write(sensor->regmap, sensor->cur_mode->regs,
			    sensor->cur_mode->num_regs, &ret);
	if (ret)
		return ret;

	ret = __v4l2_ctrl_handler_setup(&sensor->ctrl_handler);
	if (ret)
		return ret;

	ret = cci_write(sensor->regmap, S5KGM1ST_REG_MODE_SELECT,
			S5KGM1ST_MODE_STREAMING, NULL);
	if (ret)
		return ret;

	msleep(10);
	sensor->streaming = true;
	return 0;
}

static int s5kgm1st_stop_streaming(struct s5kgm1st *sensor)
{
	u64 frame_cnt = 0;
	int ret, i;

	ret = cci_write(sensor->regmap, S5KGM1ST_REG_MODE_SELECT,
			S5KGM1ST_MODE_STANDBY, NULL);
	if (ret)
		return ret;

	for (i = 0; i < 20; i++) {
		msleep(5);
		if (!cci_read(sensor->regmap, S5KGM1ST_REG_FRAME_COUNT,
			      &frame_cnt, NULL) && frame_cnt == 0xff)
			break;
	}

	sensor->streaming = false;
	return 0;
}

static int s5kgm1st_set_stream(struct v4l2_subdev *sd, int enable)
{
	struct s5kgm1st *sensor = to_s5kgm1st(sd);
	int ret = 0;

	if (enable) {
		ret = pm_runtime_resume_and_get(sensor->dev);
		if (ret < 0)
			return ret;
		ret = s5kgm1st_start_streaming(sensor);
		if (ret) {
			pm_runtime_put_autosuspend(sensor->dev);
			return ret;
		}
	} else {
		ret = s5kgm1st_stop_streaming(sensor);
		pm_runtime_mark_last_busy(sensor->dev);
		pm_runtime_put_autosuspend(sensor->dev);
	}

	return ret;
}

static int s5kgm1st_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct s5kgm1st *sensor = to_s5kgm1st(sd);
	int ret;

	/* Vendor 20611 sequence: RST low, AVDD, DVDD, DOVDD, RST high, MCLK. */
	gpiod_set_value_cansleep(sensor->reset, 1);
	usleep_range(1000, 2000);

	ret = regulator_bulk_enable(ARRAY_SIZE(s5kgm1st_supplies),
				    sensor->supplies);
	if (ret)
		return ret;
	usleep_range(1000, 2000);

	gpiod_set_value_cansleep(sensor->reset, 0);
	usleep_range(2000, 3000);

	ret = clk_prepare_enable(sensor->xclk);
	if (ret) {
		gpiod_set_value_cansleep(sensor->reset, 1);
		regulator_bulk_disable(ARRAY_SIZE(s5kgm1st_supplies),
				       sensor->supplies);
		return ret;
	}
	usleep_range(2000, 3000);
	return 0;
}

static int s5kgm1st_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct s5kgm1st *sensor = to_s5kgm1st(sd);

	sensor->initialized = false;
	sensor->streaming = false;
	gpiod_set_value_cansleep(sensor->reset, 1);
	clk_disable_unprepare(sensor->xclk);
	regulator_bulk_disable(ARRAY_SIZE(s5kgm1st_supplies), sensor->supplies);
	return 0;
}

static DEFINE_RUNTIME_DEV_PM_OPS(s5kgm1st_pm_ops, s5kgm1st_power_off,
				 s5kgm1st_power_on, NULL);

static int s5kgm1st_enum_mbus_code(struct v4l2_subdev *sd,
				   struct v4l2_subdev_state *sd_state,
				   struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index > 0)
		return -EINVAL;
	code->code = S5KGM1ST_MBUS_CODE;
	return 0;
}

static int s5kgm1st_enum_frame_size(struct v4l2_subdev *sd,
				    struct v4l2_subdev_state *sd_state,
				    struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index >= ARRAY_SIZE(s5kgm1st_modes) ||
	    fse->code != S5KGM1ST_MBUS_CODE)
		return -EINVAL;
	fse->min_width = s5kgm1st_modes[fse->index].width;
	fse->max_width = fse->min_width;
	fse->min_height = s5kgm1st_modes[fse->index].height;
	fse->max_height = fse->min_height;
	return 0;
}

static int s5kgm1st_set_pad_format(struct v4l2_subdev *sd,
				   struct v4l2_subdev_state *sd_state,
				   struct v4l2_subdev_format *fmt)
{
	struct s5kgm1st *sensor = to_s5kgm1st(sd);
	const struct s5kgm1st_mode *mode;
	struct v4l2_mbus_framefmt *framefmt;

	if (fmt->pad != 0)
		return -EINVAL;

	mode = v4l2_find_nearest_size(s5kgm1st_modes,
				      ARRAY_SIZE(s5kgm1st_modes),
				      width, height,
				      fmt->format.width, fmt->format.height);

	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE && mode != sensor->cur_mode) {
		int hblank = mode->line_length - mode->width;
		int vblank_min = mode->frame_length - mode->height;
		int ret;

		if (sensor->streaming)
			return -EBUSY;
		sensor->cur_mode = mode;
		ret = __v4l2_ctrl_modify_range(sensor->hblank, hblank, hblank,
					       1, hblank);
		if (ret)
			return ret;
		ret = __v4l2_ctrl_modify_range(sensor->vblank, vblank_min,
					       S5KGM1ST_FLL_MAX - mode->height,
					       1, vblank_min);
		if (ret)
			return ret;
		ret = __v4l2_ctrl_s_ctrl(sensor->vblank, vblank_min);
		if (ret)
			return ret;
	}

	fmt->format.width = mode->width;
	fmt->format.height = mode->height;
	fmt->format.code = S5KGM1ST_MBUS_CODE;
	fmt->format.field = V4L2_FIELD_NONE;
	framefmt = v4l2_subdev_state_get_format(sd_state, 0);
	*framefmt = fmt->format;
	return 0;
}

static int s5kgm1st_entity_init_state(struct v4l2_subdev *sd,
				      struct v4l2_subdev_state *sd_state)
{
	struct v4l2_subdev_format fmt = { };

	fmt.which = sd_state ? V4L2_SUBDEV_FORMAT_TRY :
			       V4L2_SUBDEV_FORMAT_ACTIVE;
	fmt.format.code = S5KGM1ST_MBUS_CODE;
	fmt.format.width = S5KGM1ST_WIDTH;
	fmt.format.height = S5KGM1ST_HEIGHT;
	return s5kgm1st_set_pad_format(sd, sd_state, &fmt);
}

static int s5kgm1st_get_selection(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *sd_state,
				  struct v4l2_subdev_selection *sel)
{
	if (sel->pad)
		return -EINVAL;

	switch (sel->target) {
	case V4L2_SEL_TGT_NATIVE_SIZE:
	case V4L2_SEL_TGT_CROP_BOUNDS:
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP:
		sel->r = (struct v4l2_rect) { 0, 0, S5KGM1ST_WIDTH, S5KGM1ST_HEIGHT };
		return 0;
	default:
		return -EINVAL;
	}
}

static const struct v4l2_subdev_pad_ops s5kgm1st_pad_ops = {
	.enum_mbus_code = s5kgm1st_enum_mbus_code,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = s5kgm1st_set_pad_format,
	.get_selection = s5kgm1st_get_selection,
	.enum_frame_size = s5kgm1st_enum_frame_size,
};

static const struct v4l2_subdev_video_ops s5kgm1st_video_ops = {
	.s_stream = s5kgm1st_set_stream,
};

static const struct v4l2_subdev_ops s5kgm1st_subdev_ops = {
	.pad = &s5kgm1st_pad_ops,
	.video = &s5kgm1st_video_ops,
};

static const struct v4l2_subdev_internal_ops s5kgm1st_internal_ops = {
	.init_state = s5kgm1st_entity_init_state,
};

static int s5kgm1st_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct s5kgm1st *sensor;
	u32 chip_id = 0;
	int ret;

	sensor = devm_kzalloc(dev, sizeof(*sensor), GFP_KERNEL);
	if (!sensor)
		return -ENOMEM;
	sensor->client = client;
	sensor->dev = dev;
	sensor->cur_mode = &s5kgm1st_modes[0];

	sensor->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(sensor->regmap))
		return dev_err_probe(dev, PTR_ERR(sensor->regmap),
				     "failed to init i2c regmap\n");

	sensor->xclk = devm_clk_get(dev, NULL);
	if (IS_ERR(sensor->xclk))
		return dev_err_probe(dev, PTR_ERR(sensor->xclk),
				     "failed to get clock\n");

	memcpy(sensor->supplies, s5kgm1st_supplies, sizeof(s5kgm1st_supplies));
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(s5kgm1st_supplies),
				      sensor->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get regulators\n");

	sensor->reset = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(sensor->reset))
		return dev_err_probe(dev, PTR_ERR(sensor->reset),
				     "failed to get reset gpio\n");

	v4l2_i2c_subdev_init(&sensor->sd, client, &s5kgm1st_subdev_ops);
	sensor->sd.internal_ops = &s5kgm1st_internal_ops;
	sensor->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE |
			    V4L2_SUBDEV_FL_HAS_EVENTS;
	sensor->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	sensor->pad.flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&sensor->sd.entity, 1, &sensor->pad);
	if (ret)
		return ret;

	ret = s5kgm1st_power_on(dev);
	if (ret)
		return dev_err_probe(dev, ret, "power on failed\n");

	ret = s5kgm1st_read_chip_id(sensor, &chip_id);
	if (ret) {
		dev_err(dev, "failed to read chip id: %d\n", ret);
		goto err_power;
	}
	if (chip_id != S5KGM1ST_CHIP_ID) {
		dev_err(dev, "chip id mismatch: 0x%04x != 0x%04x\n",
			chip_id, S5KGM1ST_CHIP_ID);
		ret = -ENXIO;
		goto err_power;
	}
	dev_info(dev, "S5KGM1ST chip id 0x%04x detected\n", chip_id);

	ret = s5kgm1st_init_controls(sensor);
	if (ret) {
		dev_err_probe(dev, ret, "failed to init controls\n");
		goto err_power;
	}

	sensor->sd.state_lock = sensor->ctrl_handler.lock;
	ret = v4l2_subdev_init_finalize(&sensor->sd);
	if (ret)
		goto err_ctrl;

	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);

	ret = v4l2_async_register_subdev_sensor(&sensor->sd);
	if (ret)
		goto err_pm;

	pm_runtime_idle(dev);

	dev_info(dev, "S5KGM1ST %dx%d sensor registered\n",
		 S5KGM1ST_WIDTH, S5KGM1ST_HEIGHT);
	return 0;

err_pm:
	pm_runtime_disable(dev);
err_ctrl:
	v4l2_ctrl_handler_free(&sensor->ctrl_handler);
err_power:
	s5kgm1st_power_off(dev);
	media_entity_cleanup(&sensor->sd.entity);
	return ret;
}

static void s5kgm1st_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct s5kgm1st *sensor = to_s5kgm1st(sd);

	v4l2_async_unregister_subdev(sd);
	pm_runtime_disable(sensor->dev);
	if (!pm_runtime_status_suspended(sensor->dev))
		s5kgm1st_power_off(sensor->dev);
	pm_runtime_set_suspended(sensor->dev);
	v4l2_ctrl_handler_free(&sensor->ctrl_handler);
	media_entity_cleanup(&sd->entity);
}

static const struct of_device_id s5kgm1st_of_match[] = {
	{ .compatible = "samsung,s5kgm1st" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, s5kgm1st_of_match);

static const struct i2c_device_id s5kgm1st_id[] = {
	{ "s5kgm1st", 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, s5kgm1st_id);

static struct i2c_driver s5kgm1st_i2c_driver = {
	.driver = {
		.name = "s5kgm1st",
		.pm = pm_sleep_ptr(&s5kgm1st_pm_ops),
		.of_match_table = s5kgm1st_of_match,
	},
	.probe = s5kgm1st_probe,
	.remove = s5kgm1st_remove,
	.id_table = s5kgm1st_id,
};

module_i2c_driver(s5kgm1st_i2c_driver);

MODULE_DESCRIPTION("Samsung S5KGM1ST MIPI CSI-2 sensor driver");
MODULE_LICENSE("GPL");
