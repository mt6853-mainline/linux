// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung S5K3P9SP 16 MP MIPI CSI-2 sensor driver.
 *
 * realme V5 (RMX2111 / Project 20611) front camera (cam1 on i2c4,
 * 7-bit address 0x10).  Modes: 2320x1744 and 4640x3488 @ 30 fps,
 * 4-lane MIPI, 24 MHz MCLK from CAMTG4.
 *
 * Register tables extracted from the OPPO/realme 4.14 vendor driver
 * (s5k3p9sp_mipi_raw_20611/s5k3p9spmipiraw_Sensor.c).
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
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

#define S5K3P9SP_REG_CHIP_ID		CCI_REG16(0x0000)
#define S5K3P9SP_CHIP_ID		0x3109

#define S5K3P9SP_REG_FRAME_COUNT	CCI_REG8(0x0005)
#define S5K3P9SP_REG_MODE_SELECT	CCI_REG8(0x0100)
#define S5K3P9SP_MODE_STANDBY		0x00
#define S5K3P9SP_MODE_STREAMING		0x01

#define S5K3P9SP_REG_EXPOSURE		CCI_REG16(0x0202)
#define S5K3P9SP_EXPOSURE_MIN		3
#define S5K3P9SP_EXPOSURE_MARGIN	3
#define S5K3P9SP_EXPOSURE_DEFAULT	0x0400

#define S5K3P9SP_REG_ANALOG_GAIN	CCI_REG16(0x0204)
#define S5K3P9SP_ANA_GAIN_MIN		32
#define S5K3P9SP_ANA_GAIN_MAX		512
#define S5K3P9SP_ANA_GAIN_DEFAULT	32

#define S5K3P9SP_REG_FLL		CCI_REG16(0x0340)
#define S5K3P9SP_FLL_MAX		0xfffc

#define S5K3P9SP_PIXEL_RATE		560000000ULL
#define S5K3P9SP_LINK_FREQ_PRE		336000000ULL
#define S5K3P9SP_LINK_FREQ_FULL		732000000ULL

#define S5K3P9SP_WIDTH			2320
#define S5K3P9SP_HEIGHT			1744
#define S5K3P9SP_FULL_WIDTH		4640
#define S5K3P9SP_FULL_HEIGHT		3488

#define S5K3P9SP_MBUS_CODE		MEDIA_BUS_FMT_SGBRG10_1X10

struct s5k3p9sp_mode {
	unsigned int width;
	unsigned int height;
	unsigned int line_length;
	unsigned int frame_length;
	unsigned int link_freq_idx;
	const struct cci_reg_sequence *regs;
	unsigned int num_regs;
};

struct s5k3p9sp {
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct v4l2_ctrl_handler ctrl_handler;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *analogue_gain;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *pixel_rate;
	struct v4l2_ctrl *link_freq;

	struct regmap *regmap;
	struct device *dev;
	struct clk *xclk;
	struct regulator_bulk_data supplies[3];
	struct gpio_desc *reset;
	const struct s5k3p9sp_mode *cur_mode;
	bool initialized;
	bool streaming;
};

static const s64 s5k3p9sp_link_freqs[] = {
	S5K3P9SP_LINK_FREQ_PRE,
	S5K3P9SP_LINK_FREQ_FULL,
};

static const struct regulator_bulk_data s5k3p9sp_supplies[] = {
	{ .supply = "avdd" },
	{ .supply = "dvdd" },
	{ .supply = "dovdd" },
};

static const struct cci_reg_sequence s5k3p9sp_init_reset[] = {
	{ CCI_REG16(0x6028), 0x4000 }, { CCI_REG16(0x0000), 0x101e }, { CCI_REG16(0x0000), 0x3109 },
	{ CCI_REG16(0x6010), 0x0001 },
};

static const struct cci_reg_sequence s5k3p9sp_init_regs[] = {
	{ CCI_REG16(0x6214), 0x7970 }, { CCI_REG16(0x6218), 0x7150 }, { CCI_REG16(0x0a02), 0x007e },
	{ CCI_REG16(0x6028), 0x2000 }, { CCI_REG16(0x602a), 0x3f4c }, { CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 }, { CCI_REG16(0x6f12), 0x0649 }, { CCI_REG16(0x6f12), 0x0548 },
	{ CCI_REG16(0x6f12), 0xc1f8 }, { CCI_REG16(0x6f12), 0xc405 }, { CCI_REG16(0x6f12), 0x0549 },
	{ CCI_REG16(0x6f12), 0x081a }, { CCI_REG16(0x6f12), 0x0349 }, { CCI_REG16(0x6f12), 0xa1f8 },
	{ CCI_REG16(0x6f12), 0xc805 }, { CCI_REG16(0x6f12), 0x00f0 }, { CCI_REG16(0x6f12), 0x65bc },
	{ CCI_REG16(0x6f12), 0x0000 }, { CCI_REG16(0x6f12), 0x2000 }, { CCI_REG16(0x6f12), 0x4a84 },
	{ CCI_REG16(0x6f12), 0x2000 }, { CCI_REG16(0x6f12), 0x2ed0 }, { CCI_REG16(0x6f12), 0x2000 },
	{ CCI_REG16(0x6f12), 0x6c00 }, { CCI_REG16(0x6f12), 0x0000 }, { CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 }, { CCI_REG16(0x6f12), 0x0000 }, { CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 }, { CCI_REG16(0x6f12), 0x40ba }, { CCI_REG16(0x6f12), 0x7047 },
	{ CCI_REG16(0x6f12), 0x0000 }, { CCI_REG16(0x6f12), 0x0000 }, { CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 }, { CCI_REG16(0x6f12), 0x0000 }, { CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0xc0ba }, { CCI_REG16(0x6f12), 0x7047 }, { CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 }, { CCI_REG16(0x6f12), 0x0000 }, { CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 }, { CCI_REG16(0x6f12), 0x0000 }, { CCI_REG16(0x6f12), 0x2de9 },
	{ CCI_REG16(0x6f12), 0xf047 }, { CCI_REG16(0x6f12), 0x1c46 }, { CCI_REG16(0x6f12), 0x9046 },
	{ CCI_REG16(0x6f12), 0x8946 }, { CCI_REG16(0x6f12), 0x0746 }, { CCI_REG16(0x6f12), 0xfe48 },
	{ CCI_REG16(0x6f12), 0x0022 }, { CCI_REG16(0x6f12), 0x0068 }, { CCI_REG16(0x6f12), 0x86b2 },
	{ CCI_REG16(0x6f12), 0x050c }, { CCI_REG16(0x6f12), 0x3146 }, { CCI_REG16(0x6f12), 0x2846 },
	{ CCI_REG16(0x6f12), 0x00f0 }, { CCI_REG16(0x6f12), 0xc5fc }, { CCI_REG16(0x6f12), 0x2346 },
	{ CCI_REG16(0x6f12), 0x4246 }, { CCI_REG16(0x6f12), 0x4946 }, { CCI_REG16(0x6f12), 0x3846 },
	{ CCI_REG16(0x6f12), 0x00f0 }, { CCI_REG16(0x6f12), 0xc4fc }, { CCI_REG16(0x6f12), 0xf848 },
	{ CCI_REG16(0x6f12), 0x90f8 }, { CCI_REG16(0x6f12), 0x8b02 }, { CCI_REG16(0x6f12), 0x88b1 },
	{ CCI_REG16(0x6f12), 0x788a }, { CCI_REG16(0x6f12), 0x04f1 }, { CCI_REG16(0x6f12), 0x0054 },
	{ CCI_REG16(0x6f12), 0x04eb }, { CCI_REG16(0x6f12), 0x8001 }, { CCI_REG16(0x6f12), 0x09e0 },
	{ CCI_REG16(0x6f12), 0x2268 }, { CCI_REG16(0x6f12), 0xc2f3 }, { CCI_REG16(0x6f12), 0xc360 },
	{ CCI_REG16(0x6f12), 0x90fa }, { CCI_REG16(0x6f12), 0xa0f0 }, { CCI_REG16(0x6f12), 0x22f0 },
	{ CCI_REG16(0x6f12), 0x7842 }, { CCI_REG16(0x6f12), 0x42ea }, { CCI_REG16(0x6f12), 0x5000 },
	{ CCI_REG16(0x6f12), 0x01c4 }, { CCI_REG16(0x6f12), 0x8c42 }, { CCI_REG16(0x6f12), 0xf3d1 },
	{ CCI_REG16(0x6f12), 0x3146 }, { CCI_REG16(0x6f12), 0x2846 }, { CCI_REG16(0x6f12), 0xbde8 },
	{ CCI_REG16(0x6f12), 0xf047 }, { CCI_REG16(0x6f12), 0x0122 }, { CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xa2bc }, { CCI_REG16(0x6f12), 0x2de9 }, { CCI_REG16(0x6f12), 0xfc5f },
	{ CCI_REG16(0x6f12), 0x8346 }, { CCI_REG16(0x6f12), 0xe748 }, { CCI_REG16(0x6f12), 0x8a46 },
	{ CCI_REG16(0x6f12), 0x0022 }, { CCI_REG16(0x6f12), 0x4068 }, { CCI_REG16(0x6f12), 0x010c },
	{ CCI_REG16(0x6f12), 0x80b2 }, { CCI_REG16(0x6f12), 0xcde9 }, { CCI_REG16(0x6f12), 0x0001 },
	{ CCI_REG16(0x6f12), 0x0146 }, { CCI_REG16(0x6f12), 0x0198 }, { CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x93fc }, { CCI_REG16(0x6f12), 0xabfb }, { CCI_REG16(0x6f12), 0x0a10 },
	{ CCI_REG16(0x6f12), 0xe24b }, { CCI_REG16(0x6f12), 0xe04d }, { CCI_REG16(0x6f12), 0xe04a },
	{ CCI_REG16(0x6f12), 0x93f8 }, { CCI_REG16(0x6f12), 0x9160 }, { CCI_REG16(0x6f12), 0x05f5 },
	{ CCI_REG16(0x6f12), 0xaa69 }, { CCI_REG16(0x6f12), 0x06fb }, { CCI_REG16(0x6f12), 0x0bf6 },
	{ CCI_REG16(0x6f12), 0x0023 }, { CCI_REG16(0x6f12), 0x891b }, { CCI_REG16(0x6f12), 0x4d46 },
	{ CCI_REG16(0x6f12), 0x60eb }, { CCI_REG16(0x6f12), 0x0300 }, { CCI_REG16(0x6f12), 0x03c5 },
	{ CCI_REG16(0x6f12), 0x1d46 }, { CCI_REG16(0x6f12), 0xebfb }, { CCI_REG16(0x6f12), 0x0a65 },
	{ CCI_REG16(0x6f12), 0x02f5 }, { CCI_REG16(0x6f12), 0xab67 }, { CCI_REG16(0x6f12), 0x3a46 },
	{ CCI_REG16(0x6f12), 0xd64c }, { CCI_REG16(0x6f12), 0x60c2 }, { CCI_REG16(0x6f12), 0xa4f8 },
	{ CCI_REG16(0x6f12), 0x4835 }, { CCI_REG16(0x6f12), 0x04f5 }, { CCI_REG16(0x6f12), 0xa962 },
	{ CCI_REG16(0x6f12), 0x94f8 }, { CCI_REG16(0x6f12), 0xa0c4 }, { CCI_REG16(0x6f12), 0x94f8 },
	{ CCI_REG16(0x6f12), 0xa144 }, { CCI_REG16(0x6f12), 0x4ff4 }, { CCI_REG16(0x6f12), 0xf858 },
	{ CCI_REG16(0x6f12), 0xbcf1 }, { CCI_REG16(0x6f12), 0x010f }, { CCI_REG16(0x6f12), 0x03d0 },
	{ CCI_REG16(0x6f12), 0xbcf1 }, { CCI_REG16(0x6f12), 0x020f }, { CCI_REG16(0x6f12), 0x14d0 },
	{ CCI_REG16(0x6f12), 0x29e0 }, { CCI_REG16(0x6f12), 0x08ea }, { CCI_REG16(0x6f12), 0x0423 },
	{ CCI_REG16(0x6f12), 0x43f0 }, { CCI_REG16(0x6f12), 0x1103 }, { CCI_REG16(0x6f12), 0x1380 },
	{ CCI_REG16(0x6f12), 0x2346 }, { CCI_REG16(0x6f12), 0x0022 }, { CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x6afc }, { CCI_REG16(0x6f12), 0xc9e9 }, { CCI_REG16(0x6f12), 0x0001 },
	{ CCI_REG16(0x6f12), 0x2346 }, { CCI_REG16(0x6f12), 0x0022 }, { CCI_REG16(0x6f12), 0x2846 },
	{ CCI_REG16(0x6f12), 0x3146 }, { CCI_REG16(0x6f12), 0x00f0 }, { CCI_REG16(0x6f12), 0x62fc },
	{ CCI_REG16(0x6f12), 0xc7e9 }, { CCI_REG16(0x6f12), 0x0001 }, { CCI_REG16(0x6f12), 0x15e0 },
	{ CCI_REG16(0x6f12), 0x08ea }, { CCI_REG16(0x6f12), 0x042c }, { CCI_REG16(0x6f12), 0x4cf0 },
	{ CCI_REG16(0x6f12), 0x010c }, { CCI_REG16(0x6f12), 0xa2f8 }, { CCI_REG16(0x6f12), 0x00c0 },
	{ CCI_REG16(0x6f12), 0xa1fb }, { CCI_REG16(0x6f12), 0x042c }, { CCI_REG16(0x6f12), 0x00fb },
	{ CCI_REG16(0x6f12), 0x04c0 }, { CCI_REG16(0x6f12), 0x01fb }, { CCI_REG16(0x6f12), 0x0301 },
	{ CCI_REG16(0x6f12), 0xc9e9 }, { CCI_REG16(0x6f12), 0x0012 }, { CCI_REG16(0x6f12), 0xa6fb },
	{ CCI_REG16(0x6f12), 0x0401 }, { CCI_REG16(0x6f12), 0x05fb }, { CCI_REG16(0x6f12), 0x0411 },
	{ CCI_REG16(0x6f12), 0x06fb }, { CCI_REG16(0x6f12), 0x0311 }, { CCI_REG16(0x6f12), 0xc7e9 },
	{ CCI_REG16(0x6f12), 0x0010 }, { CCI_REG16(0x6f12), 0xb848 }, { CCI_REG16(0x6f12), 0xb949 },
	{ CCI_REG16(0x6f12), 0xb0f8 }, { CCI_REG16(0x6f12), 0x4805 }, { CCI_REG16(0x6f12), 0x0880 },
	{ CCI_REG16(0x6f12), 0xb848 }, { CCI_REG16(0x6f12), 0x0cc8 }, { CCI_REG16(0x6f12), 0x48f6 },
	{ CCI_REG16(0x6f12), 0x2200 }, { CCI_REG16(0x6f12), 0x00f0 }, { CCI_REG16(0x6f12), 0x43fc },
	{ CCI_REG16(0x6f12), 0xb548 }, { CCI_REG16(0x6f12), 0x0830 }, { CCI_REG16(0x6f12), 0x0cc8 },
	{ CCI_REG16(0x6f12), 0x48f6 }, { CCI_REG16(0x6f12), 0x2a00 }, { CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x3cfc }, { CCI_REG16(0x6f12), 0x5846 }, { CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x3efc }, { CCI_REG16(0x6f12), 0xad49 }, { CCI_REG16(0x6f12), 0x0122 },
	{ CCI_REG16(0x6f12), 0xc1f8 }, { CCI_REG16(0x6f12), 0x68a5 }, { CCI_REG16(0x6f12), 0xdde9 },
	{ CCI_REG16(0x6f12), 0x0010 }, { CCI_REG16(0x6f12), 0x02b0 }, { CCI_REG16(0x6f12), 0xbde8 },
	{ CCI_REG16(0x6f12), 0xf05f }, { CCI_REG16(0x6f12), 0x00f0 }, { CCI_REG16(0x6f12), 0x1fbc },
	{ CCI_REG16(0x6f12), 0xa84a }, { CCI_REG16(0x6f12), 0x92f8 }, { CCI_REG16(0x6f12), 0xd525 },
	{ CCI_REG16(0x6f12), 0x2ab1 }, { CCI_REG16(0x6f12), 0xa64a }, { CCI_REG16(0x6f12), 0xa54b },
	{ CCI_REG16(0x6f12), 0xd2f8 }, { CCI_REG16(0x6f12), 0x6825 }, { CCI_REG16(0x6f12), 0xc3f8 },
	{ CCI_REG16(0x6f12), 0x3024 }, { CCI_REG16(0x6f12), 0xa34a }, { CCI_REG16(0x6f12), 0xd2f8 },
	{ CCI_REG16(0x6f12), 0x3024 }, { CCI_REG16(0x6f12), 0x00f0 }, { CCI_REG16(0x6f12), 0x29bc },
	{ CCI_REG16(0x6f12), 0x10b5 }, { CCI_REG16(0x6f12), 0xa049 }, { CCI_REG16(0x6f12), 0xa34a },
	{ CCI_REG16(0x6f12), 0xa44b }, { CCI_REG16(0x6f12), 0xd1f8 }, { CCI_REG16(0x6f12), 0x3c14 },
	{ CCI_REG16(0x6f12), 0x947c }, { CCI_REG16(0x6f12), 0x0cb1 }, { CCI_REG16(0x6f12), 0x908a },
	{ CCI_REG16(0x6f12), 0x1be0 }, { CCI_REG16(0x6f12), 0x9b4a }, { CCI_REG16(0x6f12), 0x92f8 },
	{ CCI_REG16(0x6f12), 0xa220 }, { CCI_REG16(0x6f12), 0xc2f1 }, { CCI_REG16(0x6f12), 0x0c02 },
	{ CCI_REG16(0x6f12), 0xd140 }, { CCI_REG16(0x6f12), 0x4843 }, { CCI_REG16(0x6f12), 0x010a },
	{ CCI_REG16(0x6f12), 0x9d48 }, { CCI_REG16(0x6f12), 0xd0f8 }, { CCI_REG16(0x6f12), 0x8400 },
	{ CCI_REG16(0x6f12), 0x0279 }, { CCI_REG16(0x6f12), 0x4a43 }, { CCI_REG16(0x6f12), 0x4179 },
	{ CCI_REG16(0x6f12), 0xc088 }, { CCI_REG16(0x6f12), 0xca40 }, { CCI_REG16(0x6f12), 0x00eb },
	{ CCI_REG16(0x6f12), 0x1210 }, { CCI_REG16(0x6f12), 0x4ff4 }, { CCI_REG16(0x6f12), 0x8021 },
	{ CCI_REG16(0x6f12), 0xb1fb }, { CCI_REG16(0x6f12), 0xf0f0 }, { CCI_REG16(0x6f12), 0x0911 },
	{ CCI_REG16(0x6f12), 0x8842 }, { CCI_REG16(0x6f12), 0x04d2 }, { CCI_REG16(0x6f12), 0x4028 },
	{ CCI_REG16(0x6f12), 0x00d8 }, { CCI_REG16(0x6f12), 0x4020 }, { CCI_REG16(0x6f12), 0x5880 },
	{ CCI_REG16(0x6f12), 0x10bd }, { CCI_REG16(0x6f12), 0x0846 }, { CCI_REG16(0x6f12), 0xfbe7 },
	{ CCI_REG16(0x6f12), 0x4168 }, { CCI_REG16(0x6f12), 0x4a7b }, { CCI_REG16(0x6f12), 0x9149 },
	{ CCI_REG16(0x6f12), 0xa1f8 }, { CCI_REG16(0x6f12), 0x8223 }, { CCI_REG16(0x6f12), 0x4268 },
	{ CCI_REG16(0x6f12), 0x537b }, { CCI_REG16(0x6f12), 0x002b }, { CCI_REG16(0x6f12), 0x15d0 },
	{ CCI_REG16(0x6f12), 0x01f5 }, { CCI_REG16(0x6f12), 0x6171 }, { CCI_REG16(0x6f12), 0x927b },
	{ CCI_REG16(0x6f12), 0x0a80 }, { CCI_REG16(0x6f12), 0x4068 }, { CCI_REG16(0x6f12), 0xc07b },
	{ CCI_REG16(0x6f12), 0x4880 }, { CCI_REG16(0x6f12), 0x8b48 }, { CCI_REG16(0x6f12), 0xb0f8 },
	{ CCI_REG16(0x6f12), 0xc220 }, { CCI_REG16(0x6f12), 0x8a80 }, { CCI_REG16(0x6f12), 0xb0f8 },
	{ CCI_REG16(0x6f12), 0xc420 }, { CCI_REG16(0x6f12), 0xca80 }, { CCI_REG16(0x6f12), 0x10f8 },
	{ CCI_REG16(0x6f12), 0xc72f }, { CCI_REG16(0x6f12), 0xc078 }, { CCI_REG16(0x6f12), 0x5208 },
	{ CCI_REG16(0x6f12), 0x4008 }, { CCI_REG16(0x6f12), 0x42ea }, { CCI_REG16(0x6f12), 0x8000 },
	{ CCI_REG16(0x6f12), 0x0881 }, { CCI_REG16(0x6f12), 0x7047 }, { CCI_REG16(0x6f12), 0x2de9 },
	{ CCI_REG16(0x6f12), 0xff4f }, { CCI_REG16(0x6f12), 0x8348 }, { CCI_REG16(0x6f12), 0x83b0 },
	{ CCI_REG16(0x6f12), 0x1d46 }, { CCI_REG16(0x6f12), 0xc079 }, { CCI_REG16(0x6f12), 0xddf8 },
	{ CCI_REG16(0x6f12), 0x44b0 }, { CCI_REG16(0x6f12), 0x1646 }, { CCI_REG16(0x6f12), 0x0f46 },
	{ CCI_REG16(0x6f12), 0x0028 }, { CCI_REG16(0x6f12), 0x6ed0 }, { CCI_REG16(0x6f12), 0xdff8 },
	{ CCI_REG16(0x6f12), 0xf4a1 }, { CCI_REG16(0x6f12), 0x0af1 }, { CCI_REG16(0x6f12), 0xba0a },
	{ CCI_REG16(0x6f12), 0xaaf1 }, { CCI_REG16(0x6f12), 0x1c00 }, { CCI_REG16(0x6f12), 0xb0f8 },
	{ CCI_REG16(0x6f12), 0x0090 }, { CCI_REG16(0x6f12), 0xb0f8 }, { CCI_REG16(0x6f12), 0x0480 },
	{ CCI_REG16(0x6f12), 0x00f0 }, { CCI_REG16(0x6f12), 0xccfb }, { CCI_REG16(0x6f12), 0x0399 },
	{ CCI_REG16(0x6f12), 0x109c }, { CCI_REG16(0x6f12), 0x0843 }, { CCI_REG16(0x6f12), 0x04f1 },
	{ CCI_REG16(0x6f12), 0x8044 }, { CCI_REG16(0x6f12), 0x07d0 }, { CCI_REG16(0x6f12), 0xa780 },
	{ CCI_REG16(0x6f12), 0xe680 }, { CCI_REG16(0x6f12), 0xaaf1 }, { CCI_REG16(0x6f12), 0x1c00 },
	{ CCI_REG16(0x6f12), 0x0188 }, { CCI_REG16(0x6f12), 0x2181 }, { CCI_REG16(0x6f12), 0x8088 },
	{ CCI_REG16(0x6f12), 0x20e0 }, { CCI_REG16(0x6f12), 0x6848 }, { CCI_REG16(0x6f12), 0x9af8 },
	{ CCI_REG16(0x6f12), 0x0c10 }, { CCI_REG16(0x6f12), 0xb0f8 }, { CCI_REG16(0x6f12), 0xd801 },
	{ CCI_REG16(0x6f12), 0x4843 }, { CCI_REG16(0x6f12), 0x0290 }, { CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xbafb }, { CCI_REG16(0x6f12), 0x0028 }, { CCI_REG16(0x6f12), 0x0298 },
	{ CCI_REG16(0x6f12), 0x01d0 }, { CCI_REG16(0x6f12), 0x361a }, { CCI_REG16(0x6f12), 0x00e0 },
	{ CCI_REG16(0x6f12), 0x0744 }, { CCI_REG16(0x6f12), 0xa780 }, { CCI_REG16(0x6f12), 0xe680 },
	{ CCI_REG16(0x6f12), 0x6048 }, { CCI_REG16(0x6f12), 0xb0f8 }, { CCI_REG16(0x6f12), 0xda61 },
	{ CCI_REG16(0x6f12), 0x90f8 }, { CCI_REG16(0x6f12), 0x8a02 }, { CCI_REG16(0x6f12), 0x4643 },
	{ CCI_REG16(0x6f12), 0x00f0 }, { CCI_REG16(0x6f12), 0xaffb }, { CCI_REG16(0x6f12), 0x10b1 },
	{ CCI_REG16(0x6f12), 0xa8eb }, { CCI_REG16(0x6f12), 0x0608 }, { CCI_REG16(0x6f12), 0x00e0 },
	{ CCI_REG16(0x6f12), 0xb144 }, { CCI_REG16(0x6f12), 0xa4f8 }, { CCI_REG16(0x6f12), 0x0890 },
	{ CCI_REG16(0x6f12), 0x4046 }, { CCI_REG16(0x6f12), 0x6081 }, { CCI_REG16(0x6f12), 0x0398 },
	{ CCI_REG16(0x6f12), 0x28b1 }, { CCI_REG16(0x6f12), 0x5648 }, { CCI_REG16(0x6f12), 0x90f8 },
	{ CCI_REG16(0x6f12), 0x4f11 }, { CCI_REG16(0x6f12), 0x90f8 }, { CCI_REG16(0x6f12), 0x8902 },
	{ CCI_REG16(0x6f12), 0x03e0 }, { CCI_REG16(0x6f12), 0x9af8 }, { CCI_REG16(0x6f12), 0x0d10 },
	{ CCI_REG16(0x6f12), 0x9af8 }, { CCI_REG16(0x6f12), 0x0c00 }, { CCI_REG16(0x6f12), 0x0a01 },
	{ CCI_REG16(0x6f12), 0x5149 }, { CCI_REG16(0x6f12), 0x91f8 }, { CCI_REG16(0x6f12), 0x4e11 },
	{ CCI_REG16(0x6f12), 0x42ea }, { CCI_REG16(0x6f12), 0x8121 }, { CCI_REG16(0x6f12), 0x41f0 },
	{ CCI_REG16(0x6f12), 0x0301 }, { CCI_REG16(0x6f12), 0xa181 }, { CCI_REG16(0x6f12), 0x0121 },
	{ CCI_REG16(0x6f12), 0xff22 }, { CCI_REG16(0x6f12), 0x02eb }, { CCI_REG16(0x6f12), 0x4000 },
	{ CCI_REG16(0x6f12), 0x41ea }, { CCI_REG16(0x6f12), 0x0020 }, { CCI_REG16(0x6f12), 0xe081 },
	{ CCI_REG16(0x6f12), 0x01a9 }, { CCI_REG16(0x6f12), 0x6846 }, { CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x8bfb }, { CCI_REG16(0x6f12), 0x9df8 }, { CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x9df8 }, { CCI_REG16(0x6f12), 0x0410 }, { CCI_REG16(0x6f12), 0x40ea },
	{ CCI_REG16(0x6f12), 0x0120 }, { CCI_REG16(0x6f12), 0x2082 }, { CCI_REG16(0x6f12), 0x5f46 },
	{ CCI_REG16(0x6f12), 0x3e46 }, { CCI_REG16(0x6f12), 0x00f0 }, { CCI_REG16(0x6f12), 0x7bfb },
	{ CCI_REG16(0x6f12), 0x791e }, { CCI_REG16(0x6f12), 0x0028 }, { CCI_REG16(0x6f12), 0xa889 },
	{ CCI_REG16(0x6f12), 0x04d0 }, { CCI_REG16(0x6f12), 0x4718 }, { CCI_REG16(0x6f12), 0x46f6 },
	{ CCI_REG16(0x6f12), 0xa410 }, { CCI_REG16(0x6f12), 0x03e0 }, { CCI_REG16(0x6f12), 0x3fe0 },
	{ CCI_REG16(0x6f12), 0x4618 }, { CCI_REG16(0x6f12), 0x46f6 }, { CCI_REG16(0x6f12), 0x2410 },
	{ CCI_REG16(0x6f12), 0xa880 }, { CCI_REG16(0x6f12), 0x6782 }, { CCI_REG16(0x6f12), 0xe682 },
	{ CCI_REG16(0x6f12), 0x0020 }, { CCI_REG16(0x6f12), 0xa082 }, { CCI_REG16(0x6f12), 0xa888 },
	{ CCI_REG16(0x6f12), 0x2080 }, { CCI_REG16(0x6f12), 0x00f0 }, { CCI_REG16(0x6f12), 0x70fb },
	{ CCI_REG16(0x6f12), 0x0128 }, { CCI_REG16(0x6f12), 0x0cd1 }, { CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x71fb }, { CCI_REG16(0x6f12), 0x48b1 }, { CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x73fb }, { CCI_REG16(0x6f12), 0x30b1 }, { CCI_REG16(0x6f12), 0x40f2 },
	{ CCI_REG16(0x6f12), 0x1340 }, { CCI_REG16(0x6f12), 0xa081 }, { CCI_REG16(0x6f12), 0x40f2 },
	{ CCI_REG16(0x6f12), 0x0110 }, { CCI_REG16(0x6f12), 0xe081 }, { CCI_REG16(0x6f12), 0x2082 },
	{ CCI_REG16(0x6f12), 0x2b6a }, { CCI_REG16(0x6f12), 0x0021 }, { CCI_REG16(0x6f12), 0x8320 },
	{ CCI_REG16(0x6f12), 0x109a }, { CCI_REG16(0x6f12), 0x00f0 }, { CCI_REG16(0x6f12), 0x6afb },
	{ CCI_REG16(0x6f12), 0xe881 }, { CCI_REG16(0x6f12), 0x00f0 }, { CCI_REG16(0x6f12), 0x58fb },
	{ CCI_REG16(0x6f12), 0x0126 }, { CCI_REG16(0x6f12), 0x0128 }, { CCI_REG16(0x6f12), 0x12d1 },
	{ CCI_REG16(0x6f12), 0x00f0 }, { CCI_REG16(0x6f12), 0x58fb }, { CCI_REG16(0x6f12), 0x78b1 },
	{ CCI_REG16(0x6f12), 0x00f0 }, { CCI_REG16(0x6f12), 0x5afb }, { CCI_REG16(0x6f12), 0x60b1 },
	{ CCI_REG16(0x6f12), 0x2680 }, { CCI_REG16(0x6f12), 0x3048 }, { CCI_REG16(0x6f12), 0x0021 },
	{ CCI_REG16(0x6f12), 0x04e0 }, { CCI_REG16(0x6f12), 0x0288 }, { CCI_REG16(0x6f12), 0x5208 },
	{ CCI_REG16(0x6f12), 0x20f8 }, { CCI_REG16(0x6f12), 0x022b }, { CCI_REG16(0x6f12), 0x491c },
	{ CCI_REG16(0x6f12), 0xea89 }, { CCI_REG16(0x6f12), 0xb1eb }, { CCI_REG16(0x6f12), 0x420f },
	{ CCI_REG16(0x6f12), 0xf6db }, { CCI_REG16(0x6f12), 0xe989 }, { CCI_REG16(0x6f12), 0xa889 },
	{ CCI_REG16(0x6f12), 0x8142 }, { CCI_REG16(0x6f12), 0x00d9 }, { CCI_REG16(0x6f12), 0xe881 },
	{ CCI_REG16(0x6f12), 0x2680 }, { CCI_REG16(0x6f12), 0x07b0 }, { CCI_REG16(0x6f12), 0xbde8 },
	{ CCI_REG16(0x6f12), 0xf08f }, { CCI_REG16(0x6f12), 0x2de9 }, { CCI_REG16(0x6f12), 0xf843 },
	{ CCI_REG16(0x6f12), 0x1a48 }, { CCI_REG16(0x6f12), 0x0022 }, { CCI_REG16(0x6f12), 0x4069 },
	{ CCI_REG16(0x6f12), 0x85b2 }, { CCI_REG16(0x6f12), 0x4fea }, { CCI_REG16(0x6f12), 0x1048 },
	{ CCI_REG16(0x6f12), 0x2946 }, { CCI_REG16(0x6f12), 0x4046 }, { CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xfbfa }, { CCI_REG16(0x6f12), 0x00f0 }, { CCI_REG16(0x6f12), 0x3ffb },
	{ CCI_REG16(0x6f12), 0x204f }, { CCI_REG16(0x6f12), 0x97f8 }, { CCI_REG16(0x6f12), 0x7300 },
	{ CCI_REG16(0x6f12), 0x30b1 }, { CCI_REG16(0x6f12), 0x1348 }, { CCI_REG16(0x6f12), 0x90f8 },
	{ CCI_REG16(0x6f12), 0x8b02 }, { CCI_REG16(0x6f12), 0x10b1 }, { CCI_REG16(0x6f12), 0x1d49 },
	{ CCI_REG16(0x6f12), 0x1b20 }, { CCI_REG16(0x6f12), 0x0880 }, { CCI_REG16(0x6f12), 0x1c48 },
	{ CCI_REG16(0x6f12), 0x0e4e }, { CCI_REG16(0x6f12), 0x3436 }, { CCI_REG16(0x6f12), 0x90f8 },
	{ CCI_REG16(0x6f12), 0xc046 }, { CCI_REG16(0x6f12), 0xb089 }, { CCI_REG16(0x6f12), 0x98b9 },
	{ CCI_REG16(0x6f12), 0x0020 }, { CCI_REG16(0x6f12), 0xadf8 }, { CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0a48 }, { CCI_REG16(0x6f12), 0x0222 }, { CCI_REG16(0x6f12), 0x6946 },
	{ CCI_REG16(0x6f12), 0xb0f8 }, { CCI_REG16(0x6f12), 0x0006 }, { CCI_REG16(0x6f12), 0x2e30 },
	{ CCI_REG16(0x6f12), 0x00f0 }, { CCI_REG16(0x6f12), 0x27fb }, { CCI_REG16(0x6f12), 0x10b1 },
	{ CCI_REG16(0x6f12), 0xbdf8 }, { CCI_REG16(0x6f12), 0x0000 }, { CCI_REG16(0x6f12), 0xb081 },
	{ CCI_REG16(0x6f12), 0xb089 }, { CCI_REG16(0x6f12), 0x10b9 }, { CCI_REG16(0x6f12), 0x4ff4 },
	{ CCI_REG16(0x6f12), 0x8060 }, { CCI_REG16(0x6f12), 0xb081 }, { CCI_REG16(0x6f12), 0x97f8 },
	{ CCI_REG16(0x6f12), 0x7500 }, { CCI_REG16(0x6f12), 0x1de0 }, { CCI_REG16(0x6f12), 0x2000 },
	{ CCI_REG16(0x6f12), 0x4a40 }, { CCI_REG16(0x6f12), 0x2000 }, { CCI_REG16(0x6f12), 0x2ed0 },
	{ CCI_REG16(0x6f12), 0x2000 }, { CCI_REG16(0x6f12), 0x0e20 }, { CCI_REG16(0x6f12), 0x4000 },
	{ CCI_REG16(0x6f12), 0x8832 }, { CCI_REG16(0x6f12), 0x2000 }, { CCI_REG16(0x6f12), 0x3420 },
	{ CCI_REG16(0x6f12), 0x2000 }, { CCI_REG16(0x6f12), 0x21a0 }, { CCI_REG16(0x6f12), 0x2000 },
	{ CCI_REG16(0x6f12), 0x3f40 }, { CCI_REG16(0x6f12), 0x2000 }, { CCI_REG16(0x6f12), 0x3e70 },
	{ CCI_REG16(0x6f12), 0x4000 }, { CCI_REG16(0x6f12), 0xa000 }, { CCI_REG16(0x6f12), 0x2000 },
	{ CCI_REG16(0x6f12), 0x38c0 }, { CCI_REG16(0x6f12), 0x2000 }, { CCI_REG16(0x6f12), 0x2210 },
	{ CCI_REG16(0x6f12), 0x2000 }, { CCI_REG16(0x6f12), 0x8000 }, { CCI_REG16(0x6f12), 0x2000 },
	{ CCI_REG16(0x6f12), 0x2850 }, { CCI_REG16(0x6f12), 0x4000 }, { CCI_REG16(0x6f12), 0xf47e },
	{ CCI_REG16(0x6f12), 0x2000 }, { CCI_REG16(0x6f12), 0x0fe0 }, { CCI_REG16(0x6f12), 0x28b1 },
	{ CCI_REG16(0x6f12), 0xb089 }, { CCI_REG16(0x6f12), 0x18b1 }, { CCI_REG16(0x6f12), 0x6043 },
	{ CCI_REG16(0x6f12), 0x00f5 }, { CCI_REG16(0x6f12), 0x0070 }, { CCI_REG16(0x6f12), 0x840a },
	{ CCI_REG16(0x6f12), 0xfe48 }, { CCI_REG16(0x6f12), 0x4ff4 }, { CCI_REG16(0x6f12), 0x8072 },
	{ CCI_REG16(0x6f12), 0xb0f8 }, { CCI_REG16(0x6f12), 0x7c07 }, { CCI_REG16(0x6f12), 0x9042 },
	{ CCI_REG16(0x6f12), 0x01d9 }, { CCI_REG16(0x6f12), 0x0146 }, { CCI_REG16(0x6f12), 0x00e0 },
	{ CCI_REG16(0x6f12), 0x1146 }, { CCI_REG16(0x6f12), 0x8b01 }, { CCI_REG16(0x6f12), 0xa3f5 },
	{ CCI_REG16(0x6f12), 0x8043 }, { CCI_REG16(0x6f12), 0x9042 }, { CCI_REG16(0x6f12), 0x01d9 },
	{ CCI_REG16(0x6f12), 0x0146 }, { CCI_REG16(0x6f12), 0x00e0 }, { CCI_REG16(0x6f12), 0x1146 },
	{ CCI_REG16(0x6f12), 0x01fb }, { CCI_REG16(0x6f12), 0x0431 }, { CCI_REG16(0x6f12), 0xff23 },
	{ CCI_REG16(0x6f12), 0xb3eb }, { CCI_REG16(0x6f12), 0x112f }, { CCI_REG16(0x6f12), 0x0ed9 },
	{ CCI_REG16(0x6f12), 0x9042 }, { CCI_REG16(0x6f12), 0x01d9 }, { CCI_REG16(0x6f12), 0x0146 },
	{ CCI_REG16(0x6f12), 0x00e0 }, { CCI_REG16(0x6f12), 0x1146 }, { CCI_REG16(0x6f12), 0x8901 },
	{ CCI_REG16(0x6f12), 0xa1f5 }, { CCI_REG16(0x6f12), 0x8041 }, { CCI_REG16(0x6f12), 0x9042 },
	{ CCI_REG16(0x6f12), 0x00d8 }, { CCI_REG16(0x6f12), 0x1046 }, { CCI_REG16(0x6f12), 0x00fb },
	{ CCI_REG16(0x6f12), 0x0410 }, { CCI_REG16(0x6f12), 0x000a }, { CCI_REG16(0x6f12), 0x00e0 },
	{ CCI_REG16(0x6f12), 0xff20 }, { CCI_REG16(0x6f12), 0xeb49 }, { CCI_REG16(0x6f12), 0x0880 },
	{ CCI_REG16(0x6f12), 0x2946 }, { CCI_REG16(0x6f12), 0x4046 }, { CCI_REG16(0x6f12), 0xbde8 },
	{ CCI_REG16(0x6f12), 0xf843 }, { CCI_REG16(0x6f12), 0x0122 }, { CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x7aba }, { CCI_REG16(0x6f12), 0x70b5 }, { CCI_REG16(0x6f12), 0xe748 },
	{ CCI_REG16(0x6f12), 0x0022 }, { CCI_REG16(0x6f12), 0x8169 }, { CCI_REG16(0x6f12), 0x0c0c },
	{ CCI_REG16(0x6f12), 0x8db2 }, { CCI_REG16(0x6f12), 0x2946 }, { CCI_REG16(0x6f12), 0x2046 },
	{ CCI_REG16(0x6f12), 0x00f0 }, { CCI_REG16(0x6f12), 0x70fa }, { CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xbefa }, { CCI_REG16(0x6f12), 0xe248 }, { CCI_REG16(0x6f12), 0x90f8 },
	{ CCI_REG16(0x6f12), 0x7410 }, { CCI_REG16(0x6f12), 0x11b1 }, { CCI_REG16(0x6f12), 0x0021 },
	{ CCI_REG16(0x6f12), 0x80f8 }, { CCI_REG16(0x6f12), 0x7010 }, { CCI_REG16(0x6f12), 0xe048 },
	{ CCI_REG16(0x6f12), 0x4ff4 }, { CCI_REG16(0x6f12), 0x8071 }, { CCI_REG16(0x6f12), 0x90f8 },
	{ CCI_REG16(0x6f12), 0x6f20 }, { CCI_REG16(0x6f12), 0x4ff4 }, { CCI_REG16(0x6f12), 0x3040 },
	{ CCI_REG16(0x6f12), 0x00f0 }, { CCI_REG16(0x6f12), 0x5efa }, { CCI_REG16(0x6f12), 0x2946 },
	{ CCI_REG16(0x6f12), 0x2046 }, { CCI_REG16(0x6f12), 0xbde8 }, { CCI_REG16(0x6f12), 0x7040 },
	{ CCI_REG16(0x6f12), 0x0122 }, { CCI_REG16(0x6f12), 0x00f0 }, { CCI_REG16(0x6f12), 0x57ba },
	{ CCI_REG16(0x6f12), 0x70b5 }, { CCI_REG16(0x6f12), 0x0446 }, { CCI_REG16(0x6f12), 0xd648 },
	{ CCI_REG16(0x6f12), 0xd74d }, { CCI_REG16(0x6f12), 0x90f8 }, { CCI_REG16(0x6f12), 0x0804 },
	{ CCI_REG16(0x6f12), 0xc8b1 }, { CCI_REG16(0x6f12), 0x2846 }, { CCI_REG16(0x6f12), 0x90f8 },
	{ CCI_REG16(0x6f12), 0x0906 }, { CCI_REG16(0x6f12), 0xa8b1 }, { CCI_REG16(0x6f12), 0x2846 },
	{ CCI_REG16(0x6f12), 0xd5f8 }, { CCI_REG16(0x6f12), 0x8423 }, { CCI_REG16(0x6f12), 0xc0f8 },
	{ CCI_REG16(0x6f12), 0x1424 }, { CCI_REG16(0x6f12), 0x00f2 }, { CCI_REG16(0x6f12), 0x1441 },
	{ CCI_REG16(0x6f12), 0x2a46 }, { CCI_REG16(0x6f12), 0xd5f8 }, { CCI_REG16(0x6f12), 0x9003 },
	{ CCI_REG16(0x6f12), 0xc2f8 }, { CCI_REG16(0x6f12), 0x2004 }, { CCI_REG16(0x6f12), 0xd5f8 },
	{ CCI_REG16(0x6f12), 0xc043 }, { CCI_REG16(0x6f12), 0x1046 }, { CCI_REG16(0x6f12), 0xc5f8 },
	{ CCI_REG16(0x6f12), 0xe442 }, { CCI_REG16(0x6f12), 0xc0f8 }, { CCI_REG16(0x6f12), 0x3044 },
	{ CCI_REG16(0x6f12), 0x0846 }, { CCI_REG16(0x6f12), 0x00f0 }, { CCI_REG16(0x6f12), 0x8bfa },
	{ CCI_REG16(0x6f12), 0xc749 }, { CCI_REG16(0x6f12), 0xb5f8 }, { CCI_REG16(0x6f12), 0xb022 },
	{ CCI_REG16(0x6f12), 0x088f }, { CCI_REG16(0x6f12), 0x498f }, { CCI_REG16(0x6f12), 0x201a },
	{ CCI_REG16(0x6f12), 0x401e }, { CCI_REG16(0x6f12), 0x1144 }, { CCI_REG16(0x6f12), 0x8142 },
	{ CCI_REG16(0x6f12), 0x00d9 }, { CCI_REG16(0x6f12), 0x0846 }, { CCI_REG16(0x6f12), 0xa5f8 },
	{ CCI_REG16(0x6f12), 0xb202 }, { CCI_REG16(0x6f12), 0x70bd }, { CCI_REG16(0x6f12), 0x2de9 },
	{ CCI_REG16(0x6f12), 0xf041 }, { CCI_REG16(0x6f12), 0x0646 }, { CCI_REG16(0x6f12), 0xbd48 },
	{ CCI_REG16(0x6f12), 0x0022 }, { CCI_REG16(0x6f12), 0x006a }, { CCI_REG16(0x6f12), 0x85b2 },
	{ CCI_REG16(0x6f12), 0x040c }, { CCI_REG16(0x6f12), 0x2946 }, { CCI_REG16(0x6f12), 0x2046 },
	{ CCI_REG16(0x6f12), 0x00f0 }, { CCI_REG16(0x6f12), 0x1cfa }, { CCI_REG16(0x6f12), 0x3046 },
	{ CCI_REG16(0x6f12), 0x00f0 }, { CCI_REG16(0x6f12), 0x73fa }, { CCI_REG16(0x6f12), 0xbb48 },
	{ CCI_REG16(0x6f12), 0xbb4f }, { CCI_REG16(0x6f12), 0x0068 }, { CCI_REG16(0x6f12), 0x3b68 },
	{ CCI_REG16(0x6f12), 0x418b }, { CCI_REG16(0x6f12), 0x090a }, { CCI_REG16(0x6f12), 0x83f8 },
	{ CCI_REG16(0x6f12), 0x3610 }, { CCI_REG16(0x6f12), 0xc17e }, { CCI_REG16(0x6f12), 0x83f8 },
	{ CCI_REG16(0x6f12), 0x3810 }, { CCI_REG16(0x6f12), 0xb449 }, { CCI_REG16(0x6f12), 0x91f8 },
	{ CCI_REG16(0x6f12), 0x4c21 }, { CCI_REG16(0x6f12), 0x002a }, { CCI_REG16(0x6f12), 0xd1f8 },
	{ CCI_REG16(0x6f12), 0x3421 }, { CCI_REG16(0x6f12), 0x01d0 }, { CCI_REG16(0x6f12), 0x521c },
	{ CCI_REG16(0x6f12), 0x5208 }, { CCI_REG16(0x6f12), 0xce33 }, { CCI_REG16(0x6f12), 0x160a },
	{ CCI_REG16(0x6f12), 0x1e71 }, { CCI_REG16(0x6f12), 0x9a71 }, { CCI_REG16(0x6f12), 0xb1f8 },
	{ CCI_REG16(0x6f12), 0x3c21 }, { CCI_REG16(0x6f12), 0xc2f3 }, { CCI_REG16(0x6f12), 0x5712 },
	{ CCI_REG16(0x6f12), 0x1a70 }, { CCI_REG16(0x6f12), 0x91f8 }, { CCI_REG16(0x6f12), 0x3d21 },
	{ CCI_REG16(0x6f12), 0xd200 }, { CCI_REG16(0x6f12), 0x9a70 }, { CCI_REG16(0x6f12), 0x91f8 },
	{ CCI_REG16(0x6f12), 0x4d21 }, { CCI_REG16(0x6f12), 0xce3b }, { CCI_REG16(0x6f12), 0x22b1 },
	{ CCI_REG16(0x6f12), 0xd1f8 }, { CCI_REG16(0x6f12), 0x3821 }, { CCI_REG16(0x6f12), 0x521c },
	{ CCI_REG16(0x6f12), 0x5608 }, { CCI_REG16(0x6f12), 0x01e0 }, { CCI_REG16(0x6f12), 0xd1f8 },
	{ CCI_REG16(0x6f12), 0x3861 }, { CCI_REG16(0x6f12), 0x7a68 }, { CCI_REG16(0x6f12), 0x4fea },
	{ CCI_REG16(0x6f12), 0x162c }, { CCI_REG16(0x6f12), 0x01f5 }, { CCI_REG16(0x6f12), 0x9071 },
	{ CCI_REG16(0x6f12), 0x82f8 }, { CCI_REG16(0x6f12), 0x16c0 }, { CCI_REG16(0x6f12), 0x1676 },
	{ CCI_REG16(0x6f12), 0xce8b }, { CCI_REG16(0x6f12), 0x00f5 }, { CCI_REG16(0x6f12), 0xba70 },
	{ CCI_REG16(0x6f12), 0xc6f3 }, { CCI_REG16(0x6f12), 0x5716 }, { CCI_REG16(0x6f12), 0x9674 },
	{ CCI_REG16(0x6f12), 0xce7f }, { CCI_REG16(0x6f12), 0xf600 }, { CCI_REG16(0x6f12), 0x1675 },
	{ CCI_REG16(0x6f12), 0x0e8c }, { CCI_REG16(0x6f12), 0xcf68 }, { CCI_REG16(0x6f12), 0xf608 },
	{ CCI_REG16(0x6f12), 0x7e43 }, { CCI_REG16(0x6f12), 0x360b }, { CCI_REG16(0x6f12), 0x370a },
	{ CCI_REG16(0x6f12), 0x03f8 }, { CCI_REG16(0x6f12), 0xd67f }, { CCI_REG16(0x6f12), 0x7732 },
	{ CCI_REG16(0x6f12), 0x9e70 }, { CCI_REG16(0x6f12), 0x0688 }, { CCI_REG16(0x6f12), 0x360a },
	{ CCI_REG16(0x6f12), 0x02f8 }, { CCI_REG16(0x6f12), 0x276c }, { CCI_REG16(0x6f12), 0x4678 },
	{ CCI_REG16(0x6f12), 0x02f8 }, { CCI_REG16(0x6f12), 0x256c }, { CCI_REG16(0x6f12), 0x8688 },
	{ CCI_REG16(0x6f12), 0x360a }, { CCI_REG16(0x6f12), 0x02f8 }, { CCI_REG16(0x6f12), 0x1f6c },
	{ CCI_REG16(0x6f12), 0x4679 }, { CCI_REG16(0x6f12), 0x02f8 }, { CCI_REG16(0x6f12), 0x1d6c },
	{ CCI_REG16(0x6f12), 0x8f4e }, { CCI_REG16(0x6f12), 0x96f8 }, { CCI_REG16(0x6f12), 0x1064 },
	{ CCI_REG16(0x6f12), 0xd671 }, { CCI_REG16(0x6f12), 0x8d4e }, { CCI_REG16(0x6f12), 0x96f8 },
	{ CCI_REG16(0x6f12), 0x1164 }, { CCI_REG16(0x6f12), 0x5672 }, { CCI_REG16(0x6f12), 0x8b4e },
	{ CCI_REG16(0x6f12), 0x96f8 }, { CCI_REG16(0x6f12), 0x0b64 }, { CCI_REG16(0x6f12), 0xd672 },
	{ CCI_REG16(0x6f12), 0x894e }, { CCI_REG16(0x6f12), 0x96f8 }, { CCI_REG16(0x6f12), 0x0964 },
	{ CCI_REG16(0x6f12), 0x5673 }, { CCI_REG16(0x6f12), 0x90f8 }, { CCI_REG16(0x6f12), 0x3060 },
	{ CCI_REG16(0x6f12), 0xd673 }, { CCI_REG16(0x6f12), 0x90f8 }, { CCI_REG16(0x6f12), 0xde00 },
	{ CCI_REG16(0x6f12), 0x02f8 }, { CCI_REG16(0x6f12), 0x1f0f }, { CCI_REG16(0x6f12), 0x8448 },
	{ CCI_REG16(0x6f12), 0x00f2 }, { CCI_REG16(0x6f12), 0x7246 }, { CCI_REG16(0x6f12), 0x90f8 },
	{ CCI_REG16(0x6f12), 0x7204 }, { CCI_REG16(0x6f12), 0x9074 }, { CCI_REG16(0x6f12), 0x3078 },
	{ CCI_REG16(0x6f12), 0x1075 }, { CCI_REG16(0x6f12), 0xa522 }, { CCI_REG16(0x6f12), 0xda70 },
	{ CCI_REG16(0x6f12), 0x0e20 }, { CCI_REG16(0x6f12), 0x1871 }, { CCI_REG16(0x6f12), 0x11f8 },
	{ CCI_REG16(0x6f12), 0x7e0c }, { CCI_REG16(0x6f12), 0xc0f1 }, { CCI_REG16(0x6f12), 0x0c01 },
	{ CCI_REG16(0x6f12), 0x7c48 }, { CCI_REG16(0x6f12), 0xd0f8 }, { CCI_REG16(0x6f12), 0x3c04 },
	{ CCI_REG16(0x6f12), 0xc840 }, { CCI_REG16(0x6f12), 0x060a }, { CCI_REG16(0x6f12), 0x9e71 },
	{ CCI_REG16(0x6f12), 0x1872 }, { CCI_REG16(0x6f12), 0x0120 }, { CCI_REG16(0x6f12), 0x03f8 },
	{ CCI_REG16(0x6f12), 0x2c0c }, { CCI_REG16(0x6f12), 0x7748 }, { CCI_REG16(0x6f12), 0xd0f8 },
	{ CCI_REG16(0x6f12), 0x4c04 }, { CCI_REG16(0x6f12), 0xc840 }, { CCI_REG16(0x6f12), 0xaa21 },
	{ CCI_REG16(0x6f12), 0x03f8 }, { CCI_REG16(0x6f12), 0x571d }, { CCI_REG16(0x6f12), 0x0226 },
	{ CCI_REG16(0x6f12), 0x5e70 }, { CCI_REG16(0x6f12), 0x9a70 }, { CCI_REG16(0x6f12), 0x3022 },
	{ CCI_REG16(0x6f12), 0xda70 }, { CCI_REG16(0x6f12), 0x5a22 }, { CCI_REG16(0x6f12), 0x1a71 },
	{ CCI_REG16(0x6f12), 0x060a }, { CCI_REG16(0x6f12), 0x5e71 }, { CCI_REG16(0x6f12), 0x9a71 },
	{ CCI_REG16(0x6f12), 0xd871 }, { CCI_REG16(0x6f12), 0x1972 }, { CCI_REG16(0x6f12), 0x0020 },
	{ CCI_REG16(0x6f12), 0x5872 }, { CCI_REG16(0x6f12), 0x2946 }, { CCI_REG16(0x6f12), 0x2046 },
	{ CCI_REG16(0x6f12), 0xbde8 }, { CCI_REG16(0x6f12), 0xf041 }, { CCI_REG16(0x6f12), 0x0122 },
	{ CCI_REG16(0x6f12), 0x00f0 }, { CCI_REG16(0x6f12), 0x77b9 }, { CCI_REG16(0x6f12), 0x2de9 },
	{ CCI_REG16(0x6f12), 0xf041 }, { CCI_REG16(0x6f12), 0x0746 }, { CCI_REG16(0x6f12), 0x6448 },
	{ CCI_REG16(0x6f12), 0x0c46 }, { CCI_REG16(0x6f12), 0x0022 }, { CCI_REG16(0x6f12), 0x406a },
	{ CCI_REG16(0x6f12), 0x86b2 }, { CCI_REG16(0x6f12), 0x050c }, { CCI_REG16(0x6f12), 0x3146 },
	{ CCI_REG16(0x6f12), 0x2846 }, { CCI_REG16(0x6f12), 0x00f0 }, { CCI_REG16(0x6f12), 0x6af9 },
	{ CCI_REG16(0x6f12), 0x2146 }, { CCI_REG16(0x6f12), 0x3846 }, { CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xc5f9 }, { CCI_REG16(0x6f12), 0x6048 }, { CCI_REG16(0x6f12), 0x90f8 },
	{ CCI_REG16(0x6f12), 0x9702 }, { CCI_REG16(0x6f12), 0x10b9 }, { CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x97f9 }, { CCI_REG16(0x6f12), 0x20b1 }, { CCI_REG16(0x6f12), 0x04f1 },
	{ CCI_REG16(0x6f12), 0x8044 }, { CCI_REG16(0x6f12), 0xa08a }, { CCI_REG16(0x6f12), 0x401c },
	{ CCI_REG16(0x6f12), 0xa082 }, { CCI_REG16(0x6f12), 0x3146 }, { CCI_REG16(0x6f12), 0x2846 },
	{ CCI_REG16(0x6f12), 0xbde8 }, { CCI_REG16(0x6f12), 0xf041 }, { CCI_REG16(0x6f12), 0x0122 },
	{ CCI_REG16(0x6f12), 0x00f0 }, { CCI_REG16(0x6f12), 0x53b9 }, { CCI_REG16(0x6f12), 0x2de9 },
	{ CCI_REG16(0x6f12), 0xf041 }, { CCI_REG16(0x6f12), 0x0746 }, { CCI_REG16(0x6f12), 0x5248 },
	{ CCI_REG16(0x6f12), 0x0e46 }, { CCI_REG16(0x6f12), 0x0022 }, { CCI_REG16(0x6f12), 0x806a },
	{ CCI_REG16(0x6f12), 0x85b2 }, { CCI_REG16(0x6f12), 0x040c }, { CCI_REG16(0x6f12), 0x2946 },
	{ CCI_REG16(0x6f12), 0x2046 }, { CCI_REG16(0x6f12), 0x00f0 }, { CCI_REG16(0x6f12), 0x46f9 },
	{ CCI_REG16(0x6f12), 0x3146 }, { CCI_REG16(0x6f12), 0x3846 }, { CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xa6f9 }, { CCI_REG16(0x6f12), 0x4b4f }, { CCI_REG16(0x6f12), 0x4df2 },
	{ CCI_REG16(0x6f12), 0x0c26 }, { CCI_REG16(0x6f12), 0x3437 }, { CCI_REG16(0x6f12), 0x4ff4 },
	{ CCI_REG16(0x6f12), 0x8061 }, { CCI_REG16(0x6f12), 0x3a78 }, { CCI_REG16(0x6f12), 0x3046 },
	{ CCI_REG16(0x6f12), 0x00f0 }, { CCI_REG16(0x6f12), 0x38f9 }, { CCI_REG16(0x6f12), 0x7878 },
	{ CCI_REG16(0x6f12), 0xc8b3 }, { CCI_REG16(0x6f12), 0x0022 }, { CCI_REG16(0x6f12), 0x4ff4 },
	{ CCI_REG16(0x6f12), 0x0071 }, { CCI_REG16(0x6f12), 0x3046 }, { CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x30f9 }, { CCI_REG16(0x6f12), 0x4848 }, { CCI_REG16(0x6f12), 0x0088 },
	{ CCI_REG16(0x6f12), 0x484b }, { CCI_REG16(0x6f12), 0xa3f8 }, { CCI_REG16(0x6f12), 0x4402 },
	{ CCI_REG16(0x6f12), 0x4648 }, { CCI_REG16(0x6f12), 0x001d }, { CCI_REG16(0x6f12), 0x0088 },
	{ CCI_REG16(0x6f12), 0xa3f8 }, { CCI_REG16(0x6f12), 0x4602 }, { CCI_REG16(0x6f12), 0xb3f8 },
	{ CCI_REG16(0x6f12), 0x4402 }, { CCI_REG16(0x6f12), 0xb3f8 }, { CCI_REG16(0x6f12), 0x4612 },
	{ CCI_REG16(0x6f12), 0x4218 }, { CCI_REG16(0x6f12), 0x02d0 }, { CCI_REG16(0x6f12), 0x8002 },
	{ CCI_REG16(0x6f12), 0xb0fb }, { CCI_REG16(0x6f12), 0xf2f2 }, { CCI_REG16(0x6f12), 0x91b2 },
	{ CCI_REG16(0x6f12), 0x404a }, { CCI_REG16(0x6f12), 0xa3f8 }, { CCI_REG16(0x6f12), 0x4812 },
	{ CCI_REG16(0x6f12), 0x5088 }, { CCI_REG16(0x6f12), 0x1288 }, { CCI_REG16(0x6f12), 0x3d4b },
	{ CCI_REG16(0x6f12), 0xa3f8 }, { CCI_REG16(0x6f12), 0xa605 }, { CCI_REG16(0x6f12), 0xa3f8 },
	{ CCI_REG16(0x6f12), 0xa825 }, { CCI_REG16(0x6f12), 0x8018 }, { CCI_REG16(0x6f12), 0x05d0 },
	{ CCI_REG16(0x6f12), 0x9202 }, { CCI_REG16(0x6f12), 0xb2fb }, { CCI_REG16(0x6f12), 0xf0f0 },
	{ CCI_REG16(0x6f12), 0x1a46 }, { CCI_REG16(0x6f12), 0xa2f8 }, { CCI_REG16(0x6f12), 0xaa05 },
	{ CCI_REG16(0x6f12), 0x3648 }, { CCI_REG16(0x6f12), 0xb0f8 }, { CCI_REG16(0x6f12), 0xaa05 },
	{ CCI_REG16(0x6f12), 0x0a18 }, { CCI_REG16(0x6f12), 0x01fb }, { CCI_REG16(0x6f12), 0x1020 },
	{ CCI_REG16(0x6f12), 0x40f3 }, { CCI_REG16(0x6f12), 0x9510 }, { CCI_REG16(0x6f12), 0x1028 },
	{ CCI_REG16(0x6f12), 0x06dc }, { CCI_REG16(0x6f12), 0x0028 }, { CCI_REG16(0x6f12), 0x05da },
	{ CCI_REG16(0x6f12), 0x0020 }, { CCI_REG16(0x6f12), 0x03e0 }, { CCI_REG16(0x6f12), 0xffe7 },
	{ CCI_REG16(0x6f12), 0x0122 }, { CCI_REG16(0x6f12), 0xc3e7 }, { CCI_REG16(0x6f12), 0x1020 },
	{ CCI_REG16(0x6f12), 0x2f49 }, { CCI_REG16(0x6f12), 0x0880 }, { CCI_REG16(0x6f12), 0x2946 },
	{ CCI_REG16(0x6f12), 0x2046 }, { CCI_REG16(0x6f12), 0xbde8 }, { CCI_REG16(0x6f12), 0xf041 },
	{ CCI_REG16(0x6f12), 0x0122 }, { CCI_REG16(0x6f12), 0x00f0 }, { CCI_REG16(0x6f12), 0xefb8 },
	{ CCI_REG16(0x6f12), 0x70b5 }, { CCI_REG16(0x6f12), 0x2148 }, { CCI_REG16(0x6f12), 0x0022 },
	{ CCI_REG16(0x6f12), 0xc16a }, { CCI_REG16(0x6f12), 0x0c0c }, { CCI_REG16(0x6f12), 0x8db2 },
	{ CCI_REG16(0x6f12), 0x2946 }, { CCI_REG16(0x6f12), 0x2046 }, { CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xe5f8 }, { CCI_REG16(0x6f12), 0x2148 }, { CCI_REG16(0x6f12), 0x0268 },
	{ CCI_REG16(0x6f12), 0xb2f8 }, { CCI_REG16(0x6f12), 0x6202 }, { CCI_REG16(0x6f12), 0x8301 },
	{ CCI_REG16(0x6f12), 0x92f8 }, { CCI_REG16(0x6f12), 0x6002 }, { CCI_REG16(0x6f12), 0x10f0 },
	{ CCI_REG16(0x6f12), 0x020f }, { CCI_REG16(0x6f12), 0x09d0 }, { CCI_REG16(0x6f12), 0x1848 },
	{ CCI_REG16(0x6f12), 0x3430 }, { CCI_REG16(0x6f12), 0x8188 }, { CCI_REG16(0x6f12), 0x9942 },
	{ CCI_REG16(0x6f12), 0x06d8 }, { CCI_REG16(0x6f12), 0x4088 }, { CCI_REG16(0x6f12), 0xa0f5 },
	{ CCI_REG16(0x6f12), 0x5141 }, { CCI_REG16(0x6f12), 0x2339 }, { CCI_REG16(0x6f12), 0x01d1 },
	{ CCI_REG16(0x6f12), 0x00f0 }, { CCI_REG16(0x6f12), 0x38f9 }, { CCI_REG16(0x6f12), 0x2946 },
	{ CCI_REG16(0x6f12), 0x2046 }, { CCI_REG16(0x6f12), 0xbde8 }, { CCI_REG16(0x6f12), 0x7040 },
	{ CCI_REG16(0x6f12), 0x0122 }, { CCI_REG16(0x6f12), 0x00f0 }, { CCI_REG16(0x6f12), 0xc8b8 },
	{ CCI_REG16(0x6f12), 0x70b5 }, { CCI_REG16(0x6f12), 0x0646 }, { CCI_REG16(0x6f12), 0x0d48 },
	{ CCI_REG16(0x6f12), 0x0022 }, { CCI_REG16(0x6f12), 0x016b }, { CCI_REG16(0x6f12), 0x0c0c },
	{ CCI_REG16(0x6f12), 0x8db2 }, { CCI_REG16(0x6f12), 0x2946 }, { CCI_REG16(0x6f12), 0x2046 },
	{ CCI_REG16(0x6f12), 0x00f0 }, { CCI_REG16(0x6f12), 0xbdf8 }, { CCI_REG16(0x6f12), 0x3046 },
	{ CCI_REG16(0x6f12), 0x00f0 }, { CCI_REG16(0x6f12), 0x28f9 }, { CCI_REG16(0x6f12), 0x0749 },
	{ CCI_REG16(0x6f12), 0x114a }, { CCI_REG16(0x6f12), 0x3431 }, { CCI_REG16(0x6f12), 0xcb79 },
	{ CCI_REG16(0x6f12), 0xd068 }, { CCI_REG16(0x6f12), 0x9840 }, { CCI_REG16(0x6f12), 0xd060 },
	{ CCI_REG16(0x6f12), 0x1068 }, { CCI_REG16(0x6f12), 0x9840 }, { CCI_REG16(0x6f12), 0x1060 },
	{ CCI_REG16(0x6f12), 0x8868 }, { CCI_REG16(0x6f12), 0x19e0 }, { CCI_REG16(0x6f12), 0x2000 },
	{ CCI_REG16(0x6f12), 0x0fe0 }, { CCI_REG16(0x6f12), 0x4000 }, { CCI_REG16(0x6f12), 0xf474 },
	{ CCI_REG16(0x6f12), 0x2000 }, { CCI_REG16(0x6f12), 0x4a40 }, { CCI_REG16(0x6f12), 0x2000 },
	{ CCI_REG16(0x6f12), 0x2850 }, { CCI_REG16(0x6f12), 0x2000 }, { CCI_REG16(0x6f12), 0x0e20 },
	{ CCI_REG16(0x6f12), 0x2000 }, { CCI_REG16(0x6f12), 0x2ed0 }, { CCI_REG16(0x6f12), 0x2000 },
	{ CCI_REG16(0x6f12), 0x08d0 }, { CCI_REG16(0x6f12), 0x2000 }, { CCI_REG16(0x6f12), 0x36e0 },
	{ CCI_REG16(0x6f12), 0x4000 }, { CCI_REG16(0x6f12), 0x9404 }, { CCI_REG16(0x6f12), 0x2000 },
	{ CCI_REG16(0x6f12), 0x38c0 }, { CCI_REG16(0x6f12), 0x4000 }, { CCI_REG16(0x6f12), 0xd214 },
	{ CCI_REG16(0x6f12), 0x4000 }, { CCI_REG16(0x6f12), 0xa410 }, { CCI_REG16(0x6f12), 0x2000 },
	{ CCI_REG16(0x6f12), 0x3254 }, { CCI_REG16(0x6f12), 0xd063 }, { CCI_REG16(0x6f12), 0x2946 },
	{ CCI_REG16(0x6f12), 0x2046 }, { CCI_REG16(0x6f12), 0xbde8 }, { CCI_REG16(0x6f12), 0x7040 },
	{ CCI_REG16(0x6f12), 0x0122 }, { CCI_REG16(0x6f12), 0x00f0 }, { CCI_REG16(0x6f12), 0x8cb8 },
	{ CCI_REG16(0x6f12), 0x10b5 }, { CCI_REG16(0x6f12), 0x0022 }, { CCI_REG16(0x6f12), 0xaff6 },
	{ CCI_REG16(0x6f12), 0x9701 }, { CCI_REG16(0x6f12), 0x3348 }, { CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xf8f8 }, { CCI_REG16(0x6f12), 0x334c }, { CCI_REG16(0x6f12), 0x0022 },
	{ CCI_REG16(0x6f12), 0xaff6 }, { CCI_REG16(0x6f12), 0x3f01 }, { CCI_REG16(0x6f12), 0x2060 },
	{ CCI_REG16(0x6f12), 0x3148 }, { CCI_REG16(0x6f12), 0x00f0 }, { CCI_REG16(0x6f12), 0xf0f8 },
	{ CCI_REG16(0x6f12), 0x6060 }, { CCI_REG16(0x6f12), 0xaff2 }, { CCI_REG16(0x6f12), 0x4970 },
	{ CCI_REG16(0x6f12), 0x2f49 }, { CCI_REG16(0x6f12), 0x0022 }, { CCI_REG16(0x6f12), 0xc861 },
	{ CCI_REG16(0x6f12), 0xaff2 }, { CCI_REG16(0x6f12), 0x9f61 }, { CCI_REG16(0x6f12), 0x2e48 },
	{ CCI_REG16(0x6f12), 0x00f0 }, { CCI_REG16(0x6f12), 0xe5f8 }, { CCI_REG16(0x6f12), 0x0022 },
	{ CCI_REG16(0x6f12), 0xaff2 }, { CCI_REG16(0x6f12), 0x2d51 }, { CCI_REG16(0x6f12), 0x2061 },
	{ CCI_REG16(0x6f12), 0x2b48 }, { CCI_REG16(0x6f12), 0x00f0 }, { CCI_REG16(0x6f12), 0xdef8 },
	{ CCI_REG16(0x6f12), 0x0022 }, { CCI_REG16(0x6f12), 0xaff2 }, { CCI_REG16(0x6f12), 0x2341 },
	{ CCI_REG16(0x6f12), 0x6061 }, { CCI_REG16(0x6f12), 0x2948 }, { CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xd7f8 }, { CCI_REG16(0x6f12), 0x0022 }, { CCI_REG16(0x6f12), 0xaff2 },
	{ CCI_REG16(0x6f12), 0xe931 }, { CCI_REG16(0x6f12), 0xa061 }, { CCI_REG16(0x6f12), 0x2648 },
	{ CCI_REG16(0x6f12), 0x00f0 }, { CCI_REG16(0x6f12), 0xd0f8 }, { CCI_REG16(0x6f12), 0x0022 },
	{ CCI_REG16(0x6f12), 0xaff2 }, { CCI_REG16(0x6f12), 0x6b71 }, { CCI_REG16(0x6f12), 0xe061 },
	{ CCI_REG16(0x6f12), 0x2448 }, { CCI_REG16(0x6f12), 0x00f0 }, { CCI_REG16(0x6f12), 0xc9f8 },
	{ CCI_REG16(0x6f12), 0x0022 }, { CCI_REG16(0x6f12), 0xaff2 }, { CCI_REG16(0x6f12), 0x2371 },
	{ CCI_REG16(0x6f12), 0xa060 }, { CCI_REG16(0x6f12), 0x2148 }, { CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xc2f8 }, { CCI_REG16(0x6f12), 0x0022 }, { CCI_REG16(0x6f12), 0xaff2 },
	{ CCI_REG16(0x6f12), 0xb731 }, { CCI_REG16(0x6f12), 0xe060 }, { CCI_REG16(0x6f12), 0x1f48 },
	{ CCI_REG16(0x6f12), 0x00f0 }, { CCI_REG16(0x6f12), 0xbbf8 }, { CCI_REG16(0x6f12), 0x0022 },
	{ CCI_REG16(0x6f12), 0xaff2 }, { CCI_REG16(0x6f12), 0x6121 }, { CCI_REG16(0x6f12), 0x2062 },
	{ CCI_REG16(0x6f12), 0x1c48 }, { CCI_REG16(0x6f12), 0x00f0 }, { CCI_REG16(0x6f12), 0xb4f8 },
	{ CCI_REG16(0x6f12), 0x6062 }, { CCI_REG16(0x6f12), 0x0020 }, { CCI_REG16(0x6f12), 0x04f1 },
	{ CCI_REG16(0x6f12), 0x3401 }, { CCI_REG16(0x6f12), 0x0246 }, { CCI_REG16(0x6f12), 0x8881 },
	{ CCI_REG16(0x6f12), 0xaff2 }, { CCI_REG16(0x6f12), 0x3121 }, { CCI_REG16(0x6f12), 0x1848 },
	{ CCI_REG16(0x6f12), 0x00f0 }, { CCI_REG16(0x6f12), 0xa9f8 }, { CCI_REG16(0x6f12), 0x0022 },
	{ CCI_REG16(0x6f12), 0xaff2 }, { CCI_REG16(0x6f12), 0x7511 }, { CCI_REG16(0x6f12), 0xa062 },
	{ CCI_REG16(0x6f12), 0x1548 }, { CCI_REG16(0x6f12), 0x00f0 }, { CCI_REG16(0x6f12), 0xa2f8 },
	{ CCI_REG16(0x6f12), 0x0022 }, { CCI_REG16(0x6f12), 0xaff2 }, { CCI_REG16(0x6f12), 0x3711 },
	{ CCI_REG16(0x6f12), 0xe062 }, { CCI_REG16(0x6f12), 0x1348 }, { CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x9bf8 }, { CCI_REG16(0x6f12), 0x1249 }, { CCI_REG16(0x6f12), 0x2063 },
	{ CCI_REG16(0x6f12), 0x40f6 }, { CCI_REG16(0x6f12), 0xf100 }, { CCI_REG16(0x6f12), 0x0968 },
	{ CCI_REG16(0x6f12), 0x4883 }, { CCI_REG16(0x6f12), 0x10bd }, { CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 }, { CCI_REG16(0x6f12), 0xde1f }, { CCI_REG16(0x6f12), 0x2000 },
	{ CCI_REG16(0x6f12), 0x4a40 }, { CCI_REG16(0x6f12), 0x0000 }, { CCI_REG16(0x6f12), 0x5f3b },
	{ CCI_REG16(0x6f12), 0x2000 }, { CCI_REG16(0x6f12), 0x0850 }, { CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0xd719 }, { CCI_REG16(0x6f12), 0x0000 }, { CCI_REG16(0x6f12), 0x27ff },
	{ CCI_REG16(0x6f12), 0x0000 }, { CCI_REG16(0x6f12), 0x39e3 }, { CCI_REG16(0x6f12), 0x0001 },
	{ CCI_REG16(0x6f12), 0x32cf }, { CCI_REG16(0x6f12), 0x0001 }, { CCI_REG16(0x6f12), 0x1e3b },
	{ CCI_REG16(0x6f12), 0x0000 }, { CCI_REG16(0x6f12), 0xec45 }, { CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x67b9 }, { CCI_REG16(0x6f12), 0x0000 }, { CCI_REG16(0x6f12), 0xe62b },
	{ CCI_REG16(0x6f12), 0x0001 }, { CCI_REG16(0x6f12), 0x2265 }, { CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x8c83 }, { CCI_REG16(0x6f12), 0x0000 }, { CCI_REG16(0x6f12), 0x5449 },
	{ CCI_REG16(0x6f12), 0x2000 }, { CCI_REG16(0x6f12), 0x08d0 }, { CCI_REG16(0x6f12), 0x4af2 },
	{ CCI_REG16(0x6f12), 0x2b1c }, { CCI_REG16(0x6f12), 0xc0f2 }, { CCI_REG16(0x6f12), 0x000c },
	{ CCI_REG16(0x6f12), 0x6047 }, { CCI_REG16(0x6f12), 0x4df6 }, { CCI_REG16(0x6f12), 0x1f6c },
	{ CCI_REG16(0x6f12), 0xc0f2 }, { CCI_REG16(0x6f12), 0x000c }, { CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x44f6 }, { CCI_REG16(0x6f12), 0x655c }, { CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x010c }, { CCI_REG16(0x6f12), 0x6047 }, { CCI_REG16(0x6f12), 0x45f6 },
	{ CCI_REG16(0x6f12), 0x433c }, { CCI_REG16(0x6f12), 0xc0f2 }, { CCI_REG16(0x6f12), 0x000c },
	{ CCI_REG16(0x6f12), 0x6047 }, { CCI_REG16(0x6f12), 0x45f6 }, { CCI_REG16(0x6f12), 0xe36c },
	{ CCI_REG16(0x6f12), 0xc0f2 }, { CCI_REG16(0x6f12), 0x000c }, { CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x46f2 }, { CCI_REG16(0x6f12), 0x7b1c }, { CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x000c }, { CCI_REG16(0x6f12), 0x6047 }, { CCI_REG16(0x6f12), 0x44f6 },
	{ CCI_REG16(0x6f12), 0xd90c }, { CCI_REG16(0x6f12), 0xc0f2 }, { CCI_REG16(0x6f12), 0x000c },
	{ CCI_REG16(0x6f12), 0x6047 }, { CCI_REG16(0x6f12), 0x44f6 }, { CCI_REG16(0x6f12), 0x791c },
	{ CCI_REG16(0x6f12), 0xc0f2 }, { CCI_REG16(0x6f12), 0x000c }, { CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x44f6 }, { CCI_REG16(0x6f12), 0x811c }, { CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x000c }, { CCI_REG16(0x6f12), 0x6047 }, { CCI_REG16(0x6f12), 0x44f2 },
	{ CCI_REG16(0x6f12), 0xb50c }, { CCI_REG16(0x6f12), 0xc0f2 }, { CCI_REG16(0x6f12), 0x000c },
	{ CCI_REG16(0x6f12), 0x6047 }, { CCI_REG16(0x6f12), 0x44f6 }, { CCI_REG16(0x6f12), 0xe90c },
	{ CCI_REG16(0x6f12), 0xc0f2 }, { CCI_REG16(0x6f12), 0x000c }, { CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x43f6 }, { CCI_REG16(0x6f12), 0x155c }, { CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x000c }, { CCI_REG16(0x6f12), 0x6047 }, { CCI_REG16(0x6f12), 0x43f6 },
	{ CCI_REG16(0x6f12), 0x1d5c }, { CCI_REG16(0x6f12), 0xc0f2 }, { CCI_REG16(0x6f12), 0x000c },
	{ CCI_REG16(0x6f12), 0x6047 }, { CCI_REG16(0x6f12), 0x4df2 }, { CCI_REG16(0x6f12), 0xc95c },
	{ CCI_REG16(0x6f12), 0xc0f2 }, { CCI_REG16(0x6f12), 0x000c }, { CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x42f2 }, { CCI_REG16(0x6f12), 0xff7c }, { CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x000c }, { CCI_REG16(0x6f12), 0x6047 }, { CCI_REG16(0x6f12), 0x48f2 },
	{ CCI_REG16(0x6f12), 0x712c }, { CCI_REG16(0x6f12), 0xc0f2 }, { CCI_REG16(0x6f12), 0x000c },
	{ CCI_REG16(0x6f12), 0x6047 }, { CCI_REG16(0x6f12), 0x43f6 }, { CCI_REG16(0x6f12), 0xe31c },
	{ CCI_REG16(0x6f12), 0xc0f2 }, { CCI_REG16(0x6f12), 0x000c }, { CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x43f2 }, { CCI_REG16(0x6f12), 0x374c }, { CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x010c }, { CCI_REG16(0x6f12), 0x6047 }, { CCI_REG16(0x6f12), 0x46f2 },
	{ CCI_REG16(0x6f12), 0xb97c }, { CCI_REG16(0x6f12), 0xc0f2 }, { CCI_REG16(0x6f12), 0x000c },
	{ CCI_REG16(0x6f12), 0x6047 }, { CCI_REG16(0x6f12), 0x4ef2 }, { CCI_REG16(0x6f12), 0x2b6c },
	{ CCI_REG16(0x6f12), 0xc0f2 }, { CCI_REG16(0x6f12), 0x000c }, { CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x42f2 }, { CCI_REG16(0x6f12), 0x652c }, { CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x010c }, { CCI_REG16(0x6f12), 0x6047 }, { CCI_REG16(0x6f12), 0x48f6 },
	{ CCI_REG16(0x6f12), 0x834c }, { CCI_REG16(0x6f12), 0xc0f2 }, { CCI_REG16(0x6f12), 0x000c },
	{ CCI_REG16(0x6f12), 0x6047 }, { CCI_REG16(0x6f12), 0x45f2 }, { CCI_REG16(0x6f12), 0x494c },
	{ CCI_REG16(0x6f12), 0xc0f2 }, { CCI_REG16(0x6f12), 0x000c }, { CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x4cf2 }, { CCI_REG16(0x6f12), 0x2d1c }, { CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x000c }, { CCI_REG16(0x6f12), 0x6047 }, { CCI_REG16(0x6028), 0x2000 },
	{ CCI_REG16(0x602a), 0x16f0 }, { CCI_REG16(0x6f12), 0x2929 }, { CCI_REG16(0x602a), 0x16f2 },
	{ CCI_REG16(0x6f12), 0x2929 }, { CCI_REG16(0x602a), 0x16fa }, { CCI_REG16(0x6f12), 0x0029 },
	{ CCI_REG16(0x602a), 0x16fc }, { CCI_REG16(0x6f12), 0x0029 }, { CCI_REG16(0x602a), 0x1708 },
	{ CCI_REG16(0x6f12), 0x0029 }, { CCI_REG16(0x602a), 0x170a }, { CCI_REG16(0x6f12), 0x0029 },
	{ CCI_REG16(0x602a), 0x1712 }, { CCI_REG16(0x6f12), 0x2929 }, { CCI_REG16(0x602a), 0x1714 },
	{ CCI_REG16(0x6f12), 0x2929 }, { CCI_REG16(0x602a), 0x1716 }, { CCI_REG16(0x6f12), 0x2929 },
	{ CCI_REG16(0x602a), 0x1722 }, { CCI_REG16(0x6f12), 0x152a }, { CCI_REG16(0x602a), 0x1724 },
	{ CCI_REG16(0x6f12), 0x152a }, { CCI_REG16(0x602a), 0x172c }, { CCI_REG16(0x6f12), 0x002a },
	{ CCI_REG16(0x602a), 0x172e }, { CCI_REG16(0x6f12), 0x002a }, { CCI_REG16(0x602a), 0x1736 },
	{ CCI_REG16(0x6f12), 0x1500 }, { CCI_REG16(0x602a), 0x1738 }, { CCI_REG16(0x6f12), 0x1500 },
	{ CCI_REG16(0x602a), 0x1740 }, { CCI_REG16(0x6f12), 0x152a }, { CCI_REG16(0x602a), 0x1742 },
	{ CCI_REG16(0x6f12), 0x152a }, { CCI_REG16(0x602a), 0x16be }, { CCI_REG16(0x6f12), 0x1515 },
	{ CCI_REG16(0x6f12), 0x1515 }, { CCI_REG16(0x602a), 0x16c8 }, { CCI_REG16(0x6f12), 0x0029 },
	{ CCI_REG16(0x6f12), 0x0029 }, { CCI_REG16(0x602a), 0x16d6 }, { CCI_REG16(0x6f12), 0x0015 },
	{ CCI_REG16(0x6f12), 0x0015 }, { CCI_REG16(0x602a), 0x16e0 }, { CCI_REG16(0x6f12), 0x2929 },
	{ CCI_REG16(0x6f12), 0x2929 }, { CCI_REG16(0x6f12), 0x2929 }, { CCI_REG16(0x602a), 0x19b8 },
	{ CCI_REG16(0x6f12), 0x0100 }, { CCI_REG16(0x602a), 0x2224 }, { CCI_REG16(0x6f12), 0x0100 },
	{ CCI_REG16(0x602a), 0x0df8 }, { CCI_REG16(0x6f12), 0x1001 }, { CCI_REG16(0x602a), 0x1eda },
	{ CCI_REG16(0x6f12), 0x000e }, { CCI_REG16(0x6f12), 0x000e }, { CCI_REG16(0x6f12), 0x000e },
	{ CCI_REG16(0x6f12), 0x000e }, { CCI_REG16(0x6f12), 0x000e }, { CCI_REG16(0x6f12), 0x000e },
	{ CCI_REG16(0x6f12), 0x000e }, { CCI_REG16(0x6f12), 0x000e }, { CCI_REG16(0x6f12), 0x000e },
	{ CCI_REG16(0x6f12), 0x000e }, { CCI_REG16(0x6f12), 0x000e }, { CCI_REG16(0x6f12), 0x000e },
	{ CCI_REG16(0x6f12), 0x000e }, { CCI_REG16(0x6f12), 0x000e }, { CCI_REG16(0x6f12), 0x000e },
	{ CCI_REG16(0x6f12), 0x000e }, { CCI_REG16(0x602a), 0x16a0 }, { CCI_REG16(0x6f12), 0x3d09 },
	{ CCI_REG16(0x602a), 0x10a8 }, { CCI_REG16(0x6f12), 0x000e }, { CCI_REG16(0x602a), 0x1198 },
	{ CCI_REG16(0x6f12), 0x002b }, { CCI_REG16(0x602a), 0x1002 }, { CCI_REG16(0x6f12), 0x0001 },
	{ CCI_REG16(0x602a), 0x0f70 }, { CCI_REG16(0x6f12), 0x0101 }, { CCI_REG16(0x6f12), 0x002f },
	{ CCI_REG16(0x6f12), 0x007f }, { CCI_REG16(0x6f12), 0x0030 }, { CCI_REG16(0x6f12), 0x0080 },
	{ CCI_REG16(0x6f12), 0x000b }, { CCI_REG16(0x6f12), 0x0009 }, { CCI_REG16(0x6f12), 0xf46e },
	{ CCI_REG16(0x602a), 0x0faa }, { CCI_REG16(0x6f12), 0x000d }, { CCI_REG16(0x6f12), 0x0003 },
	{ CCI_REG16(0x6f12), 0xf464 }, { CCI_REG16(0x602a), 0x1698 }, { CCI_REG16(0x6f12), 0x0d05 },
	{ CCI_REG16(0x602a), 0x20a0 }, { CCI_REG16(0x6f12), 0x0001 }, { CCI_REG16(0x6f12), 0x0203 },
	{ CCI_REG16(0x602a), 0x4a74 }, { CCI_REG16(0x6f12), 0x0101 }, { CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x1f80 }, { CCI_REG16(0x6f12), 0x0000 }, { CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 }, { CCI_REG16(0x602a), 0x0ff4 }, { CCI_REG16(0x6f12), 0x0100 },
	{ CCI_REG16(0x6f12), 0x1800 }, { CCI_REG16(0x6028), 0x4000 }, { CCI_REG16(0x0fea), 0x1440 },
	{ CCI_REG16(0x0b06), 0x0101 }, { CCI_REG16(0xf44a), 0x0007 }, { CCI_REG16(0xf456), 0x000a },
	{ CCI_REG16(0xf46a), 0xbfa0 }, { CCI_REG16(0x0d80), 0x1388 }, { CCI_REG16(0xb134), 0x0000 },
	{ CCI_REG16(0xb136), 0x0000 }, { CCI_REG16(0xb138), 0x0000 },
};

static const struct cci_reg_sequence s5k3p9sp_mode_2320x1744[] = {
	{ CCI_REG16(0x6028), 0x4000 }, { CCI_REG16(0x6214), 0x7970 }, { CCI_REG16(0x6218), 0x7150 },
	{ CCI_REG16(0x6028), 0x2000 }, { CCI_REG16(0x602a), 0x0ed6 }, { CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x1cf0 }, { CCI_REG16(0x6f12), 0x0200 }, { CCI_REG16(0x602a), 0x0e58 },
	{ CCI_REG16(0x6f12), 0x0023 }, { CCI_REG16(0x602a), 0x1694 }, { CCI_REG16(0x6f12), 0x170f },
	{ CCI_REG16(0x602a), 0x16aa }, { CCI_REG16(0x6f12), 0x009d }, { CCI_REG16(0x6f12), 0x000f },
	{ CCI_REG16(0x602a), 0x1098 }, { CCI_REG16(0x6f12), 0x0012 }, { CCI_REG16(0x602a), 0x2690 },
	{ CCI_REG16(0x6f12), 0x0100 }, { CCI_REG16(0x6f12), 0x0000 }, { CCI_REG16(0x602a), 0x16a8 },
	{ CCI_REG16(0x6f12), 0x38c0 }, { CCI_REG16(0x602a), 0x108c }, { CCI_REG16(0x6f12), 0x0002 },
	{ CCI_REG16(0x602a), 0x10cc }, { CCI_REG16(0x6f12), 0x0001 }, { CCI_REG16(0x602a), 0x10d0 },
	{ CCI_REG16(0x6f12), 0x000f }, { CCI_REG16(0x602a), 0x0f50 }, { CCI_REG16(0x6f12), 0x0200 },
	{ CCI_REG16(0x602a), 0x1758 }, { CCI_REG16(0x6f12), 0x0000 }, { CCI_REG16(0x6028), 0x4000 },
	{ CCI_REG16(0x0344), 0x0000 }, { CCI_REG16(0x0346), 0x0008 }, { CCI_REG16(0x0348), 0x122f },
	{ CCI_REG16(0x034a), 0x0da7 }, { CCI_REG16(0x034c), 0x0910 }, { CCI_REG16(0x034e), 0x06d0 },
	{ CCI_REG16(0x0350), 0x0004 }, { CCI_REG16(0x0900), 0x0122 }, { CCI_REG16(0x0380), 0x0002 },
	{ CCI_REG16(0x0382), 0x0002 }, { CCI_REG16(0x0384), 0x0002 }, { CCI_REG16(0x0386), 0x0002 },
	{ CCI_REG16(0x0404), 0x1000 }, { CCI_REG16(0x0402), 0x1010 }, { CCI_REG16(0x0400), 0x1010 },
	{ CCI_REG16(0x0114), 0x0300 }, { CCI_REG16(0x0110), 0x1002 }, { CCI_REG16(0x0136), 0x1800 },
	{ CCI_REG16(0x0300), 0x0007 }, { CCI_REG16(0x0302), 0x0001 }, { CCI_REG16(0x0304), 0x0006 },
	{ CCI_REG16(0x0306), 0x00f5 }, { CCI_REG16(0x0308), 0x0008 }, { CCI_REG16(0x030a), 0x0001 },
	{ CCI_REG16(0x030c), 0x0000 }, { CCI_REG16(0x030e), 0x0004 }, { CCI_REG16(0x0310), 0x0070 },
	{ CCI_REG16(0x0312), 0x0001 }, { CCI_REG16(0x0340), 0x0a30 }, { CCI_REG16(0x0342), 0x1bf0 },
	{ CCI_REG16(0x0202), 0x0100 }, { CCI_REG16(0x0200), 0x0100 }, { CCI_REG16(0x021e), 0x0000 },
	{ CCI_REG16(0x0d00), 0x0000 }, { CCI_REG16(0x0d02), 0x0001 },
};

static const struct cci_reg_sequence s5k3p9sp_mode_4640x3488[] = {
	{ CCI_REG16(0x6028), 0x4000 }, { CCI_REG16(0x6214), 0x7970 }, { CCI_REG16(0x6218), 0x7150 },
	{ CCI_REG16(0x6028), 0x2000 }, { CCI_REG16(0x602a), 0x0ed6 }, { CCI_REG16(0x6f12), 0x0100 },
	{ CCI_REG16(0x602a), 0x1cf0 }, { CCI_REG16(0x6f12), 0x0100 }, { CCI_REG16(0x602a), 0x0e58 },
	{ CCI_REG16(0x6f12), 0x0040 }, { CCI_REG16(0x602a), 0x1694 }, { CCI_REG16(0x6f12), 0x1b0f },
	{ CCI_REG16(0x602a), 0x16aa }, { CCI_REG16(0x6f12), 0x009d }, { CCI_REG16(0x6f12), 0x0007 },
	{ CCI_REG16(0x602a), 0x1098 }, { CCI_REG16(0x6f12), 0x000a }, { CCI_REG16(0x602a), 0x2690 },
	{ CCI_REG16(0x6f12), 0x0000 }, { CCI_REG16(0x6f12), 0x0055 }, { CCI_REG16(0x602a), 0x16a8 },
	{ CCI_REG16(0x6f12), 0x38cd }, { CCI_REG16(0x602a), 0x108c }, { CCI_REG16(0x6f12), 0x0003 },
	{ CCI_REG16(0x602a), 0x10cc }, { CCI_REG16(0x6f12), 0x0008 }, { CCI_REG16(0x602a), 0x10d0 },
	{ CCI_REG16(0x6f12), 0x000f }, { CCI_REG16(0x602a), 0x0f50 }, { CCI_REG16(0x6f12), 0x0200 },
	{ CCI_REG16(0x602a), 0x1758 }, { CCI_REG16(0x6f12), 0x0020 }, { CCI_REG16(0x6028), 0x4000 },
	{ CCI_REG16(0x0344), 0x0000 }, { CCI_REG16(0x0346), 0x0008 }, { CCI_REG16(0x0348), 0x122f },
	{ CCI_REG16(0x034a), 0x0da7 }, { CCI_REG16(0x034c), 0x1220 }, { CCI_REG16(0x034e), 0x0da0 },
	{ CCI_REG16(0x0350), 0x0008 }, { CCI_REG16(0x0900), 0x0011 }, { CCI_REG16(0x0380), 0x0001 },
	{ CCI_REG16(0x0382), 0x0001 }, { CCI_REG16(0x0384), 0x0001 }, { CCI_REG16(0x0386), 0x0001 },
	{ CCI_REG16(0x0404), 0x1000 }, { CCI_REG16(0x0402), 0x1010 }, { CCI_REG16(0x0400), 0x1010 },
	{ CCI_REG16(0x0114), 0x0300 }, { CCI_REG16(0x0110), 0x1002 }, { CCI_REG16(0x0136), 0x1800 },
	{ CCI_REG16(0x0300), 0x0007 }, { CCI_REG16(0x0302), 0x0001 }, { CCI_REG16(0x0304), 0x0006 },
	{ CCI_REG16(0x0306), 0x00f5 }, { CCI_REG16(0x0308), 0x0008 }, { CCI_REG16(0x030a), 0x0001 },
	{ CCI_REG16(0x030c), 0x0000 }, { CCI_REG16(0x030e), 0x0004 }, { CCI_REG16(0x0310), 0x007a },
	{ CCI_REG16(0x0312), 0x0000 }, { CCI_REG16(0x0340), 0x0e54 }, { CCI_REG16(0x0342), 0x13e0 },
	{ CCI_REG16(0x0202), 0x0100 }, { CCI_REG16(0x0200), 0x0100 }, { CCI_REG16(0x021e), 0x0000 },
	{ CCI_REG16(0x0d00), 0x0000 }, { CCI_REG16(0x0d02), 0x0001 },
};

static const struct s5k3p9sp_mode s5k3p9sp_modes[] = {
	{
		.width = S5K3P9SP_WIDTH,
		.height = S5K3P9SP_HEIGHT,
		.line_length = 7152,
		.frame_length = 2608,
		.link_freq_idx = 0,
		.regs = s5k3p9sp_mode_2320x1744,
		.num_regs = ARRAY_SIZE(s5k3p9sp_mode_2320x1744),
	},
	{
		.width = S5K3P9SP_FULL_WIDTH,
		.height = S5K3P9SP_FULL_HEIGHT,
		.line_length = 5088,
		.frame_length = 3668,
		.link_freq_idx = 1,
		.regs = s5k3p9sp_mode_4640x3488,
		.num_regs = ARRAY_SIZE(s5k3p9sp_mode_4640x3488),
	},
};

#define to_s5k3p9sp(__sd) container_of(__sd, struct s5k3p9sp, sd)

static int s5k3p9sp_read_chip_id(struct s5k3p9sp *sensor, u32 *id)
{
	u64 val;
	int ret;

	ret = cci_read(sensor->regmap, S5K3P9SP_REG_CHIP_ID, &val, NULL);
	if (ret)
		return ret;
	*id = val;
	return 0;
}

static int s5k3p9sp_init_sensor(struct s5k3p9sp *sensor)
{
	int ret = 0;

	cci_multi_reg_write(sensor->regmap, s5k3p9sp_init_reset,
			    ARRAY_SIZE(s5k3p9sp_init_reset), &ret);
	if (ret)
		return ret;
	msleep(3);

	cci_multi_reg_write(sensor->regmap, s5k3p9sp_init_regs,
			    ARRAY_SIZE(s5k3p9sp_init_regs), &ret);
	return ret;
}

static int s5k3p9sp_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct s5k3p9sp *sensor = container_of(ctrl->handler, struct s5k3p9sp,
					       ctrl_handler);
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		s64 vts = sensor->cur_mode->height + ctrl->val;
		s64 max_exp = vts - S5K3P9SP_EXPOSURE_MARGIN;

		__v4l2_ctrl_modify_range(sensor->exposure,
					 S5K3P9SP_EXPOSURE_MIN,
					 max_exp, 1,
					 min_t(s64, sensor->exposure->val,
					       max_exp));
	}

	if (!pm_runtime_get_if_in_use(sensor->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		cci_write(sensor->regmap, S5K3P9SP_REG_EXPOSURE, ctrl->val, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		cci_write(sensor->regmap, S5K3P9SP_REG_ANALOG_GAIN, ctrl->val, &ret);
		break;
	case V4L2_CID_VBLANK:
		cci_write(sensor->regmap, S5K3P9SP_REG_FLL,
			  sensor->cur_mode->height + ctrl->val, &ret);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	pm_runtime_put_autosuspend(sensor->dev);
	return ret;
}

static const struct v4l2_ctrl_ops s5k3p9sp_ctrl_ops = {
	.s_ctrl = s5k3p9sp_set_ctrl,
};

static int s5k3p9sp_init_controls(struct s5k3p9sp *sensor)
{
	const struct s5k3p9sp_mode *mode = sensor->cur_mode;
	struct v4l2_ctrl_handler *hdl = &sensor->ctrl_handler;
	struct v4l2_fwnode_device_properties props;
	int ret;

	v4l2_ctrl_handler_init(hdl, 8);
	sensor->link_freq = v4l2_ctrl_new_int_menu(hdl, &s5k3p9sp_ctrl_ops,
						   V4L2_CID_LINK_FREQ,
						   ARRAY_SIZE(s5k3p9sp_link_freqs) - 1,
						   mode->link_freq_idx,
						   s5k3p9sp_link_freqs);
	if (sensor->link_freq)
		sensor->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	sensor->pixel_rate = v4l2_ctrl_new_std(hdl, &s5k3p9sp_ctrl_ops,
					       V4L2_CID_PIXEL_RATE,
					       S5K3P9SP_PIXEL_RATE,
					       S5K3P9SP_PIXEL_RATE, 1,
					       S5K3P9SP_PIXEL_RATE);
	sensor->hblank = v4l2_ctrl_new_std(hdl, &s5k3p9sp_ctrl_ops,
					   V4L2_CID_HBLANK,
					   mode->line_length - mode->width,
					   mode->line_length - mode->width, 1,
					   mode->line_length - mode->width);
	if (sensor->hblank)
		sensor->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	sensor->vblank = v4l2_ctrl_new_std(hdl, &s5k3p9sp_ctrl_ops,
					   V4L2_CID_VBLANK,
					   mode->frame_length - mode->height,
					   S5K3P9SP_FLL_MAX - mode->height, 1,
					   mode->frame_length - mode->height);
	sensor->exposure = v4l2_ctrl_new_std(hdl, &s5k3p9sp_ctrl_ops,
					     V4L2_CID_EXPOSURE,
					     S5K3P9SP_EXPOSURE_MIN,
					     mode->frame_length - S5K3P9SP_EXPOSURE_MARGIN,
					     1, S5K3P9SP_EXPOSURE_DEFAULT);
	sensor->analogue_gain = v4l2_ctrl_new_std(hdl, &s5k3p9sp_ctrl_ops,
						  V4L2_CID_ANALOGUE_GAIN,
						  S5K3P9SP_ANA_GAIN_MIN,
						  S5K3P9SP_ANA_GAIN_MAX, 1,
						  S5K3P9SP_ANA_GAIN_DEFAULT);

	if (hdl->error) {
		ret = hdl->error;
		goto err_free;
	}

	ret = v4l2_fwnode_device_parse(sensor->dev, &props);
	if (ret)
		goto err_free;

	ret = v4l2_ctrl_new_fwnode_properties(hdl, &s5k3p9sp_ctrl_ops, &props);
	if (ret)
		goto err_free;

	sensor->sd.ctrl_handler = hdl;
	return 0;

err_free:
	v4l2_ctrl_handler_free(hdl);
	return ret;
}

static int s5k3p9sp_start_streaming(struct s5k3p9sp *sensor)
{
	int ret = 0;

	if (!sensor->initialized) {
		ret = s5k3p9sp_init_sensor(sensor);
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

	ret = cci_write(sensor->regmap, S5K3P9SP_REG_MODE_SELECT,
			S5K3P9SP_MODE_STREAMING, NULL);
	if (ret)
		return ret;

	msleep(10);
	sensor->streaming = true;
	return 0;
}

static int s5k3p9sp_stop_streaming(struct s5k3p9sp *sensor)
{
	u64 frame_cnt = 0;
	int ret, i;

	ret = cci_write(sensor->regmap, S5K3P9SP_REG_MODE_SELECT,
			S5K3P9SP_MODE_STANDBY, NULL);
	if (ret)
		return ret;

	for (i = 0; i < 20; i++) {
		msleep(5);
		if (!cci_read(sensor->regmap, S5K3P9SP_REG_FRAME_COUNT,
			      &frame_cnt, NULL) && frame_cnt == 0xff)
			break;
	}

	sensor->streaming = false;
	return 0;
}

static int s5k3p9sp_set_stream(struct v4l2_subdev *sd, int enable)
{
	struct s5k3p9sp *sensor = to_s5k3p9sp(sd);
	int ret = 0;

	if (enable) {
		ret = pm_runtime_resume_and_get(sensor->dev);
		if (ret < 0)
			return ret;
		ret = s5k3p9sp_start_streaming(sensor);
		if (ret) {
			pm_runtime_put_autosuspend(sensor->dev);
			return ret;
		}
	} else {
		ret = s5k3p9sp_stop_streaming(sensor);
		pm_runtime_mark_last_busy(sensor->dev);
		pm_runtime_put_autosuspend(sensor->dev);
	}

	return ret;
}

static int s5k3p9sp_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct s5k3p9sp *sensor = to_s5k3p9sp(sd);
	int ret;

	/* Vendor 20611 sequence: RST low, AVDD, DVDD, DOVDD, MCLK, RST high. */
	gpiod_set_value_cansleep(sensor->reset, 1);
	usleep_range(1000, 2000);

	ret = regulator_bulk_enable(ARRAY_SIZE(s5k3p9sp_supplies),
				    sensor->supplies);
	if (ret)
		return ret;
	usleep_range(1000, 2000);

	ret = clk_prepare_enable(sensor->xclk);
	if (ret) {
		regulator_bulk_disable(ARRAY_SIZE(s5k3p9sp_supplies),
				       sensor->supplies);
		return ret;
	}
	usleep_range(1000, 2000);

	gpiod_set_value_cansleep(sensor->reset, 0);
	usleep_range(2000, 3000);
	return 0;
}

static int s5k3p9sp_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct s5k3p9sp *sensor = to_s5k3p9sp(sd);

	sensor->initialized = false;
	sensor->streaming = false;
	gpiod_set_value_cansleep(sensor->reset, 1);
	clk_disable_unprepare(sensor->xclk);
	regulator_bulk_disable(ARRAY_SIZE(s5k3p9sp_supplies), sensor->supplies);
	return 0;
}

static DEFINE_RUNTIME_DEV_PM_OPS(s5k3p9sp_pm_ops, s5k3p9sp_power_off,
				 s5k3p9sp_power_on, NULL);

static int s5k3p9sp_enum_mbus_code(struct v4l2_subdev *sd,
				   struct v4l2_subdev_state *sd_state,
				   struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index > 0)
		return -EINVAL;
	code->code = S5K3P9SP_MBUS_CODE;
	return 0;
}

static int s5k3p9sp_enum_frame_size(struct v4l2_subdev *sd,
				    struct v4l2_subdev_state *sd_state,
				    struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index >= ARRAY_SIZE(s5k3p9sp_modes) ||
	    fse->code != S5K3P9SP_MBUS_CODE)
		return -EINVAL;
	fse->min_width = s5k3p9sp_modes[fse->index].width;
	fse->max_width = fse->min_width;
	fse->min_height = s5k3p9sp_modes[fse->index].height;
	fse->max_height = fse->min_height;
	return 0;
}

static int s5k3p9sp_set_pad_format(struct v4l2_subdev *sd,
				   struct v4l2_subdev_state *sd_state,
				   struct v4l2_subdev_format *fmt)
{
	struct s5k3p9sp *sensor = to_s5k3p9sp(sd);
	const struct s5k3p9sp_mode *mode;
	struct v4l2_mbus_framefmt *framefmt;

	if (fmt->pad != 0)
		return -EINVAL;

	mode = v4l2_find_nearest_size(s5k3p9sp_modes,
				      ARRAY_SIZE(s5k3p9sp_modes),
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
					       S5K3P9SP_FLL_MAX - mode->height,
					       1, vblank_min);
		if (ret)
			return ret;
		ret = __v4l2_ctrl_s_ctrl(sensor->vblank, vblank_min);
		if (ret)
			return ret;
		ret = __v4l2_ctrl_s_ctrl(sensor->link_freq, mode->link_freq_idx);
		if (ret)
			return ret;
	}

	fmt->format.width = mode->width;
	fmt->format.height = mode->height;
	fmt->format.code = S5K3P9SP_MBUS_CODE;
	fmt->format.field = V4L2_FIELD_NONE;
	framefmt = v4l2_subdev_state_get_format(sd_state, 0);
	*framefmt = fmt->format;
	return 0;
}

static int s5k3p9sp_entity_init_state(struct v4l2_subdev *sd,
				      struct v4l2_subdev_state *sd_state)
{
	struct v4l2_subdev_format fmt = { };

	fmt.which = sd_state ? V4L2_SUBDEV_FORMAT_TRY :
			       V4L2_SUBDEV_FORMAT_ACTIVE;
	fmt.format.code = S5K3P9SP_MBUS_CODE;
	fmt.format.width = S5K3P9SP_WIDTH;
	fmt.format.height = S5K3P9SP_HEIGHT;
	return s5k3p9sp_set_pad_format(sd, sd_state, &fmt);
}

static int s5k3p9sp_get_selection(struct v4l2_subdev *sd,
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
		sel->r = (struct v4l2_rect) { 0, 0, S5K3P9SP_FULL_WIDTH, S5K3P9SP_FULL_HEIGHT };
		return 0;
	default:
		return -EINVAL;
	}
}

static const struct v4l2_subdev_pad_ops s5k3p9sp_pad_ops = {
	.enum_mbus_code = s5k3p9sp_enum_mbus_code,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = s5k3p9sp_set_pad_format,
	.get_selection = s5k3p9sp_get_selection,
	.enum_frame_size = s5k3p9sp_enum_frame_size,
};

static const struct v4l2_subdev_video_ops s5k3p9sp_video_ops = {
	.s_stream = s5k3p9sp_set_stream,
};

static const struct v4l2_subdev_ops s5k3p9sp_subdev_ops = {
	.pad = &s5k3p9sp_pad_ops,
	.video = &s5k3p9sp_video_ops,
};

static const struct v4l2_subdev_internal_ops s5k3p9sp_internal_ops = {
	.init_state = s5k3p9sp_entity_init_state,
};

static int s5k3p9sp_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct s5k3p9sp *sensor;
	u32 chip_id = 0;
	int ret;

	sensor = devm_kzalloc(dev, sizeof(*sensor), GFP_KERNEL);
	if (!sensor)
		return -ENOMEM;
	sensor->dev = dev;
	sensor->cur_mode = &s5k3p9sp_modes[0];

	sensor->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(sensor->regmap))
		return dev_err_probe(dev, PTR_ERR(sensor->regmap),
				     "failed to init i2c regmap\n");

	sensor->xclk = devm_clk_get(dev, NULL);
	if (IS_ERR(sensor->xclk))
		return dev_err_probe(dev, PTR_ERR(sensor->xclk),
				     "failed to get clock\n");

	memcpy(sensor->supplies, s5k3p9sp_supplies, sizeof(s5k3p9sp_supplies));
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(s5k3p9sp_supplies),
				      sensor->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get regulators\n");

	sensor->reset = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(sensor->reset))
		return dev_err_probe(dev, PTR_ERR(sensor->reset),
				     "failed to get reset gpio\n");

	v4l2_i2c_subdev_init(&sensor->sd, client, &s5k3p9sp_subdev_ops);
	sensor->sd.internal_ops = &s5k3p9sp_internal_ops;
	sensor->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE |
			    V4L2_SUBDEV_FL_HAS_EVENTS;
	sensor->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	sensor->pad.flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&sensor->sd.entity, 1, &sensor->pad);
	if (ret)
		return ret;

	ret = s5k3p9sp_power_on(dev);
	if (ret)
		return dev_err_probe(dev, ret, "power on failed\n");

	ret = s5k3p9sp_read_chip_id(sensor, &chip_id);
	if (ret) {
		dev_err(dev, "failed to read chip id: %d\n", ret);
		goto err_power;
	}
	if (chip_id != S5K3P9SP_CHIP_ID) {
		dev_err(dev, "chip id mismatch: 0x%04x != 0x%04x\n",
			chip_id, S5K3P9SP_CHIP_ID);
		ret = -ENXIO;
		goto err_power;
	}
	dev_info(dev, "S5K3P9SP chip id 0x%04x detected\n", chip_id);

	ret = s5k3p9sp_init_controls(sensor);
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

	dev_info(dev, "S5K3P9SP %dx%d sensor registered\n",
		 S5K3P9SP_WIDTH, S5K3P9SP_HEIGHT);
	return 0;

err_pm:
	pm_runtime_disable(dev);
err_ctrl:
	v4l2_ctrl_handler_free(&sensor->ctrl_handler);
err_power:
	s5k3p9sp_power_off(dev);
	media_entity_cleanup(&sensor->sd.entity);
	return ret;
}

static void s5k3p9sp_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct s5k3p9sp *sensor = to_s5k3p9sp(sd);

	v4l2_async_unregister_subdev(sd);
	pm_runtime_disable(sensor->dev);
	if (!pm_runtime_status_suspended(sensor->dev))
		s5k3p9sp_power_off(sensor->dev);
	pm_runtime_set_suspended(sensor->dev);
	v4l2_ctrl_handler_free(&sensor->ctrl_handler);
	media_entity_cleanup(&sd->entity);
}

static const struct of_device_id s5k3p9sp_of_match[] = {
	{ .compatible = "samsung,s5k3p9sp" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, s5k3p9sp_of_match);

static const struct i2c_device_id s5k3p9sp_id[] = {
	{ "s5k3p9sp", 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, s5k3p9sp_id);

static struct i2c_driver s5k3p9sp_i2c_driver = {
	.driver = {
		.name = "s5k3p9sp",
		.pm = pm_sleep_ptr(&s5k3p9sp_pm_ops),
		.of_match_table = s5k3p9sp_of_match,
	},
	.probe = s5k3p9sp_probe,
	.remove = s5k3p9sp_remove,
	.id_table = s5k3p9sp_id,
};

module_i2c_driver(s5k3p9sp_i2c_driver);

MODULE_DESCRIPTION("Samsung S5K3P9SP MIPI CSI-2 sensor driver");
MODULE_LICENSE("GPL");
