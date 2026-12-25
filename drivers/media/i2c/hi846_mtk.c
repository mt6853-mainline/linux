// SPDX-License-Identifier: GPL-2.0-only
/*
 * SK Hynix HI846 8 MP MIPI CSI-2 sensor driver (24 MHz MCLK variant).
 *
 * realme V5 (RMX2111 / Project 20611) rear ultrawide camera (cam2 on i2c8,
 * 7-bit address 0x22).  Modes: 3264x2448 and 1632x1224 @ 30 fps,
 * 2-lane MIPI, 24 MHz MCLK from CAMTG2.
 *
 * Register tables extracted from the OPPO/realme 4.14 vendor driver
 * (hi846_mipi_raw_20611/hi846mipiraw_Sensor.c).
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

#define HI846_REG_CHIP_ID_MSB		CCI_REG8(0x0f17)
#define HI846_REG_CHIP_ID_LSB		CCI_REG8(0x0f16)
#define HI846_CHIP_ID			0x0846

#define HI846_REG_MODE_SELECT		CCI_REG16(0x0a00)
#define HI846_MODE_STANDBY		0x0000
#define HI846_MODE_STREAMING		0x0100

#define HI846_REG_FLL			CCI_REG16(0x0006)
#define HI846_FLL_MAX			0xfff9

#define HI846_REG_EXPOSURE_H		CCI_REG8(0x0073)
#define HI846_REG_EXPOSURE_L		CCI_REG16(0x0074)
#define HI846_EXPOSURE_MIN		4
#define HI846_EXPOSURE_MARGIN		6
#define HI846_EXPOSURE_DEFAULT		0x09d8

#define HI846_REG_ANALOG_GAIN		CCI_REG8(0x0077)
#define HI846_ANA_GAIN_MIN		64
#define HI846_ANA_GAIN_MAX		1024
#define HI846_ANA_GAIN_STEP		4
#define HI846_ANA_GAIN_DEFAULT		64

#define HI846_FULL_WIDTH		3264
#define HI846_FULL_HEIGHT		2448
#define HI846_LINE_LENGTH		3800
#define HI846_FRAME_LENGTH		2526

#define HI846_PIXEL_RATE_FULL		288000000ULL
#define HI846_LINK_FREQ_FULL		720000000LL

#define HI846_MBUS_CODE			MEDIA_BUS_FMT_SGRBG10_1X10

struct hi846_mode {
	unsigned int width;
	unsigned int height;
	unsigned int line_length;
	unsigned int frame_length;
	u64 pixel_rate;
	unsigned int link_freq_idx;
	const struct cci_reg_sequence *regs;
	unsigned int num_regs;
};

struct hi846 {
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct v4l2_ctrl_handler ctrl_handler;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *analogue_gain;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *pixel_rate;
	struct v4l2_ctrl *link_freq;

	struct i2c_client *client;
	struct regmap *regmap;
	struct device *dev;
	struct clk *xclk;
	struct regulator_bulk_data supplies[3];
	struct gpio_desc *reset;
	const struct hi846_mode *cur_mode;
	bool initialized;
	bool streaming;
};

static const struct regulator_bulk_data hi846_supplies[] = {
	{ .supply = "avdd" },
	{ .supply = "dvdd" },
	{ .supply = "dovdd" },
};

static const s64 hi846_link_freqs[] = {
	HI846_LINK_FREQ_FULL,
};

static const struct cci_reg_sequence hi846_init_regs[] = {
	{ CCI_REG16(0x2000), 0x9d7a }, { CCI_REG16(0x2002), 0x00ef }, { CCI_REG16(0x2004), 0x0047 }, { CCI_REG16(0x2006), 0x3fff },
	{ CCI_REG16(0x2008), 0x3fff }, { CCI_REG16(0x200a), 0xc216 }, { CCI_REG16(0x200c), 0x1292 }, { CCI_REG16(0x200e), 0xc01a },
	{ CCI_REG16(0x2010), 0x403d }, { CCI_REG16(0x2012), 0x000e }, { CCI_REG16(0x2014), 0x403e }, { CCI_REG16(0x2016), 0x0b80 },
	{ CCI_REG16(0x2018), 0x403f }, { CCI_REG16(0x201a), 0x82ae }, { CCI_REG16(0x201c), 0x1292 }, { CCI_REG16(0x201e), 0xc00c },
	{ CCI_REG16(0x2020), 0x4130 }, { CCI_REG16(0x2022), 0x43e2 }, { CCI_REG16(0x2024), 0x0180 }, { CCI_REG16(0x2026), 0x4130 },
	{ CCI_REG16(0x2028), 0x7400 }, { CCI_REG16(0x202a), 0x5000 }, { CCI_REG16(0x202c), 0x0253 }, { CCI_REG16(0x202e), 0x0ad1 },
	{ CCI_REG16(0x2030), 0x2360 }, { CCI_REG16(0x2032), 0x0009 }, { CCI_REG16(0x2034), 0x5020 }, { CCI_REG16(0x2036), 0x000b },
	{ CCI_REG16(0x2038), 0x0002 }, { CCI_REG16(0x203a), 0x0044 }, { CCI_REG16(0x203c), 0x0016 }, { CCI_REG16(0x203e), 0x1792 },
	{ CCI_REG16(0x2040), 0x7002 }, { CCI_REG16(0x2042), 0x154f }, { CCI_REG16(0x2044), 0x00d5 }, { CCI_REG16(0x2046), 0x000b },
	{ CCI_REG16(0x2048), 0x0019 }, { CCI_REG16(0x204a), 0x1698 }, { CCI_REG16(0x204c), 0x000e }, { CCI_REG16(0x204e), 0x099a },
	{ CCI_REG16(0x2050), 0x0058 }, { CCI_REG16(0x2052), 0x7000 }, { CCI_REG16(0x2054), 0x1799 }, { CCI_REG16(0x2056), 0x0310 },
	{ CCI_REG16(0x2058), 0x03c3 }, { CCI_REG16(0x205a), 0x004c }, { CCI_REG16(0x205c), 0x064a }, { CCI_REG16(0x205e), 0x0001 },
	{ CCI_REG16(0x2060), 0x0007 }, { CCI_REG16(0x2062), 0x0bc7 }, { CCI_REG16(0x2064), 0x0055 }, { CCI_REG16(0x2066), 0x7000 },
	{ CCI_REG16(0x2068), 0x1550 }, { CCI_REG16(0x206a), 0x158a }, { CCI_REG16(0x206c), 0x0004 }, { CCI_REG16(0x206e), 0x1488 },
	{ CCI_REG16(0x2070), 0x7010 }, { CCI_REG16(0x2072), 0x1508 }, { CCI_REG16(0x2074), 0x0004 }, { CCI_REG16(0x2076), 0x0016 },
	{ CCI_REG16(0x2078), 0x03d5 }, { CCI_REG16(0x207a), 0x0055 }, { CCI_REG16(0x207c), 0x08ca }, { CCI_REG16(0x207e), 0x2019 },
	{ CCI_REG16(0x2080), 0x0007 }, { CCI_REG16(0x2082), 0x7057 }, { CCI_REG16(0x2084), 0x0fc7 }, { CCI_REG16(0x2086), 0x5041 },
	{ CCI_REG16(0x2088), 0x12c8 }, { CCI_REG16(0x208a), 0x5060 }, { CCI_REG16(0x208c), 0x5080 }, { CCI_REG16(0x208e), 0x2084 },
	{ CCI_REG16(0x2090), 0x12c8 }, { CCI_REG16(0x2092), 0x7800 }, { CCI_REG16(0x2094), 0x0802 }, { CCI_REG16(0x2096), 0x040f },
	{ CCI_REG16(0x2098), 0x1007 }, { CCI_REG16(0x209a), 0x0803 }, { CCI_REG16(0x209c), 0x080b }, { CCI_REG16(0x209e), 0x3803 },
	{ CCI_REG16(0x20a0), 0x0807 }, { CCI_REG16(0x20a2), 0x0404 }, { CCI_REG16(0x20a4), 0x0400 }, { CCI_REG16(0x20a6), 0xffff },
	{ CCI_REG16(0x20a8), 0xf0b2 }, { CCI_REG16(0x20aa), 0xffef }, { CCI_REG16(0x20ac), 0x0a84 }, { CCI_REG16(0x20ae), 0x1292 },
	{ CCI_REG16(0x20b0), 0xc02e }, { CCI_REG16(0x20b2), 0x4130 }, { CCI_REG16(0x20b4), 0xf0b2 }, { CCI_REG16(0x20b6), 0xffbf },
	{ CCI_REG16(0x20b8), 0x2004 }, { CCI_REG16(0x20ba), 0x403f }, { CCI_REG16(0x20bc), 0x00c3 }, { CCI_REG16(0x20be), 0x4fe2 },
	{ CCI_REG16(0x20c0), 0x831e }, { CCI_REG16(0x20c2), 0x43cf }, { CCI_REG16(0x20c4), 0x0000 }, { CCI_REG16(0x20c6), 0x9382 },
	{ CCI_REG16(0x20c8), 0xc314 }, { CCI_REG16(0x20ca), 0x2003 }, { CCI_REG16(0x20cc), 0x12b0 }, { CCI_REG16(0x20ce), 0xcab0 },
	{ CCI_REG16(0x20d0), 0x4130 }, { CCI_REG16(0x20d2), 0x12b0 }, { CCI_REG16(0x20d4), 0xc90a }, { CCI_REG16(0x20d6), 0x4130 },
	{ CCI_REG16(0x20d8), 0x42d2 }, { CCI_REG16(0x20da), 0x831e }, { CCI_REG16(0x20dc), 0x00c3 }, { CCI_REG16(0x20de), 0x9382 },
	{ CCI_REG16(0x20e0), 0xc314 }, { CCI_REG16(0x20e2), 0x2009 }, { CCI_REG16(0x20e4), 0x120b }, { CCI_REG16(0x20e6), 0x120a },
	{ CCI_REG16(0x20e8), 0x1209 }, { CCI_REG16(0x20ea), 0x1208 }, { CCI_REG16(0x20ec), 0x1207 }, { CCI_REG16(0x20ee), 0x1206 },
	{ CCI_REG16(0x20f0), 0x4030 }, { CCI_REG16(0x20f2), 0xc15e }, { CCI_REG16(0x20f4), 0x4130 }, { CCI_REG16(0x20f6), 0x1292 },
	{ CCI_REG16(0x20f8), 0xc008 }, { CCI_REG16(0x20fa), 0x4130 }, { CCI_REG16(0x20fc), 0x430e }, { CCI_REG16(0x20fe), 0x930a },
	{ CCI_REG16(0x2100), 0x2407 }, { CCI_REG16(0x2102), 0xc312 }, { CCI_REG16(0x2104), 0x100c }, { CCI_REG16(0x2106), 0x2801 },
	{ CCI_REG16(0x2108), 0x5a0e }, { CCI_REG16(0x210a), 0x5a0a }, { CCI_REG16(0x210c), 0x930c }, { CCI_REG16(0x210e), 0x23f7 },
	{ CCI_REG16(0x2110), 0x4130 }, { CCI_REG16(0x2112), 0x42d2 }, { CCI_REG16(0x2114), 0x82a1 }, { CCI_REG16(0x2116), 0x00c2 },
	{ CCI_REG16(0x2118), 0x421a }, { CCI_REG16(0x211a), 0x0b80 }, { CCI_REG16(0x211c), 0x903a }, { CCI_REG16(0x2120), 0x2809 },
	{ CCI_REG16(0x2122), 0x503a }, { CCI_REG16(0x2126), 0x421c }, { CCI_REG16(0x2128), 0x8318 }, { CCI_REG16(0x212a), 0x12b0 },
	{ CCI_REG16(0x212c), 0xfcfc }, { CCI_REG16(0x212e), 0x4e82 }, { CCI_REG16(0x2130), 0x831c }, { CCI_REG16(0x2132), 0x3c02 },
	{ CCI_REG16(0x2134), 0x4382 }, { CCI_REG16(0x2136), 0x831c }, { CCI_REG16(0x2138), 0x1292 }, { CCI_REG16(0x213a), 0xc040 },
	{ CCI_REG16(0x213c), 0xd292 }, { CCI_REG16(0x213e), 0x8322 }, { CCI_REG16(0x2140), 0x0a84 }, { CCI_REG16(0x2142), 0x4130 },
	{ CCI_REG16(0x2144), 0x1292 }, { CCI_REG16(0x2146), 0xc006 }, { CCI_REG16(0x2148), 0x42a2 }, { CCI_REG16(0x214a), 0x7324 },
	{ CCI_REG16(0x214c), 0x9382 }, { CCI_REG16(0x214e), 0xc314 }, { CCI_REG16(0x2150), 0x2011 }, { CCI_REG16(0x2152), 0x425f },
	{ CCI_REG16(0x2154), 0x82a1 }, { CCI_REG16(0x2156), 0xf25f }, { CCI_REG16(0x2158), 0x00c1 }, { CCI_REG16(0x215a), 0xf35f },
	{ CCI_REG16(0x215c), 0x2406 }, { CCI_REG16(0x215e), 0x425f }, { CCI_REG16(0x2160), 0x00c0 }, { CCI_REG16(0x2162), 0xf37f },
	{ CCI_REG16(0x2164), 0x522f }, { CCI_REG16(0x2166), 0x4f82 }, { CCI_REG16(0x2168), 0x7324 }, { CCI_REG16(0x216a), 0x425f },
	{ CCI_REG16(0x216c), 0x82d4 }, { CCI_REG16(0x216e), 0xf35f }, { CCI_REG16(0x2170), 0x4fc2 }, { CCI_REG16(0x2172), 0x01b3 },
	{ CCI_REG16(0x2174), 0x93c2 }, { CCI_REG16(0x2176), 0x829f }, { CCI_REG16(0x2178), 0x2421 }, { CCI_REG16(0x217a), 0x403e },
	{ CCI_REG16(0x217c), 0xfffe }, { CCI_REG16(0x217e), 0x40b2 }, { CCI_REG16(0x2180), 0xec78 }, { CCI_REG16(0x2182), 0x8326 },
	{ CCI_REG16(0x2184), 0x40b2 }, { CCI_REG16(0x2186), 0xec78 }, { CCI_REG16(0x2188), 0x8328 }, { CCI_REG16(0x218a), 0x40b2 },
	{ CCI_REG16(0x218c), 0xec78 }, { CCI_REG16(0x218e), 0x832a }, { CCI_REG16(0x2190), 0xb3d2 }, { CCI_REG16(0x2192), 0x008c },
	{ CCI_REG16(0x2194), 0x2405 }, { CCI_REG16(0x2196), 0x4e0f }, { CCI_REG16(0x2198), 0x503f }, { CCI_REG16(0x219a), 0xffd8 },
	{ CCI_REG16(0x219c), 0x4f82 }, { CCI_REG16(0x219e), 0x8326 }, { CCI_REG16(0x21a0), 0x90f2 }, { CCI_REG16(0x21a2), 0x0003 },
	{ CCI_REG16(0x21a4), 0x008c }, { CCI_REG16(0x21a6), 0x2401 }, { CCI_REG16(0x21a8), 0x4130 }, { CCI_REG16(0x21aa), 0x421f },
	{ CCI_REG16(0x21ac), 0x8326 }, { CCI_REG16(0x21ae), 0x5e0f }, { CCI_REG16(0x21b0), 0x4f82 }, { CCI_REG16(0x21b2), 0x8328 },
	{ CCI_REG16(0x21b4), 0x5e0f }, { CCI_REG16(0x21b6), 0x4f82 }, { CCI_REG16(0x21b8), 0x832a }, { CCI_REG16(0x21ba), 0x3ff6 },
	{ CCI_REG16(0x21bc), 0x432e }, { CCI_REG16(0x21be), 0x3fdf }, { CCI_REG16(0x21c0), 0x421f }, { CCI_REG16(0x21c2), 0x7100 },
	{ CCI_REG16(0x21c4), 0x4f0e }, { CCI_REG16(0x21c6), 0x503e }, { CCI_REG16(0x21c8), 0xffd8 }, { CCI_REG16(0x21ca), 0x4e82 },
	{ CCI_REG16(0x21cc), 0x7a04 }, { CCI_REG16(0x21ce), 0x421e }, { CCI_REG16(0x21d0), 0x8326 }, { CCI_REG16(0x21d2), 0x5f0e },
	{ CCI_REG16(0x21d4), 0x4e82 }, { CCI_REG16(0x21d6), 0x7a06 }, { CCI_REG16(0x21d8), 0x0b00 }, { CCI_REG16(0x21da), 0x7304 },
	{ CCI_REG16(0x21dc), 0x0050 }, { CCI_REG16(0x21de), 0x40b2 }, { CCI_REG16(0x21e0), 0xd081 }, { CCI_REG16(0x21e2), 0x0b88 },
	{ CCI_REG16(0x21e4), 0x421e }, { CCI_REG16(0x21e6), 0x8328 }, { CCI_REG16(0x21e8), 0x5f0e }, { CCI_REG16(0x21ea), 0x4e82 },
	{ CCI_REG16(0x21ec), 0x7a0e }, { CCI_REG16(0x21ee), 0x521f }, { CCI_REG16(0x21f0), 0x832a }, { CCI_REG16(0x21f2), 0x4f82 },
	{ CCI_REG16(0x21f4), 0x7a10 }, { CCI_REG16(0x21f6), 0x0b00 }, { CCI_REG16(0x21f8), 0x7304 }, { CCI_REG16(0x21fa), 0x007a },
	{ CCI_REG16(0x21fc), 0x40b2 }, { CCI_REG16(0x21fe), 0x0081 }, { CCI_REG16(0x2200), 0x0b88 }, { CCI_REG16(0x2202), 0x4392 },
	{ CCI_REG16(0x2204), 0x7a0a }, { CCI_REG16(0x2206), 0x0800 }, { CCI_REG16(0x2208), 0x7a0c }, { CCI_REG16(0x220a), 0x0b00 },
	{ CCI_REG16(0x220c), 0x7304 }, { CCI_REG16(0x220e), 0x022b }, { CCI_REG16(0x2210), 0x40b2 }, { CCI_REG16(0x2212), 0xd081 },
	{ CCI_REG16(0x2214), 0x0b88 }, { CCI_REG16(0x2216), 0x0b00 }, { CCI_REG16(0x2218), 0x7304 }, { CCI_REG16(0x221a), 0x0255 },
	{ CCI_REG16(0x221c), 0x40b2 }, { CCI_REG16(0x221e), 0x0081 }, { CCI_REG16(0x2220), 0x0b88 }, { CCI_REG16(0x2222), 0x9382 },
	{ CCI_REG16(0x2224), 0x7112 }, { CCI_REG16(0x2226), 0x2403 }, { CCI_REG16(0x2228), 0xf0b2 }, { CCI_REG16(0x222a), 0xffef },
	{ CCI_REG16(0x222c), 0x0a84 }, { CCI_REG16(0x222e), 0x4130 }, { CCI_REG16(0x2230), 0x421e }, { CCI_REG16(0x2232), 0x831c },
	{ CCI_REG16(0x2234), 0x430f }, { CCI_REG16(0x2236), 0x4130 }, { CCI_REG16(0x2238), 0x120b }, { CCI_REG16(0x223a), 0x430b },
	{ CCI_REG16(0x223c), 0x1292 }, { CCI_REG16(0x223e), 0xc03c }, { CCI_REG16(0x2240), 0x421e }, { CCI_REG16(0x2242), 0x0b80 },
	{ CCI_REG16(0x2244), 0x93c2 }, { CCI_REG16(0x2246), 0x829a }, { CCI_REG16(0x2248), 0x2403 }, { CCI_REG16(0x224a), 0x9392 },
	{ CCI_REG16(0x224c), 0x826e }, { CCI_REG16(0x224e), 0x241b }, { CCI_REG16(0x2250), 0x4292 }, { CCI_REG16(0x2252), 0x8320 },
	{ CCI_REG16(0x2254), 0x8322 }, { CCI_REG16(0x2256), 0xb3a2 }, { CCI_REG16(0x2258), 0x8258 }, { CCI_REG16(0x225a), 0x241c },
	{ CCI_REG16(0x225c), 0x4b0f }, { CCI_REG16(0x225e), 0x5f0f }, { CCI_REG16(0x2260), 0x9f1e }, { CCI_REG16(0x2262), 0xff90 },
	{ CCI_REG16(0x2264), 0x2804 }, { CCI_REG16(0x2266), 0x531b }, { CCI_REG16(0x2268), 0x903b }, { CCI_REG16(0x226a), 0x0006 },
	{ CCI_REG16(0x226c), 0x2bf7 }, { CCI_REG16(0x226e), 0x903b }, { CCI_REG16(0x2270), 0x0006 }, { CCI_REG16(0x2272), 0x2406 },
	{ CCI_REG16(0x2274), 0x903b }, { CCI_REG16(0x2276), 0x0006 }, { CCI_REG16(0x2278), 0x280d }, { CCI_REG16(0x227a), 0x403b },
	{ CCI_REG16(0x227c), 0x0005 }, { CCI_REG16(0x227e), 0x3c0a }, { CCI_REG16(0x2280), 0x4382 }, { CCI_REG16(0x2282), 0x8322 },
	{ CCI_REG16(0x2284), 0x3ff7 }, { CCI_REG16(0x2286), 0x421f }, { CCI_REG16(0x2288), 0x0a84 }, { CCI_REG16(0x228a), 0xf03f },
	{ CCI_REG16(0x228c), 0x0010 }, { CCI_REG16(0x228e), 0x4f82 }, { CCI_REG16(0x2290), 0x8320 }, { CCI_REG16(0x2292), 0x3fde },
	{ CCI_REG16(0x2294), 0x4b0f }, { CCI_REG16(0x2296), 0x5f0f }, { CCI_REG16(0x2298), 0x5f0f }, { CCI_REG16(0x229a), 0x503f },
	{ CCI_REG16(0x229c), 0xfee6 }, { CCI_REG16(0x229e), 0x4fa2 }, { CCI_REG16(0x22a0), 0x0482 }, { CCI_REG16(0x22a2), 0x4f92 },
	{ CCI_REG16(0x22a4), 0x0002 }, { CCI_REG16(0x22a6), 0x0484 }, { CCI_REG16(0x22a8), 0x4b0e }, { CCI_REG16(0x22aa), 0x5e0e },
	{ CCI_REG16(0x22ac), 0x5e0e }, { CCI_REG16(0x22ae), 0x5e0e }, { CCI_REG16(0x22b0), 0x4b0f }, { CCI_REG16(0x22b2), 0x5f0f },
	{ CCI_REG16(0x22b4), 0x5f0f }, { CCI_REG16(0x22b6), 0x5f0e }, { CCI_REG16(0x22b8), 0x4e92 }, { CCI_REG16(0x22ba), 0xff46 },
	{ CCI_REG16(0x22bc), 0x0496 }, { CCI_REG16(0x22be), 0x4b0f }, { CCI_REG16(0x22c0), 0x5f0f }, { CCI_REG16(0x22c2), 0x5b0f },
	{ CCI_REG16(0x22c4), 0x5f0f }, { CCI_REG16(0x22c6), 0x521f }, { CCI_REG16(0x22c8), 0x831a }, { CCI_REG16(0x22ca), 0x5f0f },
	{ CCI_REG16(0x22cc), 0x4f92 }, { CCI_REG16(0x22ce), 0xff46 }, { CCI_REG16(0x22d0), 0x0498 }, { CCI_REG16(0x22d2), 0x503e },
	{ CCI_REG16(0x22d4), 0xfefe }, { CCI_REG16(0x22d6), 0x403d }, { CCI_REG16(0x22d8), 0x0006 }, { CCI_REG16(0x22da), 0x403f },
	{ CCI_REG16(0x22dc), 0x048a }, { CCI_REG16(0x22de), 0x1292 }, { CCI_REG16(0x22e0), 0xc00c }, { CCI_REG16(0x22e2), 0x413b },
	{ CCI_REG16(0x22e4), 0x4130 }, { CCI_REG16(0x22e6), 0x0110 }, { CCI_REG16(0x22e8), 0x00f4 }, { CCI_REG16(0x22ea), 0x0118 },
	{ CCI_REG16(0x22ec), 0x00fa }, { CCI_REG16(0x22ee), 0x0124 }, { CCI_REG16(0x22f0), 0x0102 }, { CCI_REG16(0x22f2), 0x0140 },
	{ CCI_REG16(0x22f4), 0x0110 }, { CCI_REG16(0x22f6), 0x0170 }, { CCI_REG16(0x22f8), 0x012a }, { CCI_REG16(0x22fa), 0x01dc },
	{ CCI_REG16(0x22fc), 0x015a }, { CCI_REG16(0x22fe), 0x01c6 }, { CCI_REG16(0x2300), 0x038b }, { CCI_REG16(0x2302), 0xf0f1 },
	{ CCI_REG16(0x2304), 0x008d }, { CCI_REG16(0x2306), 0x011a }, { CCI_REG16(0x2308), 0x864c }, { CCI_REG16(0x230a), 0x01b8 },
	{ CCI_REG16(0x230c), 0x0371 }, { CCI_REG16(0x230e), 0xea0f }, { CCI_REG16(0x2310), 0x0086 }, { CCI_REG16(0x2312), 0x010c },
	{ CCI_REG16(0x2314), 0x8312 }, { CCI_REG16(0x2316), 0x018a }, { CCI_REG16(0x2318), 0x0313 }, { CCI_REG16(0x231a), 0xe070 },
	{ CCI_REG16(0x231c), 0x007e }, { CCI_REG16(0x231e), 0x00fc }, { CCI_REG16(0x2320), 0x7f02 }, { CCI_REG16(0x2322), 0x0148 },
	{ CCI_REG16(0x2324), 0x028f }, { CCI_REG16(0x2326), 0xcccd }, { CCI_REG16(0x2328), 0x0071 }, { CCI_REG16(0x232a), 0x00e3 },
	{ CCI_REG16(0x232c), 0x7878 }, { CCI_REG16(0x232e), 0x00f8 }, { CCI_REG16(0x2330), 0x01f0 }, { CCI_REG16(0x2332), 0xb216 },
	{ CCI_REG16(0x2334), 0x005e }, { CCI_REG16(0x2336), 0x00bd }, { CCI_REG16(0x2338), 0x6df6 }, { CCI_REG16(0x233a), 0x0094 },
	{ CCI_REG16(0x233c), 0x0128 }, { CCI_REG16(0x233e), 0x89ae }, { CCI_REG16(0x2340), 0x0046 }, { CCI_REG16(0x2342), 0x008c },
	{ CCI_REG16(0x2344), 0x5eb5 }, { CCI_REG16(0x2346), 0x0000 }, { CCI_REG16(0x2348), 0x0000 }, { CCI_REG16(0x234a), 0x023a },
	{ CCI_REG16(0x234c), 0x0214 }, { CCI_REG16(0x234e), 0x0410 }, { CCI_REG16(0x2350), 0x04c4 }, { CCI_REG16(0x2352), 0x0030 },
	{ CCI_REG16(0x2354), 0x001a }, { CCI_REG16(0x2356), 0x0252 }, { CCI_REG16(0x2358), 0x0228 }, { CCI_REG16(0x235a), 0x041e },
	{ CCI_REG16(0x235c), 0x04d2 }, { CCI_REG16(0x235e), 0x0078 }, { CCI_REG16(0x2360), 0x0042 }, { CCI_REG16(0x2362), 0x0272 },
	{ CCI_REG16(0x2364), 0x0248 }, { CCI_REG16(0x2366), 0x0436 }, { CCI_REG16(0x2368), 0x04ea }, { CCI_REG16(0x236a), 0x0120 },
	{ CCI_REG16(0x236c), 0x0088 }, { CCI_REG16(0x236e), 0x02aa }, { CCI_REG16(0x2370), 0x0280 }, { CCI_REG16(0x2372), 0x0460 },
	{ CCI_REG16(0x2374), 0x0604 }, { CCI_REG16(0x2376), 0x02d0 }, { CCI_REG16(0x2378), 0x010a }, { CCI_REG16(0x237a), 0x0312 },
	{ CCI_REG16(0x237c), 0x02e8 }, { CCI_REG16(0x237e), 0x04ae }, { CCI_REG16(0x2380), 0x0638 }, { CCI_REG16(0x2382), 0x0510 },
	{ CCI_REG16(0x2384), 0x02a0 }, { CCI_REG16(0x2386), 0x0478 }, { CCI_REG16(0x2388), 0x044e }, { CCI_REG16(0x238a), 0x053e },
	{ CCI_REG16(0x238c), 0x0698 }, { CCI_REG16(0x238e), 0x00c0 }, { CCI_REG16(0x2390), 0x00c8 }, { CCI_REG16(0x2392), 0x00d0 },
	{ CCI_REG16(0x2394), 0x00d8 }, { CCI_REG16(0x2396), 0x00e0 }, { CCI_REG16(0x2398), 0x00e8 }, { CCI_REG16(0x239a), 0x00f0 },
	{ CCI_REG16(0x23fe), 0xc056 }, { CCI_REG16(0x3232), 0xfc0c }, { CCI_REG16(0x3236), 0xfc22 }, { CCI_REG16(0x3238), 0xfd12 },
	{ CCI_REG16(0x323a), 0xfdc0 }, { CCI_REG16(0x323c), 0xfd44 }, { CCI_REG16(0x3240), 0xfe38 }, { CCI_REG16(0x3244), 0xfe30 },
	{ CCI_REG16(0x3246), 0xfcd8 }, { CCI_REG16(0x3248), 0xfca8 }, { CCI_REG16(0x324e), 0xfcb4 }, { CCI_REG16(0x326a), 0x8302 },
	{ CCI_REG16(0x326c), 0x830a }, { CCI_REG16(0x326e), 0x0000 }, { CCI_REG16(0x32ca), 0xfc28 }, { CCI_REG16(0x32cc), 0xc3bc },
	{ CCI_REG16(0x32ce), 0xc34c }, { CCI_REG16(0x32d0), 0xc35a }, { CCI_REG16(0x32d2), 0xc368 }, { CCI_REG16(0x32d4), 0xc376 },
	{ CCI_REG16(0x32d6), 0xc3c2 }, { CCI_REG16(0x32d8), 0xc3e6 }, { CCI_REG16(0x32da), 0x0003 }, { CCI_REG16(0x32dc), 0x0003 },
	{ CCI_REG16(0x32de), 0x00c7 }, { CCI_REG16(0x32e0), 0x0031 }, { CCI_REG16(0x32e2), 0x0031 }, { CCI_REG16(0x32e4), 0x0031 },
	{ CCI_REG16(0x32e6), 0xfc28 }, { CCI_REG16(0x32e8), 0xc3bc }, { CCI_REG16(0x32ea), 0xc384 }, { CCI_REG16(0x32ec), 0xc392 },
	{ CCI_REG16(0x32ee), 0xc3a0 }, { CCI_REG16(0x32f0), 0xc3ae }, { CCI_REG16(0x32f2), 0xc3c4 }, { CCI_REG16(0x32f4), 0xc3e6 },
	{ CCI_REG16(0x32f6), 0x0003 }, { CCI_REG16(0x32f8), 0x0003 }, { CCI_REG16(0x32fa), 0x00c7 }, { CCI_REG16(0x32fc), 0x0031 },
	{ CCI_REG16(0x32fe), 0x0031 }, { CCI_REG16(0x3300), 0x0031 }, { CCI_REG16(0x3302), 0x82ca }, { CCI_REG16(0x3304), 0xc164 },
	{ CCI_REG16(0x3306), 0x82e6 }, { CCI_REG16(0x3308), 0xc19c }, { CCI_REG16(0x330a), 0x001f }, { CCI_REG16(0x330c), 0x001a },
	{ CCI_REG16(0x330e), 0x0034 }, { CCI_REG16(0x3310), 0x0000 }, { CCI_REG16(0x3312), 0x0000 }, { CCI_REG16(0x3314), 0xfc94 },
	{ CCI_REG16(0x3316), 0xc3d8 }, { CCI_REG16(0x211e), 0x0070 }, { CCI_REG16(0x2124), 0xff90 }, { CCI_REG16(0x3318), 0x0000 },
	{ CCI_REG16(0x331a), 0x0001 }, { CCI_REG16(0x3258), 0x0000 }, { CCI_REG16(0x0a00), 0x0000 }, { CCI_REG16(0x0e04), 0x0012 },
	{ CCI_REG16(0x002e), 0x1111 }, { CCI_REG16(0x0032), 0x1111 }, { CCI_REG16(0x0022), 0x0008 }, { CCI_REG16(0x0026), 0x0040 },
	{ CCI_REG16(0x0028), 0x0017 }, { CCI_REG16(0x002c), 0x09cf }, { CCI_REG16(0x005c), 0x2101 }, { CCI_REG16(0x0006), 0x09bc },
	{ CCI_REG16(0x0008), 0x0ed8 }, { CCI_REG16(0x000e), 0x0200 }, { CCI_REG16(0x000c), 0x0022 }, { CCI_REG16(0x0a22), 0x0000 },
	{ CCI_REG16(0x0a24), 0x0000 }, { CCI_REG16(0x0804), 0x0000 }, { CCI_REG16(0x0a12), 0x0cc0 }, { CCI_REG16(0x0a14), 0x0990 },
	{ CCI_REG16(0x0074), 0x09b6 }, { CCI_REG16(0x0076), 0x0000 }, { CCI_REG16(0x051e), 0x0000 }, { CCI_REG16(0x0200), 0x0400 },
	{ CCI_REG16(0x0a1a), 0x0c00 }, { CCI_REG16(0x0a0c), 0x0010 }, { CCI_REG16(0x0a1e), 0x0ccf }, { CCI_REG16(0x0402), 0x0110 },
	{ CCI_REG16(0x0404), 0x00f4 }, { CCI_REG16(0x0408), 0x0000 }, { CCI_REG16(0x0410), 0x008d }, { CCI_REG16(0x0412), 0x011a },
	{ CCI_REG16(0x0414), 0x864c }, { CCI_REG16(0x021c), 0x0003 }, { CCI_REG16(0x021e), 0x0235 }, { CCI_REG16(0x0c00), 0x9950 },
	{ CCI_REG16(0x0c06), 0x0021 }, { CCI_REG16(0x0c10), 0x0040 }, { CCI_REG16(0x0c12), 0x0040 }, { CCI_REG16(0x0c14), 0x0040 },
	{ CCI_REG16(0x0c16), 0x0040 }, { CCI_REG16(0x0a02), 0x0100 }, { CCI_REG16(0x0a04), 0x015a }, { CCI_REG16(0x0418), 0x0000 },
	{ CCI_REG16(0x0128), 0x0027 }, { CCI_REG16(0x012a), 0xffff }, { CCI_REG16(0x0120), 0x0044 }, { CCI_REG16(0x0122), 0x0374 },
	{ CCI_REG16(0x012c), 0x001f }, { CCI_REG16(0x012e), 0xffff }, { CCI_REG16(0x0124), 0x003e }, { CCI_REG16(0x0126), 0x0376 },
	{ CCI_REG16(0x0746), 0x0050 }, { CCI_REG16(0x0748), 0x01d5 }, { CCI_REG16(0x074a), 0x022b }, { CCI_REG16(0x074c), 0x03b0 },
	{ CCI_REG16(0x0756), 0x043f }, { CCI_REG16(0x0758), 0x3f1d }, { CCI_REG16(0x0b02), 0xe04d }, { CCI_REG16(0x0b10), 0x6821 },
	{ CCI_REG16(0x0b12), 0x0120 }, { CCI_REG16(0x0b14), 0x0001 }, { CCI_REG16(0x2008), 0x38fd }, { CCI_REG16(0x326e), 0x0000 },
	{ CCI_REG16(0x0900), 0x0320 }, { CCI_REG16(0x0902), 0xc31a }, { CCI_REG16(0x0914), 0xc109 }, { CCI_REG16(0x0916), 0x061a },
	{ CCI_REG16(0x0918), 0x0406 }, { CCI_REG16(0x091a), 0x0a09 }, { CCI_REG16(0x091c), 0x0c07 }, { CCI_REG16(0x091e), 0x0a00 },
	{ CCI_REG16(0x090c), 0x03fc }, { CCI_REG16(0x090e), 0x0028 }, { CCI_REG16(0x0954), 0x0089 }, { CCI_REG16(0x0956), 0x0000 },
	{ CCI_REG16(0x0958), 0xca00 }, { CCI_REG16(0x095a), 0x9240 }, { CCI_REG16(0x0f08), 0x2f04 }, { CCI_REG16(0x0f30), 0x001f },
	{ CCI_REG16(0x0f36), 0x001f }, { CCI_REG16(0x0f04), 0x3a00 }, { CCI_REG16(0x0f32), 0x025a }, { CCI_REG16(0x0f38), 0x0373 },
	{ CCI_REG16(0x0f2a), 0x0024 }, { CCI_REG16(0x006a), 0x0100 }, { CCI_REG16(0x004c), 0x0100 }, { CCI_REG16(0x0044), 0x0001 },
};

static const struct cci_reg_sequence hi846_mode_3264x2448[] = {
	{ CCI_REG16(0x002e), 0x1111 }, { CCI_REG16(0x0032), 0x1111 }, { CCI_REG16(0x0026), 0x0040 }, { CCI_REG16(0x002c), 0x09cf },
	{ CCI_REG16(0x005c), 0x2101 }, { CCI_REG16(0x0006), 0x09de }, { CCI_REG16(0x0008), 0x0ed8 }, { CCI_REG16(0x000c), 0x0022 },
	{ CCI_REG16(0x0a22), 0x0000 }, { CCI_REG16(0x0a24), 0x0000 }, { CCI_REG16(0x0804), 0x0000 }, { CCI_REG16(0x0a12), 0x0cc0 },
	{ CCI_REG16(0x0a14), 0x0990 }, { CCI_REG16(0x0074), 0x09d8 }, { CCI_REG16(0x0a04), 0x014a }, { CCI_REG16(0x0418), 0x0000 },
	{ CCI_REG16(0x0b02), 0xe04d }, { CCI_REG16(0x0b10), 0x6821 }, { CCI_REG16(0x0b12), 0x0120 }, { CCI_REG16(0x0b14), 0x0001 },
	{ CCI_REG16(0x2008), 0x38fd }, { CCI_REG16(0x326e), 0x0000 }, { CCI_REG16(0x0900), 0x0320 }, { CCI_REG16(0x0902), 0xc31a },
	{ CCI_REG16(0x0914), 0xc109 }, { CCI_REG16(0x0916), 0x061a }, { CCI_REG16(0x0918), 0x0406 }, { CCI_REG16(0x091a), 0x0a09 },
	{ CCI_REG16(0x091c), 0x0c07 }, { CCI_REG16(0x091e), 0x0a00 }, { CCI_REG16(0x090c), 0x03fc }, { CCI_REG16(0x090e), 0x0028 },
	{ CCI_REG16(0x0954), 0x0089 }, { CCI_REG16(0x0956), 0x0000 }, { CCI_REG16(0x0958), 0xca00 }, { CCI_REG16(0x095a), 0x9240 },
	{ CCI_REG16(0x0f32), 0x025a }, { CCI_REG16(0x0f38), 0x025a }, { CCI_REG16(0x0f2a), 0x0024 }, { CCI_REG16(0x004c), 0x0100 },
	{ CCI_REG16(0x331a), 0x0001 },
};

static const struct hi846_mode hi846_modes[] = {
	{
		.width = HI846_FULL_WIDTH,
		.height = HI846_FULL_HEIGHT,
		.line_length = HI846_LINE_LENGTH,
		.frame_length = HI846_FRAME_LENGTH,
		.pixel_rate = HI846_PIXEL_RATE_FULL,
		.link_freq_idx = 0,
		.regs = hi846_mode_3264x2448,
		.num_regs = ARRAY_SIZE(hi846_mode_3264x2448),
	},
};

static inline struct hi846 *to_hi846(struct v4l2_subdev *sd)
{
	return container_of(sd, struct hi846, sd);
}

static int hi846_read_chip_id(struct hi846 *sensor, u32 *chip_id)
{
	u64 msb = 0, lsb = 0;
	int ret;

	ret = cci_read(sensor->regmap, HI846_REG_CHIP_ID_MSB, &msb, NULL);
	if (ret)
		return ret;
	ret = cci_read(sensor->regmap, HI846_REG_CHIP_ID_LSB, &lsb, NULL);
	if (ret)
		return ret;
	*chip_id = ((u32)msb << 8) | (u32)lsb;
	return 0;
}

static int hi846_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct hi846 *sensor = container_of(ctrl->handler, struct hi846,
					    ctrl_handler);
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		s64 vts = sensor->cur_mode->height + ctrl->val;
		s64 max_exp = vts - HI846_EXPOSURE_MARGIN;

		__v4l2_ctrl_modify_range(sensor->exposure,
					 HI846_EXPOSURE_MIN,
					 max_exp, 1,
					 min_t(s64, sensor->exposure->val,
					       max_exp));
	}

	if (!pm_runtime_get_if_in_use(sensor->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		cci_write(sensor->regmap, HI846_REG_EXPOSURE_H,
			  (ctrl->val >> 16) & 0xff, &ret);
		cci_write(sensor->regmap, HI846_REG_EXPOSURE_L,
			  ctrl->val & 0xffff, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		cci_write(sensor->regmap, HI846_REG_ANALOG_GAIN,
			  clamp_t(int, ctrl->val / 4 - 16, 0, 0xf0), &ret);
		break;
	case V4L2_CID_VBLANK:
		cci_write(sensor->regmap, HI846_REG_FLL,
			  sensor->cur_mode->height + ctrl->val, &ret);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	pm_runtime_put_autosuspend(sensor->dev);
	return ret;
}

static const struct v4l2_ctrl_ops hi846_ctrl_ops = {
	.s_ctrl = hi846_set_ctrl,
};

static int hi846_init_controls(struct hi846 *sensor)
{
	const struct hi846_mode *mode = sensor->cur_mode;
	struct v4l2_ctrl_handler *hdl = &sensor->ctrl_handler;
	struct v4l2_fwnode_device_properties props;
	int ret;

	v4l2_ctrl_handler_init(hdl, 8);
	sensor->link_freq = v4l2_ctrl_new_int_menu(hdl, &hi846_ctrl_ops,
						 V4L2_CID_LINK_FREQ,
						 ARRAY_SIZE(hi846_link_freqs) - 1,
						 mode->link_freq_idx,
						 hi846_link_freqs);
	if (sensor->link_freq)
		sensor->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	sensor->pixel_rate = v4l2_ctrl_new_std(hdl, &hi846_ctrl_ops,
					     V4L2_CID_PIXEL_RATE,
					     HI846_PIXEL_RATE_FULL,
					     HI846_PIXEL_RATE_FULL, 1,
					     mode->pixel_rate);
	sensor->hblank = v4l2_ctrl_new_std(hdl, &hi846_ctrl_ops,
					 V4L2_CID_HBLANK,
					 mode->line_length - mode->width,
					 mode->line_length - mode->width, 1,
					 mode->line_length - mode->width);
	if (sensor->hblank)
		sensor->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	sensor->vblank = v4l2_ctrl_new_std(hdl, &hi846_ctrl_ops,
					 V4L2_CID_VBLANK,
					 mode->frame_length - mode->height,
					 HI846_FLL_MAX - mode->height, 1,
					 mode->frame_length - mode->height);
	sensor->exposure = v4l2_ctrl_new_std(hdl, &hi846_ctrl_ops,
					   V4L2_CID_EXPOSURE,
					   HI846_EXPOSURE_MIN,
					   mode->frame_length - HI846_EXPOSURE_MARGIN,
					   1, HI846_EXPOSURE_DEFAULT);
	sensor->analogue_gain = v4l2_ctrl_new_std(hdl, &hi846_ctrl_ops,
						V4L2_CID_ANALOGUE_GAIN,
						HI846_ANA_GAIN_MIN,
						HI846_ANA_GAIN_MAX,
						HI846_ANA_GAIN_STEP,
						HI846_ANA_GAIN_DEFAULT);

	if (hdl->error) {
		ret = hdl->error;
		goto err_free;
	}

	ret = v4l2_fwnode_device_parse(sensor->dev, &props);
	if (ret)
		goto err_free;

	ret = v4l2_ctrl_new_fwnode_properties(hdl, &hi846_ctrl_ops, &props);
	if (ret)
		goto err_free;

	sensor->sd.ctrl_handler = hdl;
	return 0;

err_free:
	v4l2_ctrl_handler_free(hdl);
	return ret;
}

static int hi846_start_streaming(struct hi846 *sensor)
{
	int ret = 0;

	if (!sensor->initialized) {
		cci_multi_reg_write(sensor->regmap, hi846_init_regs,
				    ARRAY_SIZE(hi846_init_regs), &ret);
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

	ret = cci_write(sensor->regmap, HI846_REG_MODE_SELECT,
			HI846_MODE_STREAMING, NULL);
	if (ret)
		return ret;

	usleep_range(1000, 2000);
	sensor->streaming = true;
	return 0;
}

static int hi846_stop_streaming(struct hi846 *sensor)
{
	int ret;

	ret = cci_write(sensor->regmap, HI846_REG_MODE_SELECT,
			HI846_MODE_STANDBY, NULL);
	sensor->streaming = false;
	return ret;
}

static int hi846_set_stream(struct v4l2_subdev *sd, int enable)
{
	struct hi846 *sensor = to_hi846(sd);
	int ret = 0;

	if (enable) {
		ret = pm_runtime_resume_and_get(sensor->dev);
		if (ret < 0)
			return ret;
		ret = hi846_start_streaming(sensor);
		if (ret) {
			pm_runtime_put_autosuspend(sensor->dev);
			return ret;
		}
	} else {
		ret = hi846_stop_streaming(sensor);
		pm_runtime_mark_last_busy(sensor->dev);
		pm_runtime_put_autosuspend(sensor->dev);
	}

	return ret;
}

static int hi846_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct hi846 *sensor = to_hi846(sd);
	int ret;

	gpiod_set_value_cansleep(sensor->reset, 1);
	usleep_range(1000, 2000);

	ret = regulator_bulk_enable(ARRAY_SIZE(hi846_supplies),
				    sensor->supplies);
	if (ret)
		return ret;
	usleep_range(1000, 2000);

	ret = clk_prepare_enable(sensor->xclk);
	if (ret) {
		regulator_bulk_disable(ARRAY_SIZE(hi846_supplies),
				       sensor->supplies);
		return ret;
	}
	msleep(5);

	gpiod_set_value_cansleep(sensor->reset, 0);
	msleep(5);
	return 0;
}

static int hi846_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct hi846 *sensor = to_hi846(sd);

	sensor->initialized = false;
	sensor->streaming = false;
	gpiod_set_value_cansleep(sensor->reset, 1);
	clk_disable_unprepare(sensor->xclk);
	regulator_bulk_disable(ARRAY_SIZE(hi846_supplies), sensor->supplies);
	return 0;
}

static DEFINE_RUNTIME_DEV_PM_OPS(hi846_pm_ops, hi846_power_off,
				 hi846_power_on, NULL);

static int hi846_enum_mbus_code(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *sd_state,
				struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index > 0)
		return -EINVAL;
	code->code = HI846_MBUS_CODE;
	return 0;
}

static int hi846_enum_frame_size(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *sd_state,
				 struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index >= ARRAY_SIZE(hi846_modes) ||
	    fse->code != HI846_MBUS_CODE)
		return -EINVAL;
	fse->min_width = hi846_modes[fse->index].width;
	fse->max_width = fse->min_width;
	fse->min_height = hi846_modes[fse->index].height;
	fse->max_height = fse->min_height;
	return 0;
}

static int hi846_set_pad_format(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *sd_state,
				struct v4l2_subdev_format *fmt)
{
	struct hi846 *sensor = to_hi846(sd);
	const struct hi846_mode *mode;
	struct v4l2_mbus_framefmt *framefmt;

	if (fmt->pad != 0)
		return -EINVAL;

	mode = v4l2_find_nearest_size(hi846_modes,
				      ARRAY_SIZE(hi846_modes),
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
					       HI846_FLL_MAX - mode->height,
					       1, vblank_min);
		if (ret)
			return ret;
		ret = __v4l2_ctrl_s_ctrl(sensor->vblank, vblank_min);
		if (ret)
			return ret;
		ret = __v4l2_ctrl_s_ctrl_int64(sensor->pixel_rate,
					       mode->pixel_rate);
		if (ret)
			return ret;
		ret = __v4l2_ctrl_s_ctrl(sensor->link_freq,
					 mode->link_freq_idx);
		if (ret)
			return ret;
	}

	fmt->format.width = mode->width;
	fmt->format.height = mode->height;
	fmt->format.code = HI846_MBUS_CODE;
	fmt->format.field = V4L2_FIELD_NONE;
	framefmt = v4l2_subdev_state_get_format(sd_state, 0);
	*framefmt = fmt->format;
	return 0;
}

static int hi846_entity_init_state(struct v4l2_subdev *sd,
				   struct v4l2_subdev_state *sd_state)
{
	struct v4l2_subdev_format fmt = { };

	fmt.which = sd_state ? V4L2_SUBDEV_FORMAT_TRY :
			       V4L2_SUBDEV_FORMAT_ACTIVE;
	fmt.format.code = HI846_MBUS_CODE;
	fmt.format.width = HI846_FULL_WIDTH;
	fmt.format.height = HI846_FULL_HEIGHT;
	return hi846_set_pad_format(sd, sd_state, &fmt);
}

static int hi846_get_selection(struct v4l2_subdev *sd,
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
		sel->r = (struct v4l2_rect) { 0, 0, HI846_FULL_WIDTH, HI846_FULL_HEIGHT };
		return 0;
	default:
		return -EINVAL;
	}
}

static const struct v4l2_subdev_pad_ops hi846_pad_ops = {
	.enum_mbus_code = hi846_enum_mbus_code,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = hi846_set_pad_format,
	.get_selection = hi846_get_selection,
	.enum_frame_size = hi846_enum_frame_size,
};

static const struct v4l2_subdev_video_ops hi846_video_ops = {
	.s_stream = hi846_set_stream,
};

static const struct v4l2_subdev_ops hi846_subdev_ops = {
	.pad = &hi846_pad_ops,
	.video = &hi846_video_ops,
};

static const struct v4l2_subdev_internal_ops hi846_internal_ops = {
	.init_state = hi846_entity_init_state,
};

static int hi846_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct hi846 *sensor;
	u32 chip_id = 0;
	int ret;

	sensor = devm_kzalloc(dev, sizeof(*sensor), GFP_KERNEL);
	if (!sensor)
		return -ENOMEM;
	sensor->client = client;
	sensor->dev = dev;
	sensor->cur_mode = &hi846_modes[0];

	sensor->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(sensor->regmap))
		return dev_err_probe(dev, PTR_ERR(sensor->regmap),
				     "failed to init i2c regmap\n");

	sensor->xclk = devm_clk_get(dev, NULL);
	if (IS_ERR(sensor->xclk))
		return dev_err_probe(dev, PTR_ERR(sensor->xclk),
				     "failed to get clock\n");

	memcpy(sensor->supplies, hi846_supplies, sizeof(hi846_supplies));
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(hi846_supplies),
				      sensor->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get regulators\n");

	sensor->reset = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(sensor->reset))
		return dev_err_probe(dev, PTR_ERR(sensor->reset),
				     "failed to get reset gpio\n");

	v4l2_i2c_subdev_init(&sensor->sd, client, &hi846_subdev_ops);
	sensor->sd.internal_ops = &hi846_internal_ops;
	sensor->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE |
			    V4L2_SUBDEV_FL_HAS_EVENTS;
	sensor->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	sensor->pad.flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&sensor->sd.entity, 1, &sensor->pad);
	if (ret)
		return ret;

	ret = hi846_power_on(dev);
	if (ret) {
		media_entity_cleanup(&sensor->sd.entity);
		return dev_err_probe(dev, ret, "power on failed\n");
	}

	ret = hi846_read_chip_id(sensor, &chip_id);
	if (ret) {
		dev_err(dev, "failed to read chip id: %d\n", ret);
		goto err_power;
	}
	if (chip_id != HI846_CHIP_ID) {
		dev_err(dev, "chip id mismatch: 0x%04x != 0x%04x\n",
			chip_id, HI846_CHIP_ID);
		ret = -ENXIO;
		goto err_power;
	}
	dev_info(dev, "HI846 chip id 0x%04x detected\n", chip_id);

	ret = hi846_init_controls(sensor);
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
	pm_runtime_set_autosuspend_delay(dev, 2000);
	pm_runtime_use_autosuspend(dev);

	ret = v4l2_async_register_subdev_sensor(&sensor->sd);
	if (ret)
		goto err_pm;

	pm_runtime_idle(dev);

	dev_info(dev, "HI846 %dx%d sensor registered\n",
		 HI846_FULL_WIDTH, HI846_FULL_HEIGHT);
	return 0;

err_pm:
	pm_runtime_disable(dev);
err_ctrl:
	v4l2_ctrl_handler_free(&sensor->ctrl_handler);
err_power:
	hi846_power_off(dev);
	media_entity_cleanup(&sensor->sd.entity);
	return ret;
}

static void hi846_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct hi846 *sensor = to_hi846(sd);

	v4l2_async_unregister_subdev(sd);
	pm_runtime_disable(sensor->dev);
	if (!pm_runtime_status_suspended(sensor->dev))
		hi846_power_off(sensor->dev);
	pm_runtime_set_suspended(sensor->dev);
	v4l2_ctrl_handler_free(&sensor->ctrl_handler);
	media_entity_cleanup(&sd->entity);
}

static const struct of_device_id hi846_of_match[] = {
	{ .compatible = "hynix,hi846-24m" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, hi846_of_match);

static const struct i2c_device_id hi846_id[] = {
	{ "hi846", 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, hi846_id);

static struct i2c_driver hi846_i2c_driver = {
	.driver = {
		.name = "hi846",
		.pm = pm_sleep_ptr(&hi846_pm_ops),
		.of_match_table = hi846_of_match,
	},
	.probe = hi846_probe,
	.remove = hi846_remove,
	.id_table = hi846_id,
};

module_i2c_driver(hi846_i2c_driver);

MODULE_DESCRIPTION("SK Hynix HI846 (24 MHz) MIPI CSI-2 sensor driver");
MODULE_LICENSE("GPL");
