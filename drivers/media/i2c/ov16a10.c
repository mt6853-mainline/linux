// SPDX-License-Identifier: GPL-2.0-only
/*
 * OmniVision OV16A10 16 MP MIPI CSI-2 sensor driver.
 *
 * PECM30 main (rear) camera.  4608x2992 and 4608x3456 modes
 * (vendor "slim_video" and "capture", 4-lane MIPI), software
 * exposure / analogue gain through V4L2 controls.
 *
 * The register tables are taken from the OPPO vendor driver
 * (imgsensor/.../ov16a10_mipi_raw/ov16a10mipiraw_Sensor.c):
 * addr_data_pair_init_ov16a10 and addr_data_pair_slim_video_setting_ov16a10.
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

#define OV16A10_REG_MODE_SELECT		CCI_REG8(0x0100)
#define OV16A10_MODE_STANDBY		0x00
#define OV16A10_MODE_STREAMING		0x01

#define OV16A10_REG_CHIP_ID		CCI_REG24(0x300a)
#define OV16A10_CHIP_ID			0x561641

/* Exposure: 0x3500[22:16], 0x3501[15:8], 0x3502[7:1] in lines. */
#define OV16A10_REG_EXPOSURE		CCI_REG24(0x3500)
#define OV16A10_EXPOSURE_MIN		8
#define OV16A10_EXPOSURE_MARGIN		8
#define OV16A10_EXPOSURE_DEFAULT	0x0f48

/* Analogue gain: 0x3508/0x3509, 0x100 = 1x (up to 15x = 0xf00). */
#define OV16A10_REG_ANALOG_GAIN		CCI_REG16(0x3508)
#define OV16A10_REG_DIG_GAIN_H		CCI_REG8(0x350a)
#define OV16A10_REG_DIG_GAIN_M		CCI_REG8(0x350b)
#define OV16A10_REG_DIG_GAIN_L		CCI_REG8(0x350c)
#define OV16A10_ANA_GAIN_MIN		0x100
#define OV16A10_ANA_GAIN_MAX		0xf00
#define OV16A10_ANA_GAIN_DEFAULT	0x100

/* Frame length (VTS) */
#define OV16A10_REG_VTS			CCI_REG16(0x380e)
#define OV16A10_VTS_MAX			0x7ffe

/*
 * Horizontal blanking.  The vendor driver uses a 850-cycle line length for
 * this mode, which is smaller than the 4608-pixel output width, so the
 * register value can't be expressed as a V4L2 HBLANK.  Expose a fixed
 * zero hblank so the V4L2 control is present (libcamera requires it).
 */
#define OV16A10_HBLANK			0

#define OV16A10_WIDTH			4608
#define OV16A10_HEIGHT			2992
#define OV16A10_FULL_HEIGHT		3456
#define OV16A10_BIN_HEIGHT		(OV16A10_FULL_HEIGHT / 2)
#define OV16A10_REG_HEIGHT		CCI_REG16(0x380a)
#define OV16A10_PREVIEW_VTS		3920
#define OV16A10_STILL_VTS		(2 * OV16A10_PREVIEW_VTS)

static const struct v4l2_area ov16a10_sizes[] = {
	{ OV16A10_WIDTH, OV16A10_HEIGHT },
	{ OV16A10_WIDTH, OV16A10_FULL_HEIGHT },
	{ OV16A10_WIDTH / 2, OV16A10_BIN_HEIGHT },
};

struct ov16a10 {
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

	struct regmap *regmap;
	struct device *dev;
	struct clk *xclk;
	struct regulator_bulk_data supplies[3];
	struct gpio_desc *reset;
	unsigned int height;
	bool initialized;
	bool streaming;
};

static const struct regulator_bulk_data ov16a10_supplies[] = {
	{ .supply = "avdd" },
	{ .supply = "dvdd" },
	{ .supply = "dovdd" },
};

/* vendor addr_data_pair_init_ov16a10 (641 entries) */
static const struct cci_reg_sequence ov16a10_init_regs[] = {
	{ CCI_REG8(0x0103), 0x01 },
	{ CCI_REG8(0x0102), 0x01 },
	{ CCI_REG8(0x0301), 0x48 },
	{ CCI_REG8(0x0302), 0x31 },
	{ CCI_REG8(0x0303), 0x04 },
	{ CCI_REG8(0x0305), 0xc2 },
	{ CCI_REG8(0x0306), 0x00 },
	{ CCI_REG8(0x0320), 0x02 },
	{ CCI_REG8(0x0323), 0x04 },
	{ CCI_REG8(0x0326), 0xd8 },
	{ CCI_REG8(0x0327), 0x0b },
	{ CCI_REG8(0x0329), 0x01 },
	{ CCI_REG8(0x0343), 0x04 },
	{ CCI_REG8(0x0344), 0x01 },
	{ CCI_REG8(0x0345), 0x2c },
	{ CCI_REG8(0x0346), 0xc0 },
	{ CCI_REG8(0x034a), 0x07 },
	{ CCI_REG8(0x300e), 0x22 },
	{ CCI_REG8(0x3012), 0x41 },
	{ CCI_REG8(0x3016), 0xd2 },
	{ CCI_REG8(0x3018), 0x70 },
	{ CCI_REG8(0x301e), 0x98 },
	{ CCI_REG8(0x3025), 0x03 },
	{ CCI_REG8(0x3026), 0x10 },
	{ CCI_REG8(0x3027), 0x08 },
	{ CCI_REG8(0x3102), 0x00 },
	{ CCI_REG8(0x3400), 0x04 },
	{ CCI_REG8(0x3406), 0x04 },
	{ CCI_REG8(0x3408), 0x04 },
	{ CCI_REG8(0x3421), 0x09 },
	{ CCI_REG8(0x3422), 0x20 },
	{ CCI_REG8(0x3423), 0x15 },
	{ CCI_REG8(0x3424), 0x40 },
	{ CCI_REG8(0x3425), 0x14 },
	{ CCI_REG8(0x3426), 0x04 },
	{ CCI_REG8(0x3504), 0x08 },
	{ CCI_REG8(0x3508), 0x01 },
	{ CCI_REG8(0x3509), 0x00 },
	{ CCI_REG8(0x350a), 0x01 },
	{ CCI_REG8(0x350b), 0x00 },
	{ CCI_REG8(0x350c), 0x00 },
	{ CCI_REG8(0x3548), 0x01 },
	{ CCI_REG8(0x3549), 0x00 },
	{ CCI_REG8(0x354a), 0x01 },
	{ CCI_REG8(0x354b), 0x00 },
	{ CCI_REG8(0x354c), 0x00 },
	{ CCI_REG8(0x3600), 0xff },
	{ CCI_REG8(0x3602), 0x42 },
	{ CCI_REG8(0x3603), 0x7b },
	{ CCI_REG8(0x3608), 0x9b },
	{ CCI_REG8(0x360a), 0x69 },
	{ CCI_REG8(0x360b), 0x53 },
	{ CCI_REG8(0x3618), 0xc0 },
	{ CCI_REG8(0x361a), 0x8b },
	{ CCI_REG8(0x361d), 0x20 },
	{ CCI_REG8(0x361e), 0x10 },
	{ CCI_REG8(0x361f), 0x01 },
	{ CCI_REG8(0x3620), 0x89 },
	{ CCI_REG8(0x3624), 0x8f },
	{ CCI_REG8(0x3629), 0x09 },
	{ CCI_REG8(0x362e), 0x50 },
	{ CCI_REG8(0x3631), 0xe2 },
	{ CCI_REG8(0x3632), 0xe2 },
	{ CCI_REG8(0x3634), 0x10 },
	{ CCI_REG8(0x3635), 0x10 },
	{ CCI_REG8(0x3636), 0x10 },
	{ CCI_REG8(0x3639), 0xa6 },
	{ CCI_REG8(0x363a), 0xaa },
	{ CCI_REG8(0x363b), 0x0c },
	{ CCI_REG8(0x363c), 0x16 },
	{ CCI_REG8(0x363d), 0x29 },
	{ CCI_REG8(0x363e), 0x4f },
	{ CCI_REG8(0x3642), 0xa8 },
	{ CCI_REG8(0x3652), 0x00 },
	{ CCI_REG8(0x3653), 0x00 },
	{ CCI_REG8(0x3654), 0x8a },
	{ CCI_REG8(0x3656), 0x0c },
	{ CCI_REG8(0x3657), 0x8e },
	{ CCI_REG8(0x3660), 0x80 },
	{ CCI_REG8(0x3663), 0x00 },
	{ CCI_REG8(0x3664), 0x00 },
	{ CCI_REG8(0x3668), 0x05 },
	{ CCI_REG8(0x3669), 0x05 },
	{ CCI_REG8(0x370d), 0x10 },
	{ CCI_REG8(0x370e), 0x05 },
	{ CCI_REG8(0x370f), 0x10 },
	{ CCI_REG8(0x3711), 0x01 },
	{ CCI_REG8(0x3712), 0x09 },
	{ CCI_REG8(0x3713), 0x40 },
	{ CCI_REG8(0x3714), 0xe4 },
	{ CCI_REG8(0x3716), 0x04 },
	{ CCI_REG8(0x3717), 0x01 },
	{ CCI_REG8(0x3718), 0x02 },
	{ CCI_REG8(0x3719), 0x01 },
	{ CCI_REG8(0x371a), 0x02 },
	{ CCI_REG8(0x371b), 0x02 },
	{ CCI_REG8(0x371c), 0x01 },
	{ CCI_REG8(0x371d), 0x02 },
	{ CCI_REG8(0x371e), 0x12 },
	{ CCI_REG8(0x371f), 0x02 },
	{ CCI_REG8(0x3720), 0x14 },
	{ CCI_REG8(0x3721), 0x12 },
	{ CCI_REG8(0x3722), 0x44 },
	{ CCI_REG8(0x3723), 0x60 },
	{ CCI_REG8(0x372f), 0x34 },
	{ CCI_REG8(0x3726), 0x21 },
	{ CCI_REG8(0x37d0), 0x02 },
	{ CCI_REG8(0x37d1), 0x10 },
	{ CCI_REG8(0x37db), 0x08 },
	{ CCI_REG8(0x3808), 0x12 },
	{ CCI_REG8(0x3809), 0x30 },
	{ CCI_REG8(0x380a), 0x0d },
	{ CCI_REG8(0x380b), 0xa8 },
	{ CCI_REG8(0x380c), 0x03 },
	{ CCI_REG8(0x380d), 0x52 },
	{ CCI_REG8(0x380e), 0x0f },
	{ CCI_REG8(0x380f), 0x50 },
	{ CCI_REG8(0x3814), 0x11 },
	{ CCI_REG8(0x3815), 0x11 },
	{ CCI_REG8(0x3820), 0x00 },
	{ CCI_REG8(0x3821), 0x06 },
	{ CCI_REG8(0x3822), 0x00 },
	{ CCI_REG8(0x3823), 0x00 },
	{ CCI_REG8(0x3837), 0x10 },
	{ CCI_REG8(0x383c), 0x22 },
	{ CCI_REG8(0x383d), 0xff },
	{ CCI_REG8(0x383e), 0x0d },
	{ CCI_REG8(0x383f), 0x33 },
	{ CCI_REG8(0x3857), 0x01 },
	{ CCI_REG8(0x388f), 0x00 },
	{ CCI_REG8(0x3890), 0x00 },
	{ CCI_REG8(0x3891), 0x00 },
	{ CCI_REG8(0x3d81), 0x10 },
	{ CCI_REG8(0x3d83), 0x0c },
	{ CCI_REG8(0x3d84), 0x00 },
	{ CCI_REG8(0x3d85), 0x1b },
	{ CCI_REG8(0x3d88), 0x00 },
	{ CCI_REG8(0x3d89), 0x00 },
	{ CCI_REG8(0x3d8a), 0x00 },
	{ CCI_REG8(0x3d8b), 0x01 },
	{ CCI_REG8(0x3d8c), 0x77 },
	{ CCI_REG8(0x3d8d), 0xa0 },
	{ CCI_REG8(0x3f00), 0x02 },
	{ CCI_REG8(0x3f0c), 0x07 },
	{ CCI_REG8(0x3f0d), 0x2f },
	{ CCI_REG8(0x4012), 0x0d },
	{ CCI_REG8(0x4015), 0x04 },
	{ CCI_REG8(0x4016), 0x1b },
	{ CCI_REG8(0x4017), 0x04 },
	{ CCI_REG8(0x4018), 0x0b },
	{ CCI_REG8(0x401b), 0x10 },
	{ CCI_REG8(0x401e), 0x01 },
	{ CCI_REG8(0x401f), 0x38 },
	{ CCI_REG8(0x4500), 0x20 },
	{ CCI_REG8(0x4501), 0x31 },
	{ CCI_REG8(0x4502), 0xb4 },
	{ CCI_REG8(0x4586), 0x00 },
	{ CCI_REG8(0x4588), 0x02 },
	{ CCI_REG8(0x4640), 0x00 },
	{ CCI_REG8(0x4641), 0x28 },
	{ CCI_REG8(0x4643), 0x08 },
	{ CCI_REG8(0x4645), 0x04 },
	{ CCI_REG8(0x4806), 0x40 },
	{ CCI_REG8(0x480e), 0x00 },
	{ CCI_REG8(0x4815), 0x2b },
	{ CCI_REG8(0x481b), 0x3c },
	{ CCI_REG8(0x481f), 0x2d },
	{ CCI_REG8(0x4833), 0x18 },
	{ CCI_REG8(0x4837), 0x08 },
	{ CCI_REG8(0x484b), 0x07 },
	{ CCI_REG8(0x4850), 0x41 },
	{ CCI_REG8(0x4860), 0x00 },
	{ CCI_REG8(0x4861), 0xec },
	{ CCI_REG8(0x4864), 0x00 },
	{ CCI_REG8(0x4883), 0x00 },
	{ CCI_REG8(0x4888), 0x10 },
	{ CCI_REG8(0x4a00), 0x10 },
	{ CCI_REG8(0x4e00), 0x00 },
	{ CCI_REG8(0x4e01), 0x04 },
	{ CCI_REG8(0x4e02), 0x01 },
	{ CCI_REG8(0x4e03), 0x00 },
	{ CCI_REG8(0x4e04), 0x08 },
	{ CCI_REG8(0x4e05), 0x04 },
	{ CCI_REG8(0x4e06), 0x00 },
	{ CCI_REG8(0x4e07), 0x13 },
	{ CCI_REG8(0x4e08), 0x01 },
	{ CCI_REG8(0x4e09), 0x00 },
	{ CCI_REG8(0x4e0a), 0x15 },
	{ CCI_REG8(0x4e0b), 0x0e },
	{ CCI_REG8(0x4e0c), 0x00 },
	{ CCI_REG8(0x4e0d), 0x17 },
	{ CCI_REG8(0x4e0e), 0x07 },
	{ CCI_REG8(0x4e0f), 0x00 },
	{ CCI_REG8(0x4e10), 0x19 },
	{ CCI_REG8(0x4e11), 0x06 },
	{ CCI_REG8(0x4e12), 0x00 },
	{ CCI_REG8(0x4e13), 0x1b },
	{ CCI_REG8(0x4e14), 0x08 },
	{ CCI_REG8(0x4e15), 0x00 },
	{ CCI_REG8(0x4e16), 0x1f },
	{ CCI_REG8(0x4e17), 0x08 },
	{ CCI_REG8(0x4e18), 0x00 },
	{ CCI_REG8(0x4e19), 0x21 },
	{ CCI_REG8(0x4e1a), 0x0e },
	{ CCI_REG8(0x4e1b), 0x00 },
	{ CCI_REG8(0x4e1c), 0x2d },
	{ CCI_REG8(0x4e1d), 0x30 },
	{ CCI_REG8(0x4e1e), 0x00 },
	{ CCI_REG8(0x4e1f), 0x6a },
	{ CCI_REG8(0x4e20), 0x05 },
	{ CCI_REG8(0x4e21), 0x00 },
	{ CCI_REG8(0x4e22), 0x6c },
	{ CCI_REG8(0x4e23), 0x05 },
	{ CCI_REG8(0x4e24), 0x00 },
	{ CCI_REG8(0x4e25), 0x6e },
	{ CCI_REG8(0x4e26), 0x39 },
	{ CCI_REG8(0x4e27), 0x00 },
	{ CCI_REG8(0x4e28), 0x7a },
	{ CCI_REG8(0x4e29), 0x6d },
	{ CCI_REG8(0x4e2a), 0x00 },
	{ CCI_REG8(0x4e2b), 0x00 },
	{ CCI_REG8(0x4e2c), 0x00 },
	{ CCI_REG8(0x4e2d), 0x00 },
	{ CCI_REG8(0x4e2e), 0x00 },
	{ CCI_REG8(0x4e2f), 0x00 },
	{ CCI_REG8(0x4e30), 0x00 },
	{ CCI_REG8(0x4e31), 0x00 },
	{ CCI_REG8(0x4e32), 0x00 },
	{ CCI_REG8(0x4e33), 0x00 },
	{ CCI_REG8(0x4e34), 0x00 },
	{ CCI_REG8(0x4e35), 0x00 },
	{ CCI_REG8(0x4e36), 0x00 },
	{ CCI_REG8(0x4e37), 0x00 },
	{ CCI_REG8(0x4e38), 0x00 },
	{ CCI_REG8(0x4e39), 0x00 },
	{ CCI_REG8(0x4e3a), 0x00 },
	{ CCI_REG8(0x4e3b), 0x00 },
	{ CCI_REG8(0x4e3c), 0x00 },
	{ CCI_REG8(0x4e3d), 0x00 },
	{ CCI_REG8(0x4e3e), 0x00 },
	{ CCI_REG8(0x4e3f), 0x00 },
	{ CCI_REG8(0x4e40), 0x00 },
	{ CCI_REG8(0x4e41), 0x00 },
	{ CCI_REG8(0x4e42), 0x00 },
	{ CCI_REG8(0x4e43), 0x00 },
	{ CCI_REG8(0x4e44), 0x00 },
	{ CCI_REG8(0x4e45), 0x00 },
	{ CCI_REG8(0x4e46), 0x00 },
	{ CCI_REG8(0x4e47), 0x00 },
	{ CCI_REG8(0x4e48), 0x00 },
	{ CCI_REG8(0x4e49), 0x00 },
	{ CCI_REG8(0x4e4a), 0x00 },
	{ CCI_REG8(0x4e4b), 0x00 },
	{ CCI_REG8(0x4e4c), 0x00 },
	{ CCI_REG8(0x4e4d), 0x00 },
	{ CCI_REG8(0x4e4e), 0x00 },
	{ CCI_REG8(0x4e4f), 0x00 },
	{ CCI_REG8(0x4e50), 0x00 },
	{ CCI_REG8(0x4e51), 0x00 },
	{ CCI_REG8(0x4e52), 0x00 },
	{ CCI_REG8(0x4e53), 0x00 },
	{ CCI_REG8(0x4e54), 0x00 },
	{ CCI_REG8(0x4e55), 0x00 },
	{ CCI_REG8(0x4e56), 0x00 },
	{ CCI_REG8(0x4e57), 0x00 },
	{ CCI_REG8(0x4e58), 0x00 },
	{ CCI_REG8(0x4e59), 0x00 },
	{ CCI_REG8(0x4e5a), 0x00 },
	{ CCI_REG8(0x4e5b), 0x00 },
	{ CCI_REG8(0x4e5c), 0x00 },
	{ CCI_REG8(0x4e5d), 0x00 },
	{ CCI_REG8(0x4e5e), 0x00 },
	{ CCI_REG8(0x4e5f), 0x00 },
	{ CCI_REG8(0x4e60), 0x00 },
	{ CCI_REG8(0x4e61), 0x00 },
	{ CCI_REG8(0x4e62), 0x00 },
	{ CCI_REG8(0x4e63), 0x00 },
	{ CCI_REG8(0x4e64), 0x00 },
	{ CCI_REG8(0x4e65), 0x00 },
	{ CCI_REG8(0x4e66), 0x00 },
	{ CCI_REG8(0x4e67), 0x00 },
	{ CCI_REG8(0x4e68), 0x00 },
	{ CCI_REG8(0x4e69), 0x00 },
	{ CCI_REG8(0x4e6a), 0x00 },
	{ CCI_REG8(0x4e6b), 0x00 },
	{ CCI_REG8(0x4e6c), 0x00 },
	{ CCI_REG8(0x4e6d), 0x00 },
	{ CCI_REG8(0x4e6e), 0x00 },
	{ CCI_REG8(0x4e6f), 0x00 },
	{ CCI_REG8(0x4e70), 0x00 },
	{ CCI_REG8(0x4e71), 0x00 },
	{ CCI_REG8(0x4e72), 0x00 },
	{ CCI_REG8(0x4e73), 0x00 },
	{ CCI_REG8(0x4e74), 0x00 },
	{ CCI_REG8(0x4e75), 0x00 },
	{ CCI_REG8(0x4e76), 0x00 },
	{ CCI_REG8(0x4e77), 0x00 },
	{ CCI_REG8(0x4e78), 0x1c },
	{ CCI_REG8(0x4e79), 0x1e },
	{ CCI_REG8(0x4e7a), 0x00 },
	{ CCI_REG8(0x4e7b), 0x00 },
	{ CCI_REG8(0x4e7c), 0x2c },
	{ CCI_REG8(0x4e7d), 0x2f },
	{ CCI_REG8(0x4e7e), 0x79 },
	{ CCI_REG8(0x4e7f), 0x7b },
	{ CCI_REG8(0x4e80), 0x0a },
	{ CCI_REG8(0x4e81), 0x31 },
	{ CCI_REG8(0x4e82), 0x66 },
	{ CCI_REG8(0x4e83), 0x81 },
	{ CCI_REG8(0x4e84), 0x03 },
	{ CCI_REG8(0x4e85), 0x40 },
	{ CCI_REG8(0x4e86), 0x02 },
	{ CCI_REG8(0x4e87), 0x09 },
	{ CCI_REG8(0x4e88), 0x43 },
	{ CCI_REG8(0x4e89), 0x53 },
	{ CCI_REG8(0x4e8a), 0x32 },
	{ CCI_REG8(0x4e8b), 0x67 },
	{ CCI_REG8(0x4e8c), 0x05 },
	{ CCI_REG8(0x4e8d), 0x83 },
	{ CCI_REG8(0x4e8e), 0x00 },
	{ CCI_REG8(0x4e8f), 0x00 },
	{ CCI_REG8(0x4e90), 0x00 },
	{ CCI_REG8(0x4e91), 0x00 },
	{ CCI_REG8(0x4e92), 0x00 },
	{ CCI_REG8(0x4e93), 0x00 },
	{ CCI_REG8(0x4e94), 0x00 },
	{ CCI_REG8(0x4e95), 0x00 },
	{ CCI_REG8(0x4e96), 0x00 },
	{ CCI_REG8(0x4e97), 0x00 },
	{ CCI_REG8(0x4e98), 0x00 },
	{ CCI_REG8(0x4e99), 0x00 },
	{ CCI_REG8(0x4e9a), 0x00 },
	{ CCI_REG8(0x4e9b), 0x00 },
	{ CCI_REG8(0x4e9c), 0x00 },
	{ CCI_REG8(0x4e9d), 0x00 },
	{ CCI_REG8(0x4e9e), 0x00 },
	{ CCI_REG8(0x4e9f), 0x00 },
	{ CCI_REG8(0x4ea0), 0x00 },
	{ CCI_REG8(0x4ea1), 0x00 },
	{ CCI_REG8(0x4ea2), 0x00 },
	{ CCI_REG8(0x4ea3), 0x00 },
	{ CCI_REG8(0x4ea4), 0x00 },
	{ CCI_REG8(0x4ea5), 0x00 },
	{ CCI_REG8(0x4ea6), 0x1e },
	{ CCI_REG8(0x4ea7), 0x20 },
	{ CCI_REG8(0x4ea8), 0x32 },
	{ CCI_REG8(0x4ea9), 0x6d },
	{ CCI_REG8(0x4eaa), 0x18 },
	{ CCI_REG8(0x4eab), 0x7f },
	{ CCI_REG8(0x4eac), 0x00 },
	{ CCI_REG8(0x4ead), 0x00 },
	{ CCI_REG8(0x4eae), 0x7c },
	{ CCI_REG8(0x4eaf), 0x07 },
	{ CCI_REG8(0x4eb0), 0x7c },
	{ CCI_REG8(0x4eb1), 0x07 },
	{ CCI_REG8(0x4eb2), 0x07 },
	{ CCI_REG8(0x4eb3), 0x1c },
	{ CCI_REG8(0x4eb4), 0x07 },
	{ CCI_REG8(0x4eb5), 0x1c },
	{ CCI_REG8(0x4eb6), 0x07 },
	{ CCI_REG8(0x4eb7), 0x1c },
	{ CCI_REG8(0x4eb8), 0x07 },
	{ CCI_REG8(0x4eb9), 0x1c },
	{ CCI_REG8(0x4eba), 0x07 },
	{ CCI_REG8(0x4ebb), 0x14 },
	{ CCI_REG8(0x4ebc), 0x07 },
	{ CCI_REG8(0x4ebd), 0x1c },
	{ CCI_REG8(0x4ebe), 0x07 },
	{ CCI_REG8(0x4ebf), 0x1c },
	{ CCI_REG8(0x4ec0), 0x07 },
	{ CCI_REG8(0x4ec1), 0x1c },
	{ CCI_REG8(0x4ec2), 0x07 },
	{ CCI_REG8(0x4ec3), 0x1c },
	{ CCI_REG8(0x4ec4), 0x2c },
	{ CCI_REG8(0x4ec5), 0x2f },
	{ CCI_REG8(0x4ec6), 0x79 },
	{ CCI_REG8(0x4ec7), 0x7b },
	{ CCI_REG8(0x4ec8), 0x7c },
	{ CCI_REG8(0x4ec9), 0x07 },
	{ CCI_REG8(0x4eca), 0x7c },
	{ CCI_REG8(0x4ecb), 0x07 },
	{ CCI_REG8(0x4ecc), 0x00 },
	{ CCI_REG8(0x4ecd), 0x00 },
	{ CCI_REG8(0x4ece), 0x07 },
	{ CCI_REG8(0x4ecf), 0x31 },
	{ CCI_REG8(0x4ed0), 0x69 },
	{ CCI_REG8(0x4ed1), 0x7f },
	{ CCI_REG8(0x4ed2), 0x67 },
	{ CCI_REG8(0x4ed3), 0x00 },
	{ CCI_REG8(0x4ed4), 0x00 },
	{ CCI_REG8(0x4ed5), 0x00 },
	{ CCI_REG8(0x4ed6), 0x7c },
	{ CCI_REG8(0x4ed7), 0x07 },
	{ CCI_REG8(0x4ed8), 0x7c },
	{ CCI_REG8(0x4ed9), 0x07 },
	{ CCI_REG8(0x4eda), 0x33 },
	{ CCI_REG8(0x4edb), 0x7f },
	{ CCI_REG8(0x4edc), 0x00 },
	{ CCI_REG8(0x4edd), 0x16 },
	{ CCI_REG8(0x4ede), 0x00 },
	{ CCI_REG8(0x4edf), 0x00 },
	{ CCI_REG8(0x4ee0), 0x32 },
	{ CCI_REG8(0x4ee1), 0x70 },
	{ CCI_REG8(0x4ee2), 0x01 },
	{ CCI_REG8(0x4ee3), 0x30 },
	{ CCI_REG8(0x4ee4), 0x22 },
	{ CCI_REG8(0x4ee5), 0x28 },
	{ CCI_REG8(0x4ee6), 0x6f },
	{ CCI_REG8(0x4ee7), 0x75 },
	{ CCI_REG8(0x4ee8), 0x00 },
	{ CCI_REG8(0x4ee9), 0x00 },
	{ CCI_REG8(0x4eea), 0x30 },
	{ CCI_REG8(0x4eeb), 0x7f },
	{ CCI_REG8(0x4eec), 0x00 },
	{ CCI_REG8(0x4eed), 0x00 },
	{ CCI_REG8(0x4eee), 0x00 },
	{ CCI_REG8(0x4eef), 0x00 },
	{ CCI_REG8(0x4ef0), 0x69 },
	{ CCI_REG8(0x4ef1), 0x7f },
	{ CCI_REG8(0x4ef2), 0x07 },
	{ CCI_REG8(0x4ef3), 0x30 },
	{ CCI_REG8(0x4ef4), 0x32 },
	{ CCI_REG8(0x4ef5), 0x09 },
	{ CCI_REG8(0x4ef6), 0x7d },
	{ CCI_REG8(0x4ef7), 0x65 },
	{ CCI_REG8(0x4ef8), 0x00 },
	{ CCI_REG8(0x4ef9), 0x00 },
	{ CCI_REG8(0x4efa), 0x00 },
	{ CCI_REG8(0x4efb), 0x00 },
	{ CCI_REG8(0x4efc), 0x7f },
	{ CCI_REG8(0x4efd), 0x09 },
	{ CCI_REG8(0x4efe), 0x7f },
	{ CCI_REG8(0x4eff), 0x09 },
	{ CCI_REG8(0x4f00), 0x1e },
	{ CCI_REG8(0x4f01), 0x7c },
	{ CCI_REG8(0x4f02), 0x7f },
	{ CCI_REG8(0x4f03), 0x09 },
	{ CCI_REG8(0x4f04), 0x7f },
	{ CCI_REG8(0x4f05), 0x0b },
	{ CCI_REG8(0x4f06), 0x7c },
	{ CCI_REG8(0x4f07), 0x02 },
	{ CCI_REG8(0x4f08), 0x7c },
	{ CCI_REG8(0x4f09), 0x02 },
	{ CCI_REG8(0x4f0a), 0x32 },
	{ CCI_REG8(0x4f0b), 0x64 },
	{ CCI_REG8(0x4f0c), 0x32 },
	{ CCI_REG8(0x4f0d), 0x64 },
	{ CCI_REG8(0x4f0e), 0x32 },
	{ CCI_REG8(0x4f0f), 0x64 },
	{ CCI_REG8(0x4f10), 0x32 },
	{ CCI_REG8(0x4f11), 0x64 },
	{ CCI_REG8(0x4f12), 0x31 },
	{ CCI_REG8(0x4f13), 0x4f },
	{ CCI_REG8(0x4f14), 0x83 },
	{ CCI_REG8(0x4f15), 0x84 },
	{ CCI_REG8(0x4f16), 0x63 },
	{ CCI_REG8(0x4f17), 0x64 },
	{ CCI_REG8(0x4f18), 0x83 },
	{ CCI_REG8(0x4f19), 0x84 },
	{ CCI_REG8(0x4f1a), 0x31 },
	{ CCI_REG8(0x4f1b), 0x32 },
	{ CCI_REG8(0x4f1c), 0x7b },
	{ CCI_REG8(0x4f1d), 0x7c },
	{ CCI_REG8(0x4f1e), 0x2f },
	{ CCI_REG8(0x4f1f), 0x30 },
	{ CCI_REG8(0x4f20), 0x30 },
	{ CCI_REG8(0x4f21), 0x69 },
	{ CCI_REG8(0x4d06), 0x08 },
	{ CCI_REG8(0x5000), 0x0b },
	{ CCI_REG8(0x5001), 0x4b },
	{ CCI_REG8(0x5002), 0x57 },
	{ CCI_REG8(0x5003), 0x42 },
	{ CCI_REG8(0x5005), 0x00 },
	{ CCI_REG8(0x5038), 0x00 },
	{ CCI_REG8(0x5081), 0x00 },
	{ CCI_REG8(0x5180), 0x00 },
	{ CCI_REG8(0x5181), 0x10 },
	{ CCI_REG8(0x5182), 0x07 },
	{ CCI_REG8(0x5183), 0x8f },
	{ CCI_REG8(0x5184), 0x01 },
	{ CCI_REG8(0x5820), 0xc5 },
	{ CCI_REG8(0x5854), 0x00 },
	{ CCI_REG8(0x58cb), 0x03 },
	{ CCI_REG8(0x5bd0), 0x01 },
	{ CCI_REG8(0x5bd1), 0x06 },
	{ CCI_REG8(0x5c0e), 0x11 },
	{ CCI_REG8(0x5c11), 0x01 },
	{ CCI_REG8(0x5c16), 0x02 },
	{ CCI_REG8(0x5c17), 0x00 },
	{ CCI_REG8(0x5c1a), 0x00 },
	{ CCI_REG8(0x5c1b), 0x00 },
	{ CCI_REG8(0x5c21), 0x10 },
	{ CCI_REG8(0x5c22), 0x10 },
	{ CCI_REG8(0x5c23), 0x02 },
	{ CCI_REG8(0x5c24), 0x0a },
	{ CCI_REG8(0x5c25), 0x06 },
	{ CCI_REG8(0x5c26), 0x0e },
	{ CCI_REG8(0x5c27), 0x02 },
	{ CCI_REG8(0x5c28), 0x02 },
	{ CCI_REG8(0x5c29), 0x0a },
	{ CCI_REG8(0x5c2a), 0x0a },
	{ CCI_REG8(0x5c2b), 0x01 },
	{ CCI_REG8(0x5c2c), 0x00 },
	{ CCI_REG8(0x5c2e), 0x08 },
	{ CCI_REG8(0x5c30), 0x04 },
	{ CCI_REG8(0x5c35), 0x03 },
	{ CCI_REG8(0x5c36), 0x03 },
	{ CCI_REG8(0x5c37), 0x03 },
	{ CCI_REG8(0x5c38), 0x03 },
	{ CCI_REG8(0x5d00), 0xff },
	{ CCI_REG8(0x5d01), 0x07 },
	{ CCI_REG8(0x5d02), 0x80 },
	{ CCI_REG8(0x5d03), 0x44 },
	{ CCI_REG8(0x5d05), 0xfc },
	{ CCI_REG8(0x5d06), 0x0b },
	{ CCI_REG8(0x5d08), 0x10 },
	{ CCI_REG8(0x5d09), 0x10 },
	{ CCI_REG8(0x5d0a), 0x02 },
	{ CCI_REG8(0x5d0b), 0x0a },
	{ CCI_REG8(0x5d0c), 0x06 },
	{ CCI_REG8(0x5d0d), 0x0e },
	{ CCI_REG8(0x5d0e), 0x02 },
	{ CCI_REG8(0x5d0f), 0x02 },
	{ CCI_REG8(0x5d10), 0x0a },
	{ CCI_REG8(0x5d11), 0x0a },
	{ CCI_REG8(0x5d12), 0x01 },
	{ CCI_REG8(0x5d13), 0x00 },
	{ CCI_REG8(0x5d15), 0x10 },
	{ CCI_REG8(0x5d16), 0x10 },
	{ CCI_REG8(0x5d17), 0x10 },
	{ CCI_REG8(0x5d18), 0x10 },
	{ CCI_REG8(0x5d1a), 0x10 },
	{ CCI_REG8(0x5d1b), 0x10 },
	{ CCI_REG8(0x5d1c), 0x10 },
	{ CCI_REG8(0x5d1d), 0x10 },
	{ CCI_REG8(0x5d1e), 0x04 },
	{ CCI_REG8(0x5d1f), 0x04 },
	{ CCI_REG8(0x5d20), 0x04 },
	{ CCI_REG8(0x5d27), 0x64 },
	{ CCI_REG8(0x5d28), 0xc8 },
	{ CCI_REG8(0x5d29), 0x96 },
	{ CCI_REG8(0x5d2a), 0xff },
	{ CCI_REG8(0x5d2b), 0xc8 },
	{ CCI_REG8(0x5d2c), 0xff },
	{ CCI_REG8(0x5d2d), 0x04 },
	{ CCI_REG8(0x5d34), 0x00 },
	{ CCI_REG8(0x5d35), 0x08 },
	{ CCI_REG8(0x5d36), 0x00 },
	{ CCI_REG8(0x5d37), 0x04 },
	{ CCI_REG8(0x5d4a), 0x00 },
	{ CCI_REG8(0x5d4c), 0x00 },
	{ CCI_REG8(0x5900), 0x40 },
	{ CCI_REG8(0x5901), 0x40 },
	{ CCI_REG8(0x5902), 0x40 },
	{ CCI_REG8(0x5903), 0x40 },
	{ CCI_REG8(0x5904), 0x40 },
	{ CCI_REG8(0x5905), 0x40 },
	{ CCI_REG8(0x5906), 0x40 },
	{ CCI_REG8(0x5907), 0x40 },
	{ CCI_REG8(0x5908), 0x40 },
	{ CCI_REG8(0x5909), 0x40 },
	{ CCI_REG8(0x590a), 0x40 },
	{ CCI_REG8(0x590b), 0x40 },
	{ CCI_REG8(0x590c), 0x40 },
	{ CCI_REG8(0x590d), 0x40 },
	{ CCI_REG8(0x590e), 0x40 },
	{ CCI_REG8(0x590f), 0x40 },
	{ CCI_REG8(0x5910), 0x40 },
	{ CCI_REG8(0x5911), 0x40 },
	{ CCI_REG8(0x5912), 0x40 },
	{ CCI_REG8(0x5913), 0x40 },
	{ CCI_REG8(0x5914), 0x40 },
	{ CCI_REG8(0x5915), 0x40 },
	{ CCI_REG8(0x5916), 0x40 },
	{ CCI_REG8(0x5917), 0x40 },
	{ CCI_REG8(0x5918), 0x40 },
	{ CCI_REG8(0x5919), 0x40 },
	{ CCI_REG8(0x591a), 0x40 },
	{ CCI_REG8(0x591b), 0x40 },
	{ CCI_REG8(0x591c), 0x40 },
	{ CCI_REG8(0x591d), 0x40 },
	{ CCI_REG8(0x591e), 0x40 },
	{ CCI_REG8(0x591f), 0x40 },
	{ CCI_REG8(0x5920), 0x40 },
	{ CCI_REG8(0x5921), 0x40 },
	{ CCI_REG8(0x5922), 0x40 },
	{ CCI_REG8(0x5923), 0x40 },
	{ CCI_REG8(0x5924), 0x40 },
	{ CCI_REG8(0x5925), 0x40 },
	{ CCI_REG8(0x5926), 0x40 },
	{ CCI_REG8(0x5927), 0x40 },
	{ CCI_REG8(0x5928), 0x40 },
	{ CCI_REG8(0x5929), 0x40 },
	{ CCI_REG8(0x592a), 0x40 },
	{ CCI_REG8(0x592b), 0x40 },
	{ CCI_REG8(0x592c), 0x40 },
	{ CCI_REG8(0x592d), 0x40 },
	{ CCI_REG8(0x592e), 0x40 },
	{ CCI_REG8(0x592f), 0x40 },
	{ CCI_REG8(0x5930), 0x40 },
	{ CCI_REG8(0x5931), 0x40 },
	{ CCI_REG8(0x5932), 0x40 },
	{ CCI_REG8(0x5933), 0x40 },
	{ CCI_REG8(0x5934), 0x40 },
	{ CCI_REG8(0x5935), 0x40 },
	{ CCI_REG8(0x5936), 0x40 },
	{ CCI_REG8(0x5937), 0x40 },
	{ CCI_REG8(0x5938), 0x40 },
	{ CCI_REG8(0x5939), 0x40 },
	{ CCI_REG8(0x593a), 0x40 },
	{ CCI_REG8(0x593b), 0x40 },
	{ CCI_REG8(0x593c), 0x40 },
	{ CCI_REG8(0x593d), 0x40 },
	{ CCI_REG8(0x593e), 0x40 },
	{ CCI_REG8(0x593f), 0x40 },
	{ CCI_REG8(0x5940), 0x40 },
	{ CCI_REG8(0x5941), 0x40 },
	{ CCI_REG8(0x5942), 0x40 },
	{ CCI_REG8(0x5943), 0x40 },
	{ CCI_REG8(0x5944), 0x40 },
	{ CCI_REG8(0x5945), 0x40 },
	{ CCI_REG8(0x5946), 0x40 },
	{ CCI_REG8(0x5947), 0x40 },
	{ CCI_REG8(0x5948), 0x40 },
	{ CCI_REG8(0x5949), 0x40 },
	{ CCI_REG8(0x594a), 0x40 },
	{ CCI_REG8(0x594b), 0x40 },
	{ CCI_REG8(0x594c), 0x40 },
	{ CCI_REG8(0x594d), 0x40 },
	{ CCI_REG8(0x594e), 0x40 },
	{ CCI_REG8(0x594f), 0x40 },
	{ CCI_REG8(0x5950), 0x40 },
	{ CCI_REG8(0x5951), 0x40 },
	{ CCI_REG8(0x5952), 0x40 },
	{ CCI_REG8(0x5953), 0x40 },
	{ CCI_REG8(0x5954), 0x40 },
	{ CCI_REG8(0x5955), 0x40 },
	{ CCI_REG8(0x5956), 0x40 },
	{ CCI_REG8(0x5957), 0x40 },
	{ CCI_REG8(0x5958), 0x40 },
	{ CCI_REG8(0x5959), 0x40 },
};

/* vendor addr_data_pair_slim_video_setting_ov16a10 (87 entries) */
static const struct cci_reg_sequence ov16a10_slim_regs[] = {
	{ CCI_REG8(0x0100), 0x00 },
	{ CCI_REG8(0x0305), 0x88 },
	{ CCI_REG8(0x0307), 0x00 },
	{ CCI_REG8(0x4837), 0x0a },
	{ CCI_REG8(0x0329), 0x01 },
	{ CCI_REG8(0x0344), 0x01 },
	{ CCI_REG8(0x0345), 0x2c },
	{ CCI_REG8(0x034a), 0x07 },
	{ CCI_REG8(0x360a), 0x69 },
	{ CCI_REG8(0x361a), 0x8b },
	{ CCI_REG8(0x3639), 0xa6 },
	{ CCI_REG8(0x3654), 0x8a },
	{ CCI_REG8(0x3656), 0x0c },
	{ CCI_REG8(0x37d0), 0x02 },
	{ CCI_REG8(0x37d1), 0x10 },
	{ CCI_REG8(0x37db), 0x08 },
	{ CCI_REG8(0x3808), 0x12 },
	{ CCI_REG8(0x3809), 0x00 },
	{ CCI_REG8(0x380a), 0x0b },
	{ CCI_REG8(0x380b), 0xb0 },
	{ CCI_REG8(0x380c), 0x03 },
	{ CCI_REG8(0x380d), 0x52 },
	{ CCI_REG8(0x380e), 0x0f },
	{ CCI_REG8(0x380f), 0x50 },
	{ CCI_REG8(0x3814), 0x11 },
	{ CCI_REG8(0x3815), 0x11 },
	{ CCI_REG8(0x3820), 0x04 },
	{ CCI_REG8(0x3821), 0x02 },
	{ CCI_REG8(0x3822), 0x00 },
	{ CCI_REG8(0x383c), 0x22 },
	{ CCI_REG8(0x4015), 0x04 },
	{ CCI_REG8(0x4016), 0x1b },
	{ CCI_REG8(0x4017), 0x04 },
	{ CCI_REG8(0x4018), 0x0b },
	{ CCI_REG8(0x401e), 0x01 },
	{ CCI_REG8(0x401f), 0x38 },
	{ CCI_REG8(0x4500), 0x20 },
	{ CCI_REG8(0x4501), 0x31 },
	{ CCI_REG8(0x4586), 0x00 },
	{ CCI_REG8(0x4588), 0x02 },
	{ CCI_REG8(0x4e05), 0x04 },
	{ CCI_REG8(0x4e11), 0x06 },
	{ CCI_REG8(0x4e1d), 0x30 },
	{ CCI_REG8(0x4e26), 0x39 },
	{ CCI_REG8(0x4e29), 0x6d },
	{ CCI_REG8(0x5000), 0x0b },
	{ CCI_REG8(0x5001), 0x4b },
	{ CCI_REG8(0x5002), 0x57 },
	{ CCI_REG8(0x5820), 0xc5 },
	{ CCI_REG8(0x5bd0), 0x01 },
	{ CCI_REG8(0x5c0e), 0x11 },
	{ CCI_REG8(0x5c21), 0x10 },
	{ CCI_REG8(0x5c22), 0x10 },
	{ CCI_REG8(0x5c23), 0x02 },
	{ CCI_REG8(0x5c24), 0x0a },
	{ CCI_REG8(0x5c25), 0x06 },
	{ CCI_REG8(0x5c26), 0x0e },
	{ CCI_REG8(0x5c27), 0x02 },
	{ CCI_REG8(0x5c28), 0x02 },
	{ CCI_REG8(0x5c29), 0x0a },
	{ CCI_REG8(0x5c2a), 0x0a },
	{ CCI_REG8(0x5d08), 0x10 },
	{ CCI_REG8(0x5d09), 0x10 },
	{ CCI_REG8(0x5d0a), 0x02 },
	{ CCI_REG8(0x5d0b), 0x0a },
	{ CCI_REG8(0x5d0c), 0x06 },
	{ CCI_REG8(0x5d0d), 0x0e },
	{ CCI_REG8(0x5d0e), 0x02 },
	{ CCI_REG8(0x5d0f), 0x02 },
	{ CCI_REG8(0x5d10), 0x0a },
	{ CCI_REG8(0x5d11), 0x0a },
	{ CCI_REG8(0x3501), 0x0f },
	{ CCI_REG8(0x3502), 0x48 },
	{ CCI_REG8(0x3508), 0x01 },
	{ CCI_REG8(0x3509), 0x00 },
	{ CCI_REG8(0x3016), 0xf0 },
	{ CCI_REG8(0x3018), 0xf0 },
	{ CCI_REG8(0x3663), 0x02 },
	{ CCI_REG8(0x3664), 0x07 },
	{ CCI_REG8(0x4641), 0x24 },
	{ CCI_REG8(0x480e), 0x04 },
	{ CCI_REG8(0x4815), 0x2b },
	{ CCI_REG8(0x484b), 0x27 },
	{ CCI_REG8(0x5005), 0x40 },
	{ CCI_REG8(0x5038), 0x40 },
	{ CCI_REG8(0x5bd0), 0x41 },
};

static const struct cci_reg_sequence ov16a10_unbinned_delta[] = {
	{ CCI_REG8(0x0305), 0x88 },
	{ CCI_REG8(0x4837), 0x0a },
	{ CCI_REG8(0x37d0), 0x02 },
	{ CCI_REG16(0x3808), OV16A10_WIDTH },
	{ CCI_REG8(0x3822), 0x00 },
	{ CCI_REG8(0x4017), 0x04 },
	{ CCI_REG8(0x4018), 0x0b },
	{ CCI_REG8(0x5000), 0x0b },
	{ CCI_REG8(0x5002), 0x57 },
	{ CCI_REG8(0x5820), 0xc5 },
};

static const struct cci_reg_sequence ov16a10_custom3_delta[] = {
	{ CCI_REG8(0x0305), 0x6b },
	{ CCI_REG8(0x4837), 0x0b },
	{ CCI_REG8(0x37d0), 0x01 },
	{ CCI_REG16(0x3808), OV16A10_WIDTH / 2 },
	{ CCI_REG8(0x3822), 0x11 },
	{ CCI_REG8(0x4017), 0x00 },
	{ CCI_REG8(0x4018), 0x07 },
	{ CCI_REG8(0x5000), 0x2b },
	{ CCI_REG8(0x5002), 0x17 },
	{ CCI_REG8(0x5820), 0xc3 },
};

#define to_ov16a10(__sd) container_of(__sd, struct ov16a10, sd)

static int ov16a10_read_chip_id(struct ov16a10 *ov, u32 *id)
{
	u64 val;
	int ret;

	ret = cci_read(ov->regmap, OV16A10_REG_CHIP_ID, &val, NULL);
	if (ret)
		return ret;
	*id = val;
	return 0;
}

static int ov16a10_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct ov16a10 *ov = container_of(ctrl->handler, struct ov16a10,
					  ctrl_handler);
	s64 max;
	int ret = 0;

	switch (ctrl->id) {
	case V4L2_CID_VBLANK:
		max = ov->height + ctrl->val - OV16A10_EXPOSURE_MARGIN;
		__v4l2_ctrl_modify_range(ov->exposure,
					 ov->exposure->minimum, max, 1,
					 min_t(s64, ov->exposure->val, max));
		break;
	}

	/* Only program the sensor while it is powered for streaming. */
	if (!pm_runtime_get_if_in_use(ov->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		ret = cci_write(ov->regmap, OV16A10_REG_EXPOSURE,
				ctrl->val & ~1, NULL);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = cci_write(ov->regmap, OV16A10_REG_ANALOG_GAIN,
				ctrl->val, NULL);
		cci_write(ov->regmap, OV16A10_REG_DIG_GAIN_H, 0x01, &ret);
		cci_write(ov->regmap, OV16A10_REG_DIG_GAIN_M, 0x00, &ret);
		cci_write(ov->regmap, OV16A10_REG_DIG_GAIN_L, 0x00, &ret);
		break;
	case V4L2_CID_VBLANK:
		ret = cci_write(ov->regmap, OV16A10_REG_VTS,
				(ov->height + ctrl->val) & ~1, NULL);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	pm_runtime_put(ov->dev);
	return ret;
}

static const struct v4l2_ctrl_ops ov16a10_ctrl_ops = {
	.s_ctrl = ov16a10_set_ctrl,
};

static int ov16a10_init_controls(struct ov16a10 *ov)
{
	struct v4l2_ctrl_handler *hdlr = &ov->ctrl_handler;
	s64 vblank_def = OV16A10_PREVIEW_VTS - OV16A10_HEIGHT;
	s64 exp_max;
	int ret;

	ret = v4l2_ctrl_handler_init(hdlr, 8);
	if (ret)
		return ret;

	ov->link_freq_val = 627200000;
	ov->link_freq = v4l2_ctrl_new_int_menu(hdlr, NULL,
					       V4L2_CID_LINK_FREQ, 0, 0,
					       &ov->link_freq_val);
	if (ov->link_freq)
		ov->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	ov->pixel_rate = v4l2_ctrl_new_std(hdlr, NULL, V4L2_CID_PIXEL_RATE,
					   100000000, 100000000, 1, 100000000);
	if (ov->pixel_rate)
		ov->pixel_rate->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	ov->vblank = v4l2_ctrl_new_std(hdlr, &ov16a10_ctrl_ops,
				       V4L2_CID_VBLANK, 8,
				       OV16A10_VTS_MAX - OV16A10_HEIGHT, 1,
				       vblank_def);
	ov->hblank = v4l2_ctrl_new_std(hdlr, NULL, V4L2_CID_HBLANK,
				       OV16A10_HBLANK, OV16A10_HBLANK, 1,
				       OV16A10_HBLANK);
	if (ov->hblank)
		ov->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	exp_max = OV16A10_HEIGHT + vblank_def - OV16A10_EXPOSURE_MARGIN;
	ov->exposure = v4l2_ctrl_new_std(hdlr, &ov16a10_ctrl_ops,
					 V4L2_CID_EXPOSURE,
					 OV16A10_EXPOSURE_MIN, exp_max, 1,
					 OV16A10_EXPOSURE_DEFAULT);
	ov->analogue_gain = v4l2_ctrl_new_std(hdlr, &ov16a10_ctrl_ops,
					      V4L2_CID_ANALOGUE_GAIN,
					      OV16A10_ANA_GAIN_MIN,
					      OV16A10_ANA_GAIN_MAX, 1,
					      OV16A10_ANA_GAIN_DEFAULT);
	if (hdlr->error) {
		ret = hdlr->error;
		v4l2_ctrl_handler_free(hdlr);
		return ret;
	}
	ov->sd.ctrl_handler = hdlr;
	return 0;
}

static int ov16a10_start_streaming(struct ov16a10 *ov)
{
	int ret = 0;

	if (!ov->initialized) {
		cci_multi_reg_write(ov->regmap, ov16a10_init_regs,
				    ARRAY_SIZE(ov16a10_init_regs), &ret);
		cci_multi_reg_write(ov->regmap, ov16a10_slim_regs,
				    ARRAY_SIZE(ov16a10_slim_regs), &ret);
	} else if (ov->height != OV16A10_BIN_HEIGHT) {
		cci_multi_reg_write(ov->regmap, ov16a10_unbinned_delta,
				    ARRAY_SIZE(ov16a10_unbinned_delta), &ret);
	}
	if (ov->height == OV16A10_BIN_HEIGHT)
		cci_multi_reg_write(ov->regmap, ov16a10_custom3_delta,
				    ARRAY_SIZE(ov16a10_custom3_delta), &ret);
	cci_write(ov->regmap, OV16A10_REG_HEIGHT, ov->height, &ret);
	cci_write(ov->regmap, OV16A10_REG_MODE_SELECT, OV16A10_MODE_STANDBY,
		  &ret);
	cci_write(ov->regmap, OV16A10_REG_DIG_GAIN_H, 0x01, &ret);
	cci_write(ov->regmap, OV16A10_REG_DIG_GAIN_M, 0x00, &ret);
	cci_write(ov->regmap, OV16A10_REG_DIG_GAIN_L, 0x00, &ret);
	if (!ret)
		ret = __v4l2_ctrl_handler_setup(ov->sd.ctrl_handler);
	cci_write(ov->regmap, OV16A10_REG_MODE_SELECT, OV16A10_MODE_STREAMING,
		  &ret);
	return ret;
}

static int ov16a10_stop_streaming(struct ov16a10 *ov)
{
	return cci_write(ov->regmap, OV16A10_REG_MODE_SELECT,
			 OV16A10_MODE_STANDBY, NULL);
}

static int ov16a10_set_stream(struct v4l2_subdev *sd, int enable)
{
	struct ov16a10 *ov = to_ov16a10(sd);
	int ret = 0;

	mutex_lock(ov->ctrl_handler.lock);
	if (enable) {
		ret = pm_runtime_resume_and_get(ov->dev);
		if (ret < 0)
			goto out;
		ret = ov16a10_start_streaming(ov);
		ov->initialized = !ret;
		if (ret) {
			pm_runtime_put_autosuspend(ov->dev);
			goto out;
		}
		ov->streaming = true;
	} else {
		ret = ov16a10_stop_streaming(ov);
		if (ret)
			ov->initialized = false;
		ov->streaming = false;
		pm_runtime_put_autosuspend(ov->dev);
	}
out:
	mutex_unlock(ov->ctrl_handler.lock);
	return ret;
}

static int ov16a10_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct ov16a10 *ov = to_ov16a10(sd);
	int ret;

	/* RST low, AVDD, DVDD, DOVDD, MCLK, RST high (vendor sequence). */
	gpiod_set_value_cansleep(ov->reset, 1);
	usleep_range(1000, 2000);

	ret = regulator_bulk_enable(ARRAY_SIZE(ov16a10_supplies), ov->supplies);
	if (ret)
		return ret;
	usleep_range(1000, 2000);

	ret = clk_prepare_enable(ov->xclk);
	if (ret) {
		regulator_bulk_disable(ARRAY_SIZE(ov16a10_supplies),
				       ov->supplies);
		return ret;
	}
	usleep_range(2000, 3000);

	gpiod_set_value_cansleep(ov->reset, 0);
	usleep_range(5000, 6000);
	return 0;
}

static int ov16a10_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct ov16a10 *ov = to_ov16a10(sd);

	ov->initialized = false;
	gpiod_set_value_cansleep(ov->reset, 1);
	clk_disable_unprepare(ov->xclk);
	regulator_bulk_disable(ARRAY_SIZE(ov16a10_supplies), ov->supplies);
	return 0;
}

static DEFINE_RUNTIME_DEV_PM_OPS(ov16a10_pm_ops, ov16a10_power_off,
				 ov16a10_power_on, NULL);

static int ov16a10_enum_mbus_code(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *sd_state,
				  struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index > 0)
		return -EINVAL;
	code->code = MEDIA_BUS_FMT_SBGGR10_1X10;
	return 0;
}

static int ov16a10_enum_frame_size(struct v4l2_subdev *sd,
				   struct v4l2_subdev_state *sd_state,
				   struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index >= ARRAY_SIZE(ov16a10_sizes) || fse->code != MEDIA_BUS_FMT_SBGGR10_1X10)
		return -EINVAL;
	fse->min_width = ov16a10_sizes[fse->index].width;
	fse->max_width = fse->min_width;
	fse->min_height = ov16a10_sizes[fse->index].height;
	fse->max_height = fse->min_height;
	return 0;
}

static int ov16a10_set_pad_format(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *sd_state,
				  struct v4l2_subdev_format *fmt)
{
	struct v4l2_mbus_framefmt *framefmt;
	struct ov16a10 *ov = to_ov16a10(sd);
	const struct v4l2_area *size;
	unsigned int height;

	if (fmt->pad != 0)
		return -EINVAL;

	size = v4l2_find_nearest_size(ov16a10_sizes, ARRAY_SIZE(ov16a10_sizes),
				      width, height, fmt->format.width, fmt->format.height);
	height = size->height;
	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE && height != ov->height) {
		unsigned int vts = height == OV16A10_FULL_HEIGHT ?
				   OV16A10_STILL_VTS : OV16A10_PREVIEW_VTS;
		int ret;

		if (ov->streaming)
			return -EBUSY;
		ov->height = height;
		ret = __v4l2_ctrl_modify_range(ov->vblank, 8,
					       OV16A10_VTS_MAX - height, 1, vts - height);
		if (ret)
			return ret;
		ret = __v4l2_ctrl_s_ctrl(ov->vblank, vts - height);
		if (ret)
			return ret;
	}
	fmt->format.width = size->width;
	fmt->format.height = height;
	fmt->format.field = V4L2_FIELD_NONE;
	if (fmt->format.code != MEDIA_BUS_FMT_SBGGR10_1X10 &&
	    fmt->format.code != MEDIA_BUS_FMT_SRGGB10_1X10)
		fmt->format.code = MEDIA_BUS_FMT_SBGGR10_1X10;
	framefmt = v4l2_subdev_state_get_format(sd_state, 0);
	*framefmt = fmt->format;
	return 0;
}

static int ov16a10_entity_init_state(struct v4l2_subdev *sd,
				     struct v4l2_subdev_state *sd_state)
{
	struct v4l2_subdev_format fmt = { };

	fmt.which = sd_state ? V4L2_SUBDEV_FORMAT_TRY :
				V4L2_SUBDEV_FORMAT_ACTIVE;
	fmt.format.code = MEDIA_BUS_FMT_SBGGR10_1X10;
	fmt.format.width = OV16A10_WIDTH;
	fmt.format.height = OV16A10_HEIGHT;
	return ov16a10_set_pad_format(sd, sd_state, &fmt);
}

static int ov16a10_get_selection(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *sd_state,
				 struct v4l2_subdev_selection *sel)
{
	if (sel->pad)
		return -EINVAL;

	switch (sel->target) {
	case V4L2_SEL_TGT_NATIVE_SIZE:
	case V4L2_SEL_TGT_CROP_BOUNDS:
		sel->r = (struct v4l2_rect) { 0, 0, 4656, 3496 };
		return 0;
	case V4L2_SEL_TGT_CROP_DEFAULT:
		sel->r = (struct v4l2_rect) { 24, 20, 4608, 3456 };
		return 0;
	case V4L2_SEL_TGT_CROP: {
		unsigned int height = v4l2_subdev_state_get_format(sd_state, 0)->height;

		if (height == OV16A10_BIN_HEIGHT)
			height = OV16A10_FULL_HEIGHT;
		sel->r = (struct v4l2_rect) {
			.left = 24,
			.top = 20 + (OV16A10_FULL_HEIGHT - height) / 2,
			.width = OV16A10_WIDTH,
			.height = height,
		};
		return 0;
	}
	default:
		return -EINVAL;
	}
}

static const struct v4l2_subdev_pad_ops ov16a10_pad_ops = {
	.enum_mbus_code = ov16a10_enum_mbus_code,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = ov16a10_set_pad_format,
	.get_selection = ov16a10_get_selection,
	.enum_frame_size = ov16a10_enum_frame_size,
};

static const struct v4l2_subdev_video_ops ov16a10_video_ops = {
	.s_stream = ov16a10_set_stream,
};

static const struct v4l2_subdev_ops ov16a10_subdev_ops = {
	.pad = &ov16a10_pad_ops,
	.video = &ov16a10_video_ops,
};

static const struct v4l2_subdev_internal_ops ov16a10_internal_ops = {
	.init_state = ov16a10_entity_init_state,
};

static int ov16a10_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct ov16a10 *ov;
	u32 chip_id = 0;
	int ret;

	ov = devm_kzalloc(dev, sizeof(*ov), GFP_KERNEL);
	if (!ov)
		return -ENOMEM;
	ov->dev = dev;

	ov->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(ov->regmap))
		return dev_err_probe(dev, PTR_ERR(ov->regmap),
				     "failed to init i2c regmap\n");

	ov->xclk = devm_clk_get(dev, NULL);
	if (IS_ERR(ov->xclk))
		return dev_err_probe(dev, PTR_ERR(ov->xclk),
				     "failed to get clock\n");

	memcpy(ov->supplies, ov16a10_supplies, sizeof(ov16a10_supplies));
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(ov16a10_supplies),
				      ov->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get regulators\n");

	ov->reset = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(ov->reset))
		return dev_err_probe(dev, PTR_ERR(ov->reset),
				     "failed to get reset gpio\n");

	v4l2_i2c_subdev_init(&ov->sd, client, &ov16a10_subdev_ops);
	ov->sd.internal_ops = &ov16a10_internal_ops;
	ov->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE |
			V4L2_SUBDEV_FL_HAS_EVENTS;
	ov->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	ov->pad.flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&ov->sd.entity, 1, &ov->pad);
	if (ret)
		return ret;

	ov->height = OV16A10_HEIGHT;

	ret = ov16a10_power_on(dev);
	if (ret)
		return dev_err_probe(dev, ret, "power on failed\n");

	ret = ov16a10_read_chip_id(ov, &chip_id);
	if (ret) {
		dev_err(dev, "failed to read chip id: %d\n", ret);
		goto err_power;
	}
	if (chip_id != OV16A10_CHIP_ID) {
		dev_err(dev, "chip id mismatch: 0x%06x != 0x%06x\n", chip_id,
			OV16A10_CHIP_ID);
		ret = -ENXIO;
		goto err_power;
	}
	dev_info(dev, "OV16A10 chip id 0x%06x detected\n", chip_id);

	ret = ov16a10_init_controls(ov);
	if (ret) {
		dev_err_probe(dev, ret, "failed to init controls\n");
		goto err_power;
	}

	ov->sd.state_lock = ov->ctrl_handler.lock;
	ret = v4l2_subdev_init_finalize(&ov->sd);
	if (ret)
		goto err_ctrl;

	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);

	ret = v4l2_async_register_subdev_sensor(&ov->sd);
	if (ret)
		goto err_pm;

	pm_runtime_idle(dev);

	dev_info(dev, "OV16A10 %dx%d sensor registered\n", OV16A10_WIDTH,
		 OV16A10_HEIGHT);
	return 0;

err_pm:
	pm_runtime_disable(dev);
err_ctrl:
	v4l2_ctrl_handler_free(&ov->ctrl_handler);
err_power:
	ov16a10_power_off(dev);
	media_entity_cleanup(&ov->sd.entity);
	return ret;
}

static void ov16a10_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct ov16a10 *ov = to_ov16a10(sd);

	v4l2_async_unregister_subdev(sd);
	pm_runtime_disable(ov->dev);
	if (!pm_runtime_status_suspended(ov->dev))
		ov16a10_power_off(ov->dev);
	pm_runtime_set_suspended(ov->dev);
	v4l2_ctrl_handler_free(&ov->ctrl_handler);
	media_entity_cleanup(&sd->entity);
}

static const struct of_device_id ov16a10_of_match[] = {
	{ .compatible = "ovti,ov16a10" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, ov16a10_of_match);

static const struct i2c_device_id ov16a10_id[] = {
	{ "ov16a10", 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, ov16a10_id);

static struct i2c_driver ov16a10_i2c_driver = {
	.driver = {
		.name = "ov16a10",
		.pm = pm_sleep_ptr(&ov16a10_pm_ops),
		.of_match_table = ov16a10_of_match,
	},
	.probe = ov16a10_probe,
	.remove = ov16a10_remove,
	.id_table = ov16a10_id,
};

module_i2c_driver(ov16a10_i2c_driver);

MODULE_DESCRIPTION("OmniVision OV16A10 MIPI CSI-2 sensor driver");
MODULE_LICENSE("GPL");
