// SPDX-License-Identifier: GPL-2.0-only
/*
 * GalaxyCore GC02M1B 2 MP mono MIPI CSI-2 sensor driver.
 *
 * PECM30 rear auxiliary camera (cam2 on i2c8, 7-bit address 0x37).
 * Single 1600x1200 mode, 1-lane MIPI, 24 MHz MCLK from CAMTG2.
 *
 * Bring-up driver: register tables taken from the OPPO vendor driver
 * (gc02m1b_mipi_mono1/gc02m1bmipimono1_Sensor.c).
 * The driver only does what is needed to identify the chip and stream
 * raw frames: software exposure through V4L2 controls.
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

#define GC02M1B_REG_PAGE		CCI_REG8(0xfe)
#define GC02M1B_REG_STREAM		CCI_REG8(0x3e)
#define GC02M1B_STREAM_ON		0x90
#define GC02M1B_STREAM_OFF		0x00

#define GC02M1B_REG_CHIP_ID_H	CCI_REG8(0xf0)
#define GC02M1B_REG_CHIP_ID_L	CCI_REG8(0xf1)
#define GC02M1B_CHIP_ID		0x02e1

/* Exposure in lines: 0x03[13:8], 0x04[7:0] (vendor set_shutter()). */
#define GC02M1B_REG_EXPOSURE_H	CCI_REG8(0x03)
#define GC02M1B_REG_EXPOSURE_L	CCI_REG8(0x04)
#define GC02M1B_EXPOSURE_MIN	6
#define GC02M1B_EXPOSURE_MARGIN	16
#define GC02M1B_EXPOSURE_DEFAULT	0x0400

#define GC02M1B_WIDTH		1600
#define GC02M1B_HEIGHT		1200
#define GC02M1B_HBLANK		0
#define GC02M1B_LINK_FREQ	336000000
#define GC02M1B_PIXEL_RATE	67200000

/* Analogue gain code: 64 = 1x, 1024 = 16x (vendor min_gain/max_gain). */
#define GC02M1B_ANA_GAIN_MIN	64
#define GC02M1B_ANA_GAIN_MAX	1024
#define GC02M1B_ANA_GAIN_DEFAULT	64

#define GC02M1B_ROTATION	0

struct gc02m1b {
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
	struct regulator_bulk_data supplies[2];
	struct gpio_desc *reset;
	struct mutex lock;	/* protects start/stop streaming */
	bool streaming;
	bool initialized;
};

static const struct regulator_bulk_data gc02m1b_supplies[] = {
	{ .supply = "dovdd" },
	{ .supply = "avdd" },
};

/* vendor init table, 199 entries */
static const struct cci_reg_sequence gc02m1b_init_regs[] = {
	{ CCI_REG8(0xfc), 0x01 }, { CCI_REG8(0xf4), 0x41 }, { CCI_REG8(0xf5), 0xc0 }, { CCI_REG8(0xf6), 0x44 },
	{ CCI_REG8(0xf8), 0x38 }, { CCI_REG8(0xf9), 0x82 }, { CCI_REG8(0xfa), 0x00 }, { CCI_REG8(0xfd), 0x80 },
	{ CCI_REG8(0xfc), 0x81 }, { CCI_REG8(0xfe), 0x03 }, { CCI_REG8(0x01), 0x0b }, { CCI_REG8(0xf7), 0x01 },
	{ CCI_REG8(0xfc), 0x80 }, { CCI_REG8(0xfc), 0x80 }, { CCI_REG8(0xfc), 0x80 }, { CCI_REG8(0xfc), 0x8e },
	{ CCI_REG8(0xfe), 0x00 }, { CCI_REG8(0x87), 0x09 }, { CCI_REG8(0xee), 0x72 }, { CCI_REG8(0xfe), 0x01 },
	{ CCI_REG8(0x8c), 0x90 }, { CCI_REG8(0xfe), 0x00 }, { CCI_REG8(0x90), 0x00 }, { CCI_REG8(0x03), 0x04 },
	{ CCI_REG8(0x04), 0x7d }, { CCI_REG8(0x41), 0x04 }, { CCI_REG8(0x42), 0xf4 }, { CCI_REG8(0x05), 0x04 },
	{ CCI_REG8(0x06), 0x48 }, { CCI_REG8(0x07), 0x00 }, { CCI_REG8(0x08), 0x18 }, { CCI_REG8(0x9d), 0x18 },
	{ CCI_REG8(0x09), 0x00 }, { CCI_REG8(0x0a), 0x02 }, { CCI_REG8(0x0d), 0x04 }, { CCI_REG8(0x0e), 0xbc },
	{ CCI_REG8(0x19), 0x04 }, { CCI_REG8(0x24), 0x00 }, { CCI_REG8(0x56), 0x20 }, { CCI_REG8(0x5b), 0x00 },
	{ CCI_REG8(0x5e), 0x01 }, { CCI_REG8(0x21), 0x3c }, { CCI_REG8(0x44), 0x20 }, { CCI_REG8(0xcc), 0x01 },
	{ CCI_REG8(0x1a), 0x04 }, { CCI_REG8(0x1f), 0x11 }, { CCI_REG8(0x27), 0x30 }, { CCI_REG8(0x2b), 0x00 },
	{ CCI_REG8(0x33), 0x00 }, { CCI_REG8(0x53), 0x90 }, { CCI_REG8(0xe6), 0x50 }, { CCI_REG8(0x39), 0x07 },
	{ CCI_REG8(0x43), 0x04 }, { CCI_REG8(0x46), 0x2a }, { CCI_REG8(0x7c), 0xa0 }, { CCI_REG8(0xd0), 0xbe },
	{ CCI_REG8(0xd1), 0x60 }, { CCI_REG8(0xd2), 0x40 }, { CCI_REG8(0xd3), 0xf3 }, { CCI_REG8(0xde), 0x1d },
	{ CCI_REG8(0xcd), 0x05 }, { CCI_REG8(0xce), 0x6f }, { CCI_REG8(0xfc), 0x88 }, { CCI_REG8(0xfe), 0x10 },
	{ CCI_REG8(0xfe), 0x00 }, { CCI_REG8(0xfc), 0x8e }, { CCI_REG8(0xfe), 0x00 }, { CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xfe), 0x00 }, { CCI_REG8(0xfe), 0x00 }, { CCI_REG8(0xfc), 0x88 }, { CCI_REG8(0xfe), 0x10 },
	{ CCI_REG8(0xfe), 0x00 }, { CCI_REG8(0xfc), 0x8e }, { CCI_REG8(0xfe), 0x04 }, { CCI_REG8(0xe0), 0x01 },
	{ CCI_REG8(0xfe), 0x00 }, { CCI_REG8(0xfe), 0x01 }, { CCI_REG8(0x53), 0x44 }, { CCI_REG8(0x87), 0x53 },
	{ CCI_REG8(0x89), 0x03 }, { CCI_REG8(0xfe), 0x00 }, { CCI_REG8(0xb0), 0x74 }, { CCI_REG8(0xb1), 0x04 },
	{ CCI_REG8(0xb2), 0x00 }, { CCI_REG8(0xb6), 0x00 }, { CCI_REG8(0xfe), 0x04 }, { CCI_REG8(0xd8), 0x00 },
	{ CCI_REG8(0xc0), 0x40 }, { CCI_REG8(0xc0), 0x00 }, { CCI_REG8(0xc0), 0x00 }, { CCI_REG8(0xc0), 0x00 },
	{ CCI_REG8(0xc0), 0x60 }, { CCI_REG8(0xc0), 0x00 }, { CCI_REG8(0xc0), 0xc0 }, { CCI_REG8(0xc0), 0x2a },
	{ CCI_REG8(0xc0), 0x80 }, { CCI_REG8(0xc0), 0x00 }, { CCI_REG8(0xc0), 0x00 }, { CCI_REG8(0xc0), 0x40 },
	{ CCI_REG8(0xc0), 0xa0 }, { CCI_REG8(0xc0), 0x00 }, { CCI_REG8(0xc0), 0x90 }, { CCI_REG8(0xc0), 0x19 },
	{ CCI_REG8(0xc0), 0xc0 }, { CCI_REG8(0xc0), 0x00 }, { CCI_REG8(0xc0), 0xd0 }, { CCI_REG8(0xc0), 0x2f },
	{ CCI_REG8(0xc0), 0xe0 }, { CCI_REG8(0xc0), 0x00 }, { CCI_REG8(0xc0), 0x90 }, { CCI_REG8(0xc0), 0x39 },
	{ CCI_REG8(0xc0), 0x00 }, { CCI_REG8(0xc0), 0x01 }, { CCI_REG8(0xc0), 0x20 }, { CCI_REG8(0xc0), 0x04 },
	{ CCI_REG8(0xc0), 0x20 }, { CCI_REG8(0xc0), 0x01 }, { CCI_REG8(0xc0), 0xe0 }, { CCI_REG8(0xc0), 0x0f },
	{ CCI_REG8(0xc0), 0x40 }, { CCI_REG8(0xc0), 0x01 }, { CCI_REG8(0xc0), 0xe0 }, { CCI_REG8(0xc0), 0x1a },
	{ CCI_REG8(0xc0), 0x60 }, { CCI_REG8(0xc0), 0x01 }, { CCI_REG8(0xc0), 0x20 }, { CCI_REG8(0xc0), 0x25 },
	{ CCI_REG8(0xc0), 0x80 }, { CCI_REG8(0xc0), 0x01 }, { CCI_REG8(0xc0), 0xa0 }, { CCI_REG8(0xc0), 0x2c },
	{ CCI_REG8(0xc0), 0xa0 }, { CCI_REG8(0xc0), 0x01 }, { CCI_REG8(0xc0), 0xe0 }, { CCI_REG8(0xc0), 0x32 },
	{ CCI_REG8(0xc0), 0xc0 }, { CCI_REG8(0xc0), 0x01 }, { CCI_REG8(0xc0), 0x20 }, { CCI_REG8(0xc0), 0x38 },
	{ CCI_REG8(0xc0), 0xe0 }, { CCI_REG8(0xc0), 0x01 }, { CCI_REG8(0xc0), 0x60 }, { CCI_REG8(0xc0), 0x3c },
	{ CCI_REG8(0xc0), 0x00 }, { CCI_REG8(0xc0), 0x02 }, { CCI_REG8(0xc0), 0xa0 }, { CCI_REG8(0xc0), 0x40 },
	{ CCI_REG8(0xc0), 0x80 }, { CCI_REG8(0xc0), 0x02 }, { CCI_REG8(0xc0), 0x18 }, { CCI_REG8(0xc0), 0x5c },
	{ CCI_REG8(0xfe), 0x00 }, { CCI_REG8(0x9f), 0x10 }, { CCI_REG8(0xfe), 0x00 }, { CCI_REG8(0x26), 0x20 },
	{ CCI_REG8(0xfe), 0x01 }, { CCI_REG8(0x40), 0x22 }, { CCI_REG8(0x46), 0x7f }, { CCI_REG8(0x49), 0x0f },
	{ CCI_REG8(0x4a), 0xf0 }, { CCI_REG8(0xfe), 0x04 }, { CCI_REG8(0x14), 0x80 }, { CCI_REG8(0x15), 0x80 },
	{ CCI_REG8(0x16), 0x80 }, { CCI_REG8(0x17), 0x80 }, { CCI_REG8(0xfe), 0x01 }, { CCI_REG8(0x41), 0x20 },
	{ CCI_REG8(0x4c), 0x00 }, { CCI_REG8(0x4d), 0x0c }, { CCI_REG8(0x44), 0x08 }, { CCI_REG8(0x48), 0x03 },
	{ CCI_REG8(0xfe), 0x01 }, { CCI_REG8(0x90), 0x01 }, { CCI_REG8(0x91), 0x00 }, { CCI_REG8(0x92), 0x06 },
	{ CCI_REG8(0x93), 0x00 }, { CCI_REG8(0x94), 0x06 }, { CCI_REG8(0x95), 0x04 }, { CCI_REG8(0x96), 0xb0 },
	{ CCI_REG8(0x97), 0x06 }, { CCI_REG8(0x98), 0x40 }, { CCI_REG8(0xfe), 0x03 }, { CCI_REG8(0x01), 0x23 },
	{ CCI_REG8(0x03), 0xce }, { CCI_REG8(0x04), 0x48 }, { CCI_REG8(0x15), 0x00 }, { CCI_REG8(0x21), 0x10 },
	{ CCI_REG8(0x22), 0x05 }, { CCI_REG8(0x23), 0x20 }, { CCI_REG8(0x25), 0x20 }, { CCI_REG8(0x26), 0x08 },
	{ CCI_REG8(0x29), 0x06 }, { CCI_REG8(0x2a), 0x0a }, { CCI_REG8(0x2b), 0x08 }, { CCI_REG8(0xfe), 0x01 },
	{ CCI_REG8(0x8c), 0x10 }, { CCI_REG8(0xfe), 0x00 }, { CCI_REG8(0x3e), 0x00 },
};

/* vendor preview_setting() (last entry streams) */
static const struct cci_reg_sequence gc02m1b_mode_regs[] = {
	{ CCI_REG8(0x41), 0x04 }, { CCI_REG8(0x42), 0xf4 }, { CCI_REG8(0x05), 0x04 }, { CCI_REG8(0x06), 0x48 },
	{ CCI_REG8(0x07), 0x00 }, { CCI_REG8(0x08), 0x18 }, { CCI_REG8(0x9d), 0x18 }, { CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0x3e), 0x90 }, { CCI_REG8(0x17), 0x80 },
};

#define to_gc02m1b(__sd) container_of(__sd, struct gc02m1b, sd)

static int gc02m1b_read_chip_id(struct gc02m1b *sensor, u32 *id)
{
	u64 hi, lo;
	int ret;

	ret = cci_read(sensor->regmap, GC02M1B_REG_CHIP_ID_H, &hi, NULL);
	if (ret)
		return ret;
	ret = cci_read(sensor->regmap, GC02M1B_REG_CHIP_ID_L, &lo, NULL);
	if (ret)
		return ret;
	*id = (hi << 8) | lo;
	return 0;
}

static int gc02m1b_set_gain(struct gc02m1b *sensor, u32 gain)
{
	static const struct {
		u16 min_ireg;
		u8 coarse;
	} steps[] = {
		{ 1024, 0x00 },
		{ 1536, 0x01 },
		{ 2035, 0x02 },
		{ 2519, 0x03 },
		{ 3165, 0x04 },
		{ 3626, 0x05 },
		{ 4148, 0x06 },
		{ 4593, 0x07 },
		{ 5095, 0x08 },
		{ 5696, 0x09 },
		{ 6270, 0x0a },
		{ 6714, 0x0b },
		{ 7210, 0x0c },
		{ 7686, 0x0d },
		{ 8214, 0x0e },
		{ 10337, 0x0f },
	};
	unsigned int i;
	u32 ireg, pregain;
	int ret = 0;

	gain = clamp_t(u32, gain, GC02M1B_ANA_GAIN_MIN,
		       GC02M1B_ANA_GAIN_MAX);
	ireg = gain << 4;

	for (i = ARRAY_SIZE(steps) - 1; i > 0; i--) {
		if (ireg >= steps[i].min_ireg)
			break;
	}

	pregain = 1024 * ireg / steps[i].min_ireg;
	cci_write(sensor->regmap, GC02M1B_REG_PAGE, 0x00, &ret);
	cci_write(sensor->regmap, CCI_REG8(0xb6), steps[i].coarse, &ret);
	cci_write(sensor->regmap, CCI_REG8(0xb1), (pregain >> 8) & 0x3f, &ret);
	cci_write(sensor->regmap, CCI_REG8(0xb2), pregain & 0xff, &ret);
	return ret;
}

static int gc02m1b_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct gc02m1b *sensor = container_of(ctrl->handler, struct gc02m1b,
					     ctrl_handler);
	s64 max;
	int ret = 0;

	switch (ctrl->id) {
	case V4L2_CID_VBLANK:
		max = GC02M1B_HEIGHT + ctrl->val - GC02M1B_EXPOSURE_MARGIN;
		__v4l2_ctrl_modify_range(sensor->exposure,
					 sensor->exposure->minimum, max, 1,
					 min_t(s64, sensor->exposure->val, max));
		break;
	}

	/* Only program the sensor while it is powered for streaming. */
	if (!pm_runtime_get_if_in_use(sensor->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		cci_write(sensor->regmap, GC02M1B_REG_PAGE, 0x00, &ret);
		cci_write(sensor->regmap, GC02M1B_REG_EXPOSURE_H,
			  (ctrl->val >> 8) & 0x3f, &ret);
		cci_write(sensor->regmap, GC02M1B_REG_EXPOSURE_L,
			  ctrl->val & 0xff, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = gc02m1b_set_gain(sensor, ctrl->val);
		break;
	}

	pm_runtime_put(sensor->dev);
	return ret;
}

static const struct v4l2_ctrl_ops gc02m1b_ctrl_ops = {
	.s_ctrl = gc02m1b_set_ctrl,
};

static int gc02m1b_init_controls(struct gc02m1b *sensor)
{
	struct v4l2_ctrl_handler *hdlr = &sensor->ctrl_handler;
	struct v4l2_ctrl *ctrl;
	int ret;

	sensor->link_freq_val = GC02M1B_LINK_FREQ;
	ret = v4l2_ctrl_handler_init(hdlr, 8);
	if (ret)
		return ret;

	sensor->link_freq = v4l2_ctrl_new_int_menu(hdlr, NULL,
						   V4L2_CID_LINK_FREQ, 0, 0,
						   &sensor->link_freq_val);
	if (sensor->link_freq)
		sensor->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	sensor->pixel_rate = v4l2_ctrl_new_std(hdlr, NULL, V4L2_CID_PIXEL_RATE,
					       GC02M1B_PIXEL_RATE,
					       GC02M1B_PIXEL_RATE, 1,
					       GC02M1B_PIXEL_RATE);
	if (sensor->pixel_rate)
		sensor->pixel_rate->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	sensor->vblank = v4l2_ctrl_new_std(hdlr, NULL, V4L2_CID_VBLANK, 8,
					   15183, 1,
					   76);
	sensor->hblank = v4l2_ctrl_new_std(hdlr, NULL, V4L2_CID_HBLANK,
					   GC02M1B_HBLANK, GC02M1B_HBLANK, 1, 0);
	sensor->exposure = v4l2_ctrl_new_std(hdlr, &gc02m1b_ctrl_ops,
					     V4L2_CID_EXPOSURE,
					     GC02M1B_EXPOSURE_MIN, 0x3fff, 1,
					     GC02M1B_EXPOSURE_DEFAULT);
	sensor->analogue_gain = v4l2_ctrl_new_std(hdlr, &gc02m1b_ctrl_ops,
						  V4L2_CID_ANALOGUE_GAIN,
						  GC02M1B_ANA_GAIN_MIN,
						  GC02M1B_ANA_GAIN_MAX, 1,
						  GC02M1B_ANA_GAIN_DEFAULT);
	ctrl = v4l2_ctrl_new_std_menu(hdlr, NULL,
				      V4L2_CID_CAMERA_ORIENTATION,
				      V4L2_CAMERA_ORIENTATION_EXTERNAL, 0,
				      V4L2_CAMERA_ORIENTATION_BACK);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	ctrl = v4l2_ctrl_new_std(hdlr, NULL,
				 V4L2_CID_CAMERA_SENSOR_ROTATION,
				 GC02M1B_ROTATION, GC02M1B_ROTATION, 1,
				 GC02M1B_ROTATION);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	if (hdlr->error) {
		ret = hdlr->error;
		v4l2_ctrl_handler_free(hdlr);
		return ret;
	}
	sensor->sd.ctrl_handler = hdlr;
	return 0;
}

static int gc02m1b_start_streaming(struct gc02m1b *sensor)
{
	int ret = 0;

	if (!sensor->initialized)
		cci_multi_reg_write(sensor->regmap, gc02m1b_init_regs,
				    ARRAY_SIZE(gc02m1b_init_regs), &ret);
	if (!ret)
		ret = __v4l2_ctrl_handler_setup(sensor->sd.ctrl_handler);
	if (!ret)
		cci_multi_reg_write(sensor->regmap, gc02m1b_mode_regs,
				    ARRAY_SIZE(gc02m1b_mode_regs), &ret);
	sensor->initialized = !ret;
	return ret;
}

static int gc02m1b_stop_streaming(struct gc02m1b *sensor)
{
	int ret = 0;

	cci_write(sensor->regmap, GC02M1B_REG_PAGE, 0x00, &ret);
	cci_write(sensor->regmap, GC02M1B_REG_STREAM, GC02M1B_STREAM_OFF, &ret);
	return ret;
}

static int gc02m1b_set_stream(struct v4l2_subdev *sd, int enable)
{
	struct gc02m1b *sensor = to_gc02m1b(sd);
	int ret = 0;

	mutex_lock(&sensor->lock);
	if (enable) {
		ret = pm_runtime_resume_and_get(sensor->dev);
		if (ret < 0)
			goto out;
		ret = gc02m1b_start_streaming(sensor);
		if (ret) {
			pm_runtime_put_autosuspend(sensor->dev);
			goto out;
		}
		sensor->streaming = true;
	} else {
		ret = gc02m1b_stop_streaming(sensor);
		if (ret)
			sensor->initialized = false;
		sensor->streaming = false;
		pm_runtime_put_autosuspend(sensor->dev);
	}
out:
	mutex_unlock(&sensor->lock);
	return ret;
}

static int gc02m1b_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct gc02m1b *sensor = to_gc02m1b(sd);
	int ret;

	/* vendor sequence: RST low, DOVDD, AVDD, MCLK, RST high */
	gpiod_set_value_cansleep(sensor->reset, 1);
	usleep_range(1000, 2000);

	ret = regulator_bulk_enable(ARRAY_SIZE(gc02m1b_supplies),
				    sensor->supplies);
	if (ret)
		return ret;
	usleep_range(1000, 2000);

	ret = clk_prepare_enable(sensor->xclk);
	if (ret) {
		regulator_bulk_disable(ARRAY_SIZE(gc02m1b_supplies),
				       sensor->supplies);
		return ret;
	}
	usleep_range(2000, 3000);

	gpiod_set_value_cansleep(sensor->reset, 0);
	usleep_range(5000, 6000);
	return 0;
}

static int gc02m1b_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct gc02m1b *sensor = to_gc02m1b(sd);

	sensor->initialized = false;
	gpiod_set_value_cansleep(sensor->reset, 1);
	clk_disable_unprepare(sensor->xclk);
	regulator_bulk_disable(ARRAY_SIZE(gc02m1b_supplies),
			       sensor->supplies);
	return 0;
}

static DEFINE_RUNTIME_DEV_PM_OPS(gc02m1b_pm_ops, gc02m1b_power_off,
				 gc02m1b_power_on, NULL);

static int gc02m1b_enum_mbus_code(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *sd_state,
				  struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index > 0)
		return -EINVAL;
	code->code = MEDIA_BUS_FMT_Y10_1X10;
	return 0;
}

static int gc02m1b_enum_frame_size(struct v4l2_subdev *sd,
				   struct v4l2_subdev_state *sd_state,
				   struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index > 0)
		return -EINVAL;
	fse->min_width = GC02M1B_WIDTH;
	fse->max_width = GC02M1B_WIDTH;
	fse->min_height = GC02M1B_HEIGHT;
	fse->max_height = GC02M1B_HEIGHT;
	return 0;
}

static int gc02m1b_set_pad_format(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *sd_state,
				  struct v4l2_subdev_format *fmt)
{
	struct v4l2_mbus_framefmt *framefmt;

	if (fmt->pad != 0)
		return -EINVAL;

	fmt->format.width = GC02M1B_WIDTH;
	fmt->format.height = GC02M1B_HEIGHT;
	fmt->format.field = V4L2_FIELD_NONE;
	if (fmt->format.code != MEDIA_BUS_FMT_Y10_1X10)
		fmt->format.code = MEDIA_BUS_FMT_Y10_1X10;
	framefmt = v4l2_subdev_state_get_format(sd_state, 0);
	*framefmt = fmt->format;
	return 0;
}

static int gc02m1b_entity_init_state(struct v4l2_subdev *sd,
				     struct v4l2_subdev_state *sd_state)
{
	struct v4l2_subdev_format fmt = { };

	fmt.which = sd_state ? V4L2_SUBDEV_FORMAT_TRY :
				V4L2_SUBDEV_FORMAT_ACTIVE;
	fmt.format.code = MEDIA_BUS_FMT_Y10_1X10;
	fmt.format.width = GC02M1B_WIDTH;
	fmt.format.height = GC02M1B_HEIGHT;
	return gc02m1b_set_pad_format(sd, sd_state, &fmt);
}

static int gc02m1b_get_selection(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *sd_state,
				 struct v4l2_subdev_selection *sel)
{
	if (sel->pad != 0)
		return -EINVAL;

	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
	case V4L2_SEL_TGT_NATIVE_SIZE:
		sel->r.left = 0;
		sel->r.top = 0;
		sel->r.width = GC02M1B_WIDTH;
		sel->r.height = GC02M1B_HEIGHT;
		return 0;
	default:
		return -EINVAL;
	}
}

static const struct v4l2_subdev_pad_ops gc02m1b_pad_ops = {
	.enum_mbus_code = gc02m1b_enum_mbus_code,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = gc02m1b_set_pad_format,
	.enum_frame_size = gc02m1b_enum_frame_size,
	.get_selection = gc02m1b_get_selection,
};

static const struct v4l2_subdev_video_ops gc02m1b_video_ops = {
	.s_stream = gc02m1b_set_stream,
};

static const struct v4l2_subdev_ops gc02m1b_subdev_ops = {
	.pad = &gc02m1b_pad_ops,
	.video = &gc02m1b_video_ops,
};

static const struct v4l2_subdev_internal_ops gc02m1b_internal_ops = {
	.init_state = gc02m1b_entity_init_state,
};

static int gc02m1b_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct gc02m1b *sensor;
	u32 chip_id = 0;
	int ret;

	sensor = devm_kzalloc(dev, sizeof(*sensor), GFP_KERNEL);
	if (!sensor)
		return -ENOMEM;
	sensor->dev = dev;

	sensor->regmap = devm_cci_regmap_init_i2c(client, 8);
	if (IS_ERR(sensor->regmap))
		return dev_err_probe(dev, PTR_ERR(sensor->regmap),
				     "failed to init i2c regmap\n");

	sensor->xclk = devm_clk_get(dev, NULL);
	if (IS_ERR(sensor->xclk))
		return dev_err_probe(dev, PTR_ERR(sensor->xclk),
				     "failed to get clock\n");

	memcpy(sensor->supplies, gc02m1b_supplies, sizeof(gc02m1b_supplies));
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(gc02m1b_supplies),
				      sensor->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get regulators\n");

	sensor->reset = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(sensor->reset))
		return dev_err_probe(dev, PTR_ERR(sensor->reset),
				     "failed to get reset gpio\n");

	v4l2_i2c_subdev_init(&sensor->sd, client, &gc02m1b_subdev_ops);
	sensor->sd.internal_ops = &gc02m1b_internal_ops;
	sensor->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE |
			    V4L2_SUBDEV_FL_HAS_EVENTS;
	sensor->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	sensor->pad.flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&sensor->sd.entity, 1, &sensor->pad);
	if (ret)
		return ret;

	mutex_init(&sensor->lock);

	ret = gc02m1b_power_on(dev);
	if (ret)
		return dev_err_probe(dev, ret, "power on failed\n");

	ret = gc02m1b_read_chip_id(sensor, &chip_id);
	if (ret) {
		dev_err(dev, "failed to read chip id: %d\n", ret);
		goto err_power;
	}
	if ((chip_id + 1) != GC02M1B_CHIP_ID) {
		dev_err(dev, "chip id mismatch: 0x%04x != 0x%04x\n",
			chip_id, GC02M1B_CHIP_ID);
		ret = -ENXIO;
		goto err_power;
	}
	dev_info(dev, "GC02M1B chip id 0x%04x detected\n", chip_id);

	ret = gc02m1b_init_controls(sensor);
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

	dev_info(dev, "GC02M1B %dx%d sensor registered\n",
		 GC02M1B_WIDTH, GC02M1B_HEIGHT);
	return 0;

err_pm:
	pm_runtime_disable(dev);
err_ctrl:
	v4l2_ctrl_handler_free(&sensor->ctrl_handler);
err_power:
	gc02m1b_power_off(dev);
	media_entity_cleanup(&sensor->sd.entity);
	return ret;
}

static void gc02m1b_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct gc02m1b *sensor = to_gc02m1b(sd);

	v4l2_async_unregister_subdev(sd);
	pm_runtime_disable(sensor->dev);
	if (!pm_runtime_status_suspended(sensor->dev))
		gc02m1b_power_off(sensor->dev);
	pm_runtime_set_suspended(sensor->dev);
	v4l2_ctrl_handler_free(&sensor->ctrl_handler);
	media_entity_cleanup(&sd->entity);
}

static const struct of_device_id gc02m1b_of_match[] = {
	{ .compatible = "galaxycore,gc02m1b" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, gc02m1b_of_match);

static const struct i2c_device_id gc02m1b_id[] = {
	{ "gc02m1b" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, gc02m1b_id);

static struct i2c_driver gc02m1b_i2c_driver = {
	.driver = {
		.name = "gc02m1b",
		.pm = pm_sleep_ptr(&gc02m1b_pm_ops),
		.of_match_table = gc02m1b_of_match,
	},
	.probe = gc02m1b_probe,
	.remove = gc02m1b_remove,
	.id_table = gc02m1b_id,
};

module_i2c_driver(gc02m1b_i2c_driver);

MODULE_DESCRIPTION("GalaxyCore GC02M1B MIPI CSI-2 sensor driver");
MODULE_LICENSE("GPL");
