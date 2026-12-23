// SPDX-License-Identifier: GPL-2.0-only
/*
 * GalaxyCore GC02K0 2 MP RAW MIPI CSI-2 sensor driver.
 *
 * PECM30 rear auxiliary camera (cam3 on i2c4, 7-bit address 0x37).
 * Single 1600x1200 mode, 1-lane MIPI, 24 MHz MCLK from CAMTG3.
 *
 * Bring-up driver: register tables taken from the OPPO vendor driver
 * (gc02k0_mipi_raw/gc02k0mipi_Sensor.c).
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

#define GC02K0_REG_PAGE		CCI_REG8(0xfe)
#define GC02K0_REG_STREAM		CCI_REG8(0xed)
#define GC02K0_STREAM_ON		0x90
#define GC02K0_STREAM_OFF		0x00

#define GC02K0_REG_CHIP_ID_H	CCI_REG8(0xf0)
#define GC02K0_REG_CHIP_ID_L	CCI_REG8(0xf1)
#define GC02K0_CHIP_ID		0x2385

/* Exposure in lines: 0x03[13:8], 0x04[7:0] (vendor set_shutter()). */
#define GC02K0_REG_EXPOSURE_H	CCI_REG8(0x03)
#define GC02K0_REG_EXPOSURE_L	CCI_REG8(0x04)
#define GC02K0_EXPOSURE_MIN	6
#define GC02K0_EXPOSURE_MARGIN	16
#define GC02K0_EXPOSURE_DEFAULT	0x0400

#define GC02K0_WIDTH		1600
#define GC02K0_HEIGHT		1200
#define GC02K0_HBLANK		0
#define GC02K0_LINK_FREQ	328000000
#define GC02K0_PIXEL_RATE	65600000

/* Analogue gain code: 64 = 1x, 512 = 8x (vendor min_gain/max_gain). */
#define GC02K0_ANA_GAIN_MIN	64
#define GC02K0_ANA_GAIN_MAX	512
#define GC02K0_ANA_GAIN_DEFAULT	64

#define GC02K0_ROTATION		0

struct gc02k0 {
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

static const struct regulator_bulk_data gc02k0_supplies[] = {
	{ .supply = "dovdd" },
	{ .supply = "avdd" },
};

/* vendor init table, 82 entries */
static const struct cci_reg_sequence gc02k0_init_regs[] = {
	{ CCI_REG8(0xfe), 0x00 }, { CCI_REG8(0xfe), 0x00 }, { CCI_REG8(0xfe), 0x00 }, { CCI_REG8(0xf2), 0x02 },
	{ CCI_REG8(0xf4), 0x03 }, { CCI_REG8(0xf7), 0x01 }, { CCI_REG8(0xf8), 0x28 }, { CCI_REG8(0xf9), 0x02 },
	{ CCI_REG8(0xfa), 0x08 }, { CCI_REG8(0xfc), 0x8e }, { CCI_REG8(0xe7), 0xcc }, { CCI_REG8(0x88), 0x03 },
	{ CCI_REG8(0x03), 0x04 }, { CCI_REG8(0x04), 0x80 }, { CCI_REG8(0x05), 0x02 }, { CCI_REG8(0x06), 0x86 },
	{ CCI_REG8(0x07), 0x00 }, { CCI_REG8(0x08), 0x10 }, { CCI_REG8(0x09), 0x00 }, { CCI_REG8(0x0a), 0x04 },
	{ CCI_REG8(0x0b), 0x00 }, { CCI_REG8(0x0c), 0x02 }, { CCI_REG8(0x17), 0xd4 }, { CCI_REG8(0x18), 0x02 },
	{ CCI_REG8(0x19), 0x17 }, { CCI_REG8(0x1c), 0x18 }, { CCI_REG8(0x20), 0x73 }, { CCI_REG8(0x21), 0x38 },
	{ CCI_REG8(0x22), 0xa2 }, { CCI_REG8(0x29), 0x20 }, { CCI_REG8(0x2f), 0x14 }, { CCI_REG8(0x3f), 0x40 },
	{ CCI_REG8(0xcd), 0x94 }, { CCI_REG8(0xce), 0x45 }, { CCI_REG8(0xd1), 0x0c }, { CCI_REG8(0xd7), 0x9b },
	{ CCI_REG8(0xd8), 0x99 }, { CCI_REG8(0xda), 0x3b }, { CCI_REG8(0xd9), 0xb5 }, { CCI_REG8(0xdb), 0x75 },
	{ CCI_REG8(0xe3), 0x1b }, { CCI_REG8(0xe4), 0xf8 }, { CCI_REG8(0x40), 0x22 }, { CCI_REG8(0x43), 0x07 },
	{ CCI_REG8(0x4e), 0x3c }, { CCI_REG8(0x4f), 0x00 }, { CCI_REG8(0x68), 0x00 }, { CCI_REG8(0xb0), 0x46 },
	{ CCI_REG8(0xb1), 0x01 }, { CCI_REG8(0xb2), 0x00 }, { CCI_REG8(0xb6), 0x00 }, { CCI_REG8(0x90), 0x01 },
	{ CCI_REG8(0x92), 0x03 }, { CCI_REG8(0x94), 0x05 }, { CCI_REG8(0x95), 0x04 }, { CCI_REG8(0x96), 0xb0 },
	{ CCI_REG8(0x97), 0x06 }, { CCI_REG8(0x98), 0x40 }, { CCI_REG8(0xfe), 0x00 }, { CCI_REG8(0xed), 0x00 },
	{ CCI_REG8(0xfe), 0x03 }, { CCI_REG8(0x01), 0x03 }, { CCI_REG8(0x02), 0x84 }, { CCI_REG8(0x03), 0xd0 },
	{ CCI_REG8(0x04), 0x04 }, { CCI_REG8(0x05), 0x00 }, { CCI_REG8(0x06), 0x80 }, { CCI_REG8(0x11), 0x2b },
	{ CCI_REG8(0x12), 0xd0 }, { CCI_REG8(0x13), 0x07 }, { CCI_REG8(0x15), 0x00 }, { CCI_REG8(0x1b), 0x10 },
	{ CCI_REG8(0x1c), 0x10 }, { CCI_REG8(0x21), 0x08 }, { CCI_REG8(0x22), 0x05 }, { CCI_REG8(0x23), 0x13 },
	{ CCI_REG8(0x24), 0x02 }, { CCI_REG8(0x25), 0x13 }, { CCI_REG8(0x26), 0x06 }, { CCI_REG8(0x29), 0x06 },
	{ CCI_REG8(0x2a), 0x12 }, { CCI_REG8(0x2b), 0x08 },
};

/* vendor preview_setting() (last entry streams) */
static const struct cci_reg_sequence gc02k0_mode_regs[] = {
	{ CCI_REG8(0xfe), 0x00 }, { CCI_REG8(0xed), 0x90 },
};

#define to_gc02k0(__sd) container_of(__sd, struct gc02k0, sd)

static int gc02k0_read_chip_id(struct gc02k0 *sensor, u32 *id)
{
	u64 hi, lo;
	int ret;

	ret = cci_read(sensor->regmap, GC02K0_REG_CHIP_ID_H, &hi, NULL);
	if (ret)
		return ret;
	ret = cci_read(sensor->regmap, GC02K0_REG_CHIP_ID_L, &lo, NULL);
	if (ret)
		return ret;
	*id = (hi << 8) | lo;
	return 0;
}

static int gc02k0_set_gain(struct gc02k0 *sensor, u32 gain)
{
	static const struct {
		u16 min_gain;
		u8 coarse;
		u8 reg20;
		u8 reg22;
	} steps[] = {
		{ 64, 0x00, 0x73, 0xa2 },
		{ 92, 0x01, 0x73, 0xa2 },
		{ 127, 0x02, 0x73, 0xa2 },
		{ 183, 0x03, 0x73, 0xa2 },
		{ 257, 0x04, 0x73, 0xa3 },
		{ 369, 0x05, 0x74, 0xa3 },
		{ 531, 0x06, 0x74, 0xa3 },
		{ 750, 0x07, 0x74, 0xa3 },
		{ 1092, 0x08, 0x75, 0xa4 },
	};
	unsigned int i;
	u32 pregain;
	int ret = 0;

	gain = clamp_t(u32, gain, GC02K0_ANA_GAIN_MIN, GC02K0_ANA_GAIN_MAX);

	for (i = ARRAY_SIZE(steps) - 1; i > 0; i--) {
		if (gain >= steps[i].min_gain)
			break;
	}

	pregain = 256 * gain / steps[i].min_gain;
	cci_write(sensor->regmap, GC02K0_REG_PAGE, 0x00, &ret);
	cci_write(sensor->regmap, CCI_REG8(0x20), steps[i].reg20, &ret);
	cci_write(sensor->regmap, CCI_REG8(0x22), steps[i].reg22, &ret);
	cci_write(sensor->regmap, CCI_REG8(0xb6), steps[i].coarse, &ret);
	cci_write(sensor->regmap, CCI_REG8(0xb1), (pregain >> 8) & 0xff, &ret);
	cci_write(sensor->regmap, CCI_REG8(0xb2), pregain & 0xff, &ret);
	return ret;
}

static int gc02k0_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct gc02k0 *sensor = container_of(ctrl->handler, struct gc02k0,
					     ctrl_handler);
	s64 max;
	int ret = 0;

	switch (ctrl->id) {
	case V4L2_CID_VBLANK:
		max = GC02K0_HEIGHT + ctrl->val - GC02K0_EXPOSURE_MARGIN;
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
		cci_write(sensor->regmap, GC02K0_REG_PAGE, 0x00, &ret);
		cci_write(sensor->regmap, GC02K0_REG_EXPOSURE_H,
			  (ctrl->val >> 8) & 0x3f, &ret);
		cci_write(sensor->regmap, GC02K0_REG_EXPOSURE_L,
			  ctrl->val & 0xff, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = gc02k0_set_gain(sensor, ctrl->val);
		break;
	}

	pm_runtime_put(sensor->dev);
	return ret;
}

static const struct v4l2_ctrl_ops gc02k0_ctrl_ops = {
	.s_ctrl = gc02k0_set_ctrl,
};

static int gc02k0_init_controls(struct gc02k0 *sensor)
{
	struct v4l2_ctrl_handler *hdlr = &sensor->ctrl_handler;
	struct v4l2_ctrl *ctrl;
	int ret;

	sensor->link_freq_val = GC02K0_LINK_FREQ;
	ret = v4l2_ctrl_handler_init(hdlr, 8);
	if (ret)
		return ret;

	sensor->link_freq = v4l2_ctrl_new_int_menu(hdlr, NULL,
						   V4L2_CID_LINK_FREQ, 0, 0,
						   &sensor->link_freq_val);
	if (sensor->link_freq)
		sensor->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	sensor->pixel_rate = v4l2_ctrl_new_std(hdlr, NULL, V4L2_CID_PIXEL_RATE,
					       GC02K0_PIXEL_RATE,
					       GC02K0_PIXEL_RATE, 1,
					       GC02K0_PIXEL_RATE);
	if (sensor->pixel_rate)
		sensor->pixel_rate->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	sensor->vblank = v4l2_ctrl_new_std(hdlr, NULL, V4L2_CID_VBLANK, 8,
					   8223, 1,
					   48);
	sensor->hblank = v4l2_ctrl_new_std(hdlr, NULL, V4L2_CID_HBLANK,
					   GC02K0_HBLANK, GC02K0_HBLANK, 1, 0);
	sensor->exposure = v4l2_ctrl_new_std(hdlr, &gc02k0_ctrl_ops,
					     V4L2_CID_EXPOSURE,
					     GC02K0_EXPOSURE_MIN, 0x3fff, 1,
					     GC02K0_EXPOSURE_DEFAULT);
	sensor->analogue_gain = v4l2_ctrl_new_std(hdlr, &gc02k0_ctrl_ops,
						  V4L2_CID_ANALOGUE_GAIN,
						  GC02K0_ANA_GAIN_MIN,
						  GC02K0_ANA_GAIN_MAX, 1,
						  GC02K0_ANA_GAIN_DEFAULT);
	ctrl = v4l2_ctrl_new_std_menu(hdlr, NULL,
				      V4L2_CID_CAMERA_ORIENTATION,
				      V4L2_CAMERA_ORIENTATION_EXTERNAL, 0,
				      V4L2_CAMERA_ORIENTATION_BACK);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	ctrl = v4l2_ctrl_new_std(hdlr, NULL,
				 V4L2_CID_CAMERA_SENSOR_ROTATION,
				 GC02K0_ROTATION, GC02K0_ROTATION, 1,
				 GC02K0_ROTATION);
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

static int gc02k0_start_streaming(struct gc02k0 *sensor)
{
	int ret = 0;

	if (!sensor->initialized)
		cci_multi_reg_write(sensor->regmap, gc02k0_init_regs,
				    ARRAY_SIZE(gc02k0_init_regs), &ret);
	if (!ret)
		ret = __v4l2_ctrl_handler_setup(sensor->sd.ctrl_handler);
	if (!ret)
		cci_multi_reg_write(sensor->regmap, gc02k0_mode_regs,
				    ARRAY_SIZE(gc02k0_mode_regs), &ret);
	sensor->initialized = !ret;
	return ret;
}

static int gc02k0_stop_streaming(struct gc02k0 *sensor)
{
	int ret = 0;

	cci_write(sensor->regmap, GC02K0_REG_PAGE, 0x00, &ret);
	cci_write(sensor->regmap, GC02K0_REG_STREAM, GC02K0_STREAM_OFF, &ret);
	return ret;
}

static int gc02k0_set_stream(struct v4l2_subdev *sd, int enable)
{
	struct gc02k0 *sensor = to_gc02k0(sd);
	int ret = 0;

	mutex_lock(&sensor->lock);
	if (enable) {
		ret = pm_runtime_resume_and_get(sensor->dev);
		if (ret < 0)
			goto out;
		ret = gc02k0_start_streaming(sensor);
		if (ret) {
			pm_runtime_put_autosuspend(sensor->dev);
			goto out;
		}
		sensor->streaming = true;
	} else {
		ret = gc02k0_stop_streaming(sensor);
		if (ret)
			sensor->initialized = false;
		sensor->streaming = false;
		pm_runtime_put_autosuspend(sensor->dev);
	}
out:
	mutex_unlock(&sensor->lock);
	return ret;
}

static int gc02k0_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct gc02k0 *sensor = to_gc02k0(sd);
	int ret;

	/* vendor sequence: RST low, DOVDD, AVDD, MCLK, RST high */
	gpiod_set_value_cansleep(sensor->reset, 1);
	usleep_range(1000, 2000);

	ret = regulator_bulk_enable(ARRAY_SIZE(gc02k0_supplies),
				    sensor->supplies);
	if (ret)
		return ret;
	usleep_range(1000, 2000);

	ret = clk_prepare_enable(sensor->xclk);
	if (ret) {
		regulator_bulk_disable(ARRAY_SIZE(gc02k0_supplies),
				       sensor->supplies);
		return ret;
	}
	usleep_range(2000, 3000);

	gpiod_set_value_cansleep(sensor->reset, 0);
	usleep_range(5000, 6000);
	return 0;
}

static int gc02k0_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct gc02k0 *sensor = to_gc02k0(sd);

	sensor->initialized = false;
	gpiod_set_value_cansleep(sensor->reset, 1);
	clk_disable_unprepare(sensor->xclk);
	regulator_bulk_disable(ARRAY_SIZE(gc02k0_supplies),
			       sensor->supplies);
	return 0;
}

static DEFINE_RUNTIME_DEV_PM_OPS(gc02k0_pm_ops, gc02k0_power_off,
				 gc02k0_power_on, NULL);

static int gc02k0_enum_mbus_code(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *sd_state,
				  struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index > 0)
		return -EINVAL;
	code->code = MEDIA_BUS_FMT_SBGGR10_1X10;
	return 0;
}

static int gc02k0_enum_frame_size(struct v4l2_subdev *sd,
				   struct v4l2_subdev_state *sd_state,
				   struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index > 0)
		return -EINVAL;
	fse->min_width = GC02K0_WIDTH;
	fse->max_width = GC02K0_WIDTH;
	fse->min_height = GC02K0_HEIGHT;
	fse->max_height = GC02K0_HEIGHT;
	return 0;
}

static int gc02k0_set_pad_format(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *sd_state,
				  struct v4l2_subdev_format *fmt)
{
	struct v4l2_mbus_framefmt *framefmt;

	if (fmt->pad != 0)
		return -EINVAL;

	fmt->format.width = GC02K0_WIDTH;
	fmt->format.height = GC02K0_HEIGHT;
	fmt->format.field = V4L2_FIELD_NONE;
	if (fmt->format.code != MEDIA_BUS_FMT_SBGGR10_1X10)
		fmt->format.code = MEDIA_BUS_FMT_SBGGR10_1X10;
	framefmt = v4l2_subdev_state_get_format(sd_state, 0);
	*framefmt = fmt->format;
	return 0;
}

static int gc02k0_entity_init_state(struct v4l2_subdev *sd,
				     struct v4l2_subdev_state *sd_state)
{
	struct v4l2_subdev_format fmt = { };

	fmt.which = sd_state ? V4L2_SUBDEV_FORMAT_TRY :
				V4L2_SUBDEV_FORMAT_ACTIVE;
	fmt.format.code = MEDIA_BUS_FMT_SBGGR10_1X10;
	fmt.format.width = GC02K0_WIDTH;
	fmt.format.height = GC02K0_HEIGHT;
	return gc02k0_set_pad_format(sd, sd_state, &fmt);
}

static int gc02k0_get_selection(struct v4l2_subdev *sd,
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
		sel->r.width = GC02K0_WIDTH;
		sel->r.height = GC02K0_HEIGHT;
		return 0;
	default:
		return -EINVAL;
	}
}

static const struct v4l2_subdev_pad_ops gc02k0_pad_ops = {
	.enum_mbus_code = gc02k0_enum_mbus_code,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = gc02k0_set_pad_format,
	.enum_frame_size = gc02k0_enum_frame_size,
	.get_selection = gc02k0_get_selection,
};

static const struct v4l2_subdev_video_ops gc02k0_video_ops = {
	.s_stream = gc02k0_set_stream,
};

static const struct v4l2_subdev_ops gc02k0_subdev_ops = {
	.pad = &gc02k0_pad_ops,
	.video = &gc02k0_video_ops,
};

static const struct v4l2_subdev_internal_ops gc02k0_internal_ops = {
	.init_state = gc02k0_entity_init_state,
};

static int gc02k0_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct gc02k0 *sensor;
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

	memcpy(sensor->supplies, gc02k0_supplies, sizeof(gc02k0_supplies));
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(gc02k0_supplies),
				      sensor->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get regulators\n");

	sensor->reset = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(sensor->reset))
		return dev_err_probe(dev, PTR_ERR(sensor->reset),
				     "failed to get reset gpio\n");

	v4l2_i2c_subdev_init(&sensor->sd, client, &gc02k0_subdev_ops);
	sensor->sd.internal_ops = &gc02k0_internal_ops;
	sensor->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE |
			    V4L2_SUBDEV_FL_HAS_EVENTS;
	sensor->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	sensor->pad.flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&sensor->sd.entity, 1, &sensor->pad);
	if (ret)
		return ret;

	mutex_init(&sensor->lock);

	ret = gc02k0_power_on(dev);
	if (ret)
		return dev_err_probe(dev, ret, "power on failed\n");

	ret = gc02k0_read_chip_id(sensor, &chip_id);
	if (ret) {
		dev_err(dev, "failed to read chip id: %d\n", ret);
		goto err_power;
	}
	if ((chip_id & 0xffef) != GC02K0_CHIP_ID) {
		dev_err(dev, "chip id mismatch: 0x%04x != 0x%04x\n",
			chip_id, GC02K0_CHIP_ID);
		ret = -ENXIO;
		goto err_power;
	}
	dev_info(dev, "GC02K0 chip id 0x%04x detected\n", chip_id);

	ret = gc02k0_init_controls(sensor);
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

	dev_info(dev, "GC02K0 %dx%d sensor registered\n",
		 GC02K0_WIDTH, GC02K0_HEIGHT);
	return 0;

err_pm:
	pm_runtime_disable(dev);
err_ctrl:
	v4l2_ctrl_handler_free(&sensor->ctrl_handler);
err_power:
	gc02k0_power_off(dev);
	media_entity_cleanup(&sensor->sd.entity);
	return ret;
}

static void gc02k0_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct gc02k0 *sensor = to_gc02k0(sd);

	v4l2_async_unregister_subdev(sd);
	pm_runtime_disable(sensor->dev);
	if (!pm_runtime_status_suspended(sensor->dev))
		gc02k0_power_off(sensor->dev);
	pm_runtime_set_suspended(sensor->dev);
	v4l2_ctrl_handler_free(&sensor->ctrl_handler);
	media_entity_cleanup(&sd->entity);
}

static const struct of_device_id gc02k0_of_match[] = {
	{ .compatible = "galaxycore,gc02k0" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, gc02k0_of_match);

static const struct i2c_device_id gc02k0_id[] = {
	{ "gc02k0" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, gc02k0_id);

static struct i2c_driver gc02k0_i2c_driver = {
	.driver = {
		.name = "gc02k0",
		.pm = pm_sleep_ptr(&gc02k0_pm_ops),
		.of_match_table = gc02k0_of_match,
	},
	.probe = gc02k0_probe,
	.remove = gc02k0_remove,
	.id_table = gc02k0_id,
};

module_i2c_driver(gc02k0_i2c_driver);

MODULE_DESCRIPTION("GalaxyCore GC02K0 MIPI CSI-2 sensor driver");
MODULE_LICENSE("GPL");
