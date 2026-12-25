// SPDX-License-Identifier: GPL-2.0-only
/*
 * OmniVision OV02B1B 2 MP monochrome MIPI CSI-2 sensor driver.
 *
 * realme V5 (RMX2111 / Project 20611) rear mono camera (cam4 on i2c4,
 * 7-bit address 0x3d).  Mode: 1600x1200 @ 30 fps, 1-lane MIPI,
 * 24 MHz MCLK from CAMTG3 (shared GPIO51).
 *
 * Register tables extracted from the OPPO/realme 4.14 vendor driver
 * (ov02b1b_mipi_raw_20611/ov02b1bmipiraw_Sensor.c).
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

#define OV02B1B_REG_PAGE		CCI_REG8(0xfd)
#define OV02B1B_REG_CHIP_ID_MSB		CCI_REG8(0x02)
#define OV02B1B_REG_CHIP_ID_LSB		CCI_REG8(0x03)
#define OV02B1B_CHIP_ID			0x002b

#define OV02B1B_REG_VBLANK_H		CCI_REG8(0x14)
#define OV02B1B_REG_VBLANK_L		CCI_REG8(0x15)
#define OV02B1B_REG_EXPOSURE_H		CCI_REG8(0x0e)
#define OV02B1B_REG_EXPOSURE_L		CCI_REG8(0x0f)
#define OV02B1B_REG_ANALOG_GAIN		CCI_REG8(0x22)
#define OV02B1B_REG_SYNC		CCI_REG8(0xfe)
#define OV02B1B_REG_STREAM		CCI_REG8(0xc2)

#define OV02B1B_WIDTH			1600
#define OV02B1B_HEIGHT			1200
/* Vendor linelength=448 in 4-pixel clocks -> HTS=1792 pixels @ 66 MHz */
#define OV02B1B_HTS			(448 * 4)
#define OV02B1B_VTS_DEF			1221
#define OV02B1B_VTS_MAX			0xffff

#define OV02B1B_EXPOSURE_MIN		4
#define OV02B1B_EXPOSURE_MARGIN		8
#define OV02B1B_EXPOSURE_DEFAULT	0x0400

#define OV02B1B_ANA_GAIN_MIN		16
#define OV02B1B_ANA_GAIN_MAX		240
#define OV02B1B_ANA_GAIN_DEFAULT	16

#define OV02B1B_PIXEL_RATE		66000000ULL
#define OV02B1B_LINK_FREQ		330000000LL

#define OV02B1B_MBUS_CODE		MEDIA_BUS_FMT_Y10_1X10

struct ov02b1b {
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
	struct regulator_bulk_data supplies[2];
	struct gpio_desc *reset;
	bool initialized;
	bool streaming;
};

static const struct regulator_bulk_data ov02b1b_supplies[] = {
	{ .supply = "avdd" },
	{ .supply = "dovdd" },
};

static const s64 ov02b1b_link_freqs[] = {
	OV02B1B_LINK_FREQ,
};

static const struct cci_reg_sequence ov02b1b_init_regs[] = {
	{ CCI_REG8(0xfc), 0x01 }, { CCI_REG8(0xfd), 0x00 }, { CCI_REG8(0xfd), 0x00 }, { CCI_REG8(0x24), 0x02 },
	{ CCI_REG8(0x25), 0x06 }, { CCI_REG8(0x29), 0x03 }, { CCI_REG8(0x2a), 0x34 }, { CCI_REG8(0x1e), 0x17 },
	{ CCI_REG8(0x33), 0x07 }, { CCI_REG8(0x35), 0x07 }, { CCI_REG8(0x4a), 0x0c }, { CCI_REG8(0x3a), 0x05 },
	{ CCI_REG8(0x3b), 0x02 }, { CCI_REG8(0x3e), 0x00 }, { CCI_REG8(0x46), 0x01 }, { CCI_REG8(0x6d), 0x03 },
	{ CCI_REG8(0xfd), 0x01 }, { CCI_REG8(0x0e), 0x02 }, { CCI_REG8(0x0f), 0x1a }, { CCI_REG8(0x18), 0x00 },
	{ CCI_REG8(0x22), 0xff }, { CCI_REG8(0x23), 0x02 }, { CCI_REG8(0x17), 0x2c }, { CCI_REG8(0x19), 0x20 },
	{ CCI_REG8(0x1b), 0x06 }, { CCI_REG8(0x1c), 0x04 }, { CCI_REG8(0x20), 0x03 }, { CCI_REG8(0x30), 0x01 },
	{ CCI_REG8(0x33), 0x01 }, { CCI_REG8(0x31), 0x0a }, { CCI_REG8(0x32), 0x09 }, { CCI_REG8(0x38), 0x01 },
	{ CCI_REG8(0x39), 0x01 }, { CCI_REG8(0x3a), 0x01 }, { CCI_REG8(0x3b), 0x01 }, { CCI_REG8(0x4f), 0x04 },
	{ CCI_REG8(0x4e), 0x05 }, { CCI_REG8(0x50), 0x01 }, { CCI_REG8(0x35), 0x0c }, { CCI_REG8(0x45), 0x2a },
	{ CCI_REG8(0x46), 0x2a }, { CCI_REG8(0x47), 0x2a }, { CCI_REG8(0x48), 0x2a }, { CCI_REG8(0x4a), 0x2c },
	{ CCI_REG8(0x4b), 0x2c }, { CCI_REG8(0x4c), 0x2c }, { CCI_REG8(0x4d), 0x2c }, { CCI_REG8(0x56), 0x3a },
	{ CCI_REG8(0x57), 0x0a }, { CCI_REG8(0x58), 0x24 }, { CCI_REG8(0x59), 0x20 }, { CCI_REG8(0x5a), 0x0a },
	{ CCI_REG8(0x5b), 0xff }, { CCI_REG8(0x37), 0x0a }, { CCI_REG8(0x42), 0x0e }, { CCI_REG8(0x68), 0x90 },
	{ CCI_REG8(0x69), 0xcd }, { CCI_REG8(0x6a), 0x8f }, { CCI_REG8(0x7c), 0x0a }, { CCI_REG8(0x7d), 0x0a },
	{ CCI_REG8(0x7e), 0x0a }, { CCI_REG8(0x7f), 0x08 }, { CCI_REG8(0x83), 0x14 }, { CCI_REG8(0x84), 0x14 },
	{ CCI_REG8(0x86), 0x14 }, { CCI_REG8(0x87), 0x07 }, { CCI_REG8(0x88), 0x0f }, { CCI_REG8(0x94), 0x02 },
	{ CCI_REG8(0x98), 0xd1 }, { CCI_REG8(0xfe), 0x02 }, { CCI_REG8(0xfd), 0x03 }, { CCI_REG8(0x97), 0x6c },
	{ CCI_REG8(0x98), 0x60 }, { CCI_REG8(0x99), 0x60 }, { CCI_REG8(0x9a), 0x6c }, { CCI_REG8(0xa1), 0x40 },
	{ CCI_REG8(0xaf), 0x04 }, { CCI_REG8(0xb1), 0x40 }, { CCI_REG8(0xae), 0x0d }, { CCI_REG8(0x88), 0x5b },
	{ CCI_REG8(0x89), 0x7c }, { CCI_REG8(0xb4), 0x05 }, { CCI_REG8(0x8c), 0x40 }, { CCI_REG8(0x8e), 0x40 },
	{ CCI_REG8(0x90), 0x40 }, { CCI_REG8(0x92), 0x40 }, { CCI_REG8(0x9b), 0x46 }, { CCI_REG8(0xac), 0x40 },
	{ CCI_REG8(0xfd), 0x00 }, { CCI_REG8(0x5a), 0x15 }, { CCI_REG8(0x74), 0x01 }, { CCI_REG8(0xfd), 0x00 },
	{ CCI_REG8(0x50), 0x40 }, { CCI_REG8(0x52), 0xb0 }, { CCI_REG8(0xfd), 0x01 }, { CCI_REG8(0x03), 0x70 },
	{ CCI_REG8(0x05), 0x10 }, { CCI_REG8(0x07), 0x20 }, { CCI_REG8(0x09), 0xb0 }, { CCI_REG8(0xfd), 0x03 },
	{ CCI_REG8(0xc2), 0x00 }, { CCI_REG8(0xfb), 0x01 },
};

static const struct cci_reg_sequence ov02b1b_preview_regs[] = {
	{ CCI_REG8(0xfd), 0x01 }, { CCI_REG8(0x14), 0x00 }, { CCI_REG8(0x15), 0x01 }, { CCI_REG8(0x0e), 0x00 },
	{ CCI_REG8(0x0f), 0xa6 },
};

static inline struct ov02b1b *to_ov02b1b(struct v4l2_subdev *sd)
{
	return container_of(sd, struct ov02b1b, sd);
}

static int ov02b1b_read_chip_id(struct ov02b1b *sensor, u32 *chip_id)
{
	u64 msb = 0, lsb = 0;
	int ret;

	ret = cci_write(sensor->regmap, OV02B1B_REG_PAGE, 0x00, NULL);
	if (ret)
		return ret;
	ret = cci_read(sensor->regmap, OV02B1B_REG_CHIP_ID_MSB, &msb, NULL);
	if (ret)
		return ret;
	ret = cci_read(sensor->regmap, OV02B1B_REG_CHIP_ID_LSB, &lsb, NULL);
	if (ret)
		return ret;
	*chip_id = ((u32)msb << 8) | (u32)lsb;
	return 0;
}

static int ov02b1b_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct ov02b1b *sensor = container_of(ctrl->handler, struct ov02b1b,
					      ctrl_handler);
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		s64 vts = OV02B1B_HEIGHT + ctrl->val;
		s64 max_exp = vts - OV02B1B_EXPOSURE_MARGIN;

		__v4l2_ctrl_modify_range(sensor->exposure,
					 OV02B1B_EXPOSURE_MIN,
					 max_exp, 1,
					 min_t(s64, sensor->exposure->val,
					       max_exp));
	}

	if (!pm_runtime_get_if_in_use(sensor->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		cci_write(sensor->regmap, OV02B1B_REG_PAGE, 0x01, &ret);
		cci_write(sensor->regmap, OV02B1B_REG_EXPOSURE_H,
			  (ctrl->val >> 8) & 0xff, &ret);
		cci_write(sensor->regmap, OV02B1B_REG_EXPOSURE_L,
			  ctrl->val & 0xff, &ret);
		cci_write(sensor->regmap, OV02B1B_REG_SYNC, 0x02, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		cci_write(sensor->regmap, OV02B1B_REG_PAGE, 0x01, &ret);
		cci_write(sensor->regmap, OV02B1B_REG_ANALOG_GAIN,
			  ctrl->val & 0xff, &ret);
		cci_write(sensor->regmap, OV02B1B_REG_SYNC, 0x02, &ret);
		break;
	case V4L2_CID_VBLANK: {
		u32 vts = OV02B1B_HEIGHT + ctrl->val;
		u32 vb_reg = vts > OV02B1B_VTS_DEF ? (vts - OV02B1B_VTS_DEF + 1) : 1;

		cci_write(sensor->regmap, OV02B1B_REG_PAGE, 0x01, &ret);
		cci_write(sensor->regmap, OV02B1B_REG_VBLANK_H,
			  (vb_reg >> 8) & 0xff, &ret);
		cci_write(sensor->regmap, OV02B1B_REG_VBLANK_L,
			  vb_reg & 0xff, &ret);
		cci_write(sensor->regmap, OV02B1B_REG_SYNC, 0x02, &ret);
		break;
	}
	default:
		ret = -EINVAL;
		break;
	}

	pm_runtime_put_autosuspend(sensor->dev);
	return ret;
}

static const struct v4l2_ctrl_ops ov02b1b_ctrl_ops = {
	.s_ctrl = ov02b1b_set_ctrl,
};

static int ov02b1b_init_controls(struct ov02b1b *sensor)
{
	struct v4l2_ctrl_handler *hdl = &sensor->ctrl_handler;
	struct v4l2_fwnode_device_properties props;
	int hblank = OV02B1B_HTS - OV02B1B_WIDTH;
	int vblank_def = OV02B1B_VTS_DEF - OV02B1B_HEIGHT;
	int ret;

	v4l2_ctrl_handler_init(hdl, 8);
	sensor->link_freq = v4l2_ctrl_new_int_menu(hdl, &ov02b1b_ctrl_ops,
						   V4L2_CID_LINK_FREQ, 0, 0,
						   ov02b1b_link_freqs);
	if (sensor->link_freq)
		sensor->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	sensor->pixel_rate = v4l2_ctrl_new_std(hdl, &ov02b1b_ctrl_ops,
					       V4L2_CID_PIXEL_RATE,
					       OV02B1B_PIXEL_RATE,
					       OV02B1B_PIXEL_RATE, 1,
					       OV02B1B_PIXEL_RATE);
	sensor->hblank = v4l2_ctrl_new_std(hdl, &ov02b1b_ctrl_ops,
					   V4L2_CID_HBLANK,
					   hblank, hblank, 1, hblank);
	if (sensor->hblank)
		sensor->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	sensor->vblank = v4l2_ctrl_new_std(hdl, &ov02b1b_ctrl_ops,
					   V4L2_CID_VBLANK,
					   vblank_def,
					   OV02B1B_VTS_MAX - OV02B1B_HEIGHT,
					   1, vblank_def);
	sensor->exposure = v4l2_ctrl_new_std(hdl, &ov02b1b_ctrl_ops,
					     V4L2_CID_EXPOSURE,
					     OV02B1B_EXPOSURE_MIN,
					     OV02B1B_VTS_DEF - OV02B1B_EXPOSURE_MARGIN,
					     1, OV02B1B_EXPOSURE_DEFAULT);
	sensor->analogue_gain = v4l2_ctrl_new_std(hdl, &ov02b1b_ctrl_ops,
						  V4L2_CID_ANALOGUE_GAIN,
						  OV02B1B_ANA_GAIN_MIN,
						  OV02B1B_ANA_GAIN_MAX, 1,
						  OV02B1B_ANA_GAIN_DEFAULT);

	if (hdl->error) {
		ret = hdl->error;
		goto err_free;
	}

	ret = v4l2_fwnode_device_parse(sensor->dev, &props);
	if (ret)
		goto err_free;

	ret = v4l2_ctrl_new_fwnode_properties(hdl, &ov02b1b_ctrl_ops, &props);
	if (ret)
		goto err_free;

	sensor->sd.ctrl_handler = hdl;
	return 0;

err_free:
	v4l2_ctrl_handler_free(hdl);
	return ret;
}

static int ov02b1b_start_streaming(struct ov02b1b *sensor)
{
	int ret = 0;

	if (!sensor->initialized) {
		cci_multi_reg_write(sensor->regmap, ov02b1b_init_regs,
				    ARRAY_SIZE(ov02b1b_init_regs), &ret);
		if (ret)
			return ret;
		msleep(10);
		sensor->initialized = true;
	}

	cci_multi_reg_write(sensor->regmap, ov02b1b_preview_regs,
			    ARRAY_SIZE(ov02b1b_preview_regs), &ret);
	if (ret)
		return ret;

	ret = __v4l2_ctrl_handler_setup(&sensor->ctrl_handler);
	if (ret)
		return ret;

	cci_write(sensor->regmap, OV02B1B_REG_PAGE, 0x03, &ret);
	cci_write(sensor->regmap, OV02B1B_REG_STREAM, 0x01, &ret);
	if (ret)
		return ret;

	sensor->streaming = true;
	return 0;
}

static int ov02b1b_stop_streaming(struct ov02b1b *sensor)
{
	int ret = 0;

	cci_write(sensor->regmap, OV02B1B_REG_PAGE, 0x03, &ret);
	cci_write(sensor->regmap, OV02B1B_REG_STREAM, 0x00, &ret);
	msleep(70);
	sensor->streaming = false;
	return ret;
}

static int ov02b1b_set_stream(struct v4l2_subdev *sd, int enable)
{
	struct ov02b1b *sensor = to_ov02b1b(sd);
	int ret = 0;

	if (enable) {
		ret = pm_runtime_resume_and_get(sensor->dev);
		if (ret < 0)
			return ret;
		ret = ov02b1b_start_streaming(sensor);
		if (ret) {
			pm_runtime_put_autosuspend(sensor->dev);
			return ret;
		}
	} else {
		ret = ov02b1b_stop_streaming(sensor);
		pm_runtime_mark_last_busy(sensor->dev);
		pm_runtime_put_autosuspend(sensor->dev);
	}

	return ret;
}

static int ov02b1b_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct ov02b1b *sensor = to_ov02b1b(sd);
	int ret;

	gpiod_set_value_cansleep(sensor->reset, 1);
	usleep_range(1000, 2000);

	ret = regulator_bulk_enable(ARRAY_SIZE(ov02b1b_supplies),
				    sensor->supplies);
	if (ret)
		return ret;
	usleep_range(1000, 2000);

	ret = clk_prepare_enable(sensor->xclk);
	if (ret) {
		regulator_bulk_disable(ARRAY_SIZE(ov02b1b_supplies),
				       sensor->supplies);
		return ret;
	}
	usleep_range(2000, 3000);

	gpiod_set_value_cansleep(sensor->reset, 0);
	msleep(10);
	return 0;
}

static int ov02b1b_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct ov02b1b *sensor = to_ov02b1b(sd);

	sensor->initialized = false;
	sensor->streaming = false;
	gpiod_set_value_cansleep(sensor->reset, 1);
	clk_disable_unprepare(sensor->xclk);
	regulator_bulk_disable(ARRAY_SIZE(ov02b1b_supplies), sensor->supplies);
	return 0;
}

static DEFINE_RUNTIME_DEV_PM_OPS(ov02b1b_pm_ops, ov02b1b_power_off,
				 ov02b1b_power_on, NULL);

static int ov02b1b_enum_mbus_code(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *sd_state,
				  struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index > 0)
		return -EINVAL;
	code->code = OV02B1B_MBUS_CODE;
	return 0;
}

static int ov02b1b_enum_frame_size(struct v4l2_subdev *sd,
				   struct v4l2_subdev_state *sd_state,
				   struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index > 0 || fse->code != OV02B1B_MBUS_CODE)
		return -EINVAL;
	fse->min_width = OV02B1B_WIDTH;
	fse->max_width = OV02B1B_WIDTH;
	fse->min_height = OV02B1B_HEIGHT;
	fse->max_height = OV02B1B_HEIGHT;
	return 0;
}

static int ov02b1b_set_pad_format(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *sd_state,
				  struct v4l2_subdev_format *fmt)
{
	struct v4l2_mbus_framefmt *framefmt;

	if (fmt->pad != 0)
		return -EINVAL;

	fmt->format.width = OV02B1B_WIDTH;
	fmt->format.height = OV02B1B_HEIGHT;
	fmt->format.code = OV02B1B_MBUS_CODE;
	fmt->format.field = V4L2_FIELD_NONE;
	framefmt = v4l2_subdev_state_get_format(sd_state, 0);
	*framefmt = fmt->format;
	return 0;
}

static int ov02b1b_entity_init_state(struct v4l2_subdev *sd,
				     struct v4l2_subdev_state *sd_state)
{
	struct v4l2_subdev_format fmt = { };

	fmt.which = sd_state ? V4L2_SUBDEV_FORMAT_TRY :
			       V4L2_SUBDEV_FORMAT_ACTIVE;
	fmt.format.code = OV02B1B_MBUS_CODE;
	fmt.format.width = OV02B1B_WIDTH;
	fmt.format.height = OV02B1B_HEIGHT;
	return ov02b1b_set_pad_format(sd, sd_state, &fmt);
}

static int ov02b1b_get_selection(struct v4l2_subdev *sd,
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
		sel->r = (struct v4l2_rect) { 0, 0, OV02B1B_WIDTH, OV02B1B_HEIGHT };
		return 0;
	default:
		return -EINVAL;
	}
}

static const struct v4l2_subdev_pad_ops ov02b1b_pad_ops = {
	.enum_mbus_code = ov02b1b_enum_mbus_code,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = ov02b1b_set_pad_format,
	.get_selection = ov02b1b_get_selection,
	.enum_frame_size = ov02b1b_enum_frame_size,
};

static const struct v4l2_subdev_video_ops ov02b1b_video_ops = {
	.s_stream = ov02b1b_set_stream,
};

static const struct v4l2_subdev_ops ov02b1b_subdev_ops = {
	.pad = &ov02b1b_pad_ops,
	.video = &ov02b1b_video_ops,
};

static const struct v4l2_subdev_internal_ops ov02b1b_internal_ops = {
	.init_state = ov02b1b_entity_init_state,
};

static int ov02b1b_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct ov02b1b *sensor;
	u32 chip_id = 0;
	int ret;

	sensor = devm_kzalloc(dev, sizeof(*sensor), GFP_KERNEL);
	if (!sensor)
		return -ENOMEM;
	sensor->client = client;
	sensor->dev = dev;

	sensor->regmap = devm_cci_regmap_init_i2c(client, 8);
	if (IS_ERR(sensor->regmap))
		return dev_err_probe(dev, PTR_ERR(sensor->regmap),
				     "failed to init i2c regmap\n");

	sensor->xclk = devm_clk_get(dev, NULL);
	if (IS_ERR(sensor->xclk))
		return dev_err_probe(dev, PTR_ERR(sensor->xclk),
				     "failed to get clock\n");

	memcpy(sensor->supplies, ov02b1b_supplies, sizeof(ov02b1b_supplies));
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(ov02b1b_supplies),
				      sensor->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get regulators\n");

	sensor->reset = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(sensor->reset))
		return dev_err_probe(dev, PTR_ERR(sensor->reset),
				     "failed to get reset gpio\n");

	v4l2_i2c_subdev_init(&sensor->sd, client, &ov02b1b_subdev_ops);
	sensor->sd.internal_ops = &ov02b1b_internal_ops;
	sensor->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE |
			    V4L2_SUBDEV_FL_HAS_EVENTS;
	sensor->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	sensor->pad.flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&sensor->sd.entity, 1, &sensor->pad);
	if (ret)
		return ret;

	ret = ov02b1b_power_on(dev);
	if (ret) {
		media_entity_cleanup(&sensor->sd.entity);
		return dev_err_probe(dev, ret, "power on failed\n");
	}

	ret = ov02b1b_read_chip_id(sensor, &chip_id);
	if (ret) {
		dev_err(dev, "failed to read chip id: %d\n", ret);
		goto err_power;
	}
	if (chip_id != OV02B1B_CHIP_ID) {
		dev_err(dev, "chip id mismatch: 0x%04x != 0x%04x\n",
			chip_id, OV02B1B_CHIP_ID);
		ret = -ENXIO;
		goto err_power;
	}
	dev_info(dev, "OV02B1B chip id 0x%04x detected\n", chip_id);

	ret = ov02b1b_init_controls(sensor);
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

	dev_info(dev, "OV02B1B %dx%d mono sensor registered\n",
		 OV02B1B_WIDTH, OV02B1B_HEIGHT);
	return 0;

err_pm:
	pm_runtime_disable(dev);
err_ctrl:
	v4l2_ctrl_handler_free(&sensor->ctrl_handler);
err_power:
	ov02b1b_power_off(dev);
	media_entity_cleanup(&sensor->sd.entity);
	return ret;
}

static void ov02b1b_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct ov02b1b *sensor = to_ov02b1b(sd);

	v4l2_async_unregister_subdev(sd);
	pm_runtime_disable(sensor->dev);
	if (!pm_runtime_status_suspended(sensor->dev))
		ov02b1b_power_off(sensor->dev);
	pm_runtime_set_suspended(sensor->dev);
	v4l2_ctrl_handler_free(&sensor->ctrl_handler);
	media_entity_cleanup(&sd->entity);
}

static const struct of_device_id ov02b1b_of_match[] = {
	{ .compatible = "ovti,ov02b1b" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, ov02b1b_of_match);

static const struct i2c_device_id ov02b1b_id[] = {
	{ "ov02b1b", 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, ov02b1b_id);

static struct i2c_driver ov02b1b_i2c_driver = {
	.driver = {
		.name = "ov02b1b",
		.pm = pm_sleep_ptr(&ov02b1b_pm_ops),
		.of_match_table = ov02b1b_of_match,
	},
	.probe = ov02b1b_probe,
	.remove = ov02b1b_remove,
	.id_table = ov02b1b_id,
};

module_i2c_driver(ov02b1b_i2c_driver);

MODULE_DESCRIPTION("OmniVision OV02B1B monochrome MIPI CSI-2 sensor driver");
MODULE_LICENSE("GPL");
