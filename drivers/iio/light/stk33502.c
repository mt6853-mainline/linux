// SPDX-License-Identifier: GPL-2.0-only
/*
 * Sensortek STK33502 ambient light / proximity sensor.
 *
 * The register map follows the STK3310 family (STATE/PSCTRL/ALSCTRL/FLAG/
 * PS_DATA/ALS_DATA/ID), and this handset's part reports 0x51 at register 0x3E,
 * which is the STK3335 id value.  The one thing that differs from STK3310 is
 * the transfer format: this part does not tolerate a repeated start between
 * the register-address write and the data read.  Every I2C transaction has to
 * end with a STOP, so reads are issued as two independent transfers instead of
 * going through regmap (which would emit write+restart+read and is NACKed).
 *
 * Copyright (c) 2026 Osilvfe <osilvfe@gmail.com>
 */
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/mutex.h>

#include <linux/iio/iio.h>

#define STK33502_REG_STATE		0x00
#define STK33502_REG_PSCTRL		0x01
#define STK33502_REG_ALSCTRL		0x02
#define STK33502_REG_INT		0x04
#define STK33502_REG_FLAG		0x10
#define STK33502_REG_PS_DATA_MSB	0x11
#define STK33502_REG_ALS_DATA_MSB	0x13
#define STK33502_REG_ALS_DATA2_MSB	0x15
#define STK33502_REG_ID			0x3e

#define STK33502_STATE_EN_PS		BIT(0)
#define STK33502_STATE_EN_ALS		BIT(1)

#define STK33502_CHIP_ID_STK3335	0x51

struct stk33502_data {
	struct i2c_client *client;
	struct mutex lock;	/* serialize multi-register reads */
};

/*
 * Read one register.  The register-address write and the data read are two
 * separate transfers so that a STOP sits between them.
 */
static int stk33502_read_reg(struct stk33502_data *data, u8 reg, u8 *val)
{
	struct i2c_client *client = data->client;
	struct i2c_msg msgs[1];
	int ret;

	msgs[0].addr = client->addr;
	msgs[0].flags = 0;
	msgs[0].len = 1;
	msgs[0].buf = &reg;
	ret = i2c_transfer(client->adapter, msgs, 1);
	if (ret != 1)
		return ret < 0 ? ret : -EIO;

	msgs[0].flags = I2C_M_RD;
	msgs[0].len = 1;
	msgs[0].buf = val;
	ret = i2c_transfer(client->adapter, msgs, 1);
	if (ret != 1)
		return ret < 0 ? ret : -EIO;

	return 0;
}

static int stk33502_write_reg(struct stk33502_data *data, u8 reg, u8 val)
{
	u8 buf[2] = { reg, val };
	struct i2c_msg msg = {
		.addr = data->client->addr,
		.flags = 0,
		.len = sizeof(buf),
		.buf = buf,
	};
	int ret;

	ret = i2c_transfer(data->client->adapter, &msg, 1);
	if (ret != 1)
		return ret < 0 ? ret : -EIO;

	return 0;
}

static int stk33502_read_data(struct stk33502_data *data, u8 reg, int *val)
{
	u8 buf[2];
	int ret;

	mutex_lock(&data->lock);
	ret = stk33502_read_reg(data, reg, &buf[0]);
	if (!ret)
		ret = stk33502_read_reg(data, reg + 1, &buf[1]);
	mutex_unlock(&data->lock);
	if (ret)
		return ret;

	*val = (buf[0] << 8) | buf[1];
	return 0;
}

/* Gain field is [5:4] of the PSCTRL/ALSCTRL registers. */
static const int stk33502_scale[][2] = {
	{ 6, 400000 }, { 1, 600000 }, { 0, 400000 }, { 0, 100000 }
};

static int stk33502_read_raw(struct iio_dev *indio_dev,
			     struct iio_chan_spec const *chan,
			     int *val, int *val2, long mask)
{
	struct stk33502_data *data = iio_priv(indio_dev);
	u8 ctrl = (chan->type == IIO_LIGHT) ? STK33502_REG_ALSCTRL :
					      STK33502_REG_PSCTRL;
	u8 reg = (chan->type == IIO_LIGHT) ? STK33502_REG_ALS_DATA_MSB :
					     STK33502_REG_PS_DATA_MSB;
	u8 gain = 0;
	int ret;

	switch (mask) {
	case IIO_CHAN_INFO_RAW:
		return stk33502_read_data(data, reg, val) ?: IIO_VAL_INT;

	case IIO_CHAN_INFO_SCALE:
		mutex_lock(&data->lock);
		ret = stk33502_read_reg(data, ctrl, &gain);
		mutex_unlock(&data->lock);
		if (ret)
			return ret;
		gain = (gain >> 4) & 0x3;
		*val = stk33502_scale[gain][0];
		*val2 = stk33502_scale[gain][1];
		if (chan->type == IIO_PROXIMITY) {
			/* Proximity has no physical unit; report raw counts. */
			*val = 1;
			*val2 = 0;
		}
		return IIO_VAL_INT_PLUS_MICRO;
	}

	return -EINVAL;
}

static const struct iio_info stk33502_info = {
	.read_raw = stk33502_read_raw,
};

static const struct iio_chan_spec stk33502_channels[] = {
	{
		.type = IIO_LIGHT,
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW) |
				      BIT(IIO_CHAN_INFO_SCALE),
	},
	{
		.type = IIO_PROXIMITY,
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW) |
				      BIT(IIO_CHAN_INFO_SCALE),
	},
};

static int stk33502_probe(struct i2c_client *client)
{
	struct stk33502_data *data;
	struct iio_dev *indio_dev;
	u8 id = 0;
	int ret;

	indio_dev = devm_iio_device_alloc(&client->dev, sizeof(*data));
	if (!indio_dev)
		return -ENOMEM;

	data = iio_priv(indio_dev);
	data->client = client;
	mutex_init(&data->lock);

	ret = stk33502_read_reg(data, STK33502_REG_ID, &id);
	if (ret)
		return dev_err_probe(&client->dev, ret, "chip id read failed\n");
	if (id != STK33502_CHIP_ID_STK3335)
		dev_info(&client->dev, "unexpected chip id 0x%02x\n", id);

	/* Both ALS and PS run continuously; the part is polled from sysfs. */
	ret = stk33502_write_reg(data, STK33502_REG_STATE,
				 STK33502_STATE_EN_ALS | STK33502_STATE_EN_PS);
	if (ret)
		return dev_err_probe(&client->dev, ret, "failed to enable\n");
	msleep(20);

	indio_dev->name = "stk33502";
	indio_dev->info = &stk33502_info;
	indio_dev->channels = stk33502_channels;
	indio_dev->num_channels = ARRAY_SIZE(stk33502_channels);
	indio_dev->modes = INDIO_DIRECT_MODE;

	ret = devm_iio_device_register(&client->dev, indio_dev);
	if (ret)
		return ret;

	dev_info(&client->dev, "STK33502 light/proximity registered (id 0x%02x)\n",
		 id);
	return 0;
}

static const struct of_device_id stk33502_of_match[] = {
	{ .compatible = "sensortek,stk33502" },
	{}
};
MODULE_DEVICE_TABLE(of, stk33502_of_match);

static const struct i2c_device_id stk33502_ids[] = {
	{ "stk33502", 0 },
	{}
};
MODULE_DEVICE_TABLE(i2c, stk33502_ids);

static struct i2c_driver stk33502_driver = {
	.driver = {
		.name = "stk33502",
		.of_match_table = stk33502_of_match,
	},
	.probe = stk33502_probe,
	.id_table = stk33502_ids,
};
module_i2c_driver(stk33502_driver);

MODULE_AUTHOR("Osilvfe <osilvfe@gmail.com>");
MODULE_DESCRIPTION("Sensortek STK33502 ambient light and proximity sensor");
MODULE_LICENSE("GPL");
