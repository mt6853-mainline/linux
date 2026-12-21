// SPDX-License-Identifier: GPL-2.0-only
/*
 * Memsic MMC5603 3-axis magnetometer (I2C)
 *
 * Minimal IIO driver for the OPPO PECM30 bring-up: the part sits on i2c1 at
 * address 0x30 and reports product id 0x10. Measurements are taken on demand
 * (single-shot), which keeps the nine output bytes of one conversion
 * consistent; the register layout follows the Memsic family convention used by
 * mmc5633.c (X0 X1 Y0 Y1 Z0 Z1 X2 Y2 Z2, 20-bit samples).
 */
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/mutex.h>

#include <linux/iio/iio.h>

#define MMC5603_REG_XOUT0	0x00
#define MMC5603_REG_STATUS	0x18
#define MMC5603_REG_ODR		0x1a
#define MMC5603_REG_CTRL0	0x1b
#define MMC5603_REG_CTRL1	0x1c
#define MMC5603_REG_CTRL2	0x1d
#define MMC5603_REG_PRODUCT	0x39

#define MMC5603_PRODUCT_ID	0x10

#define MMC5603_CTRL0_MEAS_M	BIT(0)
#define MMC5603_CTRL0_SET	BIT(3)
#define MMC5603_CTRL0_RESET	BIT(4)
#define MMC5603_STATUS_M_DONE	BIT(6)
#define MMC5603_CTRL1_SW_RST	BIT(7)
#define MMC5603_CTRL2_H_POWER	BIT(7)

#define MMC5603_DATA_LEN	9
#define MMC5603_SET_RESET_US	1000
#define MMC5603_POLL_US		1000
#define MMC5603_POLL_TRIES	100
#define MMC5603_ZERO		524288

struct mmc5603_data {
	struct i2c_client *client;
	struct mutex lock;	/* one measurement at a time */
	s32 hard_iron[3];
	u8 buf[MMC5603_DATA_LEN];
	struct iio_mount_matrix orientation;
};

static int mmc5603_read(struct mmc5603_data *data, u8 reg, u8 *buf, int len)
{
	struct i2c_msg msgs[2] = {
		{
			.addr = data->client->addr,
			.len = 1,
			.buf = &reg,
		},
		{
			.addr = data->client->addr,
			.flags = I2C_M_RD,
			.len = len,
			.buf = buf,
		},
	};
	int ret;

	ret = i2c_transfer(data->client->adapter, msgs, ARRAY_SIZE(msgs));
	if (ret < 0)
		return ret;
	return ret == ARRAY_SIZE(msgs) ? 0 : -EIO;
}

static int mmc5603_write(struct mmc5603_data *data, u8 reg, u8 val)
{
	u8 buf[2] = { reg, val };
	struct i2c_msg msg = {
		.addr = data->client->addr,
		.len = sizeof(buf),
		.buf = buf,
	};
	int ret;

	ret = i2c_transfer(data->client->adapter, &msg, 1);
	if (ret < 0)
		return ret;
	return ret == 1 ? 0 : -EIO;
}

/* Layout: X[19:16] X[15:8] ... X[3:0] ...; samples are offset-binary. */
static s32 mmc5603_axis(const u8 *buf, int idx)
{
	u32 raw = ((u32)buf[2 * idx] << 12) |
		  ((u32)buf[2 * idx + 1] << 4) |
		  (buf[6 + idx] >> 4);

	return (s32)raw - MMC5603_ZERO;
}

static int mmc5603_wait_ready(struct mmc5603_data *data)
{
	u8 status;
	int i, ret;

	for (i = 0; i < MMC5603_POLL_TRIES; i++) {
		ret = mmc5603_read(data, MMC5603_REG_STATUS, &status, 1);
		if (ret)
			return ret;
		if (status & MMC5603_STATUS_M_DONE)
			return 0;
		usleep_range(MMC5603_POLL_US, MMC5603_POLL_US + 500);
	}

	return -ETIMEDOUT;
}

static int mmc5603_raw_once(struct mmc5603_data *data, u8 ctrl0,
			    s32 *x, s32 *y, s32 *z)
{
	int ret;

	ret = mmc5603_write(data, MMC5603_REG_CTRL0, ctrl0);
	if (ret)
		return ret;

	/* SET/RESET pulse first, then a single measurement. */
	if (ctrl0 & (MMC5603_CTRL0_SET | MMC5603_CTRL0_RESET)) {
		usleep_range(MMC5603_SET_RESET_US,
			     MMC5603_SET_RESET_US + 500);
		ret = mmc5603_write(data, MMC5603_REG_CTRL0,
				    MMC5603_CTRL0_MEAS_M);
		if (ret)
			return ret;
	}

	ret = mmc5603_wait_ready(data);
	if (ret)
		return ret;

	ret = mmc5603_read(data, MMC5603_REG_XOUT0, data->buf, MMC5603_DATA_LEN);
	if (ret)
		return ret;

	*x = mmc5603_axis(data->buf, 0);
	*y = mmc5603_axis(data->buf, 1);
	*z = mmc5603_axis(data->buf, 2);
	return 0;
}

/*
 * Offset cancellation: the part needs a SET and a RESET measurement, the
 * difference of which removes the bridge offset (which is huge when neither
 * has been done - raw readings drift to tens of Gauss).
 */
static int mmc5603_measure(struct mmc5603_data *data, s32 *x, s32 *y, s32 *z)
{
	s32 sx, sy, sz, rx, ry, rz;
	int ret;

	ret = mmc5603_raw_once(data, MMC5603_CTRL0_SET, &sx, &sy, &sz);
	if (ret)
		return ret;
	ret = mmc5603_raw_once(data, MMC5603_CTRL0_RESET, &rx, &ry, &rz);
	if (ret)
		return ret;

	*x = (sx - rx) / 2;
	*y = (sy - ry) / 2;
	*z = (sz - rz) / 2;
	return 0;
}

static int mmc5603_read_raw(struct iio_dev *indio_dev,
			    struct iio_chan_spec const *chan,
			    int *val, int *val2, long mask)
{
	struct mmc5603_data *data = iio_priv(indio_dev);
	s32 x, y, z;
	int ret;

	switch (mask) {
	case IIO_CHAN_INFO_RAW:
		mutex_lock(&data->lock);
		ret = mmc5603_measure(data, &x, &y, &z);
		mutex_unlock(&data->lock);
		if (ret)
			return ret;
		*val = (chan->channel == 0) ? x : (chan->channel == 1) ? y : z;
		*val -= data->hard_iron[chan->channel];
		return IIO_VAL_INT;

	case IIO_CHAN_INFO_CALIBBIAS:
		*val = data->hard_iron[chan->channel];
		return IIO_VAL_INT;

	case IIO_CHAN_INFO_SCALE:
		/*
		 * 0.0625 mG/LSB, expressed in the IIO magnetometer base unit
		 * of gauss: 62500 nG == 0.0625 mG == 6.25 nT per LSB.
		 */
		*val = 0;
		*val2 = 62500;
		return IIO_VAL_INT_PLUS_NANO;
	}

	return -EINVAL;
}

static int mmc5603_write_raw(struct iio_dev *indio_dev,
			     struct iio_chan_spec const *chan,
			     int val, int val2, long mask)
{
	struct mmc5603_data *data = iio_priv(indio_dev);

	switch (mask) {
	case IIO_CHAN_INFO_CALIBBIAS:
		if (val < -MMC5603_ZERO || val > MMC5603_ZERO)
			return -ERANGE;
		mutex_lock(&data->lock);
		data->hard_iron[chan->channel] = val;
		mutex_unlock(&data->lock);
		return 0;
	default:
		return -EINVAL;
	}
}

static const struct iio_info mmc5603_info = {
	.read_raw = mmc5603_read_raw,
	.write_raw = mmc5603_write_raw,
};

static const struct iio_mount_matrix *
mmc5603_get_mount_matrix(const struct iio_dev *indio_dev,
			 const struct iio_chan_spec *chan)
{
	struct mmc5603_data *data = iio_priv(indio_dev);

	return &data->orientation;
}

static const struct iio_chan_spec_ext_info mmc5603_ext_info[] = {
	IIO_MOUNT_MATRIX(IIO_SHARED_BY_ALL, mmc5603_get_mount_matrix),
	{ }
};

#define MMC5603_CHANNEL(_axis, _idx) {			\
	.type = IIO_MAGN,				\
	.modified = 1,					\
	.channel = (_idx),				\
	.channel2 = IIO_MOD_ ## _axis,			\
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW) |	\
			      BIT(IIO_CHAN_INFO_SCALE) |	\
			      BIT(IIO_CHAN_INFO_CALIBBIAS), \
	.scan_index = (_idx),				\
	.ext_info = mmc5603_ext_info,			\
}

static const struct iio_chan_spec mmc5603_channels[] = {
	MMC5603_CHANNEL(X, 0),
	MMC5603_CHANNEL(Y, 1),
	MMC5603_CHANNEL(Z, 2),
	IIO_CHAN_SOFT_TIMESTAMP(3),
};

static int mmc5603_probe(struct i2c_client *client)
{
	struct mmc5603_data *data;
	struct iio_dev *indio_dev;
	u32 hard_iron[3];
	u8 id;
	int ret;

	indio_dev = devm_iio_device_alloc(&client->dev, sizeof(*data));
	if (!indio_dev)
		return -ENOMEM;

	data = iio_priv(indio_dev);
	data->client = client;
	mutex_init(&data->lock);

	if (!device_property_read_u32_array(&client->dev,
					    "memsic,hard-iron-offset",
					    hard_iron, ARRAY_SIZE(hard_iron)))
		for (int i = 0; i < ARRAY_SIZE(hard_iron); i++)
			data->hard_iron[i] = (s32)hard_iron[i];

	ret = iio_read_mount_matrix(&client->dev, &data->orientation);
	if (ret)
		return ret;

	ret = mmc5603_read(data, MMC5603_REG_PRODUCT, &id, 1);
	if (ret)
		return dev_err_probe(&client->dev, ret,
				     "cannot read product id\n");
	if (id != MMC5603_PRODUCT_ID)
		dev_warn(&client->dev, "unexpected product id 0x%02x\n", id);

	/* Soft reset, power up, and keep the part idle between measurements. */
	ret = mmc5603_write(data, MMC5603_REG_CTRL1, MMC5603_CTRL1_SW_RST);
	if (ret)
		return dev_err_probe(&client->dev, ret, "reset failed\n");
	msleep(20);

	ret = mmc5603_write(data, MMC5603_REG_CTRL2, MMC5603_CTRL2_H_POWER);
	if (ret)
		return dev_err_probe(&client->dev, ret, "cannot power up\n");
	usleep_range(10000, 11000);

	ret = mmc5603_write(data, MMC5603_REG_CTRL0, 0x00);
	if (ret)
		return dev_err_probe(&client->dev, ret, "cannot idle\n");

	indio_dev->name = "mmc5603";
	indio_dev->modes = INDIO_DIRECT_MODE;
	indio_dev->info = &mmc5603_info;
	indio_dev->channels = mmc5603_channels;
	indio_dev->num_channels = ARRAY_SIZE(mmc5603_channels);

	ret = devm_iio_device_register(&client->dev, indio_dev);
	if (ret)
		return ret;

	dev_info(&client->dev, "MMC5603 magnetometer registered\n");
	return 0;
}

static const struct of_device_id mmc5603_of_match[] = {
	{ .compatible = "memsic,mmc5603" },
	{ }
};
MODULE_DEVICE_TABLE(of, mmc5603_of_match);

static const struct i2c_device_id mmc5603_id[] = {
	{ "mmc5603" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, mmc5603_id);

static struct i2c_driver mmc5603_driver = {
	.driver = {
		.name = "mmc5603",
		.of_match_table = mmc5603_of_match,
	},
	.probe = mmc5603_probe,
	.id_table = mmc5603_id,
};
module_i2c_driver(mmc5603_driver);

MODULE_AUTHOR("Osilvfe");
MODULE_DESCRIPTION("Memsic MMC5603 3-axis magnetometer driver");
MODULE_LICENSE("GPL");
