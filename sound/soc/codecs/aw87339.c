// SPDX-License-Identifier: GPL-2.0-only
/*
 * Awinic AW87339 audio amplifier
 *
 * The AW87339 is a small I2C-controlled analog-input speaker amplifier.  It
 * has no digital audio interface of its own; the SoC codec feeds its inputs
 * and this driver only performs the reset and register sequence.
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/regmap.h>
#include <sound/soc.h>

#define AW87339_REG_CHIPID	0x00
#define AW87339_REG_SYSCTRL	0x01
#define AW87339_REG_MODECTRL	0x02
#define AW87339_REG_CPOVP	0x03
#define AW87339_REG_CPP		0x04
#define AW87339_REG_GAIN	0x05
#define AW87339_REG_AGC3_PO	0x06
#define AW87339_REG_AGC3	0x07
#define AW87339_REG_AGC2_PO	0x08
#define AW87339_REG_AGC2	0x09
#define AW87339_REG_AGC1	0x0a
#define AW87339_REG_MAX		AW87339_REG_AGC1

#define AW87339_CHIP_ID		0x39
#define AW87339_CHIP_DISABLE	0x0c
#define AW87339_RESET_DELAY_MS	2
#define AW87339_ID_RETRIES	5

struct aw87339_priv {
	struct device *dev;
	struct regmap *regmap;
	struct gpio_desc *reset_gpio;
	bool identified;
};

/* OPPO PECM30's aw87339_kspk_spk.bin, including the chip ID at index 0. */
static const u8 aw87339_kspk_cfg[] = {
	0x39, 0x0e, 0xa3, 0x06, 0x05, 0x0c,
	0x0f, 0x52, 0x09, 0x08, 0x97,
};

static int aw87339_hw_reset(struct aw87339_priv *priv)
{
	gpiod_set_value_cansleep(priv->reset_gpio, 0);
	msleep(AW87339_RESET_DELAY_MS);
	gpiod_set_value_cansleep(priv->reset_gpio, 1);
	msleep(AW87339_RESET_DELAY_MS);

	return 0;
}

static int aw87339_power_on(struct aw87339_priv *priv)
{
	unsigned int i;
	int ret;

	ret = aw87339_hw_reset(priv);
	if (ret)
		return ret;

	/* Keep SYSCTRL disabled until the rest of the configuration is loaded. */
	ret = regmap_write(priv->regmap, AW87339_REG_SYSCTRL,
			   aw87339_kspk_cfg[AW87339_REG_SYSCTRL] & 0xf7);
	if (ret)
		goto err;

	for (i = AW87339_REG_MODECTRL; i < ARRAY_SIZE(aw87339_kspk_cfg); i++) {
		ret = regmap_write(priv->regmap, i, aw87339_kspk_cfg[i]);
		if (ret)
			goto err;
	}

	/* Final SYSCTRL write enables the amplifier. */
	ret = regmap_write(priv->regmap, AW87339_REG_SYSCTRL,
			   aw87339_kspk_cfg[AW87339_REG_SYSCTRL]);
	if (ret)
		goto err;

	return 0;

err:
	dev_err(priv->dev, "failed to configure amplifier: %d\n", ret);
	gpiod_set_value_cansleep(priv->reset_gpio, 0);
	return ret;
}

static int aw87339_power_off(struct aw87339_priv *priv)
{
	int ret;

	ret = regmap_write(priv->regmap, AW87339_REG_SYSCTRL,
			   AW87339_CHIP_DISABLE);
	if (ret)
		dev_warn(priv->dev, "failed to disable amplifier: %d\n", ret);

	gpiod_set_value_cansleep(priv->reset_gpio, 0);
	msleep(AW87339_RESET_DELAY_MS);

	return 0;
}

static int aw87339_drv_event(struct snd_soc_dapm_widget *w,
			     struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *component = snd_soc_dapm_to_component(w->dapm);
	struct aw87339_priv *priv = snd_soc_component_get_drvdata(component);

	switch (event) {
	case SND_SOC_DAPM_POST_PMU:
		return aw87339_power_on(priv);
	case SND_SOC_DAPM_PRE_PMD:
		return aw87339_power_off(priv);
	default:
		return 0;
	}
}

static const struct snd_soc_dapm_widget aw87339_dapm_widgets[] = {
	SND_SOC_DAPM_INPUT("INL"),
	SND_SOC_DAPM_INPUT("INR"),
	SND_SOC_DAPM_OUT_DRV_E("DRV", SND_SOC_NOPM, 0, 0, NULL, 0,
			       aw87339_drv_event,
			       SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_PRE_PMD),
	SND_SOC_DAPM_OUTPUT("OUTL"),
	SND_SOC_DAPM_OUTPUT("OUTR"),
};

static const struct snd_soc_dapm_route aw87339_dapm_routes[] = {
	{ "DRV", NULL, "INL" },
	{ "DRV", NULL, "INR" },
	{ "OUTL", NULL, "DRV" },
	{ "OUTR", NULL, "DRV" },
};

static int aw87339_component_probe(struct snd_soc_component *component)
{
	snd_soc_component_set_drvdata(component,
				      dev_get_drvdata(component->dev));
	return 0;
}

static const struct snd_soc_component_driver aw87339_component_driver = {
	.probe = aw87339_component_probe,
	.dapm_widgets = aw87339_dapm_widgets,
	.num_dapm_widgets = ARRAY_SIZE(aw87339_dapm_widgets),
	.dapm_routes = aw87339_dapm_routes,
	.num_dapm_routes = ARRAY_SIZE(aw87339_dapm_routes),
};

static int aw87339_identify(struct aw87339_priv *priv)
{
	unsigned int id;
	int ret = -ENODEV;
	int i;

	aw87339_hw_reset(priv);

	for (i = 0; i < AW87339_ID_RETRIES; i++) {
		ret = regmap_read(priv->regmap, AW87339_REG_CHIPID, &id);
		if (!ret && id == AW87339_CHIP_ID) {
			dev_info(priv->dev, "detected chip ID 0x%02x\n", id);
			priv->identified = true;
			return 0;
		}

		if (ret)
			dev_warn(priv->dev,
				 "chip ID read failed (%d), retry %d/%d\n",
				 ret, i + 1, AW87339_ID_RETRIES);
		else
			dev_warn(priv->dev,
				 "unexpected chip ID 0x%02x, retry %d/%d\n",
				 id, i + 1, AW87339_ID_RETRIES);
		msleep(AW87339_RESET_DELAY_MS);
	}

	return ret ?: -ENODEV;
}

static const struct regmap_config aw87339_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = AW87339_REG_MAX,
	.cache_type = REGCACHE_NONE,
};

static int aw87339_i2c_probe(struct i2c_client *client)
{
	struct aw87339_priv *priv;
	int ret;

	priv = devm_kzalloc(&client->dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->dev = &client->dev;
	priv->regmap = devm_regmap_init_i2c(client, &aw87339_regmap_config);
	if (IS_ERR(priv->regmap))
		return dev_err_probe(&client->dev, PTR_ERR(priv->regmap),
				     "failed to initialize regmap\n");

	priv->reset_gpio = devm_gpiod_get(&client->dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(priv->reset_gpio))
		return dev_err_probe(&client->dev, PTR_ERR(priv->reset_gpio),
				     "failed to get reset GPIO\n");

	i2c_set_clientdata(client, priv);

	ret = aw87339_identify(priv);
	if (ret)
		dev_warn(&client->dev,
			 "chip ID unavailable; registering component for diagnostics\n");

	aw87339_power_off(priv);

	return devm_snd_soc_register_component(&client->dev,
					       &aw87339_component_driver,
					       NULL, 0);
}

static const struct of_device_id aw87339_of_match[] = {
	{ .compatible = "awinic,aw87339" },
	{ .compatible = "awinic,aw87339_pa_spk" },
	{ }
};
MODULE_DEVICE_TABLE(of, aw87339_of_match);

static const struct i2c_device_id aw87339_i2c_ids[] = {
	{ "aw87339" },
	{ "aw87339_pa_spk" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, aw87339_i2c_ids);

static struct i2c_driver aw87339_i2c_driver = {
	.driver = {
		.name = "aw87339",
		.of_match_table = aw87339_of_match,
	},
	.probe = aw87339_i2c_probe,
	.id_table = aw87339_i2c_ids,
};
module_i2c_driver(aw87339_i2c_driver);

MODULE_DESCRIPTION("Awinic AW87339 audio amplifier driver");
MODULE_LICENSE("GPL");
