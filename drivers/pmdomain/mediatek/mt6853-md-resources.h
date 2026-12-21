#ifndef __MT6853_MD_RESOURCES_H
#define __MT6853_MD_RESOURCES_H

#include <linux/array_size.h>
#include <linux/err.h>
#include <linux/property.h>
#include <linux/regulator/consumer.h>

#include "mt6853-md-power.h"

enum mt6853_md_supply_id {
	MT6853_MD_VSRAM,
	MT6853_MD_VMODEM,
	MT6853_MD_VRFDIG,
	MT6853_MD_NUM_SUPPLIES,
};

struct mt6853_md_resources {
	struct regulator *supplies[MT6853_MD_NUM_SUPPLIES];
	int startup_uv[MT6853_MD_NUM_SUPPLIES];
	struct regmap *top;
	struct regmap *infra;
	struct regmap *spm;
	u32 saved[3];
	unsigned int touched;
	unsigned int enabled;
	bool prepared;
	bool faulted;
};

static inline int mt6853_md_resources_get(struct device *dev,
					struct mt6853_md_resources *resources)
{
	static const char * const names[] = { "vsram-md", "vmodem", "vrfdig" };
	static const char * const properties[] = {
		"vsram-md-supply", "vmodem-supply", "vrfdig-supply",
	};
	struct regulator *supplies[MT6853_MD_NUM_SUPPLIES];
	unsigned int index, other;
	int ret;

	if (resources->enabled || resources->prepared || resources->touched || resources->faulted)
		return -EBUSY;
	for (index = 0; index < MT6853_MD_NUM_SUPPLIES; index++) {
		if (resources->supplies[index])
			return -EBUSY;
		if (!device_property_present(dev, properties[index]))
			return -ENODEV;
	}
	for (index = 0; index < MT6853_MD_NUM_SUPPLIES; index++) {
		supplies[index] = regulator_get_optional(dev, names[index]);
		if (IS_ERR(supplies[index])) {
			ret = PTR_ERR(supplies[index]);
			goto put;
		}
		for (other = 0; other < index; other++) {
			if (regulator_is_equal(supplies[index], supplies[other])) {
				index++;
				ret = -EINVAL;
				goto put;
			}
		}
	}
	for (index = 0; index < MT6853_MD_NUM_SUPPLIES; index++)
		resources->supplies[index] = supplies[index];
	return 0;

put:
	while (index)
		regulator_put(supplies[--index]);
	return ret;
}

static inline int mt6853_md_resources_put(struct mt6853_md_resources *resources)
{
	unsigned int index;

	if (resources->enabled || resources->prepared || resources->touched || resources->faulted)
		return -EBUSY;
	for (index = 0; index < MT6853_MD_NUM_SUPPLIES; index++) {
		if (resources->supplies[index])
			regulator_put(resources->supplies[index]);
		resources->supplies[index] = NULL;
	}
	return 0;
}

static inline struct regmap *
mt6853_md_resource_map(struct mt6853_md_resources *resources, unsigned int index)
{
	if (!index)
		return resources->top;
	return index == 1 ? resources->infra : resources->spm;
}

static const u32 mt6853_md_resource_offsets[] = { 0, 0xf0c, 8 };
static const u32 mt6853_md_resource_masks[] = { BIT(8) | BIT(9), 0xff, BIT(21) };
static const u32 mt6853_md_resource_values[] = { 0, 0x21, BIT(21) };

static inline int mt6853_md_resources_voltages(struct mt6853_md_resources *resources)
{
	unsigned int index;
	int voltage;

	for (index = 0; index < MT6853_MD_NUM_SUPPLIES; index++) {
		voltage = regulator_get_voltage(resources->supplies[index]);
		if (voltage < 0)
			return voltage;
		if (voltage != resources->startup_uv[index])
			return -ERANGE;
	}
	return 0;
}

static inline int mt6853_md_resource_update(struct mt6853_md_resources *resources,
					   unsigned int index, u32 value)
{
	struct regmap *map = mt6853_md_resource_map(resources, index);
	u32 actual;
	int ret;

	if (index == 2) {
		ret = regmap_write(resources->spm, 0, 0x0b160001);
		if (ret)
			return ret;
	}
	ret = regmap_update_bits(map, mt6853_md_resource_offsets[index],
				 mt6853_md_resource_masks[index], value);
	if (ret)
		return ret;
	ret = regmap_read(map, mt6853_md_resource_offsets[index], &actual);
	if (ret)
		return ret;
	return (actual & mt6853_md_resource_masks[index]) == value ? 0 : -EIO;
}

static inline int mt6853_md_resources_restore(struct mt6853_md_resources *resources)
{
	u32 actual;
	unsigned int index;
	int ret;

	ret = mt6853_md_cold_state(resources->spm, resources->infra);
	if (ret)
		return ret;
	for (index = 0; index < ARRAY_SIZE(resources->saved); index++) {
		if (!(resources->touched & BIT(index)))
			continue;
		ret = regmap_read(mt6853_md_resource_map(resources, index),
				  mt6853_md_resource_offsets[index], &actual);
		if (ret)
			return ret;
		actual &= mt6853_md_resource_masks[index];
		if (actual != resources->saved[index] &&
		    actual != mt6853_md_resource_values[index])
			return -EBUSY;
	}
	for (index = ARRAY_SIZE(resources->saved); index; index--) {
		if (!(resources->touched & BIT(index - 1)))
			continue;
		ret = mt6853_md_resource_update(resources, index - 1,
						 resources->saved[index - 1]);
		if (ret)
			return ret;
		resources->touched &= ~BIT(index - 1);
	}
	ret = mt6853_md_cold_state(resources->spm, resources->infra);
	if (ret)
		return ret;
	while (resources->enabled) {
		ret = regulator_disable(resources->supplies[resources->enabled - 1]);
		if (ret)
			return ret;
		resources->enabled--;
	}
	resources->prepared = false;
	return 0;
}

static inline int mt6853_md_resources_prepare(struct mt6853_md_resources *resources)
{
	unsigned int index;
	int ret;

	if (resources->faulted)
		return -EIO;
	if (resources->prepared || resources->enabled || resources->touched)
		return -EBUSY;
	if (IS_ERR_OR_NULL(resources->top) || IS_ERR_OR_NULL(resources->infra) ||
	    IS_ERR_OR_NULL(resources->spm))
		return -ENODEV;
	for (index = 0; index < MT6853_MD_NUM_SUPPLIES; index++)
		if (IS_ERR_OR_NULL(resources->supplies[index]) || resources->startup_uv[index] <= 0)
			return -EINVAL;
	ret = mt6853_md_cold_state(resources->spm, resources->infra);
	if (ret)
		return ret;
	ret = mt6853_md_resources_voltages(resources);
	if (ret)
		return ret;
	for (index = 0; index < ARRAY_SIZE(resources->saved); index++) {
		ret = regmap_read(mt6853_md_resource_map(resources, index),
				  mt6853_md_resource_offsets[index], &resources->saved[index]);
		if (ret)
			return ret;
		resources->saved[index] &= mt6853_md_resource_masks[index];
	}
	for (index = 0; index < MT6853_MD_NUM_SUPPLIES; index++) {
		ret = regulator_enable(resources->supplies[index]);
		if (ret)
			goto rollback;
		resources->enabled++;
	}
	ret = mt6853_md_resources_voltages(resources);
	if (ret)
		goto rollback;
	for (index = 0; index < ARRAY_SIZE(resources->saved); index++) {
		if (resources->saved[index] == mt6853_md_resource_values[index])
			continue;
		resources->touched |= BIT(index);
		ret = mt6853_md_resource_update(resources, index,
						 mt6853_md_resource_values[index]);
		if (ret)
			goto rollback;
	}
	resources->prepared = true;
	return 0;

rollback:
	if (mt6853_md_resources_restore(resources))
		resources->faulted = true;
	return ret;
}

static inline int mt6853_md_resources_unprepare(struct mt6853_md_resources *resources)
{
	int ret;

	if (resources->faulted)
		return -EIO;
	if (!resources->prepared)
		return -EPERM;
	ret = mt6853_md_cold_state(resources->spm, resources->infra);
	if (ret) {
		if (ret != -EBUSY)
			resources->faulted = true;
		return ret;
	}
	ret = mt6853_md_resources_restore(resources);
	if (ret)
		resources->faulted = true;
	return ret;
}

#endif
