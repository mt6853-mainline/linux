#ifndef MT6853_LARB7_H
#define MT6853_LARB7_H

#include <linux/mfd/syscon.h>
#include <linux/regmap.h>

static inline int mt6853_larb7_setup(struct regmap *larb, unsigned int first,
				     const u8 *limits, unsigned int count)
{
	unsigned int index, val;
	int ret;

	ret = regmap_update_bits(larb, 0xc, BIT(0), 0);
	if (ret)
		return ret;
	ret = regmap_read_poll_timeout(larb, 0xc, val, !(val & BIT(16)), 10, 10000);
	if (ret)
		return ret;

	for (index = 0; index < count; index++) {
		unsigned int offset = (first + index) * 4;

		ret = regmap_write(larb, 0x200 + offset, limits[index]);
		if (ret)
			return ret;
		ret = regmap_update_bits(larb, 0x380 + offset,
					 GENMASK(8, 4) | BIT(0), BIT(5));
		if (ret)
			return ret;
		ret = regmap_read(larb, 0x380 + offset, &val);
		if (ret || (val & (GENMASK(8, 4) | BIT(0))) != BIT(5))
			return ret ?: -EIO;
	}

	return 0;
}

#endif
