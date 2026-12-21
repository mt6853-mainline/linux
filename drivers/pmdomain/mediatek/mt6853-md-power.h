#ifndef __MT6853_MD_POWER_H
#define __MT6853_MD_POWER_H

#include <linux/bits.h>
#include <linux/errno.h>
#include <linux/regmap.h>

#define MT6853_MD_PWR_CON		0x300
#define MT6853_MD_PWR_STATUS	0x16c
#define MT6853_MD_BUCK_ISO		0x398
#define MT6853_MD_PWR_ON		BIT(2)
#define MT6853_MD_RESET_B		BIT(0)
#define MT6853_MD_PWR_ACK		BIT(0)
#define MT6853_MD_PROT_SET		0x2a0
#define MT6853_MD_PROT_CLR		0x2a4
#define MT6853_MD_PROT_STA		0x228
#define MT6853_MD_PROT_MASK	BIT(7)
#define MT6853_MD_VDNR_SET		0xb84
#define MT6853_MD_VDNR_CLR		0xb88
#define MT6853_MD_VDNR_STA		0xb90
#define MT6853_MD_VDNR_MASK	(BIT(2) | BIT(12) | BIT(20))
#define MT6853_MD_POLL_US		10
#define MT6853_MD_TIMEOUT_US	1000000

struct mt6853_md_power {
	bool owned;
	bool faulted;
};

static inline int mt6853_md_assert_protection(struct regmap *infra)
{
	u32 status;
	int ret;

	ret = regmap_write(infra, MT6853_MD_PROT_SET, MT6853_MD_PROT_MASK);
	if (ret)
		return ret;
	ret = regmap_read_poll_timeout(infra, MT6853_MD_PROT_STA, status,
				      (status & MT6853_MD_PROT_MASK) == MT6853_MD_PROT_MASK,
				      MT6853_MD_POLL_US, MT6853_MD_TIMEOUT_US);
	if (ret)
		return ret;
	ret = regmap_write(infra, MT6853_MD_VDNR_SET, MT6853_MD_VDNR_MASK);
	if (ret)
		return ret;
	return regmap_read_poll_timeout(infra, MT6853_MD_VDNR_STA, status,
					(status & MT6853_MD_VDNR_MASK) == MT6853_MD_VDNR_MASK,
					MT6853_MD_POLL_US, MT6853_MD_TIMEOUT_US);
}

static inline int mt6853_md_cold_state(struct regmap *spm, struct regmap *infra)
{
	u32 status;
	int ret;

	ret = regmap_read(spm, MT6853_MD_PWR_STATUS, &status);
	if (ret)
		return ret;
	if (status & MT6853_MD_PWR_ACK)
		return -EBUSY;
	ret = regmap_read(spm, MT6853_MD_PWR_CON, &status);
	if (ret)
		return ret;
	if (status & (MT6853_MD_PWR_ON | MT6853_MD_RESET_B))
		return -EBUSY;
	ret = regmap_read(spm, MT6853_MD_BUCK_ISO, &status);
	if (ret)
		return ret;
	if ((status & GENMASK(1, 0)) != GENMASK(1, 0))
		return -EBUSY;
	ret = regmap_read(infra, MT6853_MD_PROT_STA, &status);
	if (ret)
		return ret;
	if ((status & MT6853_MD_PROT_MASK) != MT6853_MD_PROT_MASK)
		return -EBUSY;
	ret = regmap_read(infra, MT6853_MD_VDNR_STA, &status);
	if (ret)
		return ret;
	return (status & MT6853_MD_VDNR_MASK) == MT6853_MD_VDNR_MASK ? 0 : -EBUSY;
}

static inline int mt6853_md_shutdown(struct regmap *spm, struct regmap *infra)
{
	u32 status;
	int ret;

	ret = mt6853_md_assert_protection(infra);
	if (ret)
		return ret;
	ret = regmap_clear_bits(spm, MT6853_MD_PWR_CON, MT6853_MD_PWR_ON);
	if (ret)
		return ret;
	ret = regmap_read_poll_timeout(spm, MT6853_MD_PWR_STATUS, status,
				      !(status & MT6853_MD_PWR_ACK),
				      MT6853_MD_POLL_US, MT6853_MD_TIMEOUT_US);
	if (ret)
		return ret;
	ret = regmap_set_bits(spm, MT6853_MD_BUCK_ISO, BIT(0));
	if (ret)
		return ret;
	ret = regmap_set_bits(spm, MT6853_MD_BUCK_ISO, BIT(1));
	if (ret)
		return ret;
	return regmap_clear_bits(spm, MT6853_MD_PWR_CON, MT6853_MD_RESET_B);
}

static inline int mt6853_md_power_on(struct mt6853_md_power *power,
			      struct regmap *spm, struct regmap *infra)
{
	u32 status;
	int ret;

	if (power->faulted)
		return -EIO;
	if (power->owned)
		return -EBUSY;
	ret = mt6853_md_cold_state(spm, infra);
	if (ret)
		return ret;
	ret = regmap_clear_bits(spm, MT6853_MD_BUCK_ISO, BIT(0));
	if (ret)
		goto rollback;
	ret = regmap_clear_bits(spm, MT6853_MD_BUCK_ISO, BIT(1));
	if (ret)
		goto rollback;
	ret = regmap_set_bits(spm, MT6853_MD_PWR_CON, MT6853_MD_RESET_B);
	if (ret)
		goto rollback;
	ret = regmap_set_bits(spm, MT6853_MD_PWR_CON, MT6853_MD_PWR_ON);
	if (ret)
		goto rollback;
	ret = regmap_read_poll_timeout(spm, MT6853_MD_PWR_STATUS, status,
				      status & MT6853_MD_PWR_ACK,
				      MT6853_MD_POLL_US, MT6853_MD_TIMEOUT_US);
	if (ret)
		goto rollback;
	ret = regmap_write(infra, MT6853_MD_VDNR_CLR, MT6853_MD_VDNR_MASK);
	if (ret)
		goto rollback;
	ret = regmap_write(infra, MT6853_MD_PROT_CLR, MT6853_MD_PROT_MASK);
	if (ret)
		goto rollback;
	power->owned = true;
	return 0;

rollback:
	if (mt6853_md_shutdown(spm, infra))
		power->faulted = true;
	return ret;
}

static inline int mt6853_md_power_off(struct mt6853_md_power *power,
			       struct regmap *spm, struct regmap *infra)
{
	int ret;

	if (power->faulted)
		return -EIO;
	if (!power->owned)
		return -EPERM;
	ret = mt6853_md_shutdown(spm, infra);
	if (ret)
		power->faulted = true;
	else
		power->owned = false;
	return ret;
}

#endif
