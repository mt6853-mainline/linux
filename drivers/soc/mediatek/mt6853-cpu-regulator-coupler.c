#include <linux/delay.h>
#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/regulator/coupler.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/machine.h>

#define MT6853_CPU_MIN_UV		600000
#define MT6853_CPU_MAX_UV		1000000
#define MT6853_SRAM_MIN_UV	750000
#define MT6853_SRAM_MAX_UV	1000000
#define MT6853_NORMAL_DIFF_UV	100000
#define MT6853_MAX_DIFF_UV	250000
#define MT6853_VOLTAGE_STEP_UV	6250
#define MT6853_RAMP_UP_UV_US	12500
#define MT6853_RAMP_DOWN_UV_US	5000
#define MT6853_PMIC_DELAY_US	5

struct mt6853_cpu_coupler {
	struct regulator_coupler coupler;
	const char *core_name;
	const char *sram_name;
	struct regulator_dev *core;
	struct regulator_dev *sram;
};

static bool mt6853_cpu_pair_valid(int core_uv, int sram_uv)
{
	return core_uv >= MT6853_CPU_MIN_UV && core_uv <= MT6853_CPU_MAX_UV &&
	       sram_uv >= MT6853_SRAM_MIN_UV && sram_uv <= MT6853_SRAM_MAX_UV &&
	       sram_uv >= min(core_uv + MT6853_NORMAL_DIFF_UV,
			      MT6853_SRAM_MAX_UV) &&
	       sram_uv - core_uv <= MT6853_MAX_DIFF_UV;
}

static int mt6853_cpu_voltage_range(struct regulator_dev *rdev, int current_uv,
				    int lower_uv, int upper_uv,
				    int *minimum_uv, int *maximum_uv)
{
	int ret;

	*minimum_uv = 0;
	*maximum_uv = upper_uv;
	ret = regulator_check_consumers(rdev, minimum_uv, maximum_uv, PM_SUSPEND_ON);
	if (ret)
		return ret;
	if (!*minimum_uv)
		*minimum_uv = current_uv;
	*minimum_uv = max(*minimum_uv, lower_uv);
	if (*minimum_uv > *maximum_uv)
		return -EINVAL;
	return regulator_check_voltage(rdev, minimum_uv, maximum_uv);
}

static int mt6853_cpu_write_voltage(struct regulator_dev *rdev,
				    int current_uv, int target_uv)
{
	int ramp, delay, ret;

	ramp = target_uv > current_uv ? MT6853_RAMP_UP_UV_US : MT6853_RAMP_DOWN_UV_US;
	delay = DIV_ROUND_UP(abs(target_uv - current_uv), ramp) + MT6853_PMIC_DELAY_US;
	ret = regulator_set_voltage_rdev(rdev, target_uv, target_uv, PM_SUSPEND_ON);
	udelay(delay);
	if (ret)
		return ret;
	ret = regulator_get_voltage_rdev(rdev);
	if (ret < 0)
		return ret;
	return ret == target_uv ? 0 : -EIO;
}

static int mt6853_cpu_balance(struct regulator_coupler *coupler,
			       struct regulator_dev *rdev, suspend_state_t state)
{
	struct mt6853_cpu_coupler *pair = container_of(coupler,
						struct mt6853_cpu_coupler, coupler);
	int core_uv, sram_uv, core_min, core_max, sram_min, sram_max;
	int target_core, target_sram, next_core, next_sram, step, ret;

	if (state != PM_SUSPEND_ON)
		return -EPERM;
	if (!pair->core || !pair->sram ||
	    (rdev != pair->core && rdev != pair->sram))
		return -EINVAL;
	if (pair->core->coupling_desc.n_resolved != 2 ||
	    pair->sram->coupling_desc.n_resolved != 2 ||
	    pair->core->coupling_desc.coupled_rdevs[1] != pair->sram ||
	    pair->sram->coupling_desc.coupled_rdevs[1] != pair->core)
		return -EINVAL;

	core_uv = regulator_get_voltage_rdev(pair->core);
	if (core_uv < 0)
		return core_uv;
	sram_uv = regulator_get_voltage_rdev(pair->sram);
	if (sram_uv < 0)
		return sram_uv;
	if (!mt6853_cpu_pair_valid(core_uv, sram_uv))
		return -ERANGE;

	ret = mt6853_cpu_voltage_range(pair->core, core_uv, MT6853_CPU_MIN_UV,
				     MT6853_CPU_MAX_UV, &core_min, &core_max);
	if (ret)
		return ret;
	sram_min = MT6853_SRAM_MIN_UV;
	sram_max = MT6853_SRAM_MAX_UV;
	ret = regulator_check_consumers(pair->sram, &sram_min, &sram_max, state);
	if (ret)
		return ret;
	ret = regulator_check_voltage(pair->sram, &sram_min, &sram_max);
	if (ret)
		return ret;

	target_core = max(core_min, sram_min - MT6853_MAX_DIFF_UV);
	target_core = roundup(target_core, MT6853_VOLTAGE_STEP_UV);
	target_sram = max(sram_min, min(target_core + MT6853_NORMAL_DIFF_UV,
				       MT6853_SRAM_MAX_UV));
	target_sram = roundup(target_sram, MT6853_VOLTAGE_STEP_UV);
	if (target_core > core_max || target_sram > sram_max ||
	    !mt6853_cpu_pair_valid(target_core, target_sram))
		return -EINVAL;

	for (step = 0; step < 16; step++) {
		if (core_uv == target_core && sram_uv == target_sram)
			return 0;
		next_sram = clamp(target_sram,
				  min(core_uv + MT6853_NORMAL_DIFF_UV,
				      MT6853_SRAM_MAX_UV),
				  min(core_uv + MT6853_MAX_DIFF_UV,
				      MT6853_SRAM_MAX_UV));
		if (next_sram != sram_uv) {
			ret = mt6853_cpu_write_voltage(pair->sram, sram_uv, next_sram);
			if (ret)
				return ret;
			sram_uv = next_sram;
		}
		next_core = clamp(target_core, sram_uv - MT6853_MAX_DIFF_UV,
				  sram_uv == MT6853_SRAM_MAX_UV ?
				  MT6853_CPU_MAX_UV : sram_uv - MT6853_NORMAL_DIFF_UV);
		if (next_core != core_uv) {
			ret = mt6853_cpu_write_voltage(pair->core, core_uv, next_core);
			if (ret)
				return ret;
			core_uv = next_core;
		}
	}

	return -ELOOP;
}

static int mt6853_cpu_attach(struct regulator_coupler *coupler,
			      struct regulator_dev *rdev)
{
	struct mt6853_cpu_coupler *pair = container_of(coupler,
						struct mt6853_cpu_coupler, coupler);
	struct regulator_dev **slot;
	const char *name = rdev_get_name(rdev);

	if (!of_machine_is_compatible("mediatek,mt6853") ||
	    rdev->coupling_desc.n_coupled != 2)
		return 1;
	if (!strcmp(name, pair->core_name))
		slot = &pair->core;
	else if (!strcmp(name, pair->sram_name))
		slot = &pair->sram;
	else
		return 1;
	if (rdev->constraints->max_spread[0] != MT6853_MAX_DIFF_UV || *slot)
		return -EINVAL;
	*slot = rdev;
	return 0;
}

static int mt6853_cpu_detach(struct regulator_coupler *coupler,
			      struct regulator_dev *rdev)
{
	struct mt6853_cpu_coupler *pair = container_of(coupler,
						struct mt6853_cpu_coupler, coupler);

	if (pair->core == rdev)
		pair->core = NULL;
	if (pair->sram == rdev)
		pair->sram = NULL;
	return 0;
}

#define MT6853_CPU_COUPLER(core_rail, sram_rail) { \
	.coupler = { \
		.attach_regulator = mt6853_cpu_attach, \
		.detach_regulator = mt6853_cpu_detach, \
		.balance_voltage = mt6853_cpu_balance, \
	}, \
	.core_name = core_rail, \
	.sram_name = sram_rail, \
}

static struct mt6853_cpu_coupler mt6853_cpu_couplers[] = {
	MT6853_CPU_COUPLER("vproc2", "vsram_proc2"),
	MT6853_CPU_COUPLER("vgpu11", "vsram_proc1"),
};

static int __init mt6853_cpu_coupler_init(void)
{
	int index, ret;

	if (!of_machine_is_compatible("mediatek,mt6853"))
		return 0;
	for (index = 0; index < ARRAY_SIZE(mt6853_cpu_couplers); index++) {
		ret = regulator_coupler_register(&mt6853_cpu_couplers[index].coupler);
		if (ret)
			return ret;
	}
	return 0;
}
arch_initcall(mt6853_cpu_coupler_init);

MODULE_DESCRIPTION("Experimental MT6853 AP-owned CPU and CCI rail coupler");
MODULE_LICENSE("GPL");
