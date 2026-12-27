#include <linux/arm-smccc.h>
#include <linux/cpu.h>
#include <linux/cpuhotplug.h>
#include <linux/init.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/soc/mediatek/mtk_sip_svc.h>
#include <linux/suspend.h>

#define MT6853_SIP_CORE_OFF MTK_SIP_SMC_CMD(0x212)
#define MT6853_MAX_CPUS 8

static int mt6853_cpuhp_state;

static int mt6853_cpuhp_power_down(unsigned int cpu)
{
	struct arm_smccc_res result;

	if (cpu >= MT6853_MAX_CPUS || cpu_online(cpu))
		return -EINVAL;

	arm_smccc_smc(MT6853_SIP_CORE_OFF, cpu, 0, 0, 0, 0, 0, 0, &result);
	if (result.a0) {
		pr_err("mt6853-cpuhp: CPU%u core-off handshake failed: %ld\n",
		       cpu, (long)result.a0);
		return -EIO;
	}

	pr_info("mt6853-cpuhp: CPU%u core-off handshake completed\n", cpu);
	return 0;
}

static int __init mt6853_cpuhp_init(void)
{
	if (!of_machine_is_compatible("mediatek,mt6853"))
		return -ENODEV;

#ifdef CONFIG_SUSPEND
	if (mem_sleep_default == PM_SUSPEND_MAX) {
		mem_sleep_default = PM_SUSPEND_TO_IDLE;
		mem_sleep_current = PM_SUSPEND_TO_IDLE;
	}
#endif

	mt6853_cpuhp_state = cpuhp_setup_state_nocalls(CPUHP_BP_PREPARE_DYN,
			"soc/mediatek/mt6853:core-off", NULL,
			mt6853_cpuhp_power_down);
	if (mt6853_cpuhp_state < 0)
		return mt6853_cpuhp_state;

	pr_info("mt6853-cpuhp: registered core-off completion at state %d\n",
		mt6853_cpuhp_state);
	return 0;
}
module_init(mt6853_cpuhp_init);

static void __exit mt6853_cpuhp_exit(void)
{
	cpuhp_remove_state_nocalls(mt6853_cpuhp_state);
}
module_exit(mt6853_cpuhp_exit);

MODULE_DESCRIPTION("MediaTek MT6853 CPU power-down completion");
MODULE_LICENSE("GPL");
