#ifndef __MT6853_MD_BROM_H
#define __MT6853_MD_BROM_H

#include <linux/arm-smccc.h>
#include <linux/errno.h>
#include <linux/soc/mediatek/mtk_sip_svc.h>

#define MT6853_MD_POWER_CONFIG	6
#define MT6853_MD_CHECK_FLAG	2
#define MT6853_MD_CHECK_DONE	3

struct mt6853_md_brom {
	struct arm_smccc_res flags;
	struct arm_smccc_res done;
	bool ready;
};

static inline void mt6853_md_brom_flags(struct arm_smccc_res *result)
{
	arm_smccc_smc(MTK_SIP_KERNEL_CCCI_CONTROL, MT6853_MD_POWER_CONFIG,
		      MT6853_MD_CHECK_FLAG, 0, 0, 0, 0, 0, result);
}

static inline int mt6853_md_brom_snapshot(struct mt6853_md_brom *snapshot)
{
	struct arm_smccc_res before = {}, after = {}, done = {};
	bool flags_ready;

	*snapshot = (struct mt6853_md_brom){};
	mt6853_md_brom_flags(&before);
	arm_smccc_smc(MTK_SIP_KERNEL_CCCI_CONTROL, MT6853_MD_POWER_CONFIG,
		      MT6853_MD_CHECK_DONE, 0, 0, 0, 0, 0, &done);
	mt6853_md_brom_flags(&after);
	if ((before.a0 | before.a1 | before.a2 | before.a3 |
	     after.a0 | after.a1 | after.a2 | after.a3) >> 32 || done.a0 > 1)
		return -EPROTO;
	if (before.a0 != after.a0 || before.a1 != after.a1 ||
	    before.a2 != after.a2 || before.a3 != after.a3 ||
	    done.a1 != after.a1 || done.a2 != after.a2 || done.a3 != after.a3)
		return -EAGAIN;
	flags_ready = after.a0 == 1 && after.a1 == 1 && after.a2 == 1 && after.a3 == 1;
	if ((done.a0 == 0) != flags_ready)
		return -EPROTO;
	snapshot->flags = after;
	snapshot->done = done;
	snapshot->ready = flags_ready;
	return 0;
}

#endif
