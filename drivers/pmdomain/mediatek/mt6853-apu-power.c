#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/mfd/mt6359/registers.h>
#include <linux/mfd/mt6359p/registers.h>
#include <linux/mfd/syscon.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/regulator/mt6315-regulator.h>

#include <dt-bindings/power/mediatek,mt6853-power.h>

#define SPM_OTHER_PWR_STATUS		0x178
#define SPM_APU_ON			BIT(5)
#define SPM_EXT_BUCK_ISO		0x39c
#define SPM_APU_ISO			(BIT(0) | BIT(5))
#define SPM_CROSS_WAKE			0x670
#define SPM_APU_WAKE			BIT(0)

#define TOP_DSP_CFG			0x40
#define TOP_IPU_IF_CFG			0x50
#define TOP_MUX_MASK			(BIT(7) | GENMASK(2, 0))

#define RPC_TOP_CON			0x000
#define RPC_SLEEP_REQ			BIT(0)
#define RPC_FIFO_BUSY			BIT(31)
#define RPC_TOP_SEL			0x004
#define RPC_IRQ_MASK_BYPASS_WFI		(0x9e | BIT(10))
#define RPC_SW_FIFO_WE			0x008
#define RPC_SWITCH_ON			BIT(4)
#define RPC_INTF_PWR_RDY		0x044
#define RPC_CONN_ONLY			0x3
#define RPC_SW_TYPE_TOP			0x200
#define RPC_SW_TYPE_VPU0		0x220
#define RPC_SW_TYPE_VPU1		0x230

#define APU_CG_STATUS			0x0
#define APU_CG_CLR			0x8
#define APU_VCORE_GATES			GENMASK(3, 0)
#define APU_CONN_GATES			(GENMASK(15, 0) | BIT(17))
#define APU_TIMEOUT_US			10000
#define APU_TRANSITION_UV		750000

enum apu_state {
	APU_ISOLATED,
	APU_ACTIVE,
	APU_FAULT,
};

struct mt6853_vpu {
	struct generic_pm_domain domain;
	struct mt6853_apu *apu;
	unsigned int rpc_id;
};

struct mt6853_apu {
	struct generic_pm_domain domain;
	struct mt6853_vpu vpu[2];
	struct generic_pm_domain *domains[MT6853_APU_DOMAIN_VPU1 + 1];
	struct genpd_onecell_data provider;
	struct mutex vpu_lock;
	struct clk_bulk_data vpu_clocks[5];
	unsigned int active_rpc;
	struct device *dev;
	struct regmap *spm;
	struct regmap *top;
	struct regmap *pmic;
	struct regmap *buck;
	void __iomem *rpc;
	void __iomem *vcore;
	void __iomem *conn;
	struct clk_bulk_data clocks[2];
	struct regulator *vvpu;
	struct regulator *vsram;
	struct regulator *core;
	int idle_uv;
	enum apu_state state;
};

static int apu_check_spm(struct mt6853_apu *apu, bool on, bool wake, bool isolated)
{
	u32 status, request, iso;
	int ret;

	ret = regmap_read(apu->spm, SPM_OTHER_PWR_STATUS, &status);
	if (!ret)
		ret = regmap_read(apu->spm, SPM_CROSS_WAKE, &request);
	if (!ret)
		ret = regmap_read(apu->spm, SPM_EXT_BUCK_ISO, &iso);
	if (ret)
		return ret;
	if (status == U32_MAX || request == U32_MAX || iso == U32_MAX)
		return -EIO;
	if (!!(status & SPM_APU_ON) != on || !!(request & SPM_APU_WAKE) != wake ||
	    (iso & SPM_APU_ISO) != (isolated ? SPM_APU_ISO : 0))
		return -EBUSY;
	return 0;
}

static int apu_wait_power(struct mt6853_apu *apu, bool on)
{
	u32 status;

	return regmap_read_poll_timeout(apu->spm, SPM_OTHER_PWR_STATUS, status,
					status != U32_MAX && !!(status & SPM_APU_ON) == on,
					10, APU_TIMEOUT_US);
}

static int apu_open_gates(void __iomem *base, u32 gates)
{
	writel(gates, base + APU_CG_CLR);
	return readl(base + APU_CG_STATUS) & gates ? -EIO : 0;
}

static int apu_wake(struct mt6853_apu *apu)
{
	u32 select;
	int ret;

	ret = apu_check_spm(apu, false, false, true);
	if (ret)
		return ret;

	apu->state = APU_FAULT;
	ret = regmap_clear_bits(apu->spm, SPM_EXT_BUCK_ISO, SPM_APU_ISO);
	if (ret)
		return ret;
	usleep_range(100, 150);
	ret = apu_check_spm(apu, false, false, false);
	if (!ret)
		ret = regmap_set_bits(apu->spm, SPM_CROSS_WAKE, SPM_APU_WAKE);
	if (!ret)
		ret = apu_wait_power(apu, true);
	if (!ret)
		ret = apu_check_spm(apu, true, true, false);
	if (ret)
		return ret;

	ret = apu_open_gates(apu->vcore, APU_VCORE_GATES);
	if (!ret)
		ret = apu_open_gates(apu->conn, APU_CONN_GATES);
	if (ret)
		return ret;
	if (readl(apu->rpc + RPC_INTF_PWR_RDY) != RPC_CONN_ONLY ||
	    readl(apu->rpc + RPC_TOP_CON) & RPC_SLEEP_REQ)
		return -EIO;
	select = readl(apu->rpc + RPC_TOP_SEL);
	if (select == U32_MAX)
		return -EIO;
	writel(0xff, apu->rpc + RPC_SW_TYPE_TOP);
	writel(0x7, apu->rpc + RPC_SW_TYPE_VPU0);
	writel(0x7, apu->rpc + RPC_SW_TYPE_VPU1);
	writel(select | RPC_IRQ_MASK_BYPASS_WFI, apu->rpc + RPC_TOP_SEL);
	usleep_range(100, 150);
	if (readl(apu->rpc + RPC_TOP_SEL) != (select | RPC_IRQ_MASK_BYPASS_WFI))
		return -EIO;
	apu->state = APU_ACTIVE;
	return 0;
}

static int apu_sleep(struct mt6853_apu *apu)
{
	u32 control;
	int ret;

	if (apu->state != APU_ACTIVE)
		return -EIO;
	if (apu->active_rpc)
		return -EBUSY;
	ret = apu_check_spm(apu, true, true, false);
	if (ret)
		return ret;
	if (readl(apu->rpc + RPC_INTF_PWR_RDY) != RPC_CONN_ONLY)
		return -EBUSY;

	apu->state = APU_FAULT;
	ret = regmap_clear_bits(apu->spm, SPM_CROSS_WAKE, SPM_APU_WAKE);
	if (!ret)
		ret = apu_check_spm(apu, true, false, false);
	if (ret)
		return ret;
	control = readl(apu->rpc + RPC_TOP_CON);
	if (control & RPC_SLEEP_REQ)
		return -EIO;
	writel(control | RPC_SLEEP_REQ, apu->rpc + RPC_TOP_CON);
	ret = apu_wait_power(apu, false);
	if (!ret)
		ret = apu_check_spm(apu, false, false, false);
	if (!ret)
		ret = regmap_set_bits(apu->spm, SPM_EXT_BUCK_ISO, SPM_APU_ISO);
	if (!ret)
		ret = apu_check_spm(apu, false, false, true);
	if (!ret)
		apu->state = APU_ISOLATED;
	return ret;
}

static int apu_check_voltage(struct mt6853_apu *apu, int target)
{
	u32 active, vvpu, vsram, vcore;
	int ret;

	if (regulator_is_enabled(apu->vvpu) != 1 || regulator_is_enabled(apu->vsram) != 1 ||
	    regulator_is_enabled(apu->core) != 1 ||
	    regulator_get_voltage(apu->vvpu) != target ||
	    regulator_get_voltage(apu->vsram) != APU_TRANSITION_UV ||
	    regulator_get_voltage(apu->core) != 725000)
		return -ERANGE;
	ret = regmap_read(apu->buck, MT6315_VBUCK3_DBG4, &active);
	if (!ret)
		ret = regmap_read(apu->buck, MT6315_VBUCK3_DBG0, &vvpu);
	if (!ret)
		ret = regmap_read(apu->pmic, MT6359P_DA_VSRAM_OTHERS_VOSEL_ADDR, &vsram);
	if (!ret)
		ret = regmap_read(apu->pmic, MT6359_DA_VCORE_VOSEL_ADDR, &vcore);
	if (ret)
		return ret;
	if (!(active & BIT(0)) || vvpu * 6250 != (u32)target ||
	    500000 + ((vsram >> 8) & 0x7f) * 6250 != APU_TRANSITION_UV ||
	    506250 + (vcore & 0x7f) * 6250 != 725000)
		return -ERANGE;
	return 0;
}

static int apu_vote(struct mt6853_apu *apu, int target)
{
	int ret;

	ret = apu_check_spm(apu, false, false, true);
	if (ret)
		return ret;
	ret = regulator_set_voltage(apu->vvpu, target, target);
	usleep_range(100, 150);
	return ret ?: apu_check_voltage(apu, target);
}

static int apu_check_clocks(struct mt6853_apu *apu)
{
	unsigned long rate = clk_get_rate(apu->clocks[1].clk);
	u32 dsp, ipu;
	int ret;

	if (clk_get_rate(apu->clocks[0].clk) != 208000000 ||
	    rate < 242660000 || rate > 242700000)
		return -ERANGE;
	ret = regmap_read(apu->top, TOP_DSP_CFG, &dsp);
	if (!ret)
		ret = regmap_read(apu->top, TOP_IPU_IF_CFG, &ipu);
	if (ret)
		return ret;
	if ((dsp & TOP_MUX_MASK) != 1 || ((ipu >> 8) & TOP_MUX_MASK) != 1)
		return -EIO;
	return 0;
}

static int apu_release(struct mt6853_apu *apu, int ret)
{
	int restore;

	if (apu->state == APU_ISOLATED) {
		restore = apu_vote(apu, apu->idle_uv);
		clk_bulk_disable_unprepare(ARRAY_SIZE(apu->clocks), apu->clocks);
		clk_rate_exclusive_put(apu->clocks[1].clk);
		clk_rate_exclusive_put(apu->clocks[0].clk);
		if (!restore)
			return ret;
		apu->state = APU_FAULT;
		ret = restore;
	}
	dev_err(apu->dev, "APU transition failed (%d); further requests blocked\n", ret);
	return ret;
}

static int apu_power_on(struct generic_pm_domain *domain)
{
	struct mt6853_apu *apu = container_of(domain, struct mt6853_apu, domain);
	int ret;

	if (apu->state != APU_ISOLATED)
		return -EIO;
	ret = apu_check_spm(apu, false, false, true);
	if (ret)
		return ret;
	apu->idle_uv = regulator_get_voltage(apu->vvpu);
	if (apu->idle_uv != 775000 && apu->idle_uv != APU_TRANSITION_UV)
		return -ERANGE;
	ret = apu_check_voltage(apu, apu->idle_uv);
	if (ret)
		return ret;

	ret = clk_rate_exclusive_get(apu->clocks[0].clk);
	if (ret)
		return ret;
	ret = clk_rate_exclusive_get(apu->clocks[1].clk);
	if (ret)
		goto put_ipu;
	ret = clk_bulk_prepare_enable(ARRAY_SIZE(apu->clocks), apu->clocks);
	if (ret)
		goto put_dsp;
	ret = apu_check_clocks(apu);
	if (ret) {
		clk_bulk_disable_unprepare(ARRAY_SIZE(apu->clocks), apu->clocks);
		goto put_dsp;
	}
	ret = apu_vote(apu, APU_TRANSITION_UV);
	if (!ret)
		ret = apu_wake(apu);
	if (ret)
		return apu_release(apu, ret);
	return 0;

put_dsp:
	clk_rate_exclusive_put(apu->clocks[1].clk);
put_ipu:
	clk_rate_exclusive_put(apu->clocks[0].clk);
	return ret;
}

static int apu_power_off(struct generic_pm_domain *domain)
{
	struct mt6853_apu *apu = container_of(domain, struct mt6853_apu, domain);
	int ret;

	if (apu->state != APU_ACTIVE)
		return -EIO;
	ret = apu_sleep(apu);
	if (ret && apu->state == APU_ACTIVE)
		return ret;
	return apu_release(apu, ret);
}

static int apu_start(struct device *dev)
{
	struct generic_pm_domain *domain = pd_to_genpd(dev->pm_domain);
	struct mt6853_apu *apu = container_of(domain, struct mt6853_apu, domain);

	guard(mutex)(&apu->vpu_lock);
	if (apu->state != APU_ACTIVE)
		return -EIO;
	return apu_check_spm(apu, true, true, false);
}

static int vpu_check_clocks(struct mt6853_apu *apu)
{
	u32 cfg;
	int ret;

	for (unsigned int index = 0; index < ARRAY_SIZE(apu->vpu_clocks); index++) {
		unsigned long rate = clk_get_rate(apu->vpu_clocks[index].clk);

		if (rate != (index == 2 ? 728000000 : 273000000))
			return -ERANGE;
	}
	ret = regmap_read(apu->top, TOP_DSP_CFG, &cfg);
	if (ret)
		return ret;
	if (((cfg >> 8) & 0x8f) != 2 || ((cfg >> 16) & 0x8f) != 2)
		return -ERANGE;
	return 0;
}

static void vpu_put_clocks(struct mt6853_apu *apu)
{
	struct clk_bulk_data *clocks = apu->vpu_clocks;

	clk_bulk_disable_unprepare(ARRAY_SIZE(apu->vpu_clocks), clocks);
	clk_rate_exclusive_put(clocks[4].clk);
	clk_rate_exclusive_put(clocks[3].clk);
}

static int vpu_get_clocks(struct mt6853_apu *apu)
{
	struct clk_bulk_data *clocks = apu->vpu_clocks;
	int ret;

	ret = clk_rate_exclusive_get(clocks[3].clk);
	if (ret)
		return ret;
	ret = clk_rate_exclusive_get(clocks[4].clk);
	if (ret)
		goto put_first;
	ret = clk_bulk_prepare_enable(ARRAY_SIZE(apu->vpu_clocks), clocks);
	if (ret) {
		clk_rate_exclusive_put(clocks[4].clk);
		goto put_first;
	}
	ret = vpu_check_clocks(apu);
	if (ret)
		vpu_put_clocks(apu);
	return ret;

put_first:
	clk_rate_exclusive_put(clocks[3].clk);
	return ret;
}

static int vpu_wait_rpc(struct mt6853_apu *apu, u32 before, u32 after)
{
	unsigned int poll;

	for (poll = 0; poll < APU_TIMEOUT_US / 10; poll++) {
		u32 ctrl, ready;
		int ret;

		usleep_range(10, 20);
		ret = apu_check_spm(apu, true, true, false);
		if (ret)
			return ret;
		ctrl = readl(apu->rpc + RPC_TOP_CON);
		ready = readl(apu->rpc + RPC_INTF_PWR_RDY);
		if ((ctrl & RPC_SLEEP_REQ) || (ready != before && ready != after))
			return -EIO;
		if (!(ctrl & RPC_FIFO_BUSY) && ready == after)
			return 0;
	}
	return -ETIMEDOUT;
}

static int vpu_switch(struct mt6853_vpu *vpu, bool on)
{
	struct mt6853_apu *apu = vpu->apu;
	unsigned int rpc_id = vpu->rpc_id;
	u32 before, after, select;
	int ret;

	if (apu->state != APU_ACTIVE || (rpc_id != 2 && rpc_id != 3))
		return -EIO;
	if (on ? apu->active_rpc != 0 : apu->active_rpc != rpc_id)
		return -EBUSY;
	ret = apu_check_spm(apu, true, true, false);
	if (!ret)
		ret = apu_check_voltage(apu, APU_TRANSITION_UV);
	if (!ret)
		ret = apu_check_clocks(apu);
	if (ret)
		goto fault;
	if (on) {
		ret = vpu_get_clocks(apu);
		if (ret)
			return ret;
	} else {
		ret = vpu_check_clocks(apu);
		if (ret)
			goto fault;
	}
	before = RPC_CONN_ONLY | (on ? 0 : BIT(rpc_id));
	after = RPC_CONN_ONLY | (on ? BIT(rpc_id) : 0);
	ret = vpu_wait_rpc(apu, before, before);
	if (ret)
		goto fault;
	select = readl(apu->rpc + RPC_TOP_SEL);
	if (select == U32_MAX ||
	    (select & RPC_IRQ_MASK_BYPASS_WFI) != RPC_IRQ_MASK_BYPASS_WFI ||
	    readl(apu->rpc + RPC_SW_TYPE_VPU0) != 7 ||
	    readl(apu->rpc + RPC_SW_TYPE_VPU1) != 7) {
		ret = -EIO;
		goto fault;
	}

	writel(rpc_id | (on ? RPC_SWITCH_ON : 0), apu->rpc + RPC_SW_FIFO_WE);
	ret = vpu_wait_rpc(apu, before, after);
	if (ret)
		goto fault;
	apu->active_rpc = on ? rpc_id : 0;
	if (!on)
		vpu_put_clocks(apu);
	return 0;

fault:
	apu->state = APU_FAULT;
	dev_err(apu->dev, "RPC %u transition to %u failed (%d); requests blocked\n",
		rpc_id, on, ret);
	return ret;
}

static int vpu_power_on(struct generic_pm_domain *domain)
{
	struct mt6853_vpu *vpu = container_of(domain, struct mt6853_vpu, domain);

	guard(mutex)(&vpu->apu->vpu_lock);
	return vpu_switch(vpu, true);
}

static int vpu_power_off(struct generic_pm_domain *domain)
{
	struct mt6853_vpu *vpu = container_of(domain, struct mt6853_vpu, domain);

	guard(mutex)(&vpu->apu->vpu_lock);
	return vpu_switch(vpu, false);
}

static int apu_get_supplies(struct mt6853_apu *apu)
{
	struct device *dev = apu->dev;
	struct device_node *node;
	unsigned int reg, mask, chip;
	int ret;

	apu->vvpu = devm_regulator_get_optional(dev, "vvpu");
	if (IS_ERR(apu->vvpu))
		return PTR_ERR(apu->vvpu);
	apu->vsram = devm_regulator_get_optional(dev, "vsram");
	if (IS_ERR(apu->vsram))
		return PTR_ERR(apu->vsram);
	apu->core = devm_regulator_get_optional(dev, "vcore");
	if (IS_ERR(apu->core))
		return PTR_ERR(apu->core);
	apu->buck = regulator_get_regmap(apu->vvpu);
	apu->pmic = regulator_get_regmap(apu->core);
	if (IS_ERR_OR_NULL(apu->buck) || IS_ERR_OR_NULL(apu->pmic) ||
	    apu->pmic != regulator_get_regmap(apu->vsram))
		return -ENODEV;
	node = dev_of_node(regmap_get_device(apu->buck));
	if (!node || !of_device_is_compatible(node, "mediatek,mt6315-regulator") ||
	    of_property_read_u32(node, "reg", &reg) || reg != 3)
		return -ENODEV;
	ret = regulator_get_hardware_vsel_register(apu->vvpu, &reg, &mask);
	if (ret || reg != MT6315_BUCK_TOP_ELR4 || mask != 0xff)
		return -ENODEV;
	ret = regmap_read(apu->pmic, MT6359P_HWCID, &chip);
	if (ret || chip < MT6359P_CHIP_VER || (chip >> 8) != 0x59)
		return -ENODEV;
	return 0;
}

static int apu_register_domains(struct mt6853_apu *apu)
{
	static const char * const names[] = { "apu-vpu0", "apu-vpu1" };
	unsigned int index;
	int ret;

	apu->domains[MT6853_APU_DOMAIN_CONN] = &apu->domain;
	for (index = 0; index < ARRAY_SIZE(apu->vpu); index++) {
		struct mt6853_vpu *vpu = &apu->vpu[index];

		vpu->apu = apu;
		vpu->rpc_id = index + 2;
		vpu->domain.name = names[index];
		vpu->domain.power_on = vpu_power_on;
		vpu->domain.power_off = vpu_power_off;
		ret = pm_genpd_init(&vpu->domain, NULL, true);
		if (ret)
			goto remove;
		ret = pm_genpd_add_subdomain(&apu->domain, &vpu->domain);
		if (ret) {
			pm_genpd_remove(&vpu->domain);
			goto remove;
		}
		apu->domains[MT6853_APU_DOMAIN_VPU0 + index] = &vpu->domain;
	}
	apu->provider.domains = apu->domains;
	apu->provider.num_domains = ARRAY_SIZE(apu->domains);
	ret = of_genpd_add_provider_onecell(apu->dev->of_node, &apu->provider);
	if (!ret)
		return 0;
remove:
	while (index) {
		struct generic_pm_domain *child = &apu->vpu[--index].domain;

		pm_genpd_remove_subdomain(&apu->domain, child);
		pm_genpd_remove(child);
	}
	return ret;
}

static int mt6853_apu_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mt6853_apu *apu;
	u32 cells;
	int ret;

	apu = devm_kzalloc(dev, sizeof(*apu), GFP_KERNEL);
	if (!apu)
		return -ENOMEM;
	apu->dev = dev;
	apu->spm = syscon_regmap_lookup_by_phandle(dev->of_node, "mediatek,spm");
	if (IS_ERR(apu->spm))
		return dev_err_probe(dev, PTR_ERR(apu->spm), "cannot get SPM\n");
	apu->top = syscon_regmap_lookup_by_phandle(dev->of_node, "clocks");
	if (IS_ERR(apu->top))
		return dev_err_probe(dev, PTR_ERR(apu->top), "cannot get TOPCKGEN\n");
	ret = apu_check_spm(apu, false, false, true);
	if (ret)
		return dev_err_probe(dev, ret, "APU not isolated at probe\n");
	ret = apu_get_supplies(apu);
	if (ret)
		return dev_err_probe(dev, ret, "cannot verify APU supplies\n");
	apu->clocks[0].id = "ipu-if";
	apu->clocks[1].id = "dsp";
	ret = devm_clk_bulk_get(dev, ARRAY_SIZE(apu->clocks), apu->clocks);
	if (ret)
		return dev_err_probe(dev, ret, "cannot get interface clocks\n");
	if (of_property_read_u32(dev->of_node, "#power-domain-cells", &cells) || cells > 1)
		return -EINVAL;
	mutex_init(&apu->vpu_lock);
	if (cells) {
		apu->vpu_clocks[0].id = "dsp1";
		apu->vpu_clocks[1].id = "dsp2";
		apu->vpu_clocks[2].id = "npupll";
		apu->vpu_clocks[3].id = "dsp1-npupll";
		apu->vpu_clocks[4].id = "dsp2-npupll";
		ret = devm_clk_bulk_get(dev, ARRAY_SIZE(apu->vpu_clocks), apu->vpu_clocks);
		if (ret)
			return dev_err_probe(dev, ret, "cannot get VPU clocks\n");
	}

	apu->rpc = devm_platform_ioremap_resource_byname(pdev, "rpc");
	if (IS_ERR(apu->rpc))
		return PTR_ERR(apu->rpc);
	apu->vcore = devm_platform_ioremap_resource_byname(pdev, "vcore");
	if (IS_ERR(apu->vcore))
		return PTR_ERR(apu->vcore);
	apu->conn = devm_platform_ioremap_resource_byname(pdev, "conn");
	if (IS_ERR(apu->conn))
		return PTR_ERR(apu->conn);

	apu->domain.name = "apu-conn";
	apu->domain.power_on = apu_power_on;
	apu->domain.power_off = apu_power_off;
	apu->domain.dev_ops.start = apu_start;
	ret = pm_genpd_init(&apu->domain, NULL, true);
	if (ret)
		return ret;
	if (cells)
		ret = apu_register_domains(apu);
	else
		ret = of_genpd_add_provider_simple(dev->of_node, &apu->domain);
	if (ret)
		pm_genpd_remove(&apu->domain);
	return ret;
}

static const struct of_device_id mt6853_apu_match[] = {
	{ .compatible = "mediatek,mt6853-apu-power" },
	{}
};

static struct platform_driver mt6853_apu_driver = {
	.probe = mt6853_apu_probe,
	.driver = {
		.name = "mt6853-apu-power",
		.of_match_table = mt6853_apu_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(mt6853_apu_driver);
