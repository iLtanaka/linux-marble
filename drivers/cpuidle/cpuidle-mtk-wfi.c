// SPDX-License-Identifier: GPL-2.0-only
/*
 * WFI-only CPU idle for MediaTek SoCs whose firmware rejects PSCI
 * CPU_SUSPEND until MediaTek's LPM and MCUPM side is up, which the kernel
 * does not drive yet.
 *
 * Without a cpuidle driver, suspend-to-idle waits in plain WFI with the
 * tick running and timekeeping going on. The second state below is WFI
 * too, but it has ->enter_s2idle and a residency no idle period reaches:
 * the governor never picks it, and suspend-to-idle enters it through the
 * cpuidle core, which freezes the tick and timekeeping around it.
 */

#include <linux/cpu.h>
#include <linux/cpuidle.h>
#include <linux/init.h>
#include <linux/of.h>
#include <asm/cpuidle.h>

static __cpuidle int mtk_wfi_enter(struct cpuidle_device *dev,
				   struct cpuidle_driver *drv, int index)
{
	cpu_do_idle();
	return index;
}

static struct cpuidle_driver mtk_wfi_idle_driver = {
	.name = "mtk_wfi_idle",
	.owner = THIS_MODULE,
	.states = {
		{
			.enter = mtk_wfi_enter,
			.exit_latency = 1,
			.target_residency = 1,
			.name = "WFI",
			.desc = "ARM WFI",
		},
		{
			.enter = mtk_wfi_enter,
			.enter_s2idle = mtk_wfi_enter,
			.exit_latency = 1,
			.target_residency = UINT_MAX,
			.name = "s2idle",
			.desc = "ARM WFI, suspend-to-idle only",
		},
	},
	.state_count = 2,
};

static const char * const mtk_wfi_idle_machines[] __initconst = {
	"mediatek,mt6897",
	NULL
};

static int __init mtk_wfi_idle_init(void)
{
	if (!of_machine_compatible_match(mtk_wfi_idle_machines))
		return 0;

	return cpuidle_register(&mtk_wfi_idle_driver, NULL);
}
device_initcall(mtk_wfi_idle_init);
