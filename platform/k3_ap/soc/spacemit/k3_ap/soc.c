/*
 * SpacemiT K3 application cores: SoC hooks.
 * SPDX-License-Identifier: Apache-2.0
 */
#include <zephyr/kernel.h>
#include <zephyr/arch/riscv/sbi.h>
#include <k3ap.h>

/* Power-off and reboot through SBI SRST (OpenSBI on the K3 advertises SRST;
 * Linux's journal: "SBI SRST extension detected"). */
void z_sys_poweroff(void)
{
	(void)k3ap_sbi_call(SBI_EXT_SRST, SBI_FUNC_SYSTEM_RESET, SBI_SRST_RESET_TYPE_SHUTDOWN,
			    SBI_SRST_RESET_REASON_NONE, 0);
	for (;;) {
		__asm__ volatile("wfi");
	}
}

void sys_arch_reboot(int type)
{
	ARG_UNUSED(type);
	(void)k3ap_sbi_call(SBI_EXT_SRST, SBI_FUNC_SYSTEM_RESET, SBI_SRST_RESET_TYPE_COLD_REBOOT,
			    SBI_SRST_RESET_REASON_NONE, 0);
}
