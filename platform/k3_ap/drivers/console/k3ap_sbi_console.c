/*
 * Console through the SBI debug console extension (DBCN, SBI 2.0), with the
 * legacy console_putchar (EID 0x01) as fallback.
 * SPDX-License-Identifier: Apache-2.0
 */
#include <zephyr/kernel.h>
#include <zephyr/init.h>
#include <zephyr/sys/printk-hooks.h>
#include <zephyr/sys/libc-hooks.h>
#include <k3ap.h>

static bool use_dbcn;

static int k3ap_sbi_putc(int c)
{
	if (use_dbcn) {
		(void)k3ap_sbi_call(K3AP_SBI_EXT_DBCN, 2, (unsigned long)(uint8_t)c, 0, 0);
	} else {
		(void)k3ap_sbi_call(0x01, 0, (unsigned long)(uint8_t)c, 0, 0);
	}
	return c;
}

static int k3ap_sbi_console_init(void)
{
	use_dbcn = k3ap_sbi_probe(K3AP_SBI_EXT_DBCN) > 0;
#ifdef CONFIG_STDOUT_CONSOLE
	__stdout_hook_install(k3ap_sbi_putc);
#endif
#ifdef CONFIG_PRINTK
	__printk_hook_install(k3ap_sbi_putc);
#endif
	return 0;
}

SYS_INIT(k3ap_sbi_console_init, PRE_KERNEL_1, CONFIG_CONSOLE_INIT_PRIORITY);
