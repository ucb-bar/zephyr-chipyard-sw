/*
 * Boot-stage RAM log, Zephyr side (format: include/zap_ramlog.h). The EFI loader reserves and
 * opens the log and says so in the boot-info page (ZAP_BI_LOG_OK); Zephyr then appends:
 *   EARLY_C (soc_prep_hook, MMU off; soc.c), GIC_UP, CONSOLE, KERNEL_UP, CPU_ONLINE per CPU,
 *   MAIN, TEST values, RESULT, FATAL (+PC), WATCHDOG, RESET_REQ / RESET_FAIL.
 * A fatal error, a watchdog expiry and (by default) the end of a sample all end in a warm reset
 * (PSCI SYSTEM_RESET2, else SYSTEM_RESET), so a blind run returns to Linux with the log intact.
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include <zephyr/kernel.h>
#include <zephyr/init.h>
#include <zephyr/fatal.h>
#include <zephyr/sys/reboot.h>
#include <zephyr/drivers/pm_cpu_ops.h>
#include <zephyr/platform/hooks.h>
#include <zephyr/sys/printk.h>
#include "zap_bootinfo.h"
#include "zap_log.h"
#include "zap_mcu_hb.h"

#define LOG_NODE DT_NODELABEL(zap_ramlog)
#define BI_NODE DT_NODELABEL(zap_bootinfo)
#define GIC_NODE DT_NODELABEL(gic)

static volatile struct zap_rl_hdr *lg;
static atomic_t finished;

FUNC_NORETURN void arch_system_halt(unsigned int reason);

static inline uint64_t rd_mpidr(void)
{
	uint64_t v;

	__asm__ volatile("mrs %0, mpidr_el1" : "=r"(v));
	return v;
}

void zap_log(uint16_t stage, uint64_t arg)
{
	if (lg != NULL) {
		zap_rl_put_mt(lg, stage, (uint8_t)arch_curr_cpu()->id, arg);
	}
	zap_mcu_on_log(stage, arg);
}

void zap_log_val(uint16_t id, uint64_t value)
{
	zap_log(ZAP_RL_TEST, ((uint64_t)id << 48) | (value & 0xffffffffffffULL));
}

static FUNC_NORETURN void zap_reset(void)
{
	int ret;

	zap_log(ZAP_RL_RESET_REQ, 1);
	ret = pm_system_reset(SYS_WARM_RESET);
	zap_log(ZAP_RL_RESET_FAIL, (uint64_t)(int64_t)ret);
	zap_log(ZAP_RL_RESET_REQ, 2);
	ret = pm_system_reset(SYS_COLD_RESET);
	zap_log(ZAP_RL_RESET_FAIL, (uint64_t)(int64_t)ret);
	for (;;) {
		__asm__ volatile("wfi");
	}
}

void zap_finish(int app, bool pass)
{
	zap_log(ZAP_RL_RESULT, ((uint64_t)app << 32) | (pass ? 1 : 0));
	atomic_set(&finished, 1);
	if (IS_ENABLED(CONFIG_ZAP_RESET_WHEN_DONE)) {
		printk("[zap] result logged; warm reset in %d s\n", CONFIG_ZAP_RESET_DELAY_S);
		k_sleep(K_SECONDS(CONFIG_ZAP_RESET_DELAY_S));
		zap_reset();
	}
}

void k_sys_fatal_error_handler(unsigned int reason, const struct arch_esf *esf)
{
	uint64_t esr;

	__asm__ volatile("mrs %0, esr_el1" : "=r"(esr));
	zap_log(ZAP_RL_Z_FATAL, ((uint64_t)reason << 32) | (esr & 0xffffffffu));
	zap_log(ZAP_RL_Z_FATAL_PC, esf != NULL ? esf->elr : 0);
	if (IS_ENABLED(CONFIG_ZAP_RESET_ON_FATAL)) {
		printk("[zap] fatal error %u logged; warm reset in 3 s\n", reason);
		k_busy_wait(3000000);
		zap_reset();
	}
	arch_system_halt(reason);
}

void soc_per_core_init_hook(void)
{
	zap_log(ZAP_RL_Z_CPU_ONLINE, rd_mpidr());
}

/* first PRE_KERNEL_1 step: adopt the log the loader opened (MMU on, region mapped flat) */
static int zap_ramlog_init(void)
{
	const volatile struct zap_bootinfo *bi =
		(const volatile struct zap_bootinfo *)DT_REG_ADDR(BI_NODE);

	if (bi->magic == ZAP_BOOTINFO_MAGIC && (bi->flags & ZAP_BI_LOG_OK) &&
	    bi->log_base == DT_REG_ADDR(LOG_NODE)) {
		volatile struct zap_rl_hdr *h = (volatile struct zap_rl_hdr *)DT_REG_ADDR(LOG_NODE);

		if (h->magic == ZAP_RL_MAGIC && h->boot == bi->log_boot) {
			lg = h;
		}
	}
	return 0;
}

static int zap_ramlog_gic_up(void)
{
	zap_log(ZAP_RL_Z_GIC_UP, sys_read32(DT_REG_ADDR_BY_IDX(GIC_NODE, 0) + 0x4)); /* GICD_TYPER */
	return 0;
}

static int zap_ramlog_kernel_up(void)
{
	zap_log(ZAP_RL_Z_KERNEL_UP, sys_clock_hw_cycles_per_sec());
	zap_log(ZAP_RL_Z_CPU_ONLINE, rd_mpidr());
	if (lg == NULL) {
		printk("[zap] RAM log: off (no log opened by the loader)\n");
	} else {
		printk("[zap] RAM log at 0x%llx, run %u\n", (unsigned long long)DT_REG_ADDR(LOG_NODE),
		       lg->boot);
	}
	return 0;
}

#if CONFIG_ZAP_WATCHDOG_S > 0
static void zap_watchdog(void *a, void *b, void *c)
{
	k_sleep(K_SECONDS(CONFIG_ZAP_WATCHDOG_S));
	if (!atomic_get(&finished)) {
		zap_log(ZAP_RL_Z_WATCHDOG, CONFIG_ZAP_WATCHDOG_S);
		printk("[zap] watchdog: no result after %d s; warm reset\n", CONFIG_ZAP_WATCHDOG_S);
		zap_reset();
	}
}
K_THREAD_DEFINE(zap_wd, 2048, zap_watchdog, NULL, NULL, NULL, K_PRIO_COOP(0), 0, 0);
#endif

SYS_INIT(zap_ramlog_init, PRE_KERNEL_1, 0);
SYS_INIT(zap_ramlog_gic_up, PRE_KERNEL_1, UTIL_INC(CONFIG_INTC_INIT_PRIORITY));
SYS_INIT(zap_ramlog_kernel_up, POST_KERNEL, 98);
