/*
 * Hello from every application core: each CPU (A78C and A55 clusters) prints its MPIDR, MIDR
 * and core kind in its own colour, then the main thread prints a summary.
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>
#include "zap_console.h"
#include "zap_log.h"

#define NCPU CONFIG_MP_MAX_NUM_CPUS
#define STACK 4096

K_THREAD_STACK_ARRAY_DEFINE(stacks, NCPU, STACK);
static struct k_thread threads[NCPU];
static atomic_t seen;

static inline uint64_t rd_mpidr(void)
{
	uint64_t v;

	__asm__ volatile("mrs %0, mpidr_el1" : "=r"(v));
	return v;
}

static inline uint64_t rd_midr(void)
{
	uint64_t v;

	__asm__ volatile("mrs %0, midr_el1" : "=r"(v));
	return v;
}

static const char *core_kind(uint64_t midr)
{
	switch ((midr >> 4) & 0xfff) {
	case 0xd4b: return "Cortex-A78C";
	case 0xd41: return "Cortex-A78";
	case 0xd05: return "Cortex-A55";
	case 0xd0b: return "Cortex-A76";
	default: return "other";
	}
}

static void hello(void *a, void *b, void *c)
{
	int want = (int)(uintptr_t)a;
	int cpu = arch_curr_cpu()->id;
	uint64_t midr = rd_midr();

	printk("hello from cpu %d (want %d): MPIDR 0x%06llx MIDR 0x%08llx %s r%llup%llu\n", cpu, want,
	       (unsigned long long)(rd_mpidr() & 0xffffff), (unsigned long long)midr, core_kind(midr),
	       (unsigned long long)((midr >> 20) & 0xf), (unsigned long long)(midr & 0xf));
	atomic_or(&seen, BIT(cpu));
}

int main(void)
{
	zap_log(ZAP_RL_Z_MAIN, ZAP_APP_HELLO);
#ifdef ZAP_TEST_FAULT
	/* test build only (-DZAP_TEST_FAULT=1): data abort to exercise the fatal-error path */
	printk("hello_all: ZAP_TEST_FAULT, writing to address 0x8\n");
	*(volatile uint32_t *)0x8 = 1;
#endif
	printk("hello_all: %d CPUs configured, cntfrq %u Hz\n", NCPU, sys_clock_hw_cycles_per_sec());
	for (int i = 0; i < NCPU; i++) {
		k_thread_create(&threads[i], stacks[i], STACK, hello, (void *)(uintptr_t)i, NULL, NULL,
				K_PRIO_PREEMPT(1), 0, K_FOREVER);
		k_thread_cpu_pin(&threads[i], i);
		k_thread_start(&threads[i]);
	}
	for (int i = 0; i < NCPU; i++) {
		k_thread_join(&threads[i], K_SECONDS(5));
	}
	printk("hello_all: cpus seen mask 0x%02lx (%s)\n", (unsigned long)atomic_get(&seen),
	       atomic_get(&seen) == BIT_MASK(NCPU) ? "PASS" : "FAIL");
	zap_console_status(atomic_get(&seen) == BIT_MASK(NCPU) ? " hello_all: PASS, all CPUs"
							       : " hello_all: FAIL");
	zap_log_val(0x0100, (uint64_t)atomic_get(&seen));
	zap_finish(ZAP_APP_HELLO, atomic_get(&seen) == BIT_MASK(NCPU));
	return 0;
}
