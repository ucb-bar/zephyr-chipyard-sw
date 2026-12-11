/*
 * System timer for Zephyr in S-mode on the SpacemiT K3 application cores.
 * SPDX-License-Identifier: Apache-2.0
 *
 * Counter: the time CSR (24 MHz SoC counter on the K3; the RT24s read the same
 * counter as mtime). Deadline: SBI TIME set_timer (default) or a direct Sstc
 * stimecmp write (CONFIG_K3AP_TIMER_SSTC). Structure follows Zephyr's
 * drivers/timer/riscv_supervisor_timer.c (COMPARE_ORDERED backend of
 * system_timer_generic.h); the difference is the optional Sstc path and no
 * dependency on a riscv,machine-timer DT node.
 *
 * Note: the counter does not start at 0 (it has run since power-on), and
 * kernel ticks count from its value at init. Absolute timeouts must be built
 * from k_uptime_ticks(), not from raw k_cycle_get_64() values (C454; the
 * xs_os.h used by the samples carries that fix).
 */
#include <zephyr/init.h>
#include <zephyr/drivers/timer/system_timer.h>
#include <zephyr/sys/clock.h>
#include <zephyr/spinlock.h>
#include <zephyr/irq.h>
#include <zephyr/arch/riscv/csr.h>
#include <k3ap.h>

#define CSR_STIMECMP 0x14d

#if defined(CONFIG_TEST)
const int32_t z_sys_timer_irq_for_test = IRQ_S_TIMER;
#endif

static inline void k3ap_set_deadline(uint64_t deadline)
{
#ifdef CONFIG_K3AP_TIMER_SSTC
	csr_write(CSR_STIMECMP, deadline);
#else
	(void)k3ap_sbi_call(K3AP_SBI_EXT_TIME, 0, (unsigned long)deadline, 0, 0);
#endif
}

#define TIMER_CORE_BACKEND_COMPARE_ORDERED
#define TIMER_CORE_COUNTER_WIDTH 64

static inline uint64_t timer_driver_cycle_get(void)
{
	return csr_read(time);
}

static inline void timer_driver_set_compare(uint64_t cycles)
{
	k3ap_set_deadline(cycles);
}

#include "system_timer_generic.h"

static void timer_isr(const void *arg)
{
	ARG_UNUSED(arg);
	/* STIP is level: an infinite deadline clears it (SBI spec for
	 * set_timer; for Sstc, STIP = time >= stimecmp). */
	k3ap_set_deadline(UINT64_MAX);
	timer_core_announce();
}

static int sys_clock_driver_init(void)
{
	IRQ_CONNECT(IRQ_S_TIMER, 0, timer_isr, NULL, 0);
	timer_core_init();
	irq_enable(IRQ_S_TIMER);
	return 0;
}

#ifdef CONFIG_SMP
void smp_timer_init(void)
{
	timer_core_smp_prime();
	irq_enable(IRQ_S_TIMER);
}
#endif

SYS_INIT(sys_clock_driver_init, PRE_KERNEL_2, CONFIG_SYSTEM_CLOCK_INIT_PRIORITY);
