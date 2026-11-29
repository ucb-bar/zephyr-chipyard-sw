/*
 * xs_periodic: XPU-RT's periodic release pattern (xs_os.h, Zephyr port) on
 * the K3 application harts, with release-lateness statistics.
 * SPDX-License-Identifier: Apache-2.0
 *
 * For every CPU in XS_CPU_MASK a cooperative thread pinned to that CPU runs
 * N_ITER periods of PERIOD_US, twice:
 *   phase "sleep": xs_os_sleep_until(next) only -> lateness = timer interrupt
 *                  + scheduler wake-up path (SBI set_timer, or Sstc with
 *                  CONFIG_K3AP_TIMER_SSTC);
 *   phase "spin":  xs_os_sleep_until(next - SPIN_US) then spin to `next`, as
 *                  the static walker does -> lateness of the spin exit.
 * Lateness = time-CSR value at release - planned release (24 MHz on the K3:
 * 41.7 ns per tick). Reported per CPU: min, mean, p50, p99, p99.9, max.
 * All loops run concurrently, so the numbers include cross-hart interference
 * (shared console excluded: nothing prints while loops run).
 */
#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>
#include <k3ap.h>
#include <xs_os.h>

#ifndef PERIOD_US
#define PERIOD_US 1000
#endif
#ifndef N_ITER
#define N_ITER 5000
#endif
#ifndef SPIN_US
#define SPIN_US 50
#endif
#ifndef XS_CPU_MASK
#define XS_CPU_MASK 0x0103 /* cpu 0, 1 (X100 cluster 0) and 8 (A100 cluster 2) */
#endif
#define NBIN 4096
#define STACK 4096
#define NCPU CONFIG_MP_MAX_NUM_CPUS

struct stats {
	uint64_t n, sum, max, min, over;
	uint32_t hist[NBIN];
};

static struct stats st[NCPU][2];
static K_THREAD_STACK_ARRAY_DEFINE(stacks, NCPU, STACK);
static struct k_thread th[NCPU];
static volatile uint64_t start_at;

static void st_add(struct stats *s, uint64_t v)
{
	s->n++;
	s->sum += v;
	s->max = v > s->max ? v : s->max;
	s->min = v < s->min ? v : s->min;
	if (v < NBIN) {
		s->hist[v]++;
	} else {
		s->over++;
	}
}

static uint64_t pct(const struct stats *s, uint32_t permille10)
{
	uint64_t want = (s->n * permille10 + 9999) / 10000, acc = 0;

	for (int i = 0; i < NBIN; i++) {
		acc += s->hist[i];
		if (acc >= want) {
			return i;
		}
	}
	return s->max;
}

static uint64_t ns(uint64_t t)
{
	return t * 1000000000ull / XPURT_TICKS_PER_SEC;
}

static void loop(void *p1, void *p2, void *p3)
{
	int cpu = (int)(uintptr_t)p1;
	const uint64_t period = (uint64_t)PERIOD_US * XPURT_TICKS_PER_SEC / 1000000u;
	const uint64_t spin = (uint64_t)SPIN_US * XPURT_TICKS_PER_SEC / 1000000u;
	int32_t x = 1 << 16, v = 0;

	xs_os_set_rt_prio(1);
	for (int ph = 0; ph < 2; ph++) {
		struct stats *s = &st[cpu][ph];
		uint64_t next = start_at + (uint64_t)ph * (N_ITER + 10) * period;

		s->min = UINT64_MAX;
		for (int i = 0; i < N_ITER; i++) {
			if (ph == 0) {
				xs_os_sleep_until(next);
			} else {
				xs_os_sleep_until(next - spin);
				while ((uint64_t)k_cycle_get_64() < next) {
				}
			}
			uint64_t t0 = k_cycle_get_64();
			/* body: PD step on a double integrator (Q16) */
			int32_t u = -(x * 4 + v * 2);

			v += u >> 6;
			x += v >> 6;
			st_add(s, t0 > next ? t0 - next : 0);
			next += period;
		}
	}
	if (x == 12345678) {
		printk("."); /* keep the body */
	}
}

int main(void)
{
	unsigned int n = arch_num_cpus();
	const uint64_t period = (uint64_t)PERIOD_US * XPURT_TICKS_PER_SEC / 1000000u;

	printk("\nk3ap xs_periodic on %s: os=%s period %d us, %d iters x 2 phases, spin %d us, "
	       "timer %s, ticks/s %llu, kernel tick %d Hz, cpu mask %#x\n",
	       CONFIG_BOARD_TARGET, XS_OS_NAME, PERIOD_US, N_ITER, SPIN_US,
	       IS_ENABLED(CONFIG_K3AP_TIMER_SSTC) ? "sstc" : "sbi",
	       (unsigned long long)XPURT_TICKS_PER_SEC, CONFIG_SYS_CLOCK_TICKS_PER_SEC,
	       XS_CPU_MASK);
	start_at = k_cycle_get_64() + 20 * period;
	for (unsigned int c = 0; c < n; c++) {
		if (!(XS_CPU_MASK & BIT(c))) {
			continue;
		}
		k_thread_create(&th[c], stacks[c], STACK, loop, (void *)(uintptr_t)c, NULL, NULL,
				K_PRIO_PREEMPT(1), 0, K_FOREVER);
#ifdef CONFIG_SCHED_CPU_MASK
		k_thread_cpu_pin(&th[c], c);
#endif
		k_thread_start(&th[c]);
	}
	for (unsigned int c = 0; c < n; c++) {
		if (XS_CPU_MASK & BIT(c)) {
			k_thread_join(&th[c], K_FOREVER);
		}
	}
	printk("lateness (ns): cpu phase  n  min  mean  p50  p99  p99.9  max  (>%d ticks: count)\n",
	       NBIN);
	for (unsigned int c = 0; c < n; c++) {
		if (!(XS_CPU_MASK & BIT(c))) {
			continue;
		}
		for (int ph = 0; ph < 2; ph++) {
			struct stats *s = &st[c][ph];

			printk("  cpu %2u %-5s %llu %llu %llu %llu %llu %llu %llu (%llu)\n", c,
			       ph ? "spin" : "sleep", (unsigned long long)s->n,
			       (unsigned long long)ns(s->min), (unsigned long long)ns(s->sum / s->n),
			       (unsigned long long)ns(pct(s, 5000)),
			       (unsigned long long)ns(pct(s, 9900)),
			       (unsigned long long)ns(pct(s, 9990)), (unsigned long long)ns(s->max),
			       (unsigned long long)s->over);
		}
	}
	printk("xs_periodic done\n");
	k3ap_test_exit(0);
	return 0;
}
