/*
 * Periodic control loop on the VENTUNO Q application cores, written against XPU-RT's portable OS
 * layer (xs_os.h, Zephyr port), as on the K3 RT24 (samples/k3_rt24/xs_periodic on branch
 * k3-rt24-target): absolute-deadline release with xs_os_sleep_until() for the coarse part and a
 * spin for the last SPIN_US, at a cooperative priority, one loop per measured CPU at once.
 * Reported per CPU: release lateness (actual - planned, counter ticks and ns: min / mean / p99 /
 * max and a histogram) and body time. The body is the K3 sample's PD step on a double
 * integrator. Live min/mean/max go to the HDMI status line.
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>
#include <xs_os.h>
#include "zap_console.h"
#include "zap_log.h"

#define SPIN_US 50
#define NCPU CONFIG_MP_MAX_NUM_CPUS
#define STACK 8192
#define NBIN 12

/* CPUs measured at the same time: A78C cpu2 (2.36 GHz), A78C cpu1, A55 cpu5 (Linux numbering) */
static const int meas_cpu[] = {2, 1, 5};
#define NMEAS ARRAY_SIZE(meas_cpu)

struct res {
	uint64_t n, sum, min, max, bmin, bmax;
	uint32_t hist[NBIN]; /* lateness bins in ns: <100, <200, <500, 1u, 2u, 5u, 10u, 20u, 50u,
			      * 100u, 1m, >=1m */
	uint64_t first_gap; /* first sleep_until target - now, to spot the C454 origin bug */
	int32_t x, v;
	int cpu;
};

static struct res res[NMEAS];
K_THREAD_STACK_ARRAY_DEFINE(stacks, NMEAS, STACK);
static struct k_thread th[NMEAS];
static const uint32_t edges_ns[NBIN - 1] = {100,    200,    500,     1000,   2000,  5000,
					     10000, 20000, 50000, 100000, 1000000};

static uint64_t to_ns(uint64_t t)
{
	return t * 1000000000ULL / XPURT_TICKS_PER_SEC;
}

static int bin(uint64_t ns)
{
	for (int i = 0; i < NBIN - 1; i++) {
		if (ns < edges_ns[i]) {
			return i;
		}
	}
	return NBIN - 1;
}

/* lateness samples of one CPU for the p99 (ticks, capped) */
static uint32_t lat[NMEAS][N_ITER];

static void loop(void *p1, void *p2, void *p3)
{
	int idx = (int)(uintptr_t)p1;
	struct res *r = &res[idx];
	const uint64_t period = (uint64_t)PERIOD_US * XPURT_TICKS_PER_SEC / 1000000U;
	const uint64_t spin = (uint64_t)SPIN_US * XPURT_TICKS_PER_SEC / 1000000U;
	int32_t x = 1 << 16, v = 0;

	r->min = r->bmin = UINT64_MAX;
	r->cpu = xs_os_cpu();
	xs_os_set_rt_prio(1);
	uint64_t next = k_cycle_get_64() + 10 * period;

	r->first_gap = next - spin - k_cycle_get_64();
	for (int i = 0; i < N_ITER; i++) {
		xs_os_sleep_until(next - spin);
		while (k_cycle_get_64() < next) {
		}
		uint64_t t0 = k_cycle_get_64();
		int32_t u = -(x * 4 + v * 2);

		v += u >> 6;
		x += v >> 6;
		uint64_t t1 = k_cycle_get_64();
		uint64_t l = t0 - next;

		r->n++;
		r->sum += l;
		r->min = MIN(r->min, l);
		r->max = MAX(r->max, l);
		r->bmin = MIN(r->bmin, t1 - t0);
		r->bmax = MAX(r->bmax, t1 - t0);
		r->hist[bin(to_ns(l))]++;
		lat[idx][i] = (uint32_t)MIN(l, UINT32_MAX);
		next += period;
	}
	r->x = x;
	r->v = v;
}

static uint32_t p99(uint32_t *a, int n)
{
	/* counting pass over a coarse histogram of the tick values, then exact selection */
	uint32_t want = (uint32_t)((uint64_t)n * 99 / 100), lo = 0, hi = UINT32_MAX;

	while (lo < hi) {
		uint32_t mid = lo + (hi - lo) / 2;
		uint32_t c = 0;

		for (int i = 0; i < n; i++) {
			c += a[i] <= mid;
		}
		if (c > want) {
			hi = mid;
		} else {
			lo = mid + 1;
		}
	}
	return lo;
}

int main(void)
{
	char st[128];

	zap_log(ZAP_RL_Z_MAIN, ZAP_APP_XS);
	printk("xs_periodic: os=%s board=%s period=%d us iters=%d spin=%d us ticks/s=%llu "
	       "(runtime %u)\n",
	       XS_OS_NAME, CONFIG_BOARD_TARGET, PERIOD_US, N_ITER, SPIN_US,
	       (unsigned long long)XPURT_TICKS_PER_SEC, sys_clock_hw_cycles_per_sec());
	if (sys_clock_hw_cycles_per_sec() != XPURT_TICKS_PER_SEC) {
		printk("xs_periodic: WARNING counter frequency differs from XPURT_TICKS_PER_SEC\n");
	}
	printk("xs_periodic: counter at start %llu ticks (%llu ms since counter reset), "
	       "uptime %lld ms\n",
	       (unsigned long long)k_cycle_get_64(),
	       (unsigned long long)(to_ns(k_cycle_get_64()) / 1000000ULL), k_uptime_get());
	for (int i = 0; i < (int)NMEAS; i++) {
		if (meas_cpu[i] >= NCPU) {
			continue;
		}
		k_thread_create(&th[i], stacks[i], STACK, loop, (void *)(uintptr_t)i, NULL, NULL,
				K_PRIO_PREEMPT(1), 0, K_FOREVER);
		k_thread_cpu_pin(&th[i], meas_cpu[i]);
		k_thread_start(&th[i]);
	}
	/* live status: every second */
	for (int s = 0; s < N_ITER / (1000000 / PERIOD_US) + 2; s++) {
		k_msleep(1000);
		int n = snprintk(st, sizeof(st), " xs_periodic t=%ds", s + 1);

		for (int i = 0; i < (int)NMEAS && n < (int)sizeof(st) - 40; i++) {
			struct res *r = &res[i];

			if (r->n) {
				n += snprintk(st + n, sizeof(st) - n, " | cpu%d max %lluns", r->cpu,
					      (unsigned long long)to_ns(r->max));
			}
		}
		zap_console_status(st);
	}
	int bad = 0, gross = 0;

	for (int i = 0; i < (int)NMEAS; i++) {
		k_thread_join(&th[i], K_SECONDS(120));
		struct res *r = &res[i];

		if (r->n == 0) {
			continue;
		}
		printk("cpu %d: n %llu first-gap %llu us | lateness ns min %llu mean %llu p99 %llu max "
		       "%llu | body ticks %llu..%llu | x=%d v=%d\n",
		       r->cpu, (unsigned long long)r->n, (unsigned long long)(to_ns(r->first_gap) / 1000),
		       (unsigned long long)to_ns(r->min), (unsigned long long)to_ns(r->sum / r->n),
		       (unsigned long long)to_ns(p99(lat[i], (int)r->n)),
		       (unsigned long long)to_ns(r->max), (unsigned long long)r->bmin,
		       (unsigned long long)r->bmax, r->x, r->v);
		printk("  hist <100 <200 <500 <1u <2u <5u <10u <20u <50u <100u <1m >=1m:");
		for (int b = 0; b < NBIN; b++) {
			printk(" %u", r->hist[b]);
		}
		printk("\n");
		zap_log_val(0x0400 + r->cpu, to_ns(r->max));
		zap_log_val(0x0410 + r->cpu, to_ns(p99(lat[i], (int)r->n)));
		zap_log_val(0x0420 + r->cpu, to_ns(r->sum / r->n));
		bad += to_ns(r->max) >= 1000000ULL;
		gross += to_ns(r->max) >= 100000000ULL;
	}
	/* C454: an unfixed xs_os_sleep_until oversleeps by the counter value at Zephyr start
	 * (seconds here); anything >= 100 ms is that, not scheduling noise
	 */
	printk("xs_periodic: sleep_until origin check %s\n", gross ? "FAIL (C454?)" : "ok");
	snprintk(st, sizeof(st), " xs_periodic: done, %s", bad ? "max lateness >= 1 ms (CHECK)" :
		 "max lateness < 1 ms on all measured CPUs");
	printk("%s\n", st);
	zap_console_status(st);
	zap_finish(ZAP_APP_XS, gross == 0);
	return 0;
}
