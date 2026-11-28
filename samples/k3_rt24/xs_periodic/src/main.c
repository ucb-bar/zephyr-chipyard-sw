/*
 * A periodic control task on RT24 #1 written against XPU-RT's portable OS
 * layer (xs_os.h, Zephyr port): absolute-deadline release with
 * xs_os_sleep_until() for the coarse part and a spin for the last stretch, as
 * the static walker does, at a cooperative real-time priority.
 * SPDX-License-Identifier: Apache-2.0
 *
 * The task body is a fixed-gain PD step on a simulated double integrator,
 * standing in for an inner control loop. Reported: release lateness
 * (actual - planned release, timer ticks and ns) and body time.
 */
#include <zephyr/kernel.h>
#include <xs_os.h>

#ifndef PERIOD_US
#define PERIOD_US 1000
#endif
#ifndef N_ITER
#define N_ITER 2000
#endif
#define SPIN_US 50 /* wake this early, then spin to the release instant */

struct stats {
	uint64_t n, sum, max, min;
};

static void st_add(struct stats *s, uint64_t v)
{
	s->n++;
	s->sum += v;
	s->max = v > s->max ? v : s->max;
	s->min = v < s->min ? v : s->min;
}

static uint64_t to_ns(uint64_t ticks)
{
	return ticks * 1000000000ull / XPURT_TICKS_PER_SEC;
}

int main(void)
{
	const uint64_t period = (uint64_t)PERIOD_US * XPURT_TICKS_PER_SEC / 1000000u;
	const uint64_t spin = (uint64_t)SPIN_US * XPURT_TICKS_PER_SEC / 1000000u;
	struct stats late = {.min = UINT64_MAX}, body = {.min = UINT64_MAX};
	int32_t x = 1 << 16, v = 0; /* Q16 position/velocity */
	uint64_t next;

	printk("xs_periodic: os=%s board=%s period=%d us iters=%d ticks/s=%llu cpu=%d\n",
	       XS_OS_NAME, CONFIG_BOARD_TARGET, PERIOD_US, N_ITER,
	       (unsigned long long)XPURT_TICKS_PER_SEC, xs_os_cpu());
	xs_os_set_rt_prio(1);
	next = k_cycle_get_64() + period;

	for (int i = 0; i < N_ITER; i++) {
		xs_os_sleep_until(next - spin);
		while (k_cycle_get_64() < next) {
		}
		uint64_t t0 = k_cycle_get_64();

		/* body: u = -kp x - kd v; v += u dt; x += v dt (dt = 1/64, Q16) */
		int32_t u = -(x * 4 + v * 2);

		v += u >> 6;
		x += v >> 6;

		uint64_t t1 = k_cycle_get_64();

		st_add(&late, t0 - next);
		st_add(&body, t1 - t0);
		next += period;
	}

	printk("xs_periodic: lateness ticks min %llu mean %llu max %llu (max %llu ns)\n",
	       (unsigned long long)late.min, (unsigned long long)(late.sum / late.n),
	       (unsigned long long)late.max, (unsigned long long)to_ns(late.max));
	printk("xs_periodic: body ticks min %llu max %llu; state x=%d v=%d\n",
	       (unsigned long long)body.min, (unsigned long long)body.max, x, v);
	printk("xs_periodic done\n");
	return 0;
}
