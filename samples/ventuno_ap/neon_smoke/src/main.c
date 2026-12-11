/*
 * NEON smoke test: the ModelBlaster int8 SDOT GEMM micro-kernels (8 x 12 tile, K = 1024) on every
 * application core. Each core runs both schedules (A78C intrinsics and A55 asm) on four seeded
 * inputs and checks the int32 tile byte for byte against (1) a scalar reference computed on the
 * core and (2) golden hashes computed on the build host by tools/golden.c. Then it times 2000
 * calls of the schedule ModelBlaster picks for that core kind (MIDR part 0xd05 = A55).
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>
#include "zap_console.h"
#include "zap_log.h"
#include "gemm_ref.h"

void kern_8x12_a78(const int8_t *a, const int8_t *b, int64_t nk4, int32_t *c);
void kern_8x12_a55_asm(const int8_t *a, const int8_t *b, int64_t nk4, int32_t *c);

#define NCPU CONFIG_MP_MAX_NUM_CPUS
#define STACK 8192
#define CALLS 2000

/* tools/golden.c on the build host, seeds 1..4 */
static const uint32_t golden[4] = {0xdc18c349u, 0xe426c4a5u, 0xea6fc424u, 0x4843be29u};

struct work {
	int8_t A[T_M][T_K];
	int8_t B[T_K][T_N];
	int32_t ref[T_M][T_N];
	int32_t out[T_M][T_N];
	int8_t ap[T_M * T_K + 128] __aligned(16);
	int8_t bp[T_N * T_K + 128] __aligned(16);
};

static struct work w[NCPU];
K_THREAD_STACK_ARRAY_DEFINE(stacks, NCPU, STACK);
static struct k_thread th[NCPU];
static int bad[NCPU];
static uint64_t ticks[NCPU];
static uint32_t part[NCPU];

static inline uint64_t rd_midr(void)
{
	uint64_t v;

	__asm__ volatile("mrs %0, midr_el1" : "=r"(v));
	return v;
}

static void worker(void *p1, void *p2, void *p3)
{
	int cpu = (int)(uintptr_t)p1;
	struct work *x = &w[cpu];
	uint32_t pn = (rd_midr() >> 4) & 0xfff;
	bool a55 = (pn == 0xd05);

	part[cpu] = pn;
	for (uint32_t seed = 1; seed <= 4; seed++) {
		gen(seed, x->A, x->B);
		pack(x->A, x->B, x->ap, x->bp);
		ref(x->A, x->B, x->ref);
		if (fnv1a(&x->ref[0][0], T_M * T_N) != golden[seed - 1]) {
			bad[cpu] |= 1; /* scalar reference disagrees with the host */
		}
		for (int k = 0; k < 2; k++) {
			memset(x->out, 0x5a, sizeof(x->out));
			if (k == 0) {
				kern_8x12_a78(x->ap, x->bp, T_K / 4, &x->out[0][0]);
			} else {
				kern_8x12_a55_asm(x->ap, x->bp, T_K / 4, &x->out[0][0]);
			}
			if (memcmp(x->out, x->ref, sizeof(x->ref)) != 0) {
				bad[cpu] |= 2 << k;
			}
		}
	}
	/* timing with the schedule ModelBlaster uses on this core kind */
	uint64_t t0 = k_cycle_get_64();

	for (int i = 0; i < CALLS; i++) {
		if (a55) {
			kern_8x12_a55_asm(x->ap, x->bp, T_K / 4, &x->out[0][0]);
		} else {
			kern_8x12_a78(x->ap, x->bp, T_K / 4, &x->out[0][0]);
		}
	}
	ticks[cpu] = k_cycle_get_64() - t0;
	if (memcmp(x->out, x->ref, sizeof(x->ref)) != 0) {
		bad[cpu] |= 8;
	}
}

int main(void)
{
	const uint64_t hz = sys_clock_hw_cycles_per_sec();
	const uint64_t ops = 2ULL * T_M * T_N * T_K * CALLS;
	int fails = 0;
	char st[96];

	zap_log(ZAP_RL_Z_MAIN, ZAP_APP_NEON);
	printk("neon_smoke: int8 SDOT 8x12 tile, K=%d, %d CPUs, golden from tools/golden.c\n", T_K,
	       NCPU);
	/* one core at a time so the timings do not share the memory system */
	for (int cpu = 0; cpu < NCPU; cpu++) {
		k_thread_create(&th[cpu], stacks[cpu], STACK, worker, (void *)(uintptr_t)cpu, NULL, NULL,
				K_PRIO_PREEMPT(1), 0, K_FOREVER);
		k_thread_cpu_pin(&th[cpu], cpu);
		k_thread_start(&th[cpu]);
		k_thread_join(&th[cpu], K_SECONDS(60));
		uint64_t mops = ticks[cpu] ? ops * hz / ticks[cpu] / 1000000ULL : 0;

		printk("cpu %d %-11s ref %s  a78-kernel %s  a55-kernel %s  %s %llu.%03llu GOPS\n", cpu,
		       part[cpu] == 0xd05 ? "Cortex-A55" : part[cpu] == 0xd4b ? "Cortex-A78C" : "other",
		       (bad[cpu] & 1) ? "FAIL" : "ok", (bad[cpu] & 2) ? "FAIL" : "ok",
		       (bad[cpu] & 4) ? "FAIL" : "ok", part[cpu] == 0xd05 ? "a55" : "a78",
		       (unsigned long long)(mops / 1000), (unsigned long long)(mops % 1000));
		fails += bad[cpu] != 0;
		/* bad bits << 40 | MIDR part << 28 | MOPS */
		zap_log_val(0x0300 + cpu, ((uint64_t)bad[cpu] << 40) | ((uint64_t)part[cpu] << 28) |
					      (mops & 0xfffffff));
	}
	snprintk(st, sizeof(st), " neon_smoke: %s (%d CPUs with mismatches)", fails ? "FAIL" : "PASS",
		 fails);
	printk("%s\n", st);
	zap_console_status(st);
	zap_finish(ZAP_APP_NEON, fails == 0);
	return 0;
}
