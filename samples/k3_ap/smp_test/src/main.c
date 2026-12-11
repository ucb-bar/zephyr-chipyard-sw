/*
 * smp_test: SMP checks across all application harts.
 * SPDX-License-Identifier: Apache-2.0
 *
 * 1. spinlock: every CPU adds 1 to a shared plain counter ITER times under a
 *    k_spinlock; the total must be NCPU * ITER.
 * 2. atomics: same with atomic_inc and no lock.
 * 3. wake-up across CPUs (k_sem give on cpu 0 -> waiter pinned on cpu k; the
 *    scheduler sends an SBI IPI): give-to-run latency in time-CSR ticks.
 * 4. coherence ping-pong: two pinned threads bounce a cache line ROUNDS
 *    times (cpu 0 <-> cpu k): one-way handoff time, same cluster vs other
 *    clusters (K3: harts 0-3, 4-7 X100; 8-11, 12-15 A100).
 */
#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>
#include <k3ap.h>

#define NCPU   CONFIG_MP_MAX_NUM_CPUS
#define STACK  4096
#define ITER   20000
#define WAKES  64
#define ROUNDS 2000

static K_THREAD_STACK_ARRAY_DEFINE(stacks, NCPU, STACK);
static struct k_thread th[NCPU];
static struct k_spinlock lock;
static volatile uint64_t plain_counter;
static atomic_t atomic_counter;
static int fails;

static uint64_t now(void) { return csr_read(time); }
static uint64_t ns(uint64_t t) { return t * 1000000000ull / CONFIG_SYS_CLOCK_HW_CYCLES_PER_SEC; }

static void run_on(int cpu, k_thread_entry_t fn, void *a, void *b, int prio)
{
	k_thread_create(&th[cpu], stacks[cpu], STACK, fn, a, b, NULL, prio, 0, K_FOREVER);
	k_thread_cpu_pin(&th[cpu], cpu);
	k_thread_start(&th[cpu]);
}

static void t_lock(void *a, void *b, void *c)
{
	for (int i = 0; i < ITER; i++) {
		k_spinlock_key_t k = k_spin_lock(&lock);

		plain_counter = plain_counter + 1;
		k_spin_unlock(&lock, k);
		atomic_inc(&atomic_counter);
	}
}

static struct k_sem wake_sem;
static volatile uint64_t t_give;
static uint64_t lat[WAKES];

static void t_waiter(void *a, void *b, void *c)
{
	int n = (int)(uintptr_t)a;

	for (int i = 0; i < n; i++) {
		k_sem_take(&wake_sem, K_FOREVER);
		lat[i] = now() - t_give;
	}
}

static int cmp_u64(const void *x, const void *y)
{
	uint64_t a = *(const uint64_t *)x, b = *(const uint64_t *)y;

	return a < b ? -1 : a > b;
}

static void sort_u64(uint64_t *v, int n)
{
	for (int i = 1; i < n; i++) {
		for (int j = i; j > 0 && cmp_u64(&v[j - 1], &v[j]) > 0; j--) {
			uint64_t t = v[j];

			v[j] = v[j - 1];
			v[j - 1] = t;
		}
	}
}

static volatile uint64_t __aligned(64) pp_line;

static void t_pong(void *a, void *b, void *c)
{
	for (uint64_t i = 1; i <= 2 * ROUNDS; i += 2) {
		while (__atomic_load_n(&pp_line, __ATOMIC_ACQUIRE) != i) {
		}
		__atomic_store_n(&pp_line, i + 1, __ATOMIC_RELEASE);
	}
}

int main(void)
{
	unsigned int n = arch_num_cpus();

	printk("\nk3ap smp_test on %s, %u CPUs\n", CONFIG_BOARD_TARGET, n);

	/* 1 + 2 */
	for (unsigned int c = 1; c < n; c++) {
		run_on(c, t_lock, NULL, NULL, K_PRIO_PREEMPT(1));
	}
	t_lock(NULL, NULL, NULL);
	for (unsigned int c = 1; c < n; c++) {
		k_thread_join(&th[c], K_FOREVER);
	}
	uint64_t want = (uint64_t)n * ITER;

	printk("spinlock counter %llu (want %llu) %s; atomic counter %ld %s\n",
	       (unsigned long long)plain_counter, (unsigned long long)want,
	       plain_counter == want ? "ok" : "FAIL", (long)atomic_get(&atomic_counter),
	       (uint64_t)atomic_get(&atomic_counter) == want ? "ok" : "FAIL");
	fails += plain_counter != want;
	fails += (uint64_t)atomic_get(&atomic_counter) != want;

	/* 3 */
	k_thread_priority_set(k_current_get(), K_PRIO_PREEMPT(2));
	printk("cross-CPU wake-up (cpu 0 k_sem_give -> pinned waiter), ns: target min p50 max\n");
	for (unsigned int c = 1; c < n; c++) {
		k_sem_init(&wake_sem, 0, 1);
		run_on(c, t_waiter, (void *)(uintptr_t)WAKES, NULL, K_PRIO_PREEMPT(1));
		k_msleep(2);
		for (int i = 0; i < WAKES; i++) {
			t_give = now();
			k_sem_give(&wake_sem);
			k_msleep(1);
		}
		k_thread_join(&th[c], K_FOREVER);
		sort_u64(lat, WAKES);
		printk("  cpu %2u (hart %2lu): %6llu %6llu %6llu\n", c,
		       (unsigned long)_kernel.cpus[c].arch.hartid, (unsigned long long)ns(lat[0]),
		       (unsigned long long)ns(lat[WAKES / 2]),
		       (unsigned long long)ns(lat[WAKES - 1]));
	}

	/* 4 */
	printk("coherence ping-pong cpu 0 <-> cpu k, %d round trips: one-way ns\n", ROUNDS);
	k_thread_priority_set(k_current_get(), K_PRIO_COOP(1));
	for (unsigned int c = 1; c < n; c++) {
		pp_line = 0;
		run_on(c, t_pong, NULL, NULL, K_PRIO_COOP(1));
		k_busy_wait(1000);
		uint64_t t0 = now();

		for (uint64_t i = 1; i <= 2 * ROUNDS; i += 2) {
			__atomic_store_n(&pp_line, i, __ATOMIC_RELEASE);
			while (__atomic_load_n(&pp_line, __ATOMIC_ACQUIRE) != i + 1) {
			}
		}
		uint64_t dt = now() - t0;

		k_thread_join(&th[c], K_FOREVER);
		printk("  cpu %2u: %llu ns one-way\n", c,
		       (unsigned long long)(ns(dt) / (2 * ROUNDS)));
	}

	printk("smp_test %s (%d failures)\n", fails ? "FAIL" : "PASS", fails);
	k3ap_test_exit(fails);
	return 0;
}
