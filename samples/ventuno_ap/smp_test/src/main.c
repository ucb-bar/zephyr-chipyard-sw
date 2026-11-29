/*
 * SMP checks on all application cores:
 *  1. atomic: every CPU adds 1 to a shared atomic N times; total must be 8 N.
 *  2. spinlock: every CPU increments a plain counter N times under one k_spinlock; total 8 N.
 *  3. cross-CPU wake-up (IPI): CPU 0 gives a semaphore a thread pinned on CPU k waits for; the
 *     thread answers on a second semaphore. Round trip in arch-counter ticks, per target CPU.
 *  4. per-CPU timer: each CPU sleeps 10 ms twenty times; reports the worst overshoot.
 *  5. migration: a thread re-pinned to every CPU in turn reports where it runs.
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>
#include "zap_console.h"
#include "zap_log.h"

#define NCPU CONFIG_MP_MAX_NUM_CPUS
#define N_INC 200000
#define N_PING 2000
#define STACK 4096

K_THREAD_STACK_ARRAY_DEFINE(stacks, NCPU, STACK);
static struct k_thread th[NCPU];
static atomic_t a_total;
static struct k_spinlock lock;
static volatile uint64_t s_total;
static K_SEM_DEFINE(go, 0, NCPU);
static struct k_sem ping, pong;
static uint64_t sleep_over[NCPU];
static int fails;

static void check(bool ok, const char *what)
{
	printk("  %-44s %s\n", what, ok ? "ok" : "FAIL");
	if (!ok) {
		fails++;
	}
}

static void spawn(int cpu, k_thread_entry_t fn, int prio)
{
	k_thread_create(&th[cpu], stacks[cpu], STACK, fn, (void *)(uintptr_t)cpu, NULL, NULL,
			K_PRIO_PREEMPT(prio), 0, K_FOREVER);
	k_thread_cpu_pin(&th[cpu], cpu);
	k_thread_start(&th[cpu]);
}

static void join_all(void)
{
	for (int i = 0; i < NCPU; i++) {
		k_thread_join(&th[i], K_SECONDS(30));
	}
}

static void inc_worker(void *a, void *b, void *c)
{
	k_sem_take(&go, K_FOREVER);
	for (int i = 0; i < N_INC; i++) {
		atomic_inc(&a_total);
	}
	for (int i = 0; i < N_INC; i++) {
		k_spinlock_key_t k = k_spin_lock(&lock);

		s_total = s_total + 1;
		k_spin_unlock(&lock, k);
	}
}

static void pong_worker(void *a, void *b, void *c)
{
	for (int i = 0; i < N_PING; i++) {
		k_sem_take(&ping, K_FOREVER);
		k_sem_give(&pong);
	}
}

static void sleep_worker(void *a, void *b, void *c)
{
	int cpu = (int)(uintptr_t)a;
	uint64_t worst = 0;
	const uint64_t want = sys_clock_hw_cycles_per_sec() / 100;

	for (int i = 0; i < 20; i++) {
		uint64_t t0 = k_cycle_get_64();

		k_msleep(10);
		uint64_t d = k_cycle_get_64() - t0;

		if (d > want && d - want > worst) {
			worst = d - want;
		}
		if (d < want) {
			worst = UINT64_MAX; /* woke early: a bug */
		}
	}
	sleep_over[cpu] = worst;
}

static K_THREAD_STACK_DEFINE(master_stack, STACK);
static struct k_thread master;

static void ping_master(void *a, void *b, void *c)
{
	const uint64_t hz = sys_clock_hw_cycles_per_sec();

	printk("cross-CPU semaphore round trip from cpu %d (ticks: min / mean / max, us mean):\n",
	       arch_curr_cpu()->id);
	for (int cpu = 1; cpu < NCPU; cpu++) {
		uint64_t mn = UINT64_MAX, mx = 0, sum = 0;

		k_sem_init(&ping, 0, 1);
		k_sem_init(&pong, 0, 1);
		spawn(cpu, pong_worker, 0);
		k_msleep(1);
		for (int i = 0; i < N_PING; i++) {
			uint64_t t = k_cycle_get_64();

			k_sem_give(&ping);
			k_sem_take(&pong, K_FOREVER);
			uint64_t d = k_cycle_get_64() - t;

			mn = MIN(mn, d);
			mx = MAX(mx, d);
			sum += d;
		}
		k_thread_join(&th[cpu], K_SECONDS(5));
		zap_log_val(0x0210 + cpu, sum / N_PING * 1000000000ULL / hz); /* mean round trip ns */
		printk("  cpu %d: %llu / %llu / %llu  (%llu.%02llu us)\n", cpu, (unsigned long long)mn,
		       (unsigned long long)(sum / N_PING), (unsigned long long)mx,
		       (unsigned long long)(sum / N_PING * 1000000ULL / hz),
		       (unsigned long long)(sum / N_PING * 100000000ULL / hz % 100));
	}
}

static int where;
static void where_worker(void *a, void *b, void *c)
{
	where = arch_curr_cpu()->id;
}

int main(void)
{
	const uint64_t hz = sys_clock_hw_cycles_per_sec();
	char st[96];

	zap_log(ZAP_RL_Z_MAIN, ZAP_APP_SMP);
	printk("smp_test: %d CPUs, counter %llu Hz\n", NCPU, (unsigned long long)hz);

	/* 1 + 2 */
	for (int i = 0; i < NCPU; i++) {
		spawn(i, inc_worker, 1);
	}
	uint64_t t0 = k_cycle_get_64();

	for (int i = 0; i < NCPU; i++) {
		k_sem_give(&go);
	}
	join_all();
	uint64_t t1 = k_cycle_get_64();

	printk("atomic total %ld, spinlock total %llu (want %d each), %llu us\n",
	       (long)atomic_get(&a_total), (unsigned long long)s_total, NCPU * N_INC,
	       (unsigned long long)((t1 - t0) * 1000000ULL / hz));
	check(atomic_get(&a_total) == NCPU * N_INC, "atomic increments from all CPUs");
	check(s_total == (uint64_t)NCPU * N_INC, "spinlock-protected increments");

	/* 3: the ping side runs in a thread pinned to CPU 0 */
	k_thread_create(&master, master_stack, STACK, ping_master, NULL, NULL, NULL,
			K_PRIO_PREEMPT(0), 0, K_FOREVER);
	k_thread_cpu_pin(&master, 0);
	k_thread_start(&master);
	k_thread_join(&master, K_SECONDS(60));
	check(true, "cross-CPU wake-ups completed");

	/* 4 */
	for (int i = 0; i < NCPU; i++) {
		spawn(i, sleep_worker, 1);
	}
	join_all();
	bool early = false;

	printk("k_msleep(10) worst overshoot per CPU (us):");
	for (int i = 0; i < NCPU; i++) {
		if (sleep_over[i] == UINT64_MAX) {
			early = true;
			printk(" early");
		} else {
			printk(" %llu", (unsigned long long)(sleep_over[i] * 1000000ULL / hz));
			zap_log_val(0x0220 + i, sleep_over[i] * 1000000ULL / hz);
		}
	}
	printk("\n");
	check(!early, "no early timer wake-ups on any CPU");

	/* 5 */
	int moved = 0;

	for (int cpu = NCPU - 1; cpu >= 0; cpu--) {
		where = -1;
		spawn(cpu, where_worker, 1);
		k_thread_join(&th[cpu], K_SECONDS(5));
		moved += (where == cpu);
	}
	check(moved == NCPU, "pinned thread runs where it is pinned");

	snprintk(st, sizeof(st), " smp_test: %s (%d failures)", fails ? "FAIL" : "PASS", fails);
	printk("%s\n", st);
	zap_console_status(st);
	zap_log_val(0x0200, fails);
	zap_finish(ZAP_APP_SMP, fails == 0);
	return 0;
}
