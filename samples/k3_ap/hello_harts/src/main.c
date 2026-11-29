/*
 * hello_harts: first image for the K3 application cores. Prints what the
 * firmware reports (SBI version, implementation, mvendorid/marchid, entry
 * hart, HSM state of every hart), then one pinned thread per CPU says hello
 * with its hart id and a timer check (k_msleep(100) against the time CSR).
 * SPDX-License-Identifier: Apache-2.0
 */
#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>
#include <k3ap.h>

#define STACK 4096
#define NCPU CONFIG_MP_MAX_NUM_CPUS

static K_THREAD_STACK_ARRAY_DEFINE(stacks, NCPU, STACK);
static struct k_thread threads[NCPU];
static atomic_t said;

static void hello(void *p1, void *p2, void *p3)
{
	int want = (int)(uintptr_t)p1;
	int cpu = (int)arch_curr_cpu()->id;
	uint64_t t0 = csr_read(time);

	k_msleep(100);
	uint64_t dt = csr_read(time) - t0;

	printk("hello from cpu %d (hart %lu)%s: k_msleep(100) = %llu time ticks (%llu us)\n", cpu,
	       k3ap_hartid(), cpu == want ? "" : " WRONG CPU", (unsigned long long)dt,
	       (unsigned long long)(dt * 1000000ull / CONFIG_SYS_CLOCK_HW_CYCLES_PER_SEC));
	atomic_inc(&said);
}

int main(void)
{
	long spec = k3ap_sbi_base(0, 0);

	printk("\nk3ap hello_harts on %s\n", CONFIG_BOARD_TARGET);
	printk("SBI spec %ld.%ld, impl id %ld version %#lx; mvendorid %#lx marchid %#lx mimpid "
	       "%#lx\n",
	       (spec >> 24) & 0x7f, spec & 0xffffff, k3ap_sbi_base(1, 0), k3ap_sbi_base(2, 0),
	       k3ap_mvendorid(), k3ap_marchid(), k3ap_mimpid());
	printk("SBI ext: TIME %ld IPI %ld HSM %ld DBCN %ld; entry hart %ld, boot hart %d, "
	       "timebase %d Hz, time now %llu\n",
	       k3ap_sbi_probe(K3AP_SBI_EXT_TIME), k3ap_sbi_probe(K3AP_SBI_EXT_IPI),
	       k3ap_sbi_probe(K3AP_SBI_EXT_HSM), k3ap_sbi_probe(K3AP_SBI_EXT_DBCN),
	       k3ap_entry_hart, CONFIG_RV_BOOT_HART, CONFIG_SYS_CLOCK_HW_CYCLES_PER_SEC,
	       (unsigned long long)csr_read(time));

	unsigned int n = arch_num_cpus();

	printk("CPUs online in Zephyr: %u\n", n);
	for (unsigned int i = 0; i < n; i++) {
#ifdef CONFIG_SMP
		unsigned long h = _kernel.cpus[i].arch.hartid;
#else
		unsigned long h = CONFIG_RV_BOOT_HART;
#endif
		printk("  cpu %u = hart %lu, HSM status %ld\n", i, h, k3ap_hart_status(h));
	}

	for (unsigned int i = 0; i < n; i++) {
		k_thread_create(&threads[i], stacks[i], STACK, hello, (void *)(uintptr_t)i, NULL,
				NULL, K_PRIO_PREEMPT(1), 0, K_FOREVER);
#ifdef CONFIG_SCHED_CPU_MASK
		k_thread_cpu_pin(&threads[i], i);
#endif
		k_thread_start(&threads[i]);
	}
	for (unsigned int i = 0; i < n; i++) {
		k_thread_join(&threads[i], K_FOREVER);
	}
	printk("hello_harts: %ld of %u CPUs said hello\n", (long)atomic_get(&said), n);
	printk("hello_harts %s\n", atomic_get(&said) == (atomic_val_t)n ? "PASS" : "FAIL");
	k3ap_test_exit(atomic_get(&said) != (atomic_val_t)n);
	return 0;
}
