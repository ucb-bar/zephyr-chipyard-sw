/*
 * RT24 bring-up check: hart id, ISA, timer rate against the cycle counter.
 * SPDX-License-Identifier: Apache-2.0
 */
#include <zephyr/kernel.h>
#include <zephyr/arch/riscv/csr.h>

int main(void)
{
	uint64_t misa = csr_read(misa);
	char isa[27] = {0};
	int n = 0;

	for (int i = 0; i < 26; i++) {
		if (misa & (1ull << i)) {
			isa[n++] = 'a' + i;
		}
	}
	printk("Hello World! %s\n", CONFIG_BOARD_TARGET);
	printk("mhartid=%lu misa=0x%llx (rv%d%s) mtime_hz=%u\n", csr_read(mhartid),
	       (unsigned long long)misa, (int)(misa >> 62) == 2 ? 64 : 32, isa,
	       CONFIG_SYS_CLOCK_HW_CYCLES_PER_SEC);

	uint64_t c0 = k_cycle_get_64();
	uint64_t r0 = csr_read(mcycle);

	k_msleep(100);
	uint64_t c1 = k_cycle_get_64();
	uint64_t r1 = csr_read(mcycle);

	printk("k_msleep(100): %llu timer ticks (%llu us), %llu core cycles\n",
	       (unsigned long long)(c1 - c0),
	       (unsigned long long)k_cyc_to_us_floor64(c1 - c0),
	       (unsigned long long)(r1 - r0));
	printk("hello_world done\n");
	return 0;
}
