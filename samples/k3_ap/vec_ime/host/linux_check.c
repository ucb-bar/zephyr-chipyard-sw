/* Same GEMM cases under Linux on the K3 (pin to an A100 hart: taskset -c 8),
 * to confirm the golden CRCs on hardware before the Zephyr image runs.
 * Build: $CROSS-gcc -O2 -static -march=rv64gcv_zba_zbb_zbs -mabi=lp64d \
 *   -DMB_GEMM_FILE='"<MB>/kernels/ime_k3_a100/ime_k3_a100_matmul_s8_ime_vmadot_8x16x8.c"' \
 *   -o vec_ime_linux linux_check.c -lm */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include "../src/gemm_golden.h"
#include "../src/gemm_case.h"
#include <riscv_vector.h>
#include MB_GEMM_FILE
int main(void)
{
	struct gemm_case cs[] = {GEMM_CASES};
	int fails = 0;
	unsigned long vlenb;
	__asm__ volatile("csrr %0, vlenb" : "=r"(vlenb));
	printf("vlenb %lu\n", vlenb);
	for (unsigned i = 0; i < sizeof(cs) / sizeof(cs[0]); i++) {
		struct gemm_case *c = &cs[i];
		uint32_t s = c->seed;
		int8_t *a = malloc(c->M * c->K), *b = malloc(c->K * c->N), *o = malloc(c->M * c->N), *r = malloc(c->M * c->N);
		gemm_fill(a, c->M * c->K, &s);
		gemm_fill(b, c->K * c->N, &s);
		gemm_ref(a, b, r, c->M, c->K, c->N, c->transpose_b);
		struct timespec t0, t1;
		clock_gettime(CLOCK_MONOTONIC, &t0);
		for (int k = 0; k < 20; k++)
			kernel_matmul_s8(a, b, o, c->M, c->K, c->N, GEMM_SCALE_A, GEMM_SCALE_B, GEMM_SCALE_OUT,
					 c->transpose_b, GEMM_SCALE_DIV, GEMM_ACT_MIN, GEMM_ACT_MAX);
		clock_gettime(CLOCK_MONOTONIC, &t1);
		double ns = ((t1.tv_sec - t0.tv_sec) * 1e9 + (t1.tv_nsec - t0.tv_nsec)) / 20;
		uint32_t crc = gemm_crc32(o, c->M * c->N);
		int ok = crc == c->golden_crc && !memcmp(o, r, c->M * c->N);
		fails += !ok;
		printf("%-26s crc %08x golden %08x %s %.0f ns/call\n", c->name, crc, c->golden_crc, ok ? "ok" : "FAIL", ns);
	}
	printf("RESULT vec_ime_linux %s\n", fails ? "FAIL" : "PASS");
	return fails;
}
