/*
 * vec_ime: vector + IME smoke test on one K3 application hart.
 * SPDX-License-Identifier: Apache-2.0
 *
 * A thread pinned on VEC_CPU (default 8 = first A100 hart) enables vector
 * state (k3ap_vector_enable) and runs:
 *   1. an RVV strip-mined multiply-add check (any V hart, any VLEN);
 *   2. one raw IME vmadot tile against the scalar product (A100 only);
 *   3. ModelBlaster's A100 GEMM (kernel_matmul_s8) on three cases, output
 *      compared element by element with the scalar oracle and its CRC-32
 *      with the host golden value (host/golden.c -> src/gemm_golden.h).
 * IME steps run only on SpacemiT hardware (SBI mvendorid 0x710) with
 * vlenb = 128 (VLEN 1024); elsewhere (QEMU, Spike, an X100 hart) they print
 * SKIP: vmadot is a custom-1 opcode those models do not implement. Build with
 * -DVEC_ASSUME_IME=ON to run them on Spike with platform/k3_ap/tools/spike_ime.
 */
#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>
#include <stdlib.h>
#include <k3ap.h>
#include "gemm_golden.h"
#include "gemm_case.h"

#ifndef VEC_CPU
#define VEC_CPU 8
#endif
#define STACK (96 * 1024)
#define GEMM_REPS 20

int vec_sanity(int32_t *a, int32_t *b, int32_t *c, int n);
int ime_tile_check(void);
void kernel_matmul_s8(const int8_t *a, const int8_t *b, int8_t *output, int M, int K, int N,
		      float scale_a, float scale_b, float scale_out, int transpose_b,
		      float scale_div, int activation_min, int activation_max);

static K_THREAD_STACK_DEFINE(vstack, STACK);
static struct k_thread vthread;
static int fails, skips;
static int32_t va[1000], vb[1000], vc[1000];
static int8_t ga[96 * 256], gb[256 * 96], gout[96 * 96], gref[96 * 96];

static void vec_main(void *p1, void *p2, void *p3)
{
	unsigned long vend = k3ap_mvendorid();

	k3ap_vector_enable();
	unsigned long vlenb = k3ap_vlenb();
#ifdef VEC_ASSUME_IME
	/* Spike with tools/spike_ime (--extension=spacemit_ime) */
	bool ime = vlenb == 128;
#else
	bool ime = vend == K3AP_MVENDORID_SPACEMIT && vlenb == 128;
#endif

	printk("vec_ime: cpu %d hart %lu, mvendorid %#lx marchid %#lx, vlenb %lu (VLEN %lu), "
	       "IME %s\n",
	       (int)arch_curr_cpu()->id, k3ap_hartid(), vend, k3ap_marchid(), vlenb, vlenb * 8,
	       ime ? "expected" : "not available here (steps SKIP)");

	int bad = vec_sanity(va, vb, vc, 1000);

	printk("  rvv vmacc 1000 x int32: %d mismatches %s\n", bad, bad ? "FAIL" : "ok");
	fails += bad != 0;

	if (ime) {
		bad = ime_tile_check();
		printk("  ime vmadot 8x16x8 tile: %d/64 mismatches %s\n", bad, bad ? "FAIL" : "ok");
		fails += bad != 0;
	} else {
		printk("  ime vmadot tile: SKIP\n");
		skips++;
	}

	struct gemm_case cs[] = {GEMM_CASES};

	for (unsigned int i = 0; i < ARRAY_SIZE(cs); i++) {
		struct gemm_case *c = &cs[i];
		bool needs_ime = c->M >= 3 && !(c->transpose_b == 0 && c->M < 32);

		if (needs_ime && !ime) {
			printk("  gemm %-26s SKIP (IME path)\n", c->name);
			skips++;
			continue;
		}
		uint32_t s = c->seed;

		gemm_fill(ga, c->M * c->K, &s);
		gemm_fill(gb, c->K * c->N, &s);
		gemm_ref(ga, gb, gref, c->M, c->K, c->N, c->transpose_b);
		memset(gout, 0x5a, sizeof(gout));
		uint64_t t0 = csr_read(time);

		for (int r = 0; r < GEMM_REPS; r++) {
			kernel_matmul_s8(ga, gb, gout, c->M, c->K, c->N, GEMM_SCALE_A, GEMM_SCALE_B,
					 GEMM_SCALE_OUT, c->transpose_b, GEMM_SCALE_DIV,
					 GEMM_ACT_MIN, GEMM_ACT_MAX);
		}
		uint64_t dt = (csr_read(time) - t0) / GEMM_REPS;
		int n = c->M * c->N, diff = 0;

		for (int j = 0; j < n; j++) {
			diff += gout[j] != gref[j];
		}
		uint32_t crc = gemm_crc32(gout, n), rcrc = gemm_crc32(gref, n);
		bool ok = diff == 0 && crc == c->golden_crc && rcrc == c->golden_crc;
		uint64_t ns = dt * 1000000000ull / CONFIG_SYS_CLOCK_HW_CYCLES_PER_SEC;

		printk("  gemm %-26s %s: %d/%d diffs, crc %08x (golden %08x, on-target ref %08x), "
		       "%llu ns/call, %llu MMAC/s\n",
		       c->name, ok ? "ok" : "FAIL", diff, n, crc, c->golden_crc, rcrc,
		       (unsigned long long)ns,
		       ns ? (unsigned long long)((uint64_t)c->M * c->K * c->N * 1000ull / ns) : 0ull);
		fails += !ok;
	}
}

int main(void)
{
	int cpu = VEC_CPU < (int)arch_num_cpus() ? VEC_CPU : (int)arch_num_cpus() - 1;

	printk("\nk3ap vec_ime on %s, vector thread on cpu %d\n", CONFIG_BOARD_TARGET, cpu);
	k_thread_create(&vthread, vstack, STACK, vec_main, NULL, NULL, NULL, K_PRIO_COOP(2), 0,
			K_FOREVER);
#ifdef CONFIG_SCHED_CPU_MASK
	k_thread_cpu_pin(&vthread, cpu);
#endif
	k_thread_start(&vthread);
	k_thread_join(&vthread, K_FOREVER);
	printk("vec_ime %s (%d failures, %d skipped)\n", fails ? "FAIL" : "PASS", fails, skips);
	k3ap_test_exit(fails);
	return 0;
}
