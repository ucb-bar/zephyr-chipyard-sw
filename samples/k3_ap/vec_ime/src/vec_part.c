/*
 * Vector code for vec_ime (compiled with -march=...v; nothing else in the
 * image is). Includes ModelBlaster's A100 IME GEMM kernel unmodified.
 * SPDX-License-Identifier: Apache-2.0
 */
#include <stdint.h>
#include <stddef.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <riscv_vector.h>

#include MB_GEMM_FILE

/* RVV sanity: c[i] = a[i] * 3 + b[i] over n int32 with strip mining.
 * Returns the number of mismatches against the scalar formula. */
int vec_sanity(int32_t *a, int32_t *b, int32_t *c, int n)
{
	for (int i = 0; i < n; i++) {
		a[i] = i * 7 - 1000;
		b[i] = 5 - i;
	}
	for (int i = 0; i < n;) {
		size_t vl = __riscv_vsetvl_e32m8((size_t)(n - i));
		vint32m8_t va = __riscv_vle32_v_i32m8(a + i, vl);
		vint32m8_t vb = __riscv_vle32_v_i32m8(b + i, vl);

		__riscv_vse32_v_i32m8(c + i, __riscv_vmacc_vx_i32m8(vb, 3, va, vl), vl);
		i += (int)vl;
	}
	int bad = 0;

	for (int i = 0; i < n; i++) {
		bad += c[i] != a[i] * 3 + b[i];
	}
	return bad;
}

/* One IME tile directly: C(8x8 int32) = A(8x16 int8) . B(8x16 int8)^T with a
 * single vmadot, against the scalar product. Returns mismatches (0..64). */
int ime_tile_check(void)
{
	static int8_t a[128], b[128];
	static int32_t c[64];

	for (int i = 0; i < 128; i++) {
		a[i] = (int8_t)(i * 37 % 15 - 7);
		b[i] = (int8_t)(i * 11 % 13 - 6);
	}
	__asm__ volatile("vsetvli t0, %[n], e8, m1, ta, ma\n\t"
			 "vle8.v v0, (%[a])\n\t"
			 "vle8.v v1, (%[b])\n\t"
			 "vmv.v.i v8, 0\n\t"
			 "vmv.v.i v9, 0\n\t"
			 ".insn r 0x2b, 3, 0x71, x8, x0, x1\n\t"
			 "vsetvli t0, %[n32], e32, m1, ta, ma\n\t"
			 "vse32.v v8, (%[c])\n\t"
			 "addi t1, %[c], 128\n\t"
			 "vse32.v v9, (t1)\n\t"
			 :
			 : [a] "r"(a), [b] "r"(b), [c] "r"(c), [n] "r"((size_t)128),
			   [n32] "r"((size_t)32)
			 : "t0", "t1", "v0", "v1", "v8", "v9", "memory");
	int bad = 0;

	for (int i = 0; i < 8; i++) {
		for (int j = 0; j < 8; j++) {
			int32_t s = 0;

			for (int k = 0; k < 16; k++) {
				s += a[i * 16 + k] * b[j * 16 + k];
			}
			bad += c[i * 8 + j] != s;
		}
	}
	return bad;
}
