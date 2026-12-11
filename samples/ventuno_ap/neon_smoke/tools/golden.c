/* Host program: prints the golden FNV-1a hashes of the reference 8x12xK int8 GEMM per seed.
 *   cc -O2 -I../src golden.c -o golden && ./golden
 * SPDX-License-Identifier: Apache-2.0 */
#include <stdio.h>
#include "gemm_ref.h"

static int8_t A[T_M][T_K], B[T_K][T_N];
static int32_t C[T_M][T_N];

int main(void)
{
	for (uint32_t seed = 1; seed <= 4; seed++) {
		gen(seed, A, B);
		ref(A, B, C);
		printf("seed %u: 0x%08x  C[0][0]=%d C[7][11]=%d\n", seed, fnv1a(&C[0][0], T_M * T_N), C[0][0],
		       C[7][11]);
	}
	return 0;
}
