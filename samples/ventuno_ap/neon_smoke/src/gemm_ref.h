/*
 * Test data, packing and scalar reference for the NEON smoke test. Header-only so the same code
 * runs in Zephyr and in tools/golden.c on the build host (which prints the golden hashes).
 * SPDX-License-Identifier: Apache-2.0
 */
#ifndef GEMM_REF_H
#define GEMM_REF_H
#include <stdint.h>

#define T_M 8
#define T_N 12
#define T_K 1024 /* multiple of 4 */

static inline uint32_t lcg_next(uint32_t *s)
{
	*s = *s * 1664525u + 1013904223u;
	return *s;
}

/* A[m][k], B[k][n] in [-128, 127] from one seed */
static inline void gen(uint32_t seed, int8_t A[T_M][T_K], int8_t B[T_K][T_N])
{
	uint32_t s = seed;

	for (int m = 0; m < T_M; m++) {
		for (int k = 0; k < T_K; k++) {
			A[m][k] = (int8_t)(lcg_next(&s) >> 24);
		}
	}
	for (int k = 0; k < T_K; k++) {
		for (int n = 0; n < T_N; n++) {
			B[k][n] = (int8_t)(lcg_next(&s) >> 24);
		}
	}
}

/* A panel [k4][8][4] and B panel [k4][12][4] as kern_8x12 reads them */
static inline void pack(const int8_t A[T_M][T_K], const int8_t B[T_K][T_N], int8_t *ap, int8_t *bp)
{
	for (int k4 = 0; k4 < T_K / 4; k4++) {
		for (int m = 0; m < T_M; m++) {
			for (int j = 0; j < 4; j++) {
				ap[k4 * 32 + m * 4 + j] = A[m][k4 * 4 + j];
			}
		}
		for (int n = 0; n < T_N; n++) {
			for (int j = 0; j < 4; j++) {
				bp[k4 * 48 + n * 4 + j] = B[k4 * 4 + j][n];
			}
		}
	}
}

static inline void ref(const int8_t A[T_M][T_K], const int8_t B[T_K][T_N], int32_t C[T_M][T_N])
{
	for (int m = 0; m < T_M; m++) {
		for (int n = 0; n < T_N; n++) {
			int32_t acc = 0;

			for (int k = 0; k < T_K; k++) {
				acc += (int32_t)A[m][k] * (int32_t)B[k][n];
			}
			C[m][n] = acc;
		}
	}
}

static inline uint32_t fnv1a(const int32_t *c, int n)
{
	uint32_t h = 2166136261u;

	for (int i = 0; i < n; i++) {
		uint32_t v = (uint32_t)c[i];

		for (int b = 0; b < 4; b++) {
			h ^= (v >> (8 * b)) & 0xff;
			h *= 16777619u;
		}
	}
	return h;
}
#endif
