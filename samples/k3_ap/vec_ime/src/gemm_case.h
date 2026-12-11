/* Shared by the Zephyr test and the host golden generator (host/golden.c). */
#ifndef GEMM_CASE_H
#define GEMM_CASE_H
#include <stdint.h>
#include <math.h>

struct gemm_case {
	const char *name;
	int M, K, N, transpose_b;
	uint32_t seed;
	uint32_t golden_crc; /* CRC-32 of the int8 output (host/golden.c) */
};

/* Case 0 takes the kernel's RVV-only small-M path (M < IME_MM_TB0_MIN_M = 32),
 * case 1 and 2 the IME vmadot path (needs the A100: VLEN 1024 + IME). */
#define GEMM_CASES                                                                                 \
	{"rvv_small_m8_k64_n96_tb0", 8, 64, 96, 0, 0x1234u, GOLD0},                                 \
	{"ime_m64_k256_n64_tb0", 64, 256, 64, 0, 0xbeefu, GOLD1},                                   \
	{"ime_m96_k200_n72_tb1", 96, 200, 72, 1, 0xc0deu, GOLD2},

#define GEMM_SCALE_A   0.02f
#define GEMM_SCALE_B   0.03f
#define GEMM_SCALE_OUT 0.5f
#define GEMM_SCALE_DIV 1.0f
#define GEMM_ACT_MIN   (-128)
#define GEMM_ACT_MAX   127

static inline uint32_t gemm_rng(uint32_t *s)
{
	uint32_t x = *s;

	x ^= x << 13;
	x ^= x >> 17;
	x ^= x << 5;
	return *s = x;
}

/* values in [-8, 7] keep accumulators in the unclamped range for K <= 256 */
static inline void gemm_fill(int8_t *p, int n, uint32_t *s)
{
	for (int i = 0; i < n; i++) {
		p[i] = (int8_t)((int)(gemm_rng(s) & 15) - 8);
	}
}

/* The kernel's oracle: out = clamp(roundf((float)acc * total)), total =
 * (sa * sb) / (so * sd) in float (ModelBlaster kernel header comment). */
static inline void gemm_ref(const int8_t *a, const int8_t *b, int8_t *out, int M, int K, int N,
			    int tb)
{
	const float total = (GEMM_SCALE_A * GEMM_SCALE_B) / (GEMM_SCALE_OUT * GEMM_SCALE_DIV);

	for (int m = 0; m < M; m++) {
		for (int n = 0; n < N; n++) {
			int32_t acc = 0;

			for (int k = 0; k < K; k++) {
				int8_t bv = tb ? b[n * K + k] : b[k * N + n];

				acc += (int32_t)a[m * K + k] * bv;
			}
			int32_t v = (int32_t)roundf((float)acc * total);

			v = v < GEMM_ACT_MIN ? GEMM_ACT_MIN : v > GEMM_ACT_MAX ? GEMM_ACT_MAX : v;
			out[m * N + n] = (int8_t)v;
		}
	}
}

static inline uint32_t gemm_crc32(const void *p, int n)
{
	const uint8_t *b = p;
	uint32_t c = 0xffffffffu;

	for (int i = 0; i < n; i++) {
		c ^= b[i];
		for (int k = 0; k < 8; k++) {
			c = (c >> 1) ^ (0xedb88320u & -(c & 1));
		}
	}
	return ~c;
}
#endif
