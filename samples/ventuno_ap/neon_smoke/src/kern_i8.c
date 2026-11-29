/*
 * ModelBlaster NEON int8 GEMM micro-kernels, copied verbatim from ModelBlaster branch neon-a78,
 * commit 3c8968fe, harness_k3ir/src/kern_neon.c (kern_8x12 and kern_8x12_a55): an 8 x 12 int32
 * tile of C += A_panel * B_panel with SDOT, A packed [k4][8][4], B packed [k4][12][4].
 * kern_8x12 is the Cortex-A78C path (intrinsics); kern_8x12_a55 the Cortex-A55 schedule
 * (inline asm, reads up to 80 bytes past the panels). Both are valid on either core.
 * SPDX-License-Identifier: Apache-2.0
 */
#include <arm_neon.h>
#include <stdint.h>
#include <string.h>

#define MR 8
#define NR 12

void kern_8x12_a78(const int8_t *a, const int8_t *b, int64_t nk4, int32_t *c);
void kern_8x12_a55_asm(const int8_t *a, const int8_t *b, int64_t nk4, int32_t *c);

static void kern_8x12(const int8_t *a, const int8_t *b, int64_t nk4, int32_t *c)
{
    int32x4_t c00 = vdupq_n_s32(0), c01 = c00, c02 = c00, c10 = c00, c11 = c00, c12 = c00, c20 = c00, c21 = c00,
              c22 = c00, c30 = c00, c31 = c00, c32 = c00, c40 = c00, c41 = c00, c42 = c00, c50 = c00, c51 = c00,
              c52 = c00, c60 = c00, c61 = c00, c62 = c00, c70 = c00, c71 = c00, c72 = c00;
    for (int64_t i = 0; i < nk4; i++) {
        const int8x16_t a0 = vld1q_s8(a), a1 = vld1q_s8(a + 16);
        const int8x16_t b0 = vld1q_s8(b), b1 = vld1q_s8(b + 16), b2 = vld1q_s8(b + 32);
        c00 = vdotq_laneq_s32(c00, b0, a0, 0); c01 = vdotq_laneq_s32(c01, b1, a0, 0); c02 = vdotq_laneq_s32(c02, b2, a0, 0);
        c10 = vdotq_laneq_s32(c10, b0, a0, 1); c11 = vdotq_laneq_s32(c11, b1, a0, 1); c12 = vdotq_laneq_s32(c12, b2, a0, 1);
        c20 = vdotq_laneq_s32(c20, b0, a0, 2); c21 = vdotq_laneq_s32(c21, b1, a0, 2); c22 = vdotq_laneq_s32(c22, b2, a0, 2);
        c30 = vdotq_laneq_s32(c30, b0, a0, 3); c31 = vdotq_laneq_s32(c31, b1, a0, 3); c32 = vdotq_laneq_s32(c32, b2, a0, 3);
        c40 = vdotq_laneq_s32(c40, b0, a1, 0); c41 = vdotq_laneq_s32(c41, b1, a1, 0); c42 = vdotq_laneq_s32(c42, b2, a1, 0);
        c50 = vdotq_laneq_s32(c50, b0, a1, 1); c51 = vdotq_laneq_s32(c51, b1, a1, 1); c52 = vdotq_laneq_s32(c52, b2, a1, 1);
        c60 = vdotq_laneq_s32(c60, b0, a1, 2); c61 = vdotq_laneq_s32(c61, b1, a1, 2); c62 = vdotq_laneq_s32(c62, b2, a1, 2);
        c70 = vdotq_laneq_s32(c70, b0, a1, 3); c71 = vdotq_laneq_s32(c71, b1, a1, 3); c72 = vdotq_laneq_s32(c72, b2, a1, 3);
        a += 32;
        b += 48;
    }
    vst1q_s32(c + 0, c00); vst1q_s32(c + 4, c01); vst1q_s32(c + 8, c02);
    vst1q_s32(c + 12, c10); vst1q_s32(c + 16, c11); vst1q_s32(c + 20, c12);
    vst1q_s32(c + 24, c20); vst1q_s32(c + 28, c21); vst1q_s32(c + 32, c22);
    vst1q_s32(c + 36, c30); vst1q_s32(c + 40, c31); vst1q_s32(c + 44, c32);
    vst1q_s32(c + 48, c40); vst1q_s32(c + 52, c41); vst1q_s32(c + 56, c42);
    vst1q_s32(c + 60, c50); vst1q_s32(c + 64, c51); vst1q_s32(c + 68, c52);
    vst1q_s32(c + 72, c60); vst1q_s32(c + 76, c61); vst1q_s32(c + 80, c62);
    vst1q_s32(c + 84, c70); vst1q_s32(c + 88, c71); vst1q_s32(c + 92, c72);
}


/* Cortex-A55 variant of kern_8x12: the in-order A55 issues a 128-bit load in two load slots that block the SIMD pipe;
 * here every q operand is built from a 64-bit "ldr d" + a GPR "ldr x" + "ins v.d[1]" (dual-issued with SDOT), loads of
 * the next k4's operands are interleaved with the current SDOT groups (B column-major groups, A and B2 double-buffered,
 * unrolled by two). Reads up to 80 bytes past the panels (buffers carry 128 bytes of slack). */
static void kern_8x12_a55(const int8_t *a, const int8_t *b, int64_t nk4, int32_t *c)
{
    if (nk4 <= 0) { memset(c, 0, MR * NR * 4); return; }
    /* the prologue loads k4 0; every half consumes one k4 and loads the next */
    __asm__ volatile(
        "movi v8.4s, #0\n\t"
        "mov v9.16b, v8.16b\n\t"
        "mov v10.16b, v8.16b\n\t"
        "mov v11.16b, v8.16b\n\t"
        "mov v12.16b, v8.16b\n\t"
        "mov v13.16b, v8.16b\n\t"
        "mov v14.16b, v8.16b\n\t"
        "mov v15.16b, v8.16b\n\t"
        "mov v16.16b, v8.16b\n\t"
        "mov v17.16b, v8.16b\n\t"
        "mov v18.16b, v8.16b\n\t"
        "mov v19.16b, v8.16b\n\t"
        "mov v20.16b, v8.16b\n\t"
        "mov v21.16b, v8.16b\n\t"
        "mov v22.16b, v8.16b\n\t"
        "mov v23.16b, v8.16b\n\t"
        "mov v24.16b, v8.16b\n\t"
        "mov v25.16b, v8.16b\n\t"
        "mov v26.16b, v8.16b\n\t"
        "mov v27.16b, v8.16b\n\t"
        "mov v28.16b, v8.16b\n\t"
        "mov v29.16b, v8.16b\n\t"
        "mov v30.16b, v8.16b\n\t"
        "mov v31.16b, v8.16b\n\t"
        "ldr q0, [%[a]]\n\t"
        "ldr q1, [%[a], #16]\n\t"
        "ldr q2, [%[b]]\n\t"
        "ldr q3, [%[b], #16]\n\t"
        "ldr q4, [%[b], #32]\n\t"
        "add %[a], %[a], #32\n\t"
        "add %[b], %[b], #48\n\t"
        "cmp %[n], #2\n\t"
        "b.lt 2f\n\t"
        "1:\n\t"
        "sdot v8.4s, v2.16b, v0.4b[0]\n\t"
        "ldr d5, [%[a]]\n\t"
        "sdot v11.4s, v2.16b, v0.4b[1]\n\t"
        "ldr x9, [%[a], #8]\n\t"
        "sdot v14.4s, v2.16b, v0.4b[2]\n\t"
        "ins v5.d[1], x9\n\t"
        "sdot v17.4s, v2.16b, v0.4b[3]\n\t"
        "ldr d6, [%[a], #16]\n\t"
        "sdot v20.4s, v2.16b, v1.4b[0]\n\t"
        "ldr x10, [%[a], #24]\n\t"
        "sdot v23.4s, v2.16b, v1.4b[1]\n\t"
        "ins v6.d[1], x10\n\t"
        "sdot v26.4s, v2.16b, v1.4b[2]\n\t"
        "sdot v29.4s, v2.16b, v1.4b[3]\n\t"
        "sdot v9.4s, v3.16b, v0.4b[0]\n\t"
        "ldr d2, [%[b]]\n\t"
        "sdot v12.4s, v3.16b, v0.4b[1]\n\t"
        "ldr x11, [%[b], #8]\n\t"
        "sdot v15.4s, v3.16b, v0.4b[2]\n\t"
        "ins v2.d[1], x11\n\t"
        "sdot v18.4s, v3.16b, v0.4b[3]\n\t"
        "ldr d7, [%[b], #32]\n\t"
        "sdot v21.4s, v3.16b, v1.4b[0]\n\t"
        "ldr x12, [%[b], #40]\n\t"
        "sdot v24.4s, v3.16b, v1.4b[1]\n\t"
        "ins v7.d[1], x12\n\t"
        "sdot v27.4s, v3.16b, v1.4b[2]\n\t"
        "sdot v30.4s, v3.16b, v1.4b[3]\n\t"
        "sdot v10.4s, v4.16b, v0.4b[0]\n\t"
        "ldr d3, [%[b], #16]\n\t"
        "sdot v13.4s, v4.16b, v0.4b[1]\n\t"
        "ldr x13, [%[b], #24]\n\t"
        "sdot v16.4s, v4.16b, v0.4b[2]\n\t"
        "add %[a], %[a], #32\n\t"
        "sdot v19.4s, v4.16b, v0.4b[3]\n\t"
        "ins v3.d[1], x13\n\t"
        "sdot v22.4s, v4.16b, v1.4b[0]\n\t"
        "add %[b], %[b], #48\n\t"
        "sdot v25.4s, v4.16b, v1.4b[1]\n\t"
        "sdot v28.4s, v4.16b, v1.4b[2]\n\t"
        "sdot v31.4s, v4.16b, v1.4b[3]\n\t"
        "sdot v8.4s, v2.16b, v5.4b[0]\n\t"
        "ldr d0, [%[a]]\n\t"
        "sdot v11.4s, v2.16b, v5.4b[1]\n\t"
        "ldr x9, [%[a], #8]\n\t"
        "sdot v14.4s, v2.16b, v5.4b[2]\n\t"
        "ins v0.d[1], x9\n\t"
        "sdot v17.4s, v2.16b, v5.4b[3]\n\t"
        "ldr d1, [%[a], #16]\n\t"
        "sdot v20.4s, v2.16b, v6.4b[0]\n\t"
        "ldr x10, [%[a], #24]\n\t"
        "sdot v23.4s, v2.16b, v6.4b[1]\n\t"
        "ins v1.d[1], x10\n\t"
        "sdot v26.4s, v2.16b, v6.4b[2]\n\t"
        "sdot v29.4s, v2.16b, v6.4b[3]\n\t"
        "sdot v9.4s, v3.16b, v5.4b[0]\n\t"
        "ldr d2, [%[b]]\n\t"
        "sdot v12.4s, v3.16b, v5.4b[1]\n\t"
        "ldr x11, [%[b], #8]\n\t"
        "sdot v15.4s, v3.16b, v5.4b[2]\n\t"
        "ins v2.d[1], x11\n\t"
        "sdot v18.4s, v3.16b, v5.4b[3]\n\t"
        "ldr d4, [%[b], #32]\n\t"
        "sdot v21.4s, v3.16b, v6.4b[0]\n\t"
        "ldr x12, [%[b], #40]\n\t"
        "sdot v24.4s, v3.16b, v6.4b[1]\n\t"
        "ins v4.d[1], x12\n\t"
        "sdot v27.4s, v3.16b, v6.4b[2]\n\t"
        "sdot v30.4s, v3.16b, v6.4b[3]\n\t"
        "sdot v10.4s, v7.16b, v5.4b[0]\n\t"
        "ldr d3, [%[b], #16]\n\t"
        "sdot v13.4s, v7.16b, v5.4b[1]\n\t"
        "ldr x13, [%[b], #24]\n\t"
        "sdot v16.4s, v7.16b, v5.4b[2]\n\t"
        "add %[a], %[a], #32\n\t"
        "sdot v19.4s, v7.16b, v5.4b[3]\n\t"
        "ins v3.d[1], x13\n\t"
        "sdot v22.4s, v7.16b, v6.4b[0]\n\t"
        "add %[b], %[b], #48\n\t"
        "sdot v25.4s, v7.16b, v6.4b[1]\n\t"
        "sdot v28.4s, v7.16b, v6.4b[2]\n\t"
        "sdot v31.4s, v7.16b, v6.4b[3]\n\t"
        "sub %[n], %[n], #2\n\t"
        "cmp %[n], #2\n\t"
        "b.ge 1b\n\t"
        "2:\n\t"
        "cbz %[n], 3f\n\t"
        "sdot v8.4s, v2.16b, v0.4b[0]\n\t"
        "ldr d5, [%[a]]\n\t"
        "sdot v11.4s, v2.16b, v0.4b[1]\n\t"
        "ldr x9, [%[a], #8]\n\t"
        "sdot v14.4s, v2.16b, v0.4b[2]\n\t"
        "ins v5.d[1], x9\n\t"
        "sdot v17.4s, v2.16b, v0.4b[3]\n\t"
        "ldr d6, [%[a], #16]\n\t"
        "sdot v20.4s, v2.16b, v1.4b[0]\n\t"
        "ldr x10, [%[a], #24]\n\t"
        "sdot v23.4s, v2.16b, v1.4b[1]\n\t"
        "ins v6.d[1], x10\n\t"
        "sdot v26.4s, v2.16b, v1.4b[2]\n\t"
        "sdot v29.4s, v2.16b, v1.4b[3]\n\t"
        "sdot v9.4s, v3.16b, v0.4b[0]\n\t"
        "ldr d2, [%[b]]\n\t"
        "sdot v12.4s, v3.16b, v0.4b[1]\n\t"
        "ldr x11, [%[b], #8]\n\t"
        "sdot v15.4s, v3.16b, v0.4b[2]\n\t"
        "ins v2.d[1], x11\n\t"
        "sdot v18.4s, v3.16b, v0.4b[3]\n\t"
        "ldr d7, [%[b], #32]\n\t"
        "sdot v21.4s, v3.16b, v1.4b[0]\n\t"
        "ldr x12, [%[b], #40]\n\t"
        "sdot v24.4s, v3.16b, v1.4b[1]\n\t"
        "ins v7.d[1], x12\n\t"
        "sdot v27.4s, v3.16b, v1.4b[2]\n\t"
        "sdot v30.4s, v3.16b, v1.4b[3]\n\t"
        "sdot v10.4s, v4.16b, v0.4b[0]\n\t"
        "ldr d3, [%[b], #16]\n\t"
        "sdot v13.4s, v4.16b, v0.4b[1]\n\t"
        "ldr x13, [%[b], #24]\n\t"
        "sdot v16.4s, v4.16b, v0.4b[2]\n\t"
        "add %[a], %[a], #32\n\t"
        "sdot v19.4s, v4.16b, v0.4b[3]\n\t"
        "ins v3.d[1], x13\n\t"
        "sdot v22.4s, v4.16b, v1.4b[0]\n\t"
        "add %[b], %[b], #48\n\t"
        "sdot v25.4s, v4.16b, v1.4b[1]\n\t"
        "sdot v28.4s, v4.16b, v1.4b[2]\n\t"
        "sdot v31.4s, v4.16b, v1.4b[3]\n\t"
        "3:\n\t"
        "st1 {v8.4s, v9.4s, v10.4s}, [%[c]], #48\n\t"
        "st1 {v11.4s, v12.4s, v13.4s}, [%[c]], #48\n\t"
        "st1 {v14.4s, v15.4s, v16.4s}, [%[c]], #48\n\t"
        "st1 {v17.4s, v18.4s, v19.4s}, [%[c]], #48\n\t"
        "st1 {v20.4s, v21.4s, v22.4s}, [%[c]], #48\n\t"
        "st1 {v23.4s, v24.4s, v25.4s}, [%[c]], #48\n\t"
        "st1 {v26.4s, v27.4s, v28.4s}, [%[c]], #48\n\t"
        "st1 {v29.4s, v30.4s, v31.4s}, [%[c]], #48\n\t"
        : [a] "+r"(a), [b] "+r"(b), [n] "+r"(nk4), [c] "+r"(c)
        :
        : "memory", "cc", "x9", "x10", "x11", "x12", "x13", "v0", "v1", "v2", "v3", "v4", "v5", "v6", "v7", "v8", "v9", "v10",
          "v11", "v12", "v13", "v14", "v15", "v16", "v17", "v18", "v19", "v20", "v21", "v22", "v23", "v24", "v25", "v26", "v27",
          "v28", "v29", "v30", "v31");
}

void kern_8x12_a78(const int8_t *a, const int8_t *b, int64_t nk4, int32_t *c)
{
	kern_8x12(a, b, nk4, c);
}

void kern_8x12_a55_asm(const int8_t *a, const int8_t *b, int64_t nk4, int32_t *c)
{
	kern_8x12_a55(a, b, nk4, c);
}
