/* Host golden CRCs for vec_ime: cc -O1 -ffp-contract=off -o golden golden.c -lm && ./golden */
#include <stdio.h>
#include <stdlib.h>
#define GOLD0 0
#define GOLD1 0
#define GOLD2 0
#include "../src/gemm_case.h"
int main(void)
{
	struct gemm_case cs[] = {GEMM_CASES};
	for (unsigned i = 0; i < sizeof(cs) / sizeof(cs[0]); i++) {
		struct gemm_case *c = &cs[i];
		uint32_t s = c->seed;
		int8_t *a = malloc(c->M * c->K), *b = malloc(c->K * c->N), *o = malloc(c->M * c->N);
		gemm_fill(a, c->M * c->K, &s);
		gemm_fill(b, c->K * c->N, &s);
		gemm_ref(a, b, o, c->M, c->K, c->N, c->transpose_b);
		printf("#define GOLD%u 0x%08xu /* %s */\n", i, gemm_crc32(o, c->M * c->N), c->name);
	}
	return 0;
}
