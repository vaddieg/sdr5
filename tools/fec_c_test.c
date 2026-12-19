// fec_c_test.c — host validation of src/main/sdr5/sdr5_fec.c against the
// Python reference (tools/lte_fec_ref.py). Reads the binary vectors written
// by tools/gen_fec_vectors.py.
//
// Build: cc -std=c11 -O2 -Wall -Wextra -I src/main/sdr5 tools/fec_c_test.c \
//            src/main/sdr5/sdr5_fec.c -o /tmp/fec_c_test
// Run:   /tmp/fec_c_test /tmp/fec_vectors.bin
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "sdr5_fec.h"

static int read_exact(FILE *f, void *p, size_t n)
{
    return fread(p, 1, n, f) == n;
}

int main(int argc, char **argv)
{
    const char *path = argc > 1 ? argv[1] : "/tmp/fec_vectors.bin";
    FILE *f = fopen(path, "rb");
    if (!f) { perror(path); return 1; }
    unsigned magic = 0, ncases = 0;
    if (!read_exact(f, &magic, 4) || magic != 0x46454331u) {
        fprintf(stderr, "bad magic\n");
        return 1;
    }
    if (!read_exact(f, &ncases, 4)) { fprintf(stderr, "bad header\n"); return 1; }

    int pass = 0, fail = 0;
    for (unsigned c = 0; c < ncases; c++) {
        int K, rv, E, exp_iters;
        if (!read_exact(f, &K, 4) || !read_exact(f, &rv, 4) ||
            !read_exact(f, &E, 4) || !read_exact(f, &exp_iters, 4)) {
            fprintf(stderr, "truncated case %u\n", c);
            return 1;
        }
        int16_t *llrs = malloc((size_t)E * sizeof(int16_t));
        int16_t *exp_demi = malloc((size_t)3 * (K + 4) * sizeof(int16_t));
        uint8_t *exp_bits = malloc((size_t)K);
        if (!llrs || !exp_demi || !exp_bits) { fprintf(stderr, "oom\n"); return 1; }
        if (!read_exact(f, llrs, (size_t)E * 2) ||
            !read_exact(f, exp_demi, (size_t)3 * (K + 4) * 2) ||
            !read_exact(f, exp_bits, (size_t)K)) {
            fprintf(stderr, "truncated case %u body\n", c);
            return 1;
        }

        int16_t *wb = malloc((size_t)3 * 1024 * 2 * sizeof(int16_t));
        int16_t *demi = malloc((size_t)3 * (K + 4) * sizeof(int16_t));
        int sb = sdr5_tdec_scratch_bytes(K);
        void *scratch = malloc((size_t)sb);
        uint8_t *bits = malloc((size_t)K);
        sdr5_rm_t rm;
        sdr5_rm_init(&rm, K, rv, wb);
        for (int i = 0; i < E; i++) sdr5_rm_push(&rm, llrs[i]);
        sdr5_rm_finish(&rm, demi);
        int demi_ok = memcmp(demi, exp_demi, (size_t)3 * (K + 4) * 2) == 0;

        sdr5_tdec_t d;
        sdr5_tdec_init(&d, K, scratch);
        int it = sdr5_tdec_decode(&d, demi, 8, bits);
        int bits_ok = memcmp(bits, exp_bits, (size_t)K) == 0;
        int iter_ok = (it == exp_iters);

        int ok = demi_ok && bits_ok && iter_ok;
        printf("case %2u K=%4d rv=%d E=%5d: demi=%s bits=%s iters=%d/%d %s\n",
               c, K, rv, E, demi_ok ? "ok" : "BAD", bits_ok ? "ok" : "BAD",
               it, exp_iters, ok ? "PASS" : "FAIL");
        if (ok) pass++; else fail++;
        free(llrs); free(exp_demi); free(exp_bits);
        free(wb); free(demi); free(scratch); free(bits);
    }
    fclose(f);
    printf("%d/%d cases passed\n", pass, pass + fail);
    return fail ? 1 : 0;
}
