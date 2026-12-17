// tools/sib1_c_test.c — host test for src/main/sdr5/sdr5_sib1.c.
// Build: cc -I src/main/sdr5 -I tools sib1_c_test.c src/main/sdr5/sdr5_sib1.c
#include <stdio.h>
#include <string.h>
#include "sdr5_sib1.h"
#include "sib1_vectors.h"

static int hexdig(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

static int hex_to_bytes(const char *hex, uint8_t *buf, int max)
{
    int n = 0;
    for (size_t i = 0; hex[i] && hex[i + 1] && n < max; i += 2) {
        int hi = hexdig(hex[i]), lo = hexdig(hex[i + 1]);
        if (hi < 0 || lo < 0) break;
        buf[n++] = (uint8_t)((hi << 4) | lo);
    }
    return n;
}

static int fails = 0;

int main(void)
{
    static const int wins[] = { 1, 2, 5, 10, 15, 20, 40 };
    static const int per[] = { 8, 16, 32, 64, 128, 256, 512 };
    (void)wins;
    uint8_t buf[512];
    for (int v = 0; v < sib1_n_vectors; v++) {
        const sib1_vec_t *tv = &sib1_vectors[v];
        int len = hex_to_bytes(tv->hex, buf, sizeof buf);
        sdr5_sib1_info_t d;
        bool ok = sdr5_sib1_decode(buf, (size_t)len, &d);
        int errs = 0;
        if (!ok || !d.ok) errs++;
        if (d.n_plmn != tv->n_plmn) errs++;
        for (int i = 0; i < tv->n_plmn && i < SDR5_SIB1_MAX_PLMNS; i++) {
            if (d.mcc[i] != (uint16_t)tv->mcc[i]) errs++;
            if (d.mnc[i] != (uint16_t)tv->mnc[i]) errs++;
            if (d.mnc_digits[i] != (uint8_t)tv->mnc_digits[i]) errs++;
        }
        if (d.tac != (uint16_t)tv->tac) errs++;
        if (d.cell_id != (uint32_t)tv->cell_id) errs++;
        if ((int)d.barred != tv->barred) errs++;
        if ((int)d.intra_freq_resel != tv->intra) errs++;
        if ((int)d.csg_indication != tv->csg_ind) errs++;
        if (tv->csg_ind && d.csg_id != (uint32_t)tv->csg_id) errs++;
        if (d.q_rx_lev_min != (int8_t)tv->qmin) errs++;
        if (d.q_rx_lev_min_offset != (int8_t)tv->qoff) errs++;
        if (d.p_max != (int8_t)tv->pmax) errs++;
        if (d.band != (uint8_t)tv->band) errs++;
        if (d.value_tag != (uint8_t)tv->tag) errs++;
        if (d.n_sib != (uint8_t)tv->n_sib) errs++;
        for (int i = 0; i < tv->n_sib && i < 16; i++) {
            if (d.sibs[i] != (uint8_t)tv->sibs[i]) errs++;
        }
        int wexp = 0;
        const char *w = tv->window;
        while (*w == 'm' || *w == 's') w++;
        while (*w) wexp = wexp * 10 + (*w++ - '0');
        if (d.si_window_ms != (uint8_t)wexp) errs++;
        if (d.si_period_frames != (uint8_t)per[tv->period]) errs++;

        if (errs) {
            fails++;
            printf("FAIL %s (%d field mismatches)\n", tv->name, errs);
            printf("   got: nplmn=%d mcc=%d mnc=%d tac=%u cell=%u barred=%d qmin=%d pmax=%d band=%d tag=%d window=%d period=%d nsib=%d\n",
                   d.n_plmn, d.mcc[0], d.mnc[0], d.tac, d.cell_id, d.barred,
                   d.q_rx_lev_min, d.p_max, d.band, d.value_tag, d.si_window_ms,
                   d.si_period_frames, d.n_sib);
        } else {
            printf("OK   %s\n", tv->name);
        }
    }
    printf("\n%s (%d/%d)\n", fails ? "SOME FAILED" : "ALL PASS", sib1_n_vectors - fails, sib1_n_vectors);
    return fails ? 1 : 0;
}
