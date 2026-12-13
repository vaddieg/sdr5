/*
 * sdr5_cell.c — on-device LTE capture + PSS/SSS/MIB/SIB1 decode (Board A).
 *
 * Stage 1 (implemented): capture IQ into PSRAM + PSS detection (frame timing +
 * PCI mod 3). Stages 2-5 (SSS, MIB, SIB1 PLMN, operator name) build on the
 * same captured buffer and are added incrementally.
 *
 * All DSP is integer (the C5 has no FPU). It is not real-time; a full scan of
 * one frequency takes a few seconds, which is acceptable.
 */
#include "sdr5_cell.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "sdr5_rx.h"
#include "sdr5_stream.h" /* sdr5_dbg */

/* rate_code -> sample rate in Msps (SDR_RATE_10M=3 ... SDR_RATE_80M=0). */
static int rate_to_mhz(unsigned rate_code) {
    switch (rate_code) {
    case 0: return 80; /* SDR_RATE_80M */
    case 1: return 40; /* SDR_RATE_40M */
    case 2: return 20; /* SDR_RATE_20M */
    case 3: return 10; /* SDR_RATE_10M */
    default: return 10;
    }
}

static int16_t *s_iq;      /* I,Q interleaved (PSRAM on Board A) */
static int      s_n;       /* samples captured */
static int      s_rate_mhz;
static int      s_pss_peak;  /* best PSS sample position */
static int      s_pss_root;  /* 0/1/2 (PCI mod 3) */

const int16_t *sdr5_cell_iq(void) { return s_iq; }
int sdr5_cell_nsamples(void) { return s_n; }
int sdr5_cell_rate_mhz(void) { return s_rate_mhz; }

/* 10-bit two's-complement field -> signed int16. */
static int16_t s10(int v) { v &= 0x3FF; return (int16_t)((v << 6) >> 6); }

int sdr5_cell_capture(unsigned freq_mhz, unsigned n_ms, unsigned rate_code) {
    int rate_mhz = rate_to_mhz(rate_code);
    int target = (int)((long)n_ms * (long)rate_mhz * 1000L); /* ms * Msps * 1000 = samples */
    if (target <= 0) return 0;
    if (target > 1500000) target = 1500000; /* ~6 MB int16-IQ cap (fits 8 MB PSRAM) */

    /* Free the previous buffer FIRST so the whole PSRAM pool is available for
     * this (large) allocation. */
    if (s_iq) { heap_caps_free(s_iq); s_iq = NULL; }
    int16_t *buf = heap_caps_malloc((size_t)target * 2 * sizeof(int16_t), MALLOC_CAP_SPIRAM);
    if (!buf) { sdr5_dbg("cell_cap alloc FAIL (%d samples)\n", target); return 0; }
    s_iq = buf;
    s_n = 0;
    s_rate_mhz = rate_mhz;

    /* Narrow the digital LPF for the cellular band: the default (widest) lets
     * out-of-band interferers into the correlation and creates spurious peaks. */
    sdr_lpf(12);
    if (!sdr_tune(freq_mhz)) { sdr5_dbg("cell_cap tune FAIL\n"); return 0; }
    vTaskDelay(pdMS_TO_TICKS(60)); /* let the LO/DC settle */

    const uint32_t *s = NULL;
    uint32_t us = 0;
    int captured = 0;
    while (captured < target) {
        unsigned chunk = (unsigned)(target - captured);
        if (chunk > SDR_MAX_SAMPLES) chunk = SDR_MAX_SAMPLES;
        sdr_status_t st = sdr_capture(chunk, rate_code, &s, &us);
        if (st != SDR_OK || !s) { sdr5_dbg("cell_cap sdr_capture st=%d n=%d\n", (int)st, captured); break; }
        for (unsigned i = 0; i < chunk; i++) {
            uint32_t w = s[i];
            s_iq[2 * captured + 2 * i]     = s10((int)w);          /* I */
            s_iq[2 * captured + 2 * i + 1] = s10((int)(w >> 10));  /* Q (stored -Q) */
        }
        captured += (int)chunk;
    }
    s_n = captured;
    return captured;
}

/* ---------- Stage 1: PSS detection ---------- */

#define PSS_N 62
static const int s_pss_roots[3] = {25, 29, 34};

/* Generate a Zadoff-Chu PSS for root u into int16 (Q3, +-8). The scale is
 * small on purpose: the correlation is a 62-tap MAC, and squaring the
 * accumulator (for the power) must stay well inside int32/int64 without
 * overflow, even summed over ~10^5 positions. Relative scale is irrelevant for
 * peak-vs-noise detection. */
static void gen_pss(int u, int16_t *re, int16_t *im) {
    for (int n = 0; n < PSS_N; n++) {
        double angle;
        if ((u & 1) == 0) angle = -M_PI * (double)u * (double)n * (double)(n + 1) / (double)PSS_N;
        else              angle = -M_PI * (double)u * (double)n * (double)n / (double)PSS_N;
        re[n] = (int16_t)lrint(cos(angle) * 8.0);
        im[n] = (int16_t)lrint(sin(angle) * 8.0);
    }
}

/* Correlate the IQ buffer against all 3 PSS roots; report the strongest hit.
 * Two-stage: a coarse stride to find the region, then a fine pass around it.
 * Returns true if a plausible peak was found (power well above the mean). */
bool sdr5_cell_find_pss(sdr5_cell_result_t *out) {
    if (s_n < PSS_N * 2) return false;
    int16_t pr[3][PSS_N], pi[3][PSS_N];
    for (int r = 0; r < 3; r++) gen_pss(s_pss_roots[r], pr[r], pi[r]);

    const int16_t *iq = s_iq;
    int n = s_n;
    int maxpos = -1;
    int64_t maxpow = 0;
    int64_t sum = 0; int64_t cnt = 0;

    /* Coarse pass (stride 4) over all positions and roots. The per-tap
     * accumulate stays int32 (62 taps x ~2^24 fits); only the final power is
     * computed in int64 to avoid squaring overflow. */
    for (int p = 0; p + PSS_N <= n; p += 4) {
        for (int r = 0; r < 3; r++) {
            int32_t acc_re = 0, acc_im = 0;
            for (int k = 0; k < PSS_N; k++) {
                int16_t x = iq[2 * (p + k)], y = iq[2 * (p + k) + 1];
                acc_re += (int32_t)x * pr[r][k] - (int32_t)y * pi[r][k];
                acc_im += (int32_t)x * pi[r][k] + (int32_t)y * pr[r][k];
            }
            int64_t pow = (int64_t)acc_re * acc_re + (int64_t)acc_im * acc_im;
            sum += pow; cnt++;
            if (pow > maxpow) { maxpow = pow; maxpos = p; s_pss_root = r; }
        }
    }
    if (maxpos < 0) return false;

    /* Fine pass: +-24 samples around the coarse peak. */
    maxpow = 0;
    int lo = maxpos - 24, hi = maxpos + 24;
    if (lo < 0) lo = 0;
    if (hi > n - PSS_N) hi = n - PSS_N;
    for (int p = lo; p <= hi; p++) {
        for (int r = 0; r < 3; r++) {
            int32_t acc_re = 0, acc_im = 0;
            for (int k = 0; k < PSS_N; k++) {
                int16_t x = iq[2 * (p + k)], y = iq[2 * (p + k) + 1];
                acc_re += (int32_t)x * pr[r][k] - (int32_t)y * pi[r][k];
                acc_im += (int32_t)x * pi[r][k] + (int32_t)y * pr[r][k];
            }
            int64_t pow = (int64_t)acc_re * acc_re + (int64_t)acc_im * acc_im;
            if (pow > maxpow) { maxpow = pow; maxpos = p; s_pss_root = r; }
        }
    }

    /* Sanity: peak should stand well above the mean correlation power. */
    int64_t mean = cnt ? sum / cnt : 0;
    bool found = maxpow > 16 * mean && maxpow > 1000;

    sdr5_dbg("pss peak=%lld mean=%lld pos=%d root=%d found=%d\n",
             (long long)maxpow, (long long)mean, maxpos, s_pss_root, (int)found);
    s_pss_peak = maxpos;
    if (out) {
        out->sync_ok = found;
        out->pci = found ? s_pss_root : -1; /* PCI mod 3 so far */
    }
    return found;
}

/* Full scan of one centre frequency. Stage 1 (PSS) implemented; later stages
 * (SSS/MIB/SIB1) will be added here. */
bool sdr5_cell_scan(unsigned freq_mhz, sdr5_cell_result_t *out) {
    memset(out, 0, sizeof(*out));
    out->freq_mhz = freq_mhz;
    out->pci = -1;
    int n = sdr5_cell_capture(freq_mhz, 120, 3 /* SDR_RATE_10M */);
    if (n <= 0) return false;
    sdr5_cell_find_pss(out);
    return true;
}
