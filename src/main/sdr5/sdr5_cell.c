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

/* 10-bit two's-complement field -> signed int16. Must sign-extend bit 9:
 * (v<<6)>>6 does NOT work (the shift runs on 32-bit int, bit 31 never set),
 * so it returned 0..1023 and corrupted negative samples. Match sext10(). */
static int16_t s10(int v) { v &= 0x3FF; return (int16_t)((v ^ 0x200) - 0x200); }

int sdr5_cell_capture(unsigned freq_mhz, unsigned n_ms, unsigned rate_code, int bw, int lpf, int gain) {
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

    /* RF front-end: set the analog bandwidth + digital LPF for the cellular
     * band (a narrower pass-band rejects out-of-band noise/interferers and
     * improves the sync-signal SNR). */
    if (bw >= 0) sdr_bandwidth(bw);
    if (lpf >= 0) sdr_lpf(lpf);
    /* gain: 0 = leave as-is; 255 = AGC; else manual PHY code. */
    if (gain == 255) sdr_gain_set(false, 0);
    else if (gain > 0) sdr_gain_set(true, (unsigned)gain);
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

/* Shared time-domain twiddle table (PSS + SSS both render the 62 sync
 * subcarriers into 667 samples at the fixed 10 Msps cellular rate). Precomputed
 * on the host and stored const in flash (rodata) so it does NOT use the C5
 * internal-RAM BSS, which is guarded against the RF dump buffer. */
#include "sdr5_cell_tw.h"
static int s_sss_len = SDR5_CELL_TW_L; /* time-domain symbol length (samples) */
#define SSS_TW_MAX SDR5_CELL_TW_L
static const int16_t *s_tw_re = sdr5_cell_tw_re;
static const int16_t *s_tw_im = sdr5_cell_tw_im;

/* ---------- Stage 1: PSS detection ---------- */

/* Precomputed time-domain PSS references (667 samples each), const in flash.
 * Index order = {25, 29, 34}; s_pss_root is the index into these. */
static const int16_t *const s_pss_ref_re[3] = {sdr5_pss_re_25, sdr5_pss_re_29, sdr5_pss_re_34};
static const int16_t *const s_pss_ref_im[3] = {sdr5_pss_im_25, sdr5_pss_im_29, sdr5_pss_im_34};

/* Correlate the IQ buffer against all 3 PSS roots; report the strongest hit.
 * Two-stage: a coarse stride to find the region, then a fine pass around it.
 * Returns true if a plausible peak was found (power well above the mean). */
bool sdr5_cell_find_pss(sdr5_cell_result_t *out) {
    if (s_n < s_sss_len * 2) return false;

    const int16_t *iq = s_iq;
    int n = s_n;
    int maxpos = -1;
    int64_t maxpow = 0;
    int64_t sum = 0; int64_t cnt = 0;

    /* Coarse pass (stride 8) over all positions and roots. Per-tap accumulate
     * stays int32 (667 taps x ~2^24 fits); only the final power is int64. */
    for (int p = 0; p + s_sss_len <= n; p += 8) {
        for (int r = 0; r < 3; r++) {
            const int16_t *re = s_pss_ref_re[r];
            const int16_t *im = s_pss_ref_im[r];
            int32_t acc_re = 0, acc_im = 0;
            for (int k = 0; k < s_sss_len; k++) {
                int16_t x = iq[2 * (p + k)], y = iq[2 * (p + k) + 1];
                acc_re += (int32_t)x * re[k] - (int32_t)y * im[k];
                acc_im += (int32_t)x * im[k] + (int32_t)y * re[k];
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
    if (hi > n - s_sss_len) hi = n - s_sss_len;
    for (int p = lo; p <= hi; p++) {
        for (int r = 0; r < 3; r++) {
            const int16_t *re = s_pss_ref_re[r];
            const int16_t *im = s_pss_ref_im[r];
            int32_t acc_re = 0, acc_im = 0;
            for (int k = 0; k < s_sss_len; k++) {
                int16_t x = iq[2 * (p + k)], y = iq[2 * (p + k) + 1];
                acc_re += (int32_t)x * re[k] - (int32_t)y * im[k];
                acc_im += (int32_t)x * im[k] + (int32_t)y * re[k];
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
        out->nid2 = found ? (s_pss_root + 1) % 3 : -1; /* roots {25,29,34} -> {1,2,0} */
    }
    return found;
}

/* ---- Stage 2: SSS (full PCI) -------------------------------------------- */
/* The 3 length-31 m-sequences (36.211 6.11.2.1), stored as +-1. */
static int8_t s_st[31], s_ct[31], s_zt[31];
static int   s_sss_init = 0;
static void sss_init(void) {
    int xs[31], xc[31], xz[31];
    for (int i = 0; i < 5; i++) xs[i] = xc[i] = xz[i] = 0;
    xs[4] = xc[4] = xz[4] = 1;
    for (int n = 5; n < 31; n++) {
        xs[n] = (xs[n-3] + xs[n-5]) & 1;
        xc[n] = (xc[n-2] + xc[n-5]) & 1;
        xz[n] = (xz[n-1] + xz[n-3] + xz[n-4] + xz[n-5]) & 1;
    }
    for (int i = 0; i < 31; i++) { s_st[i] = xs[i] ? -1 : 1; s_ct[i] = xc[i] ? -1 : 1; s_zt[i] = xz[i] ? -1 : 1; }
    s_sss_init = 1;
}

/* Build the TIME-domain SSS (int16) for a candidate cell at the capture rate.
 * F[62] is the BPSK subcarrier sequence (36.211); rendered as an OFDM symbol
 * sampled at s_rate_mhz Msps. Verified on the host against the 36.211 reference. */
static void sss_seq(int nid1, int nid2, int sub5, int16_t *re, int16_t *im) {
    int qp = nid1 / 30;
    int q = (nid1 + qp * (qp + 1) / 2) / 30;
    int mp = nid1 + q * (q + 1) / 2;
    int m0 = mp % 31;
    int m1 = (m0 + mp / 31 + 1) % 31;
    int8_t F[62];
    for (int n = 0; n < 31; n++) {
        F[2 * n]     = (int8_t)(s_st[(n + (sub5 ? m1 : m0)) % 31] * s_ct[(n + nid2) % 31]);
        F[2 * n + 1] = (int8_t)(s_st[(n + (sub5 ? m0 : m1)) % 31] * s_ct[(n + nid2 + 3) % 31]
                                * s_zt[(n + (sub5 ? m1 % 8 : m0 % 8)) % 31]);
    }
    for (int n = 0; n < s_sss_len; n++) {
        int32_t ar = 0, ai = 0;
        for (int k = 0; k < 62; k++) {
            ar += (int32_t)F[k] * s_tw_re[k * SSS_TW_MAX + n];
            ai += (int32_t)F[k] * s_tw_im[k * SSS_TW_MAX + n];
        }
        re[n] = (int16_t)(ar >> 6);
        im[n] = (int16_t)(ai >> 6);
    }
}

/* Correlate the captured IQ with one SSS (len samples) over a window; return
 * the best |power| (int64) and its absolute position. */
static int64_t sss_correlate(const int16_t *iq, int lo, int hi,
                             const int16_t *re, const int16_t *im, int *pos) {
    int64_t best = 0; int bp = -1;
    for (int p = lo; p <= hi; p++) {
        int64_t ar = 0, ai = 0;
        for (int k = 0; k < s_sss_len; k++) {
            int16_t x = iq[2 * (p + k)], y = iq[2 * (p + k) + 1];
            ar += (int64_t)x * re[k] + (int64_t)y * im[k];
            ai += (int64_t)y * re[k] - (int64_t)x * im[k];
        }
        int64_t c = ar * ar / s_sss_len + ai * ai / s_sss_len; /* normalise by length */
        if (c > best) { best = c; bp = p; }
    }
    if (pos) *pos = bp;
    return best;
}

bool sdr5_cell_find_sss(sdr5_cell_result_t *out) {
    if (!s_sss_init) sss_init();
    if (!s_pss_peak) return false;
    int n = s_n;
    /* The SSS is one symbol BEFORE the PSS; small window around that offset. */
    int center = s_pss_peak - s_sss_len;
    int lo = center - 100; if (lo < 0) lo = 0;
    int hi = center + 100; if (hi > n - s_sss_len) hi = n - s_sss_len;
    if (hi <= lo) return false;

    /* Static buffers: a 667-sample sequence won't fit the 8 KB task stack. */
    static int16_t re[SSS_TW_MAX], im[SSS_TW_MAX];
    /* Search all (nid1, nid2, subframe) -- the SSS is specific to the PCI. */
    int64_t best = 0; int best_nid1 = -1, best_nid2 = -1, best_sf = 0, best_pos = -1;
    for (int nid2 = 0; nid2 < 3; nid2++)
        for (int nid1 = 0; nid1 < 168; nid1++)
            for (int sf = 0; sf < 2; sf++) {
                sss_seq(nid1, nid2, sf, re, im);
                int p;
                int64_t c = sss_correlate(s_iq, lo, hi, re, im, &p);
                if (c > best) { best = c; best_nid1 = nid1; best_nid2 = nid2; best_sf = sf; best_pos = p; }
            }

    /* Baseline: mean peak of a few wrong groups in the same window. */
    int64_t base = 0;
    for (int g = 10; g < 40; g += 5) {
        sss_seq(g, best_nid2, 0, re, im);
        base += sss_correlate(s_iq, lo, hi, re, im, NULL);
    }
    base /= 6;
    bool ok = best_nid1 >= 0 && best > 8 * base;

    sdr5_dbg("sss nid2=%d nid1=%d sf=%d pos=%d peak/base=%.1f ok=%d\n",
             best_nid2, best_nid1, best_sf, best_pos, (double)best / (double)(base + 1), (int)ok);
    if (out) {
        out->nid2 = best_nid2;
        out->nid1 = ok ? best_nid1 : -1;
        out->sss_ok = ok;
        if (ok) out->pci = 3 * best_nid1 + best_nid2;
    }
    return ok;
}

/* Full scan of one centre frequency. Stage 1 (PSS) + stage 2 (SSS) implemented;
 * later stages (MIB/SIB1) build on the same buffer. */
bool sdr5_cell_scan(unsigned freq_mhz, sdr5_cell_result_t *out) {
    memset(out, 0, sizeof(*out));
    out->freq_mhz = freq_mhz;
    out->pci = -1;
    out->nid1 = -1;
    out->nid2 = -1;
    /* LTE: ~20 MHz analog pass-band, moderate digital LPF, moderate gain. */
    int n = sdr5_cell_capture(freq_mhz, 120, 3 /* SDR_RATE_10M */, 20, 8, 40);
    if (n <= 0) return false;
    sdr5_cell_find_pss(out);
    if (out->sync_ok) sdr5_cell_find_sss(out);
    return true;
}
