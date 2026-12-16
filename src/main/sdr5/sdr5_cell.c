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
#include "sdr5_trig.h"   /* const Q15 sin/cos tables for the CFO de-rotation */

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
            /* Q: the dump's Q field arrives negated (RX-side convention). Negating it
             * again here restores the true sign for the correlators. Measured with the
             * board's own LTE burst, whose PSS root is known (u = 34): the detector's
             * best correlation came out at root index 1 = u 29, and conjugation maps a
             * Zadoff-Chu root u to 63 - u (63 - 34 = 29), i.e. the samples reaching the
             * correlator were conjugated relative to the references. The emitter's Q
             * inversion is already compensated in pack10(), so the waveform arrives
             * analytic and only the dump's sign has to be undone. This fixes PSS root
             * selection and SSS correlation together. */
            s_iq[2 * captured + 2 * i + 1] = (int16_t)(-s10((int)(w >> 10)));  /* Q, true sign */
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
/* Shared 667-sample scratch buffers. A 667-sample sequence will not fit the
 * 8 KB task stack, so they live here (BSS). find_sss fills them with the SSS
 * candidate; the CFO search reuses them for its derotated PSS reference (it
 * runs first, and find_sss refills them before use, so they never overlap). */
static int16_t s_re[SSS_TW_MAX], s_im[SSS_TW_MAX];

/* ---------- Stage 1: PSS detection ---------- */

/* Precomputed time-domain PSS references (667 samples each), const in flash.
 * Index order = {25, 29, 34}; s_pss_root is the index into these. Regenerated by
 * tools/gen_cell_tables.py with the correct 36.211 definitions: the LTE PSS is the
 * complex length-63 Zadoff-Chu (an earlier table used a real-valued m-sequence -
 * that is NR's PSS - and mapped the sync subcarriers to 0..61 instead of +/-31). */
static const int16_t *const s_pss_ref_re[3] = {sdr5_pss_re_25, sdr5_pss_re_29, sdr5_pss_re_34};
static const int16_t *const s_pss_ref_im[3] = {sdr5_pss_im_25, sdr5_pss_im_29, sdr5_pss_im_34};

/* Correlate the IQ buffer against all 3 PSS roots; report the strongest hit.
 * Two-stage: a coarse stride to find the region, then a fine pass around it.
 * Returns true if a plausible peak was found (power well above the mean). */
/* Correlation power of one PSS root at one position - the same arithmetic as the
 * coarse/fine passes, factored out for the periodicity check below. */
static int64_t pss_pow_at(int pos, int root) {
    const int16_t *re = s_pss_ref_re[root], *im = s_pss_ref_im[root];
    int32_t acc_re = 0, acc_im = 0;
    for (int k = 0; k < s_sss_len; k++) {
        int16_t x = s_iq[2 * (pos + k)], y = s_iq[2 * (pos + k) + 1];
        acc_re += (int32_t)x * re[k] - (int32_t)y * im[k];
        acc_im += (int32_t)x * im[k] + (int32_t)y * re[k];
    }
    return (int64_t)acc_re * acc_re + (int64_t)acc_im * acc_im;
}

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

    /* Two gates, because a lone correlation spike is not a cell:
     *   - the peak must stand well above the mean correlation power, and
     *   - the same root must RECUR later in the capture. LTE sends PSS once per 5 ms
     *     half-frame, so recurrence is what separates a cell from a noise burst or a
     *     digital artifact.
     *
     * Recurrence is counted as CLUSTERS anywhere in a window after the peak, not at
     * one exact lag. Measured with our own test emitter: its received period is the
     * 5 ms table period plus the emitter's inter-chunk yield, and that gap jitters
     * (tick + scheduling, observed 6.3 ms and 8.09 ms in different runs), so a
     * single-lag check kept failing (best lag 8.2 ms once, 6.3 ms next, pow2 ~0 both
     * times) even though the sync waveform itself was perfect. Counting strong peaks
     * in a window is jitter-tolerant; a real cell puts exactly one cluster at 5 ms.
     * Stride 8 keeps the extra pass cheap (~7 M operations). */
    int64_t mean = cnt ? sum / cnt : 0;
    int clusters = 0;
    int cluster_pos = -1;
    int64_t cluster_pow = 0;   /* strongest repeated correlation peak */
    if (maxpos >= 0) {
        int lo = maxpos + s_rate_mhz * 3500;   /* >= 3.5 ms after the peak */
        int hi = maxpos + s_rate_mhz * 12000;  /* <= 12 ms after the peak */
        if (hi > n - s_sss_len) hi = n - s_sss_len;
        const int gap = s_rate_mhz * 1500;     /* 1.5 ms apart = different transmissions */
        int last = lo - gap;
        for (int p = lo; p <= hi; p += 8) {
            int64_t p2 = pss_pow_at(p, s_pss_root);
            if (p2 <= maxpow / 4) continue;
            if (p - last > gap) { clusters++; last = p; }
            if (p2 > cluster_pow) { cluster_pow = p2; cluster_pos = p; }
        }
    }
    bool periodic = clusters >= 1;
    bool found = maxpow > 16 * mean && maxpow > 1000 && periodic;

    sdr5_dbg("pss peak=%lld mean=%lld pos=%d root=%d clusters=%d cpos=%d clag=%uus cpow=%lld found=%d\n",
             (long long)maxpow, (long long)mean, maxpos, s_pss_root, clusters, cluster_pos,
             cluster_pos >= 0 ? (unsigned)((cluster_pos - maxpos) / (unsigned)s_rate_mhz) : 0u,
             (long long)cluster_pow, (int)found);
    s_pss_peak = maxpos;
    if (out) {
        out->sync_ok = found;
        /* Roots are stored in the order {25, 29, 34}; those mean NID2 = {2, 1, 0}
         * (36.211 6.11.3.2 uses u = 34 for NID2 = 0, 29 for 1, 25 for 2 - the
         * difference 34 - 25 = 9 divides 63, which is why 34 and 25 correlate
         * strongly with each other). */
        out->nid2 = found ? 2 - s_pss_root : -1;
    }
    return found;
}

/* ---- Carrier frequency offset (CFO) estimation and correction ------------
 * The two boards run independent crystals. At 2.5 GHz a mere ~14 ppm mismatch
 * is a ~35 kHz carrier offset; over one 667-sample (66.7 us) sync symbol that
 * is several full phase turns. The SSS matched filter (a 667-tap correlation)
 * loses ~8x to that (Dirichlet-kernel sinc loss), which is exactly why the
 * board's own LTE burst - a perfect PSS, correct NID2 - reported peak/base
 * only 3.2 against the 8x gate. The PSS survives because its gate (16x mean)
 * is more lenient, so frame timing is fine; only the SSS needs the offset
 * removed.
 *
 * The offset is estimated by sliding the SAME non-conjugate PSS correlation
 * find_pss uses (valid at the detected root for every NID2) over a small
 * position window and a frequency grid. The position slide matters: with a
 * large offset find_pss's peak can sit tens of samples off the true symbol,
 * and a fixed-window estimate then locks onto a Dirichlet alias (measured on
 * the test burst: -3.8 kHz instead of the true -34 kHz). All DSP below is
 * integer; the sin/cos tables live in sdr5_trig.h as const flash arrays (the
 * C5 BSS guard leaves almost no internal-RAM headroom for new statics). */

/* Power of the non-conjugate PSS correlation at one position against a
 * pre-derotated reference. Same arithmetic as the coarse PSS pass. */
static int64_t corr_taps(int p, const int16_t *gre, const int16_t *gim, int taps) {
    int64_t ar = 0, ai = 0;
    for (int k = 0; k < taps; k++) {
        int16_t x = s_iq[2 * (p + k)], y = s_iq[2 * (p + k) + 1];
        ar += (int64_t)x * gre[k] - (int64_t)y * gim[k];
        ai += (int64_t)x * gim[k] + (int64_t)y * gre[k];
    }
    return ar * ar + ai * ai;
}

static int64_t cfo_corr(int p, const int16_t *gre, const int16_t *gim) {
    return corr_taps(p, gre, gim, s_sss_len);
}

/* gre/gim = pss_ref[root] derotated by hz (Q32 phase accumulator +
 * 256-entry Q15 tables). der = exp(-j*2*pi*hz*k/FS) = c - j*s. */
static void cell_build_ref(int hz, int root, int16_t *gre, int16_t *gim) {
    const int16_t *re = s_pss_ref_re[root], *im = s_pss_ref_im[root];
    const int64_t den = (int64_t)s_rate_mhz * 1000000LL;
    uint32_t dphi = (uint32_t)(((int64_t)hz * 4294967296LL) / den);
    uint32_t phase = 0;
    for (int k = 0; k < s_sss_len; k++) {
        uint32_t idx = phase >> 24;
        int32_t c = sdr5_cos[idx], s = sdr5_sin[idx];
        gre[k] = (int16_t)(((int32_t)re[k] * c + (int32_t)im[k] * s) >> 15);
        gim[k] = (int16_t)(((int32_t)im[k] * c - (int32_t)re[k] * s) >> 15);
        phase += dphi;
    }
}

static void cfo_build_ref(int hz, int16_t *gre, int16_t *gim) {
    cell_build_ref(hz, s_pss_root, gre, gim);
}

/* Estimate the carrier offset in Hz. anchor = the PSS peak find_pss reported. */
static int sdr5_cell_cfo_estimate(int anchor) {
    int best_hz = 0, best_pos = anchor;
    int64_t best = 0;
    /* Coarse: -120..+120 kHz in 2 kHz steps (the matched-filter main lobe is
     * +-FS/L = +-15 kHz wide, so 2 kHz never skips the peak), positions
     * anchor+-96 in steps of 4. The slide matters: with an offset of a few
     * tens of kHz the non-conjugate PSS peak sits tens of samples off the
     * true symbol start (measured on the test burst: -3.8 kHz instead of
     * the true -34 kHz at a +-20 slide), and a narrower slide leaves the
     * SSS window off (peak/base 3 vs gate 8). +-120 kHz covers ~20 ppm at
     * 6 GHz plus the wide stage's residual. */
    for (int hz = -120000; hz <= 120000; hz += 2000) {
        cfo_build_ref(hz, s_re, s_im);
        for (int p = anchor - 96; p <= anchor + 96; p += 4) {
            if (p < 0 || p + s_sss_len > s_n) continue;
            int64_t pw = cfo_corr(p, s_re, s_im);
            if (pw > best) { best = pw; best_hz = hz; best_pos = p; }
        }
    }
    /* Fine: +-2 kHz in 200 Hz steps, position best_pos+-6 in steps of 2. */
    for (int hz = best_hz - 2000; hz <= best_hz + 2000; hz += 200) {
        cfo_build_ref(hz, s_re, s_im);
        for (int p = best_pos - 6; p <= best_pos + 6; p += 2) {
            if (p < 0 || p + s_sss_len > s_n) continue;
            int64_t pw = cfo_corr(p, s_re, s_im);
            if (pw > best) { best = pw; best_hz = hz; best_pos = p; }
        }
    }
    return best_hz;
}

/* De-rotate samples [start, start+len) of s_iq in place by hz. The SSS
 * correlator is phase-invariant, so the phase reference (here 0 at `start`)
 * does not matter - only that the ramp is removed. */
static void sdr5_cell_derotate(int start, int len, int hz) {
    if (start < 0) { len += start; start = 0; }
    if (len > s_n - start) len = s_n - start;
    const int64_t den = (int64_t)s_rate_mhz * 1000000LL;
    uint32_t dphi = (uint32_t)(((int64_t)hz * 4294967296LL) / den);
    uint32_t phase = 0;
    for (int i = 0; i < len; i++) {
        int n = start + i;
        uint32_t idx = phase >> 24;
        int32_t c = sdr5_cos[idx], s = sdr5_sin[idx];
        int16_t x = s_iq[2 * n], y = s_iq[2 * n + 1];
        s_iq[2 * n]     = (int16_t)(((int32_t)x * c + (int32_t)y * s) >> 15);
        s_iq[2 * n + 1] = (int16_t)(((int32_t)y * c - (int32_t)x * s) >> 15);
        phase += dphi;
    }
}

/* ---- Wide frequency-offset search ----------------------------------------
 * The receiver tunes in WHOLE MHz only (measured: `chan` = MHz on the C5),
 * while an LTE carrier sits anywhere on the 100 kHz EARFCN raster - so a real
 * cell is almost never centred in the capture, and can be up to +-500 kHz
 * away from DC. The baseband detectors need the carrier within ~15 kHz of DC
 * (the 667-sample matched filter loses coherence beyond that) and the CFO
 * trim only covers +-120 kHz, so a cell off-centre was previously invisible.
 * This stage pulls any burst in the pass-band onto DC before detection:
 *   1. sdr5_cell_anchor(): lag autocorrelation. z[p+k]*conj(z[p+k+L]) makes
 *      the carrier offset a CONSTANT phase factor - the magnitude is exactly
 *      offset-immune. The lag itself is searched (4..9 ms in 0.2 ms steps):
 *      a real cell repeats every 5 ms (+ppm), but the CPU-paced test emitter
 *      runs at ~1.83 MS/s, so its burst repeats every ~8.2 ms (measured:
 *      clag=8204us). Wherever a symbol repeats, the magnitude plateau spans
 *      symbol_len - taps (~467 samples wide), so the peak marks the symbol's
 *      span, not just a point.
 *   2. sdr5_cell_offset_estimate(): the FULL 667-tap derotated-PSS correlation
 *      across every possible symbol start inside that plateau (anchor-499
 *      .. anchor+32, stride 8) and a +-1.25 MHz grid at 15 kHz (whole-MHz
 *      tuning worst case +-500 kHz + headroom over the 1 MHz hardware-test
 *      offset), refined +-4 kHz / 500 Hz. Full taps matter: a 134-tap partial
 *      correlation is NOT discriminative - measured on the real capture, TX
 *      chunk-edge artifacts beat the true PSS replica ~200x with partial
 *      taps, while full taps invert that (PSS ~1e15 vs edges ~5e12).
 *   3. sdr5_cell_wide_verify(): a greedy 2-D grid will occasionally lock a
 *      SPURIOUS peak (TX chunk edge, noise) that is stronger than the true
 *      one (measured: -155 kHz / wrong root / +1000 samples on the raw
 *      capture). The fix is periodicity: the same (hz, root) must reproduce
 *      the correlation at pos +- period (the lag the anchor stage measured).
 *      The true burst recurs exactly, spurious peaks do not.
 *      Convention matches sdr5_cell_cfo_estimate: the returned hz is the
 *      content offset of s_iq, removed by sdr5_cell_derotate(0, s_n, hz). */

static int sdr5_cell_anchor(int *lag_out) {
    const int taps = 200;
    int bestp = -1, bestlag = -1;
    int64_t best = 0;
    for (int lag = s_rate_mhz * 4000; lag <= s_rate_mhz * 9000; lag += s_rate_mhz * 200) {
        if (s_n < lag + taps + 1) continue;
        for (int p = 0; p + lag + taps <= s_n; p += 64) {
            int64_t ar = 0, ai = 0;
            for (int k = 0; k < taps; k++) {
                int x = s_iq[2 * (p + k)], y = s_iq[2 * (p + k) + 1];
                int u = s_iq[2 * (p + lag + k)], v = s_iq[2 * (p + lag + k) + 1];
                ar += (int64_t)x * u + (int64_t)y * v;   /* z * conj(z shifted by lag) */
                ai += (int64_t)y * u - (int64_t)x * v;
            }
            int64_t mag = ar * ar + ai * ai;
            if (mag > best) { best = mag; bestp = p; bestlag = lag; }
        }
    }
    *lag_out = bestlag;
    return bestp;
}

/* Returns the offset in Hz (or -2000000 = nothing found); *pos_out = refined
 * PSS-symbol position. */
static int sdr5_cell_offset_estimate(int anchor, int lag, int *pos_out) {
    int best_hz = -2000000, best_p = -1, best_root = -1;
    int64_t best = -1;
    /* The anchor plateau marks positions whose 200-tap window lies INSIDE a
     * repeating symbol - that can be the PSS symbol OR its neighbour SSS
     * (they repeat with the same period and have similar energy; the
     * measured SSS..PSS symbol spacing is ~713..714 samples), so the coarse
     * window covers +-1100 around the anchor: either neighbour's PSS start
     * is inside it. */
    const int lo = anchor - 1100;
    const int hi = anchor + 1100;
    /* 15 kHz grid vs main lobe +-FS/L = +-15 kHz: worst mismatch half a
     * step (7.5 kHz), recovered by the fine pass below. */
    for (int hz = -1250000; hz <= 1250000; hz += 15000) {
        for (int r = 0; r < 3; r++) {
            cell_build_ref(hz, r, s_re, s_im);
            for (int p = lo; p <= hi; p += 8) {
                if (p < 0 || p + s_sss_len > s_n) continue;
                int64_t pw = corr_taps(p, s_re, s_im, s_sss_len);
                if (pw > best) { best = pw; best_hz = hz; best_p = p; best_root = r; }
            }
        }
    }
    if (best_root < 0) return -2000000;
    /* Fine: +-7.5 kHz (coarse step is 15 kHz) in 500 Hz steps. */
    for (int hz = best_hz - 7500; hz <= best_hz + 7500; hz += 500) {
        cell_build_ref(hz, best_root, s_re, s_im);
        for (int p = best_p - 32; p <= best_p + 32; p += 2) {
            if (p < 0 || p + s_sss_len > s_n) continue;
            int64_t pw = corr_taps(p, s_re, s_im, s_sss_len);
            if (pw > best) { best = pw; best_hz = hz; best_p = p; }
        }
    }
    /* Periodicity verification (see stage 3 in the section comment). The
     * recurrence position is searched +-100: the CPU-paced test emitter
     * paces each chunk at a slightly different rate (measured periods
     * 82005/82056/81933 samples), so the burst drifts +-50 samples per
     * period, and real cells carry their own timing jitter. */
    cell_build_ref(best_hz, best_root, s_re, s_im);
    int64_t p1 = 0, p2 = 0;
    for (int p = best_p - 100; p <= best_p + 100; p += 4) {
        if (p < 0 || p + s_sss_len > s_n) continue;
        int64_t q = corr_taps(p, s_re, s_im, s_sss_len);
        if (q > p1) p1 = q;
    }
    for (int dir = -1; dir <= 1; dir += 2) {
        int base = best_p + dir * lag;
        for (int p = base - 100; p <= base + 100; p += 4) {
            if (p < 0 || p + s_sss_len > s_n) continue;
            int64_t q = corr_taps(p, s_re, s_im, s_sss_len);
            if (q > p2) p2 = q;
        }
    }
    if (p2 * 2 < p1) return -2000000;  /* no recurrence -> spurious */
    *pos_out = best_p;
    return best_hz;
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
 * the best |power| (int64) and its absolute position.
 *
 * NON-CONJUGATE (sum z*ref, same arithmetic as the PSS pass) - this matters.
 * sdr5_cell_capture stores s_iq = I - j*Q_raw, i.e. the CONJUGATE of the
 * received baseband (the capture negates Q; see the s10()/IQ extraction above).
 * A conjugate matched filter (sum z*conj(ref)) is only correct for the raw
 * (non-conjugated) signal, so on this buffer it correlates conj(sss) against
 * conj(ref) and picks the wrong group. Measured end-to-end on a synthetic burst
 * with the board's real ~34 kHz offset: conjugate SSS returned nid1=17 (ratio
 * 2.9, rejected), non-conjugate returns nid1=70 (ratio 13.7, PCI 210). The PSS
 * pass was already non-conjugate, which is why PSS locked (u=34) while SSS
 * never did - the two stages disagreed on conjugation. */
static int64_t sss_correlate(const int16_t *iq, int lo, int hi,
                             const int16_t *re, const int16_t *im, int *pos) {
    int64_t best = 0; int bp = -1;
    for (int p = lo; p <= hi; p++) {
        int64_t ar = 0, ai = 0;
        for (int k = 0; k < s_sss_len; k++) {
            int16_t x = iq[2 * (p + k)], y = iq[2 * (p + k) + 1];
            ar += (int64_t)x * re[k] - (int64_t)y * im[k];
            ai += (int64_t)x * im[k] + (int64_t)y * re[k];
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

    /* Search all (nid1, nid2, subframe) -- the SSS is specific to the PCI. */
    int64_t best = 0; int best_nid1 = -1, best_nid2 = -1, best_sf = 0, best_pos = -1;
    for (int nid2 = 0; nid2 < 3; nid2++)
        for (int nid1 = 0; nid1 < 168; nid1++)
            for (int sf = 0; sf < 2; sf++) {
                sss_seq(nid1, nid2, sf, s_re, s_im);
                int p;
                int64_t c = sss_correlate(s_iq, lo, hi, s_re, s_im, &p);
                if (c > best) { best = c; best_nid1 = nid1; best_nid2 = nid2; best_sf = sf; best_pos = p; }
            }

    /* Baseline: mean peak of a few wrong groups in the same window. */
    int64_t base = 0;
    for (int g = 10; g < 40; g += 5) {
        sss_seq(g, best_nid2, 0, s_re, s_im);
        base += sss_correlate(s_iq, lo, hi, s_re, s_im, NULL);
    }
    base /= 6;
    bool ok = best_nid1 >= 0 && best > 8 * base;
    if (ok && out && out->nid2 >= 0 && best_nid2 != out->nid2) {
        sdr5_dbg("sss nid2 mismatch: pss=%d sss=%d\n", out->nid2, best_nid2);
        ok = false;
    }

    sdr5_dbg("sss nid2=%d nid1=%d sf=%d pos=%d peak/base=%.1f ok=%d\n",
             best_nid2, best_nid1, best_sf, best_pos, (double)best / (double)(base + 1), (int)ok);
    if (out) {
        /* NID2 comes from the PSS root and is authoritative: SSS only adds NID1.
         * An earlier version overwrote nid2 with the SSS winner even when the SSS
         * failed, which reported a wrong NID2 (2) next to a correct PSS (0). If the
         * SSS winner disagrees with the PSS-derived NID2 the cell identity is
         * inconsistent, so it is not accepted. */
        out->nid1 = ok ? best_nid1 : -1;
        out->sss_ok = ok;
        if (ok) {
            out->nid2 = best_nid2;
            out->pci = 3 * best_nid1 + best_nid2;
        }
    }
    return ok;
}

/* Full scan of one centre frequency. Stage 1 (PSS) + stage 2 (SSS) implemented;
 * later stages (MIB/SIB1) build on the same buffer. */
bool sdr5_cell_scan(unsigned freq_mhz, unsigned gain, sdr5_cell_result_t *out) {
    memset(out, 0, sizeof(*out));
    out->freq_mhz = freq_mhz;
    out->pci = -1;
    out->nid1 = -1;
    out->nid2 = -1;
    /* LTE: ~20 MHz analog pass-band, moderate digital LPF, moderate gain. */
    int n = sdr5_cell_capture(freq_mhz, 120, 3 /* SDR_RATE_10M */, 20, 8,
                              (int)(gain ? gain : 40));
    if (n <= 0) return false;
    sdr5_cell_find_pss(out);
    if (!out->sync_ok) return true;   /* no PSS: nothing to decode */

    /* Narrow path: estimate the carrier offset (the CFO search spans only
     * +-120 kHz), derotate the SSS window, and run the SSS matched filter.
     * The ZC PSS is offset-invariant (ideal periodic autocorrelation), so
     * find_pss locks even a MHz off-centre - it is the SSS that exposes the
     * offset, not the PSS. */
    {
        int cfo = sdr5_cell_cfo_estimate(s_pss_peak);
        sdr5_dbg("cfo est %d Hz (anchor %d root %d)\n", cfo, s_pss_peak, s_pss_root);
        sdr5_cell_derotate(s_pss_peak - 850, 1050, cfo);
        sdr5_cell_find_sss(out);
    }
    if (out->sss_ok) return true;     /* decoded */

    /* Wide rescue: the SSS gate failed, so the carrier offset was beyond the
     * narrow CFO window (whole-MHz tuning puts a real cell up to +-500 kHz off
     * DC; the test emitter has been driven +-1 MHz). Re-capture a CLEAN buffer
     * (the narrow pass already derotated a window of this one), then use the
     * wide frequency-offset search to pull the burst onto DC and retry. */
    sdr5_dbg("wide rescue: sss rejected, re-capturing\n");
    n = sdr5_cell_capture(freq_mhz, 120, 3, 20, 8, (int)(gain ? gain : 40));
    if (n <= 0) return true;
    int lag = 0;
    int anc = sdr5_cell_anchor(&lag);
    if (anc >= 0) {
        int pos = 0;
        int hz = sdr5_cell_offset_estimate(anc, lag, &pos);
        if (hz != -2000000) {
            sdr5_dbg("wide est %d Hz pos %d anchor %d lag %d\n", hz, pos, anc, lag);
            sdr5_cell_derotate(0, s_n, hz);
            sdr5_cell_find_pss(out);
            if (out->sync_ok) {
                int cfo = sdr5_cell_cfo_estimate(s_pss_peak);
                sdr5_dbg("cfo est %d Hz (anchor %d root %d)\n", cfo, s_pss_peak, s_pss_root);
                sdr5_cell_derotate(s_pss_peak - 850, 1050, cfo);
                sdr5_cell_find_sss(out);
            }
        }
    }
    return true;
}
