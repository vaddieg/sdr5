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
#include "sdr5_fec.h"    /* CRC-24A, turbo decoder, rate dematching (SIB1 PDSCH) */
#include "sdr5_sib1.h"   /* SIB1 UPER parser (PLMN from the decoded transport block) */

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
static int      s_pss_clag;  /* measured repeat period in samples (0 = none) */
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
            /* Scale before accumulating: 450k samples x ~2e13 overflows int64
             * (measured: mean came out NEGATIVE, which made the 16x gate pass
             * trivially). pow >> 8 keeps the sum at ~1e16. */
            sum += pow >> 8; cnt++;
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
    int64_t mean = cnt ? (sum / cnt) << 8 : 0;
    int clusters = 0;
    int cluster_pos = -1;
    int64_t cluster_pow = 0;   /* strongest repeated correlation peak */
    const int gap = s_rate_mhz * 1500;     /* 1.5 ms apart = different transmissions */
    if (maxpos >= 0) {
        /* The strongest peak can sit anywhere in the capture, including near an edge.
         * A PSS recurs every ~5 ms on BOTH sides, so look forward AND backward;
         * counting only forward fails when the global max lands within ~12 ms of the
         * capture end. */
        int win[2][2] = {
            {maxpos + s_rate_mhz * 3500, maxpos + s_rate_mhz * 12000}, /* forward */
            {maxpos - s_rate_mhz * 12000, maxpos - s_rate_mhz * 3500}, /* backward */
        };
        for (int w = 0; w < 2 && clusters < 2; w++) {
            int lo = win[w][0], hi = win[w][1];
            if (hi > n - s_sss_len) hi = n - s_sss_len;
            if (lo < 0) lo = 0;
            if (hi < lo) continue;
            int last = lo - gap;
            for (int p = lo; p <= hi; p += 8) {
                int64_t p2 = pss_pow_at(p, s_pss_root);
                if (p2 <= maxpow / 4) continue;
                if (p - last > gap) { clusters++; last = p; }
                if (p2 > cluster_pow) { cluster_pow = p2; cluster_pos = p; }
            }
        }
    }
    bool periodic = clusters >= 1;
    /* 12x, not 16x: a clean periodic emitter raises the mean (every 5 ms a strong
     * peak, all three roots correlating), so peak/mean sits ~14 for a valid cell.
     * The recurrence gate (clusters) is the real false-positive guard. */
    bool found = maxpow > 12 * mean && maxpow > 1000 && periodic;

    sdr5_dbg("pss peak=%lld mean=%lld pos=%d root=%d clusters=%d cpos=%d clag=%uus cpow=%lld found=%d\n",
             (long long)maxpow, (long long)mean, maxpos, s_pss_root, clusters, cluster_pos,
             cluster_pos >= 0 ? (unsigned)((cluster_pos - maxpos) / (unsigned)s_rate_mhz) : 0u,
             (long long)cluster_pow, (int)found);
    s_pss_peak = maxpos;
    s_pss_clag = (cluster_pos >= 0) ? ((cluster_pos >= maxpos) ? (cluster_pos - maxpos) : (maxpos - cluster_pos)) : 0;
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
        /* Position slide +-24 only. find_pss already refines the peak to +-1
         * sample, and a wider slide is actively harmful: with +-96 the
         * correlation surface has a spurious ridge at (pos+52, hz-34 kHz) that
         * is ~20% STRONGER than the true peak (measured on a real capture), so
         * the grid locked -31..-38 kHz on a signal whose true offset was ~0.
         * The PSS correlation peak does not move with the carrier offset (the
         * offset only attenuates it), so the slide buys nothing. */
        for (int p = anchor - 24; p <= anchor + 24; p += 4) {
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
    /* Phase refinement via the repeat-period autocorrelation. The grid
     * argmax above is a NOISY measurement: the 63-tap PSS main lobe is
     * +-15 kHz wide and at weak SNR different captures lock 1-7 kHz apart on
     * the same link, which is fatal for PBCH. But for the periodic content
     * z[n]*conj(z[n+lag]) = |z|^2 e^{-j2pi*cfo*lag/FS}, so the ANGLE of that
     * sum at the measured PSS period (find_pss's cluster lag) is exactly
     * -2pi*cfo*lag/FS - to within the 2pi ambiguity (FS/lag ~ 120-250 Hz at
     * the 4-8 ms periods). The candidate is snapped to the grid's coarse
     * value, so the result is always within half a period of the grid. */
    if (s_pss_clag >= s_rate_mhz * 200 && s_pss_clag <= s_rate_mhz * 12000) {
        int lag = s_pss_clag, taps = 400, pos = s_pss_peak;
        if (pos + lag + taps > s_n) taps = s_n - pos - lag;
        if (taps >= 100) {
            int64_t ar = 0, ai = 0;
            for (int k = 0; k < taps; k++) {
                int x = s_iq[2 * (pos + k)], y = s_iq[2 * (pos + k) + 1];
                int u = s_iq[2 * (pos + lag + k)], v = s_iq[2 * (pos + lag + k) + 1];
                ar += (int64_t)x * u + (int64_t)y * v;
                ai += (int64_t)y * u - (int64_t)x * v;
            }
            /* Coherence gate: the angle is only meaningful if the two
             * segments really are the same waveform (|c| ~ sqrt(e1*e2)).
             * Require coherence > 0.25 (c^2 * 16 > e1 * e2); otherwise the
             * lag landed on noise or a different symbol and the grid stands. */
            int64_t e1 = 0, e2 = 0;
            for (int k = 0; k < taps; k++) {
                int x = s_iq[2 * (pos + k)], y = s_iq[2 * (pos + k) + 1];
                int u = s_iq[2 * (pos + lag + k)], v = s_iq[2 * (pos + lag + k) + 1];
                e1 += (int64_t)x * x + (int64_t)y * y;
                e2 += (int64_t)u * u + (int64_t)v * v;
            }
            int64_t c2 = ar * ar + ai * ai;
            if (16 * c2 > e1 * e2) {
                double fs = (double)s_rate_mhz * 1000000.0;
                double f = -atan2((double)ai, (double)ar) * fs / (2.0 * M_PI * (double)lag);
                double per = fs / (double)lag;
                double c = f + per * floor(((double)best_hz - f) / per + 0.5);
                sdr5_dbg("cfo lag-phase %d -> %d Hz (lag %uus taps %d)\n", best_hz,
                         (int)lround(c), (unsigned)((unsigned)lag * 1000u / (unsigned)s_rate_mhz), taps);
                return (int)lround(c);
            }
            sdr5_dbg("cfo lag-phase rejected (coherence weak), grid %d Hz stands\n", best_hz);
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
    /* The SSS is one OFDM symbol before the PSS (713 samples of useful+CP at
     * the capture rate). BUT the PSS *correlation peak* does not sit at the PSS
     * useful start - the ZC matched-filter peak lands ~one symbol (667 samples)
     * after it. So the SSS is ~TWO symbols before the peak, not one. Verified on
     * the host against a clean band-limited capture: the old PSS_peak-667 window
     * missed the SSS (peak/base ~1.5, wrong NID1); PSS_peak-1380 resolves NID1=70
     * cleanly (peak/base ~4). */
    int center = s_pss_peak - (s_sss_len + 713);
    int lo = center - 150; if (lo < 0) lo = 0;
    int hi = center + 150; if (hi > n - s_sss_len) hi = n - s_sss_len;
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
        /* Not a rejection: the ZC roots cross-correlate (u=25/29 vs 34), so the PSS
         * can pick a wrong root and NID2. The SSS is specific to the (NID1, NID2)
         * pair, so a strong SSS match is authoritative and CORRECTS the NID2 below. */
        sdr5_dbg("sss nid2 corrects pss: pss=%d sss=%d\n", out->nid2, best_nid2);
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

/* ---- Stage 3: PBCH / MIB ---------------------------------------------
 * Decodes the 240-RE PBCH (36.211 6.6, 36.212 9.1.1.2) from the four 10 ms
 * frames of one 40 ms period: port-0 CRS channel estimate, hard QPSK demod,
 * Gold unscramble, rate-match combine, tail-biting Viterbi, CRC-16 with the
 * antenna-port masks. Mirrors tools/pbch_sim.py (validated 7/7 on the host),
 * all integer (the C5 has no FPU).
 *
 * One deliberate difference from the host reference: the channel is estimated
 * PER FRAME (2 CRS symbols each) and that frame's symbols are equalized with
 * that frame's H. A residual carrier offset rotates the per-symbol phase
 * common to all subcarriers, which the CRS estimate absorbs exactly, so no
 * cross-frame averaging (which a residual offset would corrupt) is needed.
 *
 * Timing: the PSS peak marks the start of the 667-sample useful part of
 * absolute symbol 6 (slot 0, l = 6). At 10 Msps: short CP = 14 @3 MS/s =
 * 46.9 samples, long CP = 16 @3 MS/s = 53.3. Symbol 7 opens slot 1, so it
 * carries the LONG prefix; symbol 0 (the channel-estimate CRS) likewise:
 *   sym 7  (slot 1 l=0, PBCH + CRS v=0)  +720
 *   sym 8  (slot 1 l=1, PBCH)           +1434
 *   sym 9  (slot 1 l=2, PBCH)           +2148
 *   sym 10 (slot 1 l=3, PBCH)           +2862
 * Port-0 CRS for the channel estimate: slot 0 l=0 (-4290) and slot 1 l=0
 * (+720) - l = 0 exists for every antenna-port count (l = 4, v = 3 only
 * appears with 2 or more ports).
 * Frames: the anchors below are found by PSS re-search, so the emitter's
 * per-chunk pacing jitter and the receiver's ppm drift do not accumulate.
 */

#define PBCH_SC   72                    /* central subcarriers -36..+35 */
#define PBCH_TAPS SDR5_CELL_TW_L        /* 667-sample DFT window */
#define PBCH_NFR  4                     /* frames per 40 ms PBCH period */
#define PBCH_NMAX 10                    /* anchors collected for phase/stride search */
static const int pbch_off[4] = {720, 1434, 2148, 2862};    /* syms 7..10 */
static const int pbch_crs_off[2] = {-4284, 720};           // slot0 l0, slot1 l0
static const int pbch_crs_ns[2] = {0, 1};

/* 36.211 7.2 Gold sequence, identical to the host reference. */
static uint32_t s_gx1, s_gx2;
static void gold_step(void) {
    uint32_t f1 = (s_gx1 ^ (s_gx1 >> 3)) & 1;
    s_gx1 = (s_gx1 >> 1) ^ (f1 << 30);
    uint32_t f2 = (s_gx2 ^ (s_gx2 >> 1) ^ (s_gx2 >> 2) ^ (s_gx2 >> 3)) & 1;
    s_gx2 = (s_gx2 >> 1) ^ (f2 << 30);
}
static void gold_init(uint32_t c_init) {
    s_gx1 = 1;
    s_gx2 = c_init & 0x7FFFFFFF;
    for (int i = 0; i < 1600; i++) gold_step();   /* c(n) = x(n + 1600) */
}
static int gold_bit(void) { int b = (int)((s_gx1 ^ s_gx2) & 1); gold_step(); return b; }

/* Port-0 CRS symbol for subcarrier pair m (36.211 6.10.1): (a + j b) / sqrt(2)
 * with a, b in {+-1}. c_init = 1024 (7 (ns+1) + l + 1) (2 n_id + 1) + 2 n_id + 1,
 * n_id = PCI (the test cell is 110 PRB, so m' = m). */
static void crs_ab(int ns, int l, int pci, int m, int *a, int *b) {
    uint32_t x1 = 1;
    uint32_t x2 = ((1024u * (7u * (unsigned)(ns + 1) + (unsigned)(l + 1)) * (2u * (unsigned)pci + 1u))
                   + 2u * (unsigned)pci + 1u) & 0x7FFFFFFF;
    for (int i = 0; i < 1600 + 2 * m; i++) {
        uint32_t f1 = (x1 ^ (x1 >> 3)) & 1;
        x1 = (x1 >> 1) ^ (f1 << 30);
        uint32_t f2 = (x2 ^ (x2 >> 1) ^ (x2 >> 2) ^ (x2 >> 3)) & 1;
        x2 = (x2 >> 1) ^ (f2 << 30);
    }
    *a = (x1 ^ x2) & 1 ? -1 : 1;
    {
        uint32_t f1 = (x1 ^ (x1 >> 3)) & 1;
        x1 = (x1 >> 1) ^ (f1 << 30);
        uint32_t f2 = (x2 ^ (x2 >> 1) ^ (x2 >> 2) ^ (x2 >> 3)) & 1;
        x2 = (x2 >> 1) ^ (f2 << 30);
    }
    *b = (x1 ^ x2) & 1 ? -1 : 1;
}

/* Per-subcarrier DFT of one 667-sample symbol window. The capture buffer is the
 * CONJUGATE of the emitted baseband (same convention the PSS/SSS correlators
 * rely on; see the Q handling in sdr5_cell_capture), and the emitter renders
 * with the positive-exponent kernel, so extracting T[k] requires conjugating
 * the samples first: T[k] = sum_t conj(z[t]) e^{-j2pi k t SC/FS}. */
static void pbch_dft(int pos, int32_t *re, int32_t *im) {
    if (pos < 0 || pos + PBCH_TAPS > s_n) {
        for (int k = 0; k < PBCH_SC; k++) { re[k] = 0; im[k] = 0; }
        return;
    }
    for (int k = 0; k < PBCH_SC; k++) {
        const int16_t *wr = sdr5_pbch_dft_re + (size_t)k * PBCH_TAPS;
        const int16_t *wi = sdr5_pbch_dft_im + (size_t)k * PBCH_TAPS;
        int32_t ar = 0, ai = 0;
        for (int t = 0; t < PBCH_TAPS; t++) {
            int16_t x = s_iq[2 * (pos + t)], y = s_iq[2 * (pos + t) + 1];
            ar += (int32_t)x * wr[t] - (int32_t)y * wi[t];
            ai -= (int32_t)x * wi[t] + (int32_t)y * wr[t];
        }
        re[k] = ar >> 6;   /* Q6 */
        im[k] = ai >> 6;
    }
}

/* Find the NEXT PSS peak (at the detected root) in [prev + min_off, prev + max_off]:
 * the FIRST position above the gate, locally refined - NOT the global max of the
 * window. The emitter repeats its sync every subframe (1 ms), so a 0.8..13 ms
 * window holds up to twelve equal PSS peaks and "global max" picks an arbitrary
 * one; consecutive anchors must be the NEAREST peaks, otherwise the PBCH segment
 * order (frame f carries segment f) is lost and every phase fails CRC.
 * The window is clamped so the whole PBCH group (slot0 l=0 CRS at -4284 .. sym 10
 * end at +2862+667) stays inside the buffer. */
static int find_next_pss(int prev, int min_off, int max_off, int64_t gate) {
    int n = s_n;
    int lo = prev + min_off;
    int hi = prev + max_off;
    if (lo < 4300) lo = 4300;
    if (hi > n - PBCH_TAPS - 2862) hi = n - PBCH_TAPS - 2862;
    if (lo > hi) return -1;
    int bp = -1;
    for (int p = lo; p <= hi; p += 8) {
        if (pss_pow_at(p, s_pss_root) > gate) { bp = p; break; }
    }
    if (bp < 0) return -1;
    int f0 = bp - 24, f1 = bp + 24;
    if (f0 < lo) f0 = lo;
    if (f1 > hi) f1 = hi;
    int64_t best = 0;
    for (int p = f0; p <= f1; p++) {
        int64_t pw = pss_pow_at(p, s_pss_root);
        if (pw > best) { best = pw; bp = p; }
    }
    return bp;
}

/* Tail-biting rate-1/3 Viterbi (K = 7, 64 states), identical to the host
 * reference: free start, best final state, bits read off the survivor path.
 * llr positive = bit 0 more likely; hist = PSRAM (i + 1, 64) u8 predecessor. */
static const int vbi_polys[3] = {0x6D, 0x4F, 0x57};   /* bit 0 = D^0 */
static int viterbi_tbc(const int16_t *llr, uint8_t *hist, int *out_bits) {
    const int N = 64;
    int16_t met[N], nmet[N];
    for (int s = 0; s < N; s++) met[s] = 0;           /* free start */
    for (int i = 0; i < 40; i++) {
        const int16_t b0 = llr[3 * i], b1 = llr[3 * i + 1], b2 = llr[3 * i + 2];
        for (int s = 0; s < N; s++) nmet[s] = -32000;
        for (int s = 0; s < N; s++) {
            if (met[s] == -32000) continue;
            for (int d = 0; d < 2; d++) {
                int sr = (s << 1) | d;
                int ns = sr & 0x3F;
                int branch = met[s];
                for (int p = 0; p < 3; p++) {
                    int v = sr & vbi_polys[p], c = 0;
                    while (v) { c ^= v & 1; v >>= 1; }
                    int16_t ll = (p == 0) ? b0 : (p == 1) ? b1 : b2;
                    branch += c ? -ll : ll;
                }
                if (branch > nmet[ns]) { nmet[ns] = branch; hist[i * 64 + ns] = (uint8_t)s; }
            }
        }
        for (int s = 0; s < N; s++) met[s] = nmet[s];
    }
    int end = 0;
    for (int s = 1; s < N; s++) if (met[s] > met[end]) end = s;
    for (int i = 39; i >= 0; i--) {
        out_bits[i] = end & 1;
        end = hist[i * 64 + end];
    }
    return 0;
}

static uint16_t mib_crc16(const int *bits24) {
    /* G(D) = D^16 + D^12 + D^5 + D^4 + D^3 + D + 1 (0x1063), MSB first. */
    uint16_t reg = 0;
    for (int i = 0; i < 24; i++) {
        reg ^= (uint16_t)(bits24[i] << 15);
        for (int b = 0; b < 16; b++)
            reg = (reg & 0x8000) ? (uint16_t)((reg << 1) ^ 0x1063) : (uint16_t)(reg << 1);
    }
    return reg;
}

static const int pbch_bw[7] = {6, 15, 25, 50, 75, 100, 200};

/* Results of the last successful MIB decode, used by stage 4 to locate the
 * subframe-5 PSS anchor (SIB1 is sent in subframe 5 of every radio frame). */
static int s_mib_anchor5 = -1;  /* PSS anchor of subframe 5 of the decoded frame */
static int s_mib_ports = 1;     /* antenna ports from the PBCH CRC mask */
static int s_mib_stride = 0;    /* anchor stride the MIB was decoded with */

/* Stage 3 entry: requires a clean buffer derotated over its full span and a
 * confirmed PCI (PSS + SSS done). Returns the decoded MIB bandwidth. */
bool sdr5_cell_decode_mib(sdr5_cell_result_t *out) {
    int pci = out->pci;
    if (pci < 0) return false;

    /* Scratch in PSRAM (the C5 internal-RAM BSS is guarded): per-subcarrier
     * DFT result (2 x 72 x int32), per-frame channel (2 x 72 x int32), and the
     * Viterbi predecessor history (40 x 64 u8). */
    static const size_t SCR = 2 * PBCH_SC * 2 * sizeof(int32_t) + 2 * PBCH_SC * 2 * sizeof(int32_t) + 40 * 64;
    int32_t *scratch = heap_caps_malloc(SCR, MALLOC_CAP_SPIRAM);
    if (!scratch) { sdr5_dbg("mib scratch alloc FAIL\n"); return false; }
    int32_t *r_re = scratch;
    int32_t *r_im = scratch + PBCH_SC;
    int32_t *h_re = scratch + 2 * PBCH_SC;
    int32_t *h_im = h_re + PBCH_SC;
    uint8_t *hist = (uint8_t *)(scratch + 4 * PBCH_SC);
    static int16_t llr[120];

    /* The four frame anchors: the detected PSS plus the next three PSS peaks
     * (each 0.8..13 ms later, so both a real 5 ms half-frame repeat and the
     * paced test emitter's ~1.6 ms subframe repeat work). */
    /* The rate-matched 1920-bit stream is split into four 480-bit segments
     * (one per subframe of the test emitter / one per 10 ms frame of a real
     * cell), but the capture start is arbitrary, so the FIRST detected PSS
     * may sit anywhere in the segment cycle. Collect up to four-plus-three
     * anchors and try each of the four cycle phases; the CRC picks the one
     * whose first anchor carries segment 0. */
    int anchors[PBCH_NMAX];
    int na = 0;
    int64_t gate = 0;
    {
        int64_t sum = 0, cnt = 0;
        for (int p = 0; p + PBCH_TAPS <= s_n; p += 32) {
            int64_t pw = pss_pow_at(p, s_pss_root);
            sum += pw >> 12; cnt++;   /* scaled: 37k x ~7e15 overflows int64 */
        }
        gate = 16 * ((cnt ? sum / cnt : 0) << 12);
        if (gate < 1000) gate = 1000;
    }
    /* The first anchor must leave room for the slot0 l=0 CRS (-4284) and the
     * last PBCH symbol (+2862 + 667). If the detected PSS is too close to an
     * edge, skip it and let the chain find the next one. */
    if (s_pss_peak >= 4300 && s_pss_peak + PBCH_TAPS + 2862 <= s_n)
        anchors[na++] = s_pss_peak;
    int prev = s_pss_peak;
    while (na < PBCH_NMAX) {
        int a = find_next_pss(prev, s_rate_mhz * 800, s_rate_mhz * 13000, gate);
        if (a < 0) break;
        anchors[na++] = a;
        prev = a;
    }
    if (na < PBCH_NFR) { sdr5_dbg("mib no PSS anchor %d\n", na - 1); heap_caps_free(scratch); return false; }

    int vshift = pci % 3;
    /* Two anchor strides, because the PBCH frame structure differs:
     *   stride 1 - the test emitter sends sync+PBCH in EVERY subframe (1 ms
     *     spacing, segments cycling 0,1,2,3,0 over its 5-subframe block);
     *   stride 2 - a real LTE cell sends PSS every 5 ms (subframes 0 and 5)
     *     but PBCH only after the subframe-0 PSS, i.e. every 10 ms.
     * Both are tried; the CRC-16 accepts only the right one. The segment
     * cycle phase is arbitrary because the capture start is arbitrary: frame
     * f of attempt `shift` is anchors[shift + f*stride] and must carry
     * segment f, so the Gold sequence restarts per attempt. Up to 5 shifts
     * (the emitter's 5-subframe block is a 5-anchor cycle, not 4). */
    int ok = 0;
    for (int stride = 1; stride <= 2 && !ok; stride++) {
        int need = 1 + (PBCH_NFR - 1) * stride;
        if (na < need) continue;
        int tries = (na - need) / stride + 1;
        if (tries > 5) tries = 5;
        for (int shift = 0; shift < tries && !ok; shift++) {
    gold_init((uint32_t)pci);
    memset(llr, 0, sizeof(llr));
    for (int f = 0; f < PBCH_NFR; f++) {
        int anc = anchors[shift + f * stride];
        /* Per-frame channel from port-0 CRS at slot 0 l = 0 and slot 1 l = 0
         * (v = 0 both; 36.211 6.10.1.2) - the CRS symbols present for every
         * antenna-port count. */
        for (int k = 0; k < PBCH_SC; k++) h_re[k] = 0, h_im[k] = 0;
        for (int c = 0; c < 2; c++) {
            pbch_dft(anc + pbch_crs_off[c], r_re, r_im);
            for (int m = 104; m < 116; m++) {
                int o = (pci % 6) % 6;   /* v = 0 */
                int k = 6 * m - 660 + o;
                if (k < -36 || k > 35) continue;
                int a, b;
                crs_ab(pbch_crs_ns[c], 0, pci, m, &a, &b);
                h_re[k + 36] += (int32_t)r_re[k + 36] * a + (int32_t)r_im[k + 36] * b;
                h_im[k + 36] += (int32_t)r_im[k + 36] * a - (int32_t)r_re[k + 36] * b;
            }
        }
        /* Linearly interpolate H between the ~12 CRS taps per symbol (flat
         * beyond the outermost taps). */
        for (int k = 0; k < PBCH_SC; k++) {
            if (h_re[k] || h_im[k]) continue;
            int prev = k, nxt = k;
            while (prev >= 0 && !(h_re[prev] || h_im[prev])) prev--;
            while (nxt < PBCH_SC && !(h_re[nxt] || h_im[nxt])) nxt++;
            if (prev < 0 && nxt >= PBCH_SC) { h_re[k] = 1; continue; }
            if (prev < 0) { h_re[k] = h_re[nxt]; h_im[k] = h_im[nxt]; continue; }
            if (nxt >= PBCH_SC) { h_re[k] = h_re[prev]; h_im[k] = h_im[prev]; continue; }
            int span = nxt - prev;
            h_re[k] = (h_re[prev] * (nxt - k) + h_re[nxt] * (k - prev)) / span;
            h_im[k] = (h_im[prev] * (nxt - k) + h_im[nxt] * (k - prev)) / span;
        }
        /* Demod the four PBCH symbols (240 REs, freq-first; the l = 0,1 rows
         * leave holes where the assumed port-0..3 CRS live). */
        int i = 0;
        for (int l = 0; l < 4; l++) {
            pbch_dft(anc + pbch_off[l], r_re, r_im);
            for (int k = -36; k < 36; k++) {
                if (l < 2 && (k - vshift) % 3 == 0) continue;
                int32_t y_re = (int32_t)r_re[k + 36] * h_re[k + 36] + (int32_t)r_im[k + 36] * h_im[k + 36];
                int32_t y_im = (int32_t)r_im[k + 36] * h_re[k + 36] - (int32_t)r_re[k + 36] * h_im[k + 36];
                int bit0 = gold_bit() ^ (y_re >= 0 ? 0 : 1);
                int bit1 = gold_bit() ^ (y_im >= 0 ? 0 : 1);
                llr[sdr5_pbch_rm_map[sdr5_pbch_rm_idx[i % 120]]] += bit0 ? -1 : 1;
                llr[sdr5_pbch_rm_map[sdr5_pbch_rm_idx[(i + 1) % 120]]] += bit1 ? -1 : 1;
                i += 2;
            }
        }
    }

    int bits[40];
    viterbi_tbc(llr, hist, bits);
    int v = 0;
    for (int i = 0; i < 24; i++) v = (v << 1) | bits[i];
    int sfn = (v >> 10) & 0xFF;
    uint16_t dec_crc = 0;
    for (int i = 0; i < 16; i++) dec_crc = (uint16_t)((dec_crc << 1) | bits[24 + i]);
    static const uint16_t masks[3] = {0x0000, 0xFFFF, 0x5555};
    int ports[3] = {1, 2, 4};
    int okp = -1;
    for (int p = 0; p < 3 && okp < 0; p++)
        if ((uint16_t)(mib_crc16(bits) ^ masks[p]) == dec_crc) okp = p;
    if (okp >= 0) {
        sdr5_dbg("mib ok (stride %d phase %d): %d antenna port(s), %d PRB, sfn %d\n",
                 stride, shift, ports[okp], pbch_bw[(v >> 21) & 7], sfn);
        out->mib_ok = true;
        out->bw_rbs = pbch_bw[(v >> 21) & 7];
        s_mib_ports = ports[okp];
        s_mib_stride = stride;
        /* For a real cell (PSS every 5 ms, PBCH only after the subframe-0
         * PSS -> stride 2) the next anchor in the list is the subframe-5 PSS
         * of the same frame: SIB1's PDSCH lives in that subframe. The old
         * 1 ms test emitter (stride 1) has no subframe-5 PBCH layout, so no
         * anchor is recorded and stage 4 is skipped. */
        s_mib_anchor5 = (stride == 2 && shift + 1 < na) ? anchors[shift + 1] : -1;
        ok = 1;
        break;
    }
    sdr5_dbg("mib crc fail stride %d phase %d (crc=%04x dec=%04x)\n",
             stride, shift, mib_crc16(bits), dec_crc);
        }
    }
    heap_caps_free(scratch);
    return ok;
}

/* ---- Stage 4: SIB1 PDSCH (PDCCH-less blind search) ---------------------
 * Decodes the SIB1 transport block from subframe 5 of the frame whose MIB was
 * decoded. Follows NoModem's esp_sdr_sib1_from_capture shortcut: instead of
 * blindly decoding the PDCCH DCI grant (which needs the full PDCCH RE map and
 * common-search-space candidates), try the plausible (CFI, nprb, RV) grant
 * hypotheses and let the CRC-24A pick the right one. Subframe 5 carries SIB1
 * (SI-RNTI 0xFFFF, QPSK, CRC-24A, rate matching 36.212 5.1.4.1, Gold
 * scrambling cinit = (RNTI<<14) + (subframe<<9) + PCI).
 *
 * Fixed grant assumption (matching the test cell and NoModem's shortcut):
 *   rb_start = 0, nprb in {9,10,11,12}, CFI in {2,1,3}, RV 0..3,
 *   TBS 256 -> K = 280 (TBS index 0, nprb 10).
 * Channel estimate from the port-0 CRS of subframe 5 (symbols 0,4,7,11),
 * interpolated in frequency (6-subcarrier spacing) and time; single-port
 * demod (SFBC for 2/4-port cells is not implemented - the test cell is 1 port,
 * and NoModem's shortcut has the same limitation).
 * Mirrors tools/sib1_phy_sim.py (validated end-to-end on the host). */

#define SIB1_K        280   /* TBS 256 + CRC-24A */
#define SIB1_TBS_BITS 256
#define SIB1_NPRB_MAX 12    /* union of the blind-search allocations: PRB 0..11 */
#define SIB1_SCALE    100   /* equalized unit QPSK symbol -> LLR ~ +/-70 */
#define SIB1_Q        65536

/* Useful-part start of each symbol of a subframe, relative to the PSS anchor
 * (symbol 6 useful start) at 10 Msps: round((u3 - 1300) * 10/3). */
static const int pdsch_sym_off[14] = {
    -4280, -3567, -2853, -2140, -1427, -713, 0, 720, 1433, 2147, 2860, 3573, 4287, 5000
};
static const int pdsch_crs_syms[4] = {0, 4, 7, 11};

static int is_crs_k(int k_rel, int shift) {
    int d = (k_rel - shift) % 6;
    if (d < 0) d += 6;
    return d == 0;
}

/* DFT of one 667-sample symbol window for nsc consecutive subcarriers starting
 * at k_rel = k_lo. The window is copied into s_re/s_im (internal RAM) so every
 * subcarrier reads fast local memory; the phase advances 3/2000 turn per tap
 * per subcarrier (15 kHz at 10 Msps), looked up in the 2000-entry Q8 table.
 * Same conjugation convention as pbch_dft: T[k] = sum conj(z[t]) e^{-j2pi k t *3/2000}. */
static void pdsch_dft(int pos, int k_lo, int nsc, int32_t *re, int32_t *im) {
    if (pos < 0 || pos + PBCH_TAPS > s_n) {
        for (int j = 0; j < nsc; j++) { re[j] = 0; im[j] = 0; }
        return;
    }
    for (int t = 0; t < PBCH_TAPS; t++) {
        s_re[t] = s_iq[2 * (pos + t)];
        s_im[t] = s_iq[2 * (pos + t) + 1];
    }
    for (int j = 0; j < nsc; j++) {
        int k = k_lo + j;
        int step = (3 * k) % 2000;
        if (step < 0) step += 2000;
        int idx = 0;
        int32_t ar = 0, ai = 0;
        for (int t = 0; t < PBCH_TAPS; t++) {
            int32_t c = sdr5_dft_cos[idx], sn = sdr5_dft_sin[idx];
            int32_t x = s_re[t], y = s_im[t];
            ar += x * c - y * sn;
            ai -= x * sn + y * c;
            idx += step;
            if (idx >= 2000) idx -= 2000;
        }
        re[j] = ar >> 8;   /* Q8 table */
        im[j] = ai >> 8;
    }
}

/* CRS channel estimate for subframe `subframe` at anchor `anc`:
 *  - crs_re/im[4 * nsc]: H at the 4 CRS symbols (0,4,7,11), frequency-
 *    interpolated to the union subcarrier range [k_lo, k_lo+nsc);
 *  - ab_re/im[14 * nsc]: precomputed inverse channel for every symbol l,
 *    A = H_re * SCALE * Q / |H|^2, B = H_im * SCALE * Q / |H|^2, so that
 *    (T_re A + T_im B) >> 16 = Re(T conj(H)) / |H|^2 * SCALE (and the same
 *    with (T_im A - T_re B) for the imaginary part).
 * t_re/t_im: nsc-entry scratch for the DFT output. */
static void pdsch_channel(int anc, int subframe, int pci, int nb_prb,
                          int k_lo, int nsc,
                          int32_t *crs_re, int32_t *crs_im,
                          int32_t *ab_re, int32_t *ab_im,
                          int32_t *t_re, int32_t *t_im) {
    (void)nb_prb;
    int ns0 = 2 * subframe;
    for (int ci = 0; ci < 4; ci++) {
        int l = pdsch_crs_syms[ci];
        int lslot = l % 7;
        int slot = l / 7;
        int v = (lslot == 0) ? 0 : 3;
        int shift = (v + pci % 6) % 6;
        int32_t *hr = crs_re + ci * nsc;
        int32_t *hi = crs_im + ci * nsc;
        pdsch_dft(anc + pdsch_sym_off[l], k_lo, nsc, t_re, t_im);
        for (int j = 0; j < nsc; j++) {
            int k_rel = k_lo + j;
            hr[j] = 0; hi[j] = 0;
            if (!is_crs_k(k_rel, shift)) continue;
            int m_prime = (k_rel - shift) / 6 + 110;   /* 36.211 6.10.1.2 */
            int a, b;
            crs_ab(ns0 + slot, lslot, pci, m_prime, &a, &b);
            hr[j] = t_re[j] * a + t_im[j] * b;
            hi[j] = t_im[j] * a - t_re[j] * b;
        }
        /* Linear interpolation in frequency, holding the edges. */
        for (int j = 0; j < nsc; j++) {
            if (is_crs_k(k_lo + j, shift)) continue;
            int pv = j - 1, nx = j + 1;
            while (pv >= 0 && !is_crs_k(k_lo + pv, shift)) pv--;
            while (nx < nsc && !is_crs_k(k_lo + nx, shift)) nx++;
            if (pv < 0) { hr[j] = hr[nx]; hi[j] = hi[nx]; }
            else if (nx >= nsc) { hr[j] = hr[pv]; hi[j] = hi[pv]; }
            else {
                int span = nx - pv;
                hr[j] = (hr[pv] * (nx - j) + hr[nx] * (j - pv)) / span;
                hi[j] = (hi[pv] * (nx - j) + hi[nx] * (j - pv)) / span;
            }
        }
    }
    /* Time interpolation between CRS symbols + inverse-channel precompute. */
    for (int l = 0; l < 14; l++) {
        int clo, chi;
        if (l <= 0)      { clo = chi = 0; }
        else if (l < 4)  { clo = 0; chi = 1; }
        else if (l == 4) { clo = chi = 1; }
        else if (l < 7)  { clo = 1; chi = 2; }
        else if (l == 7) { clo = chi = 2; }
        else if (l < 11) { clo = 2; chi = 3; }
        else             { clo = chi = 3; }
        int32_t *ar = ab_re + l * nsc;
        int32_t *ai = ab_im + l * nsc;
        for (int j = 0; j < nsc; j++) {
            int64_t hr, hi;
            if (clo == chi) {
                hr = crs_re[clo * nsc + j];
                hi = crs_im[clo * nsc + j];
            } else {
                int dlo = pdsch_crs_syms[clo], dhi = pdsch_crs_syms[chi];
                hr = ((int64_t)crs_re[clo * nsc + j] * (dhi - l)
                    + (int64_t)crs_re[chi * nsc + j] * (l - dlo)) / (dhi - dlo);
                hi = ((int64_t)crs_im[clo * nsc + j] * (dhi - l)
                    + (int64_t)crs_im[chi * nsc + j] * (l - dlo)) / (dhi - dlo);
            }
            int64_t h2 = hr * hr + hi * hi;
            int32_t A = 0, B = 0;
            if (h2 > 0) {
                int64_t num = (int64_t)SIB1_SCALE * SIB1_Q;
                int64_t a64 = (hr * num) / h2;
                int64_t b64 = (hi * num) / h2;
                if (a64 > 0x100000) a64 = 0x100000;
                if (a64 < -0x100000) a64 = -0x100000;
                if (b64 > 0x100000) b64 = 0x100000;
                if (b64 < -0x100000) b64 = -0x100000;
                A = (int32_t)a64;
                B = (int32_t)b64;
            }
            ar[j] = A;
            ai[j] = B;
        }
    }
}

/* Stage 4 entry: decode SIB1 from subframe 5 and fill plmn_ok/mcc/mnc.
 * Requires a successful MIB decode and the same (clean, derotated) buffer. */
bool sdr5_cell_decode_sib1(sdr5_cell_result_t *out) {
    if (!out->mib_ok || out->pci < 0) return false;
    int anc = s_mib_anchor5;
    if (anc < 0) {
        sdr5_dbg("sib1: no subframe-5 anchor (mib stride %d)\n", s_mib_stride);
        return false;
    }
    int nb_prb = out->bw_rbs;
    if (nb_prb < 6 || nb_prb > 110) return false;
    int ports = s_mib_ports ? s_mib_ports : 1;
    if (anc + pdsch_sym_off[0] < 0 || anc + pdsch_sym_off[13] + PBCH_TAPS > s_n) {
        sdr5_dbg("sib1: anchor %d out of range\n", anc);
        return false;
    }
    int nprb_max = (nb_prb < SIB1_NPRB_MAX) ? nb_prb : SIB1_NPRB_MAX;
    int nsc = 12 * nprb_max;
    int k_lo = -nb_prb * 6;
    int pci = out->pci;
    int subframe = 5;
    uint32_t cinit = ((uint32_t)0xFFFFu << 14) + ((uint32_t)subframe << 9) + (uint32_t)pci;

    /* PSRAM scratch: DFT grid (14 x nsc x 2 x int32), CRS H (4 x nsc x 2),
     * A/B (14 x nsc x 2), 2 x nsc temp, rate-match soft buffer and the turbo
     * decoder scratch. */
    int Kp = 288;   /* nrows = 9 for K = 280 -> 3*Kp = 864 */
    size_t sz_grid = (size_t)14 * nsc * 2 * sizeof(int32_t);
    size_t sz_crs = (size_t)4 * nsc * 2 * sizeof(int32_t);
    size_t sz_ab = (size_t)14 * nsc * 2 * sizeof(int32_t);
    size_t sz_tmp = (size_t)2 * nsc * sizeof(int32_t);
    size_t sz_wb = (size_t)3 * Kp * sizeof(int16_t);
    size_t sz_demi = (size_t)3 * (SIB1_K + 4) * sizeof(int16_t);
    size_t sz_td = (size_t)sdr5_tdec_scratch_bytes(SIB1_K);
    uint8_t *scratch = heap_caps_malloc(sz_grid + sz_crs + sz_ab + sz_tmp
                                        + sz_wb + sz_demi + sz_td, MALLOC_CAP_SPIRAM);
    if (!scratch) { sdr5_dbg("sib1 scratch alloc FAIL\n"); return false; }
    uint8_t *p = scratch;
    int32_t *tgrid_re = (int32_t *)p; p += sz_grid / 2;
    int32_t *tgrid_im = (int32_t *)p; p += sz_grid / 2;
    int32_t *crs_re = (int32_t *)p; p += sz_crs / 2;
    int32_t *crs_im = (int32_t *)p; p += sz_crs / 2;
    int32_t *ab_re = (int32_t *)p; p += sz_ab / 2;
    int32_t *ab_im = (int32_t *)p; p += sz_ab / 2;
    int32_t *t_re = (int32_t *)p; p += sz_tmp / 2;
    int32_t *t_im = (int32_t *)p; p += sz_tmp / 2;
    int16_t *wb = (int16_t *)p; p += sz_wb;
    int16_t *demi = (int16_t *)p; p += sz_demi;
    void *td_scratch = (void *)p;

    /* Extract the DFT grid for all 14 symbols over the union subcarrier range. */
    for (int l = 0; l < 14; l++) {
        pdsch_dft(anc + pdsch_sym_off[l], k_lo, nsc,
                  tgrid_re + l * nsc, tgrid_im + l * nsc);
    }
    /* Channel estimate + precomputed inverse channel for every symbol. */
    pdsch_channel(anc, subframe, pci, nb_prb, k_lo, nsc,
                  crs_re, crs_im, ab_re, ab_im, t_re, t_im);

    sdr5_tdec_t td;
    sdr5_tdec_init(&td, SIB1_K, td_scratch);
    uint8_t bits[SIB1_K];

    /* Blind search: CFI 2/1/3 x nprb 10/9/11/12 (clamped to the cell) x RV 0..3. */
    int nprb_cand[4], nc = 0;
    static const int base_nprb[4] = {10, 9, 11, 12};
    for (int i = 0; i < 4; i++)
        if (base_nprb[i] <= nb_prb) nprb_cand[nc++] = base_nprb[i];
    if (nc == 0) nprb_cand[nc++] = nb_prb;
    static const int cfi_cand[3] = {2, 1, 3};

    int found = 0;
    for (int ci = 0; ci < 3 && !found; ci++) {
        int cfi = cfi_cand[ci];
        for (int ni = 0; ni < nc && !found; ni++) {
            int nprb = nprb_cand[ni];
            int nre = 0;
            for (int rv = 0; rv < 4 && !found; rv++) {
                sdr5_rm_t rm;
                sdr5_rm_init(&rm, SIB1_K, rv, wb);
                gold_init(cinit);
                nre = 0;
                for (int l = cfi; l < 14; l++) {
                    int is_crs_sym = (l == 0 || l == 4 || l == 7 || l == 11);
                    int lslot = l % 7;
                    int v = (lslot == 0) ? 0 : 3;
                    int shift = (v + pci % 6) % 6;
                    const int32_t *tre = tgrid_re + l * nsc;
                    const int32_t *tim = tgrid_im + l * nsc;
                    const int32_t *are = ab_re + l * nsc;
                    const int32_t *aim = ab_im + l * nsc;
                    for (int k_abs = 0; k_abs < nprb * 12; k_abs++) {
                        if ((l == 5 || l == 6) && k_abs >= nb_prb * 6 - 36
                            && k_abs < nb_prb * 6 + 36) continue;
                        if (is_crs_sym) {
                            if (ports == 1) {
                                if (is_crs_k(k_abs, shift)) continue;
                            } else {
                                int d = (k_abs - pci % 6) % 3;
                                if (d < 0) d += 3;
                                if (d == 0) continue;
                            }
                        }
                        int j = k_abs;
                        int64_t v0 = ((int64_t)tre[j] * are[j] + (int64_t)tim[j] * aim[j]) >> 16;
                        int64_t v1 = ((int64_t)tim[j] * are[j] - (int64_t)tre[j] * aim[j]) >> 16;
                        int c0 = gold_bit(), c1 = gold_bit();
                        int l0 = c0 ? (int)v0 : -(int)v0;
                        int l1 = c1 ? (int)v1 : -(int)v1;
                        if (l0 > 127) l0 = 127;
                        if (l0 < -127) l0 = -127;
                        if (l1 > 127) l1 = 127;
                        if (l1 < -127) l1 = -127;
                        sdr5_rm_push(&rm, (int16_t)l0);
                        sdr5_rm_push(&rm, (int16_t)l1);
                        nre++;
                    }
                }
                sdr5_rm_finish(&rm, demi);
                int it = sdr5_tdec_decode(&td, demi, 4, bits);
                if (it <= 0) continue;
                /* Reject all-zero/all-one blocks: CRC-24A of an all-zero block
                 * is zero, so a no-signal hypothesis would otherwise pass. */
                int ones = 0;
                for (int i = 0; i < SIB1_K; i++) ones += bits[i];
                if (ones == 0 || ones == SIB1_K) continue;
                uint8_t tb[SIB1_TBS_BITS / 8];
                memset(tb, 0, sizeof(tb));
                for (int i = 0; i < SIB1_TBS_BITS; i++)
                    if (bits[i]) tb[i >> 3] |= (uint8_t)(1u << (7 - (i & 7)));
                sdr5_sib1_info_t info;
                if (!sdr5_sib1_decode(tb, sizeof(tb), &info) || !info.ok) continue;
                out->plmn_ok = true;
                out->mcc = info.mcc[0];
                out->mnc = info.mnc[0];
                sdr5_dbg("sib1 ok (cfi %d nprb %d rv %d, %d REs, %d iters): "
                         "mcc %03d mnc %d tac %u cell %u plmns %d\n",
                         cfi, nprb, rv, nre, it, info.mcc[0], info.mnc[0],
                         (unsigned)info.tac, (unsigned)info.cell_id, info.n_plmn);
                found = 1;
            }
        }
    }
    if (!found) sdr5_dbg("sib1: no hypothesis decoded (anchor %d nb_prb %d ports %d)\n",
                         anc, nb_prb, ports);
    heap_caps_free(scratch);
    return found;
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
    int n = sdr5_cell_capture(freq_mhz, 120, 3 /* SDR_RATE_10M */, 12, 4,
                              (int)(gain ? gain : 70));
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
    if (!out->sss_ok) {
        /* Wide rescue: the SSS gate failed, so the carrier offset was beyond the
         * narrow CFO window (whole-MHz tuning puts a real cell up to +-500 kHz off
         * DC; the test emitter has been driven +-1 MHz). Re-capture a CLEAN buffer
         * (the narrow pass already derotated a window of this one), then use the
         * wide frequency-offset search to pull the burst onto DC and retry. */
        sdr5_dbg("wide rescue: sss rejected, re-capturing\n");
        n = sdr5_cell_capture(freq_mhz, 120, 3, 12, 4, (int)(gain ? gain : 70));
        if (n > 0) {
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
        }
    }

    if (out->sss_ok) {
        /* Stage 3: PBCH / MIB. The passes above only derotated a small window
         * (narrow) or a buffer that was never fully corrected, and MIB needs
         * the FULL 40 ms span coherent, so re-capture a clean buffer, pull the
         * carrier onto DC, and verify with the SSS filter (unlike the ZC PSS it
         * is offset-sensitive, so it doubles as the quality gate). */
        sdr5_dbg("mib: re-capturing for PBCH\n");
        n = sdr5_cell_capture(freq_mhz, 120, 3, 12, 4, (int)(gain ? gain : 70));
        if (n > 0) {
            sdr5_cell_find_pss(out);
            if (out->sync_ok) {
                /* The main scan only reached SSS via the narrow CFO window (or
                 * the wide rescue). Try the narrow estimate first: cheaper and,
                 * measured on this signal, more reliable than the wide greedy
                 * grid, which can lock a spurious hz that still passes the
                 * periodicity gate. */
                int cfo = sdr5_cell_cfo_estimate(s_pss_peak);
                sdr5_dbg("mib cfo %d Hz (narrow)\n", cfo);
                sdr5_cell_derotate(0, s_n, cfo);
                sdr5_cell_find_pss(out);
                if (out->sync_ok) sdr5_cell_find_sss(out);
                if (!out->sss_ok) {
                    /* Offset beyond the narrow window (the main scan passed via
                     * the wide rescue): clean buffer + wide estimate. */
                    sdr5_dbg("mib: narrow cfo failed, wide estimate\n");
                    n = sdr5_cell_capture(freq_mhz, 120, 3, 12, 4, (int)(gain ? gain : 70));
                    if (n > 0) {
                        int lag = 0, anc = sdr5_cell_anchor(&lag), pos = 0;
                        int hz = (anc >= 0) ? sdr5_cell_offset_estimate(anc, lag, &pos) : -2000000;
                        if (hz != -2000000) {
                            sdr5_dbg("mib wide est %d Hz\n", hz);
                            sdr5_cell_derotate(0, s_n, hz);
                            sdr5_cell_find_pss(out);
                            if (out->sync_ok) {
                                int cfo2 = sdr5_cell_cfo_estimate(s_pss_peak);
                                sdr5_cell_derotate(s_pss_peak - 850, 1050, cfo2);
                                sdr5_cell_find_sss(out);
                            }
                        }
                    }
                }
                if (out->sss_ok) sdr5_cell_decode_mib(out);
                if (out->mib_ok) sdr5_cell_decode_sib1(out);
            }
        }
    }
    return true;
}