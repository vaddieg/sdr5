// sdr5_fec.c — LTE PDSCH FEC chain (36.212), integer-only.
//
// Port of tools/lte_fec_ref.py (validated on the host against srsRAN's
// integer pipeline). See sdr5_fec.h for the API.
#include "sdr5_fec.h"

#include <string.h>

// ---- CRC-24A (36.212 5.1.1): G(D) = D^24 + D^23 + D^18 + D^17 + D^14 +
// D^11 + D^10 + D^7 + D^6 + D^5 + D^4 + D^3 + D + 1, poly 0x1864CFB.
// MSB first, init 0, no final XOR.
uint32_t sdr5_crc24a_bits(const uint8_t *bits, int nbits)
{
    uint32_t crc = 0;
    for (int i = 0; i < nbits; i++) {
        uint32_t top = (crc >> 23) & 1u;
        crc = (crc << 1) & 0xFFFFFFu;
        if (top ^ (bits[i] & 1u))
            crc ^= 0x1864CFBu;
    }
    return crc;
}

bool sdr5_crc24a_check_bits(const uint8_t *bits, int nbits)
{
    return sdr5_crc24a_bits(bits, nbits) == 0;
}

// ---- Code-block sizes and QPP interleaver (36.212 5.1.3-3 / 5.1.3-1) -----
// The 188 sizes follow a simple pattern: 40..512 step 8 (60 entries),
// 528..1024 step 16 (32), 1056..2048 step 32 (32), 2112..6144 step 64 (64).
static int cb_size_from_index(int idx)
{
    if (idx < 0 || idx >= 188) return -1;
    if (idx < 60)  return 40 + 8 * idx;
    if (idx < 92)  return 528 + 16 * (idx - 60);
    if (idx < 124) return 1056 + 32 * (idx - 92);
    return 2112 + 64 * (idx - 124);
}

int sdr5_cb_index(int K)
{
    int idx;
    if (K < 40 || K > 6144) return -1;
    if (K <= 512)       idx = (K - 40) / 8;
    else if (K <= 1024) idx = 60 + (K - 528) / 16;
    else if (K <= 2048) idx = 92 + (K - 1056) / 32;
    else                idx = 124 + (K - 2112) / 64;
    if (cb_size_from_index(idx) != K) return -1;
    return idx;
}

// Table 5.1.3-1, indexed by the code-block size index (same order as
// TC_CB_SIZES). Stored as int16 const in flash.
static const int16_t tc_f1[188] = {
    3, 7, 19, 7, 7, 11, 5, 11, 7, 41, 103, 15, 9, 17, 9, 21, 101, 21, 57, 23, 13,
    27, 11, 27, 85, 29, 33, 15, 17, 33, 103, 19, 19, 37, 19, 21, 21, 115, 193, 21, 133, 81,
    45, 23, 243, 151, 155, 25, 51, 47, 91, 29, 29, 247, 29, 89, 91, 157, 55, 31, 17, 35, 227,
    65, 19, 37, 41, 39, 185, 43, 21, 155, 79, 139, 23, 217, 25, 17, 127, 25, 239, 17, 137, 215,
    29, 15, 147, 29, 59, 65, 55, 31, 17, 171, 67, 35, 19, 39, 19, 199, 21, 211, 21, 43, 149,
    45, 49, 71, 13, 17, 25, 183, 55, 127, 27, 29, 29, 57, 45, 31, 59, 185, 113, 31, 17, 171,
    209, 253, 367, 265, 181, 39, 27, 127, 143, 43, 29, 45, 157, 47, 13, 111, 443, 51, 51, 451, 257,
    57, 313, 271, 179, 331, 363, 375, 127, 31, 33, 43, 33, 477, 35, 233, 357, 337, 37, 71, 71, 37,
    39, 127, 39, 39, 31, 113, 41, 251, 43, 21, 43, 45, 45, 161, 89, 323, 47, 23, 47, 263
};
static const int16_t tc_f2[188] = {
    10, 12, 42, 16, 18, 20, 22, 24, 26, 84, 90, 32, 34, 108, 38, 120, 84, 44, 46, 48, 50,
    52, 36, 56, 58, 60, 62, 32, 198, 68, 210, 36, 74, 76, 78, 120, 82, 84, 86, 44, 90, 46,
    94, 48, 98, 40, 102, 52, 106, 72, 110, 168, 114, 58, 118, 180, 122, 62, 84, 64, 66, 68, 420,
    96, 74, 76, 234, 80, 82, 252, 86, 44, 120, 92, 94, 48, 98, 80, 102, 52, 106, 48, 110, 112,
    114, 58, 118, 60, 122, 124, 84, 64, 66, 204, 140, 72, 74, 76, 78, 240, 82, 252, 86, 88, 60,
    92, 846, 48, 28, 80, 102, 104, 954, 96, 110, 112, 114, 116, 354, 120, 610, 124, 420, 64, 66, 136,
    420, 216, 444, 456, 468, 80, 164, 504, 172, 88, 300, 92, 188, 96, 28, 240, 204, 104, 212, 192, 220,
    336, 228, 232, 236, 120, 244, 248, 168, 64, 130, 264, 134, 408, 138, 280, 142, 480, 146, 444, 120, 152,
    462, 234, 158, 80, 96, 902, 166, 336, 170, 86, 174, 176, 178, 120, 182, 184, 186, 94, 190, 480
};

void sdr5_tc_interleave(int K, uint16_t *fwd, uint16_t *rev)
{
    int idx = sdr5_cb_index(K);
    if (idx < 0) {
        for (int i = 0; i < K; i++) { fwd[i] = (uint16_t)i; rev[i] = (uint16_t)i; }
        return;
    }
    int f1 = tc_f1[idx], f2 = tc_f2[idx];
    int j = 0;
    int step = (f1 + f2) % K;
    int delta = (2 * f2) % K;
    for (int i = 0; i < K; i++) {
        fwd[i] = (uint16_t)j;
        rev[j] = (uint16_t)i;
        j += step;
        if (j >= K) j -= K;
        step += delta;
        if (step >= K) step -= K;
    }
}

// ---- Rate dematching (36.212 5.1.4.1) -------------------------------------
// Matches NoModem's dl_rar.c streaming dematch and tools/lte_fec_ref.py's
// rm_turbo_rx.
static const uint8_t rm_perm_tc[32] = {
    0, 16, 8, 24, 4, 20, 12, 28, 2, 18, 10, 26, 6, 22, 14, 30,
    1, 17, 9, 25, 5, 21, 13, 29, 3, 19, 11, 27, 7, 23, 15, 31
};

// Return 1 if circular-buffer position jp is a filler (dummy) position.
static int rm_isdummy(const sdr5_rm_t *rm, int jp)
{
    if (jp < rm->Kp) {
        int d_i = jp / rm->nrows;
        int d_j = jp % rm->nrows;
        return (d_j * 32 + rm_perm_tc[d_i] < rm->ndummy) ? 1 : 0;
    }
    if ((jp % 2) == 0) {
        int t = (jp - rm->Kp) / 2;
        int d_i = t / rm->nrows;
        int d_j = t % rm->nrows;
        return (d_j * 32 + rm_perm_tc[d_i] < rm->ndummy) ? 1 : 0;
    }
    int jpp = (jp - rm->Kp - 1) / 2;
    int kidx = (rm_perm_tc[jpp / rm->nrows] + 32 * (jpp % rm->nrows) + 1) % rm->Kp;
    return (kidx - rm->ndummy < 0) ? 1 : 0;
}

void sdr5_rm_init(sdr5_rm_t *rm, int K, int rv, int16_t *wb)
{
    int in_len = 3 * (K + 4);
    int nrows = (in_len / 3 - 1) / 32 + 1;
    int Kp = nrows * 32;
    int ndummy = Kp - in_len / 3;
    if (ndummy < 0) ndummy = 0;
    rm->K = K;
    rm->nrows = nrows;
    rm->Kp = Kp;
    rm->ndummy = ndummy;
    rm->Ncb = 3 * Kp;
    rm->wb = wb;
    rm->E = 0;
    int k0 = nrows * (24 * rv + 2);
    rm->jp = k0 % rm->Ncb;
    memset(wb, 0, (size_t)rm->Ncb * sizeof(int16_t));
}

void sdr5_rm_push(sdr5_rm_t *rm, int16_t llr)
{
    int jp = rm->jp;
    while (rm_isdummy(rm, jp)) {
        if (++jp >= rm->Ncb) jp = 0;
    }
    int v = (int)rm->wb[jp] + (int)llr;
    if (v > 30000) v = 30000;
    if (v < -30000) v = -30000;
    rm->wb[jp] = (int16_t)v;
    if (++jp >= rm->Ncb) jp = 0;
    rm->jp = jp;
    rm->E++;
}

void sdr5_rm_finish(const sdr5_rm_t *rm, int16_t *llr_out)
{
    int K = rm->K, Kp = rm->Kp, nrows = rm->nrows, ndummy = rm->ndummy;
    for (int i = 0; i < K + 4; i++) {
        int di = (i + ndummy) / 32;
        int dj = (i + ndummy) % 32;
        for (int j = 0; j < 3; j++) {
            int kidx;
            if (j != 2) {
                kidx = Kp * j + (j + 1) * (rm_perm_tc[dj] * nrows + di);
            } else {
                int kk = (i + ndummy - 1) % Kp;
                if (kk < 0) kk += Kp;
                kidx = (kk / 32 + nrows * rm_perm_tc[kk % 32]) % Kp;
                kidx = 2 * kidx + Kp + 1;
            }
            llr_out[i * 3 + j] = rm->wb[kidx];
        }
    }
}

// ---- Turbo decoder (Max-Log-MAP) ------------------------------------------
// Trellis: state p = (r0<<2)|(r1<<1)|r2 (r0 = newest), input u in {0,1};
// in = u ^ r1 ^ r2; next state q = (in<<2)|(r0<<1)|r1;
// parity g = u ^ r0 ^ r1. LLR positive = bit 1.
static const uint8_t tc_q[8][2] = {
    {0, 4}, {4, 0}, {5, 1}, {1, 5}, {2, 6}, {6, 2}, {7, 3}, {3, 7}
};
static const uint8_t tc_g[8][2] = {
    {0, 1}, {0, 1}, {1, 0}, {1, 0}, {1, 0}, {1, 0}, {0, 1}, {0, 1}
};

#define TDEC_INF (-0x3FFFFFFF)

static void tdec_map(sdr5_tdec_t *d, const int32_t *syst, const int32_t *app,
                     const int32_t *par, int32_t *out)
{
    const int K = d->K;
    const int N = K + 3;
    int32_t *beta = d->beta;   // (K+4) * 8

    // Backward recursion: beta[N][0] = 0, others = -inf (terminated trellis).
    for (int p = 0; p < 8; p++) beta[N * 8 + p] = (p == 0) ? 0 : TDEC_INF;
    for (int k = N - 1; k >= 0; k--) {
        int32_t x = syst[k] + ((app && k < K) ? app[k] : 0);
        int32_t y = par[k];
        const int32_t *bn = &beta[(k + 1) * 8];
        int32_t *bk = &beta[k * 8];
        for (int p = 0; p < 8; p++) {
            int32_t best = TDEC_INF;
            for (int u = 0; u < 2; u++) {
                int q = tc_q[p][u];
                int g = tc_g[p][u];
                int32_t gam = (u ? x : 0) + (g ? y : 0);
                int32_t v = bn[q];
                if (v > TDEC_INF / 2) {
                    v += gam;
                    if (v > best) best = v;
                }
            }
            bk[p] = best;
        }
    }

    // Forward recursion + soft output (LLR = m1 - m0, positive = bit 1).
    int32_t alpha[8];
    for (int p = 0; p < 8; p++) alpha[p] = (p == 0) ? 0 : TDEC_INF;
    for (int k = 0; k < N; k++) {
        int32_t x = syst[k] + ((app && k < K) ? app[k] : 0);
        int32_t y = par[k];
        int32_t na[8];
        for (int p = 0; p < 8; p++) na[p] = TDEC_INF;
        int32_t m0 = TDEC_INF, m1 = TDEC_INF;
        const int32_t *bn = &beta[(k + 1) * 8];
        for (int p = 0; p < 8; p++) {
            int32_t ap = alpha[p];
            if (ap <= TDEC_INF / 2) continue;
            for (int u = 0; u < 2; u++) {
                int q = tc_q[p][u];
                int g = tc_g[p][u];
                int32_t gam = (u ? x : 0) + (g ? y : 0);
                int32_t v = ap + gam;
                if (v > na[q]) na[q] = v;
                int32_t v2 = v + bn[q];
                if (u) { if (v2 > m1) m1 = v2; }
                else   { if (v2 > m0) m0 = v2; }
            }
        }
        out[k] = (m1 > TDEC_INF / 2 && m0 > TDEC_INF / 2) ? (m1 - m0) : 0;
        for (int p = 0; p < 8; p++) alpha[p] = na[p];
    }
}

int sdr5_tdec_scratch_bytes(int K)
{
    int n = K + 4;
    // fwd, rev (K uint16 each) + beta ((K+4)*8 int32) + 8 arrays of (K+3) int32
    int bytes = 2 * K * (int)sizeof(uint16_t)
              + n * 8 * (int)sizeof(int32_t)
              + 8 * (K + 3) * (int)sizeof(int32_t);
    return (bytes + 15) & ~15;
}

void sdr5_tdec_init(sdr5_tdec_t *d, int K, void *scratch)
{
    memset(d, 0, sizeof(*d));
    d->K = K;
    uint8_t *p = (uint8_t *)scratch;
    d->fwd = (uint16_t *)p; p += (size_t)K * sizeof(uint16_t);
    d->rev = (uint16_t *)p; p += (size_t)K * sizeof(uint16_t);
    p = (uint8_t *)(((uintptr_t)p + 3) & ~(uintptr_t)3);
    d->beta = (int32_t *)p; p += (size_t)(K + 4) * 8 * sizeof(int32_t);
    size_t arr = (size_t)(K + 3) * sizeof(int32_t);
    d->syst = (int32_t *)p; p += arr;
    d->app2 = (int32_t *)p; p += arr;
    d->p0   = (int32_t *)p; p += arr;
    d->p1   = (int32_t *)p; p += arr;
    d->app1 = (int32_t *)p; p += arr;
    d->ext1 = (int32_t *)p; p += arr;
    d->ext2 = (int32_t *)p; p += arr;
    d->out  = (int32_t *)p;
    sdr5_tc_interleave(K, d->fwd, d->rev);
}

void sdr5_tdec_new_cb(sdr5_tdec_t *d, const int16_t *llr)
{
    const int K = d->K;
    for (int i = 0; i < K; i++) {
        d->syst[i] = llr[3 * i];
        d->p0[i]   = llr[3 * i + 1];
        d->p1[i]   = llr[3 * i + 2];
    }
    for (int t = 0; t < 3; t++) {
        int i = K + t;
        d->syst[i] = llr[3 * K + 2 * t];
        d->p0[i]   = llr[3 * K + 2 * t + 1];
        d->app2[i] = llr[3 * K + 6 + 2 * t];
        d->p1[i]   = llr[3 * K + 6 + 2 * t + 1];
    }
    for (int i = 0; i < K + 3; i++) {
        d->app1[i] = 0;
        d->ext1[i] = 0;
        d->ext2[i] = 0;
    }
    d->n_iter = 0;
}

void sdr5_tdec_iteration(sdr5_tdec_t *d, uint8_t *bits)
{
    const int K = d->K;
    if ((d->n_iter & 1) == 0) {
        if (d->n_iter) {
            for (int i = 0; i < K; i++) d->app1[i] -= d->ext1[i];
        }
        tdec_map(d, d->syst, d->n_iter ? d->app1 : NULL, d->p0, d->ext1);
    } else {
        if (d->n_iter > 1) {
            for (int i = 0; i < K; i++) d->ext1[i] -= d->app1[i];
        }
        for (int i = 0; i < K; i++) d->app2[d->rev[i]] = d->ext1[i];
        tdec_map(d, d->app2, NULL, d->p1, d->ext2);
        for (int i = 0; i < K; i++) d->app1[d->fwd[i]] = d->ext2[i];
    }
    d->n_iter++;
    const int32_t *src = (d->n_iter & 1) ? d->ext1 : d->app1;
    for (int i = 0; i < K; i++) bits[i] = (src[i] > 0) ? 1 : 0;
}

int sdr5_tdec_decode(sdr5_tdec_t *d, const int16_t *llr, int max_iter, uint8_t *bits)
{
    sdr5_tdec_new_cb(d, llr);
    for (int it = 0; it < max_iter; it++) {
        sdr5_tdec_iteration(d, bits);
        if (sdr5_crc24a_check_bits(bits, d->K))
            return it + 1;
    }
    return 0;
}
