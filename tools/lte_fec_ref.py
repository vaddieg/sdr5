#!/usr/bin/env python3
"""Host reference for the LTE PDSCH FEC chain (36.212): CRC-24A, turbo code,
QPP interleaver, rate matching, and a Max-Log-MAP iterative decoder.

This mirrors NoModem/srsRAN's integer pipeline so the C port can be checked
against it bit for bit:
  - CRC-24A poly 0x1864CFB, MSB-first, init 0, no final XOR.
  - Turbo encoder as in msg3_real_encode.c (3*(K+4) bits: [syst,p0,p1]*K
    followed by 6 tail pairs, first encoder tail then second).
  - Rate matching exactly as rm_turbo.c (RM_PERM_TC, 32 columns, dummy fill,
    circular bit selection starting at nrows*(24*rv+2)).
  - Rate dematching as dl_rar.c (skip filler positions, accumulate LLRs).
  - Iterative Max-Log-MAP decoder as turbodecoder_gen.c/turbodecoder_iter.h
    (LLR positive = bit 1; trellis state = (u_{k-1},u_{k-2},u_{k-3}) with
    r0 at bit 2, next = (in<<2)|(r0<<1)|r1, in = u^r1^r2,
    parity g = u^r0^r1; terminates in state 0 after K+3 steps).

Pure Python/numpy-free. Run directly for the self test.
"""
import math

# TS 36.212 table 5.1.3-3
TC_CB_SIZES = [
    40, 48, 56, 64, 72, 80, 88, 96, 104, 112, 120, 128, 136, 144, 152, 160, 168, 176, 184,
    192, 200, 208, 216, 224, 232, 240, 248, 256, 264, 272, 280, 288, 296, 304, 312, 320, 328, 336,
    344, 352, 360, 368, 376, 384, 392, 400, 408, 416, 424, 432, 440, 448, 456, 464, 472, 480, 488,
    496, 504, 512, 528, 544, 560, 576, 592, 608, 624, 640, 656, 672, 688, 704, 720, 736, 752, 768,
    784, 800, 816, 832, 848, 864, 880, 896, 912, 928, 944, 960, 976, 992, 1008, 1024, 1056, 1088, 1120,
    1152, 1184, 1216, 1248, 1280, 1312, 1344, 1376, 1408, 1440, 1472, 1504, 1536, 1568, 1600, 1632, 1664, 1696, 1728,
    1760, 1792, 1824, 1856, 1888, 1920, 1952, 1984, 2016, 2048, 2112, 2176, 2240, 2304, 2368, 2432, 2496, 2560, 2624,
    2688, 2752, 2816, 2880, 2944, 3008, 3072, 3136, 3200, 3264, 3328, 3392, 3456, 3520, 3584, 3648, 3712, 3776, 3840,
    3904, 3968, 4032, 4096, 4160, 4224, 4288, 4352, 4416, 4480, 4544, 4608, 4672, 4736, 4800, 4864, 4928, 4992, 5056,
    5120, 5184, 5248, 5312, 5376, 5440, 5504, 5568, 5632, 5696, 5760, 5824, 5888, 5952, 6016, 6080, 6144,
]

F1_LIST = [
    3, 7, 19, 7, 7, 11, 5, 11, 7, 41, 103, 15, 9, 17, 9, 21, 101, 21, 57, 23, 13,
    27, 11, 27, 85, 29, 33, 15, 17, 33, 103, 19, 19, 37, 19, 21, 21, 115, 193, 21, 133, 81,
    45, 23, 243, 151, 155, 25, 51, 47, 91, 29, 29, 247, 29, 89, 91, 157, 55, 31, 17, 35, 227,
    65, 19, 37, 41, 39, 185, 43, 21, 155, 79, 139, 23, 217, 25, 17, 127, 25, 239, 17, 137, 215,
    29, 15, 147, 29, 59, 65, 55, 31, 17, 171, 67, 35, 19, 39, 19, 199, 21, 211, 21, 43, 149,
    45, 49, 71, 13, 17, 25, 183, 55, 127, 27, 29, 29, 57, 45, 31, 59, 185, 113, 31, 17, 171,
    209, 253, 367, 265, 181, 39, 27, 127, 143, 43, 29, 45, 157, 47, 13, 111, 443, 51, 51, 451, 257,
    57, 313, 271, 179, 331, 363, 375, 127, 31, 33, 43, 33, 477, 35, 233, 357, 337, 37, 71, 71, 37,
    39, 127, 39, 39, 31, 113, 41, 251, 43, 21, 43, 45, 45, 161, 89, 323, 47, 23, 47, 263,
]

F2_LIST = [
    10, 12, 42, 16, 18, 20, 22, 24, 26, 84, 90, 32, 34, 108, 38, 120, 84, 44, 46, 48, 50,
    52, 36, 56, 58, 60, 62, 32, 198, 68, 210, 36, 74, 76, 78, 120, 82, 84, 86, 44, 90, 46,
    94, 48, 98, 40, 102, 52, 106, 72, 110, 168, 114, 58, 118, 180, 122, 62, 84, 64, 66, 68, 420,
    96, 74, 76, 234, 80, 82, 252, 86, 44, 120, 92, 94, 48, 98, 80, 102, 52, 106, 48, 110, 112,
    114, 58, 118, 60, 122, 124, 84, 64, 66, 204, 140, 72, 74, 76, 78, 240, 82, 252, 86, 88, 60,
    92, 846, 48, 28, 80, 102, 104, 954, 96, 110, 112, 114, 116, 354, 120, 610, 124, 420, 64, 66, 136,
    420, 216, 444, 456, 468, 80, 164, 504, 172, 88, 300, 92, 188, 96, 28, 240, 204, 104, 212, 192, 220,
    336, 228, 232, 236, 120, 244, 248, 168, 64, 130, 264, 134, 408, 138, 280, 142, 480, 146, 444, 120, 152,
    462, 234, 158, 80, 96, 902, 166, 336, 170, 86, 174, 176, 178, 120, 182, 184, 186, 94, 190, 480,
]

RM_PERM_TC = [0, 16, 8, 24, 4, 20, 12, 28, 2, 18, 10, 26, 6, 22, 14, 30,
              1, 17, 9, 25, 5, 21, 13, 29, 3, 19, 11, 27, 7, 23, 15, 31]


def cb_index(long_cb):
    for i, k in enumerate(TC_CB_SIZES):
        if k >= long_cb:
            return i
    raise ValueError("invalid CB size %d" % long_cb)


def cb_size(long_cb):
    return TC_CB_SIZES[cb_index(long_cb)]


def cb_segments(tbs):
    """Return (C, K1, C1, K2, C2, F, K) for a transport block size (bits)."""
    B = tbs + 24
    if B <= 6144:
        C, Bp = 1, B
    else:
        C = (B + 6143) // 6144
        Bp = B + 24 * C
    K1 = cb_size((Bp - 1) // C + 1)
    if C == 1:
        return C, K1, 1, 0, 0, K1 - Bp, K1
    K2 = cb_size(K1 - 1)
    C2 = (C * K1 - Bp) // (K1 - K2)
    C1 = C - C2
    F = C1 * K1 + C2 * K2 - Bp
    return C, K1, C1, K2, C2, F, K1


def crc24a_checksum(bits):
    """srsran_crc_checksum over a bit list (MSB first, init 0, poly 0x1864CFB)."""
    poly = 0x1864CFB
    crc = 0
    for b in bits:
        top = (crc >> 23) & 1
        crc = (crc << 1) & 0xFFFFFF
        if top ^ b:
            crc ^= poly & 0xFFFFFF
    return crc


def crc24a_attach(bits):
    c = crc24a_checksum(bits)
    return list(bits) + [(c >> (23 - i)) & 1 for i in range(24)]


def crc24a_check(bits_with_crc):
    return crc24a_checksum(bits_with_crc) == 0


def interleaver(K):
    """Return (forward, reverse) for the LTE QPP interleaver: forward[i] = pi(i)."""
    idx = cb_index(K)
    f1, f2 = F1_LIST[idx], F2_LIST[idx]
    fwd = [0] * K
    rev = [0] * K
    j = 0
    step = (f1 + f2) % K
    delta = (2 * f2) % K
    for i in range(K):
        fwd[i] = j
        rev[j] = i
        j += step
        if j >= K:
            j -= K
        step += delta
        if step >= K:
            step -= K
    return fwd, rev


def turbo_encode(bits, K=None):
    """LTE turbo encoder (rate 1/3) for one code block of K info bits.

    Output length 3*(K+4): [syst, parity0, parity1] per info bit, then three
    tail pairs from the first constituent encoder followed by three from the
    second (same layout as msg3_real_encode.c's tcod_encode_adapted)."""
    if K is None:
        K = len(bits)
    assert len(bits) == K
    fwd, _ = interleaver(K)
    r1 = [0, 0, 0]  # reg1_0 (most recent), reg1_1, reg1_2
    r2 = [0, 0, 0]
    out = []
    for i in range(K):
        b = bits[i]
        out.append(b)
        in1 = b ^ (r1[2] ^ r1[1])
        o1 = r1[2] ^ (r1[0] ^ in1)
        r1[2], r1[1], r1[0] = r1[1], r1[0], in1
        out.append(o1)
        b2 = bits[fwd[i]]
        in2 = b2 ^ (r2[2] ^ r2[1])
        o2 = r2[2] ^ (r2[0] ^ in2)
        r2[2], r2[1], r2[0] = r2[1], r2[0], in2
        out.append(o2)
    for _ in range(3):
        bit = r1[2] ^ r1[1]
        out.append(bit)
        in1 = bit ^ (r1[2] ^ r1[1])
        o1 = r1[2] ^ (r1[0] ^ in1)
        r1[2], r1[1], r1[0] = r1[1], r1[0], in1
        out.append(o1)
    for _ in range(3):
        bit = r2[2] ^ r2[1]
        out.append(bit)
        in2 = bit ^ (r2[2] ^ r2[1])
        o2 = r2[2] ^ (r2[0] ^ in2)
        r2[2], r2[1], r2[0] = r2[1], r2[0], in2
        out.append(o2)
    return out


def rm_params(coded_len):
    in_len = coded_len
    nrows = ((in_len // 3) - 1) // 32 + 1
    Kp = nrows * 32
    ndummy = Kp - in_len // 3
    if ndummy < 0:
        ndummy = 0
    return nrows, Kp, ndummy


def rm_turbo_build(coded):
    """Build the circular w_buff (list of length 3*Kp, None = filler)."""
    in_len = len(coded)
    nrows, Kp, ndummy = rm_params(in_len)
    w = [None] * (3 * Kp)
    k = 0
    for s in range(2):
        for j in range(32):
            for i in range(nrows):
                kidx = (k % Kp) if s == 0 else (Kp + 2 * (k % Kp))
                col = i * 32 + RM_PERM_TC[j]
                if col < ndummy:
                    w[kidx] = None
                else:
                    w[kidx] = coded[(col - ndummy) * 3 + s]
                k += 1
    for k in range(Kp):
        kidx = (RM_PERM_TC[k // nrows] + 32 * (k % nrows) + 1) % Kp
        if kidx - ndummy < 0:
            w[Kp + 2 * k + 1] = None
        else:
            w[Kp + 2 * k + 1] = coded[3 * (kidx - ndummy) + 2]
    return w, nrows, Kp, ndummy


def rm_k0(nrows, rv):
    # ceil(3*Kp/(8*nrows)) == 12 always, so k0 = nrows*(24*rv + 2)
    return nrows * (24 * rv + 2)


def rm_turbo_tx(coded, E, rv=0):
    """Rate match the coded stream to E bits (36.212 5.1.4.1.2)."""
    w, nrows, Kp, ndummy = rm_turbo_build(coded)
    Ncb = 3 * Kp
    k0 = rm_k0(nrows, rv)
    out = []
    j = 0
    while len(out) < E:
        v = w[(k0 + j) % Ncb]
        if v is not None:
            out.append(v)
        j += 1
    return out


def rm_isdummy(jp, Kp, nrows, ndummy):
    if jp < Kp or (jp % 2) == 0:
        if jp >= Kp:
            d_i = ((jp - Kp) // 2) // nrows
            d_j = ((jp - Kp) // 2) % nrows
        else:
            d_i = jp // nrows
            d_j = jp % nrows
        return 1 if (d_j * 32 + RM_PERM_TC[d_i] < ndummy) else 0
    else:
        jpp = (jp - Kp - 1) // 2
        kidx = (RM_PERM_TC[jpp // nrows] + 32 * (jpp % nrows) + 1) % Kp
        return 1 if (kidx - ndummy < 0) else 0


def rm_turbo_rx(llrs, K, E, rv=0):
    """Accumulate E received LLRs into the circular buffer and deinterleave
    into the decoder input layout of length 3*(K+4). Mirrors dl_rar.c."""
    outlen = 3 * (K + 4)
    nrows, Kp, ndummy = rm_params(outlen)
    Ncb = 3 * Kp
    wb = [None] * Ncb
    jp = rm_k0(nrows, rv)
    for k in range(E):
        while rm_isdummy(jp, Kp, nrows, ndummy):
            jp += 1
            if jp == Ncb:
                jp = 0
        if wb[jp] is None:
            wb[jp] = llrs[k]
        else:
            wb[jp] += llrs[k]
        jp += 1
        if jp == Ncb:
            jp = 0
    demi = [0] * outlen
    for i in range(K + 4):
        d_i = (i + ndummy) // 32
        d_j = (i + ndummy) % 32
        for j in range(3):
            if j != 2:
                kidx = Kp * j + (j + 1) * (RM_PERM_TC[d_j] * nrows + d_i)
            else:
                kk = (i + ndummy - 1) % Kp
                kidx = (kk // 32 + nrows * RM_PERM_TC[kk % 32]) % Kp
                kidx = 2 * kidx + Kp + 1
            v = wb[kidx]
            demi[i * 3 + j] = 0 if v is None else v
    return demi


# ---- Turbo decoder -------------------------------------------------------

# Trellis tables: for each state p and input u, next state q and parity g.
_NEXT = [[0, 0], [0, 0]]  # placeholder
_QP = [[(0, 0), (0, 0)] for _ in range(8)]
for _p in range(8):
    _r0, _r1, _r2 = (_p >> 2) & 1, (_p >> 1) & 1, _p & 1
    for _u in (0, 1):
        _in = _u ^ _r1 ^ _r2
        _q = (_in << 2) | (_r0 << 1) | _r1
        _g = _u ^ _r0 ^ _r1
        _QP[_p][_u] = (_q, _g)


def extract_input(llr, K):
    """Split the rate-dematching output into decoder streams (srsRAN layout)."""
    N = K + 3
    syst = [0] * N
    app2 = [0] * N
    p0 = [0] * N
    p1 = [0] * N
    for i in range(K):
        syst[i] = llr[3 * i]
        p0[i] = llr[3 * i + 1]
        p1[i] = llr[3 * i + 2]
    for t in range(3):
        i = K + t
        syst[i] = llr[3 * K + 2 * t]
        p0[i] = llr[3 * K + 2 * t + 1]
        app2[i] = llr[3 * K + 6 + 2 * t]
        p1[i] = llr[3 * K + 6 + 2 * t + 1]
    return syst, app2, p0, p1


NEG_INF = -1e18


def max_log_map(syst, app, parity, K):
    """One Max-Log-MAP constituent decode. LLRs positive = bit 1.
    Returns the a-posteriori LLRs for K+3 trellis steps."""
    N = K + 3
    # backward recursion
    beta = [[NEG_INF] * 8 for _ in range(N + 1)]
    beta[N][0] = 0.0
    for k in range(N - 1, -1, -1):
        x = syst[k] + (app[k] if (app is not None and k < K) else 0.0)
        y = parity[k]
        bk = beta[k]
        bn = beta[k + 1]
        for p in range(8):
            best = NEG_INF
            for u in (0, 1):
                q, g = _QP[p][u]
                gamma = (x if u else 0.0) + (y if g else 0.0)
                v = gamma + bn[q]
                if v > best:
                    best = v
            bk[p] = best
    # forward recursion + soft output
    alpha = [NEG_INF] * 8
    alpha[0] = 0.0
    out = [0.0] * N
    for k in range(N):
        x = syst[k] + (app[k] if (app is not None and k < K) else 0.0)
        y = parity[k]
        na = [NEG_INF] * 8
        m0 = NEG_INF
        m1 = NEG_INF
        bn = beta[k + 1]
        for p in range(8):
            ap = alpha[p]
            if ap <= NEG_INF / 2:
                continue
            for u in (0, 1):
                q, g = _QP[p][u]
                gamma = (x if u else 0.0) + (y if g else 0.0)
                v = ap + gamma
                if v > na[q]:
                    na[q] = v
                v2 = v + bn[q]
                if u:
                    if v2 > m1:
                        m1 = v2
                else:
                    if v2 > m0:
                        m0 = v2
        out[k] = m1 - m0
        alpha = na
    return out


class TurboDecoder:
    def __init__(self, K):
        self.K = K
        self.fwd, self.rev = interleaver(K)
        self.syst, self.app2, self.p0, self.p1 = extract_input([0] * (3 * (K + 4)), K)
        self.app1 = [0.0] * (K + 3)
        self.ext1 = [0.0] * (K + 3)
        self.ext2 = [0.0] * (K + 3)
        self.n_iter = 0
        self.loaded = False

    def new_cb(self, llr):
        self.syst, self.app2, self.p0, self.p1 = extract_input(llr, self.K)
        self.n_iter = 0
        self.loaded = True

    def iteration(self):
        K = self.K
        if not self.loaded:
            raise RuntimeError("new_cb first")
        if self.n_iter % 2 == 0:
            if self.n_iter:
                for i in range(K):
                    self.app1[i] -= self.ext1[i]
            self.ext1 = max_log_map(self.syst, self.app1 if self.n_iter else None,
                                    self.p0, K)
        else:
            if self.n_iter > 1:
                for i in range(K):
                    self.ext1[i] -= self.app1[i]
            # app2 = deinterleave(ext1): scatter app2[reverse[i]] = ext1[i]
            for i in range(K):
                self.app2[self.rev[i]] = self.ext1[i]
            self.ext2 = max_log_map(self.app2, None, self.p1, K)
            # app1 = interleave(ext2): scatter app1[forward[i]] = ext2[i]
            for i in range(K):
                self.app1[self.fwd[i]] = self.ext2[i]
        self.n_iter += 1
        src = self.ext1 if (self.n_iter % 2) else self.app1
        return [1 if src[i] > 0 else 0 for i in range(K)]

    def decode(self, llr, iters=8, crc_early=True):
        self.new_cb(llr)
        bits = None
        for _ in range(iters):
            bits = self.iteration()
            if crc_early and crc24a_check(bits):
                break
        return bits, self.n_iter


# ---- QPSK / scrambling helpers -------------------------------------------

def gold_bits(c_init, n):
    x1, x2 = 1, c_init & 0x7FFFFFFF
    for _ in range(1600):
        f1 = (x1 ^ (x1 >> 3)) & 1
        x1 = (x1 >> 1) ^ (f1 << 30)
        f2 = (x2 ^ (x2 >> 1) ^ (x2 >> 2) ^ (x2 >> 3)) & 1
        x2 = (x2 >> 1) ^ (f2 << 30)
    out = []
    for _ in range(n):
        out.append((x1 ^ x2) & 1)
        f1 = (x1 ^ (x1 >> 3)) & 1
        x1 = (x1 >> 1) ^ (f1 << 30)
        f2 = (x2 ^ (x2 >> 1) ^ (x2 >> 2) ^ (x2 >> 3)) & 1
        x2 = (x2 >> 1) ^ (f2 << 30)
    return out


def qpsk_mod(bits):
    s = 1.0 / math.sqrt(2.0)
    return [complex((1 - 2 * bits[2 * i]) * s, (1 - 2 * bits[2 * i + 1]) * s)
            for i in range(len(bits) // 2)]


def qpsk_soft(llr_i, llr_q):
    """Soft QPSK demod: given equalized symbol (I,Q) with sign convention
    I > 0 -> bit 0, produce LLRs positive = bit 1."""
    return [-llr_i, -llr_q]


def scramble(bits, c_init):
    g = gold_bits(c_init, len(bits))
    return [b ^ g[i] for i, b in enumerate(bits)]


# ---- self test -----------------------------------------------------------

def _selftest():
    import random
    rng = random.Random(1234)

    # 1. CRC-24A: known check (all-zero payload + CRC should be divisible)
    for nbits in (40, 256, 280):
        msg = [rng.randrange(2) for _ in range(nbits)]
        full = crc24a_attach(msg)
        assert crc24a_check(full), "crc attach/check failed"
    # srsRAN-style byte check: CRC of a byte sequence matches bitwise
    print("crc24a ok")

    # 2. Interleaver: pi(i) = (f1*i + f2*i^2) mod K
    for K in (40, 280, 512, 1024, 6144):
        fwd, rev = interleaver(K)
        assert sorted(fwd) == list(range(K))
        idx = cb_index(K)
        f1, f2 = F1_LIST[idx], F2_LIST[idx]
        for i in (0, 1, 7, K // 3, K - 1):
            assert fwd[i] == (f1 * i + f2 * i * i) % K
            assert rev[fwd[i]] == i
    print("interleaver ok")

    # 3. Turbo encode -> rate match -> decode with clean and noisy LLRs
    for K, rv, E in ((280, 0, 2616), (280, 1, 2616), (280, 2, 2616), (280, 3, 2616),
                     (280, 0, 900), (344, 0, 1200), (40, 0, 200), (1024, 2, 4000)):
        tbs = K - 24
        if K in (280, 344, 40, 1024):
            # K must be a valid CB size and tbs multiple of 8? not required here
            pass
        msg = [rng.randrange(2) for _ in range(tbs)]
        full = crc24a_attach(msg)
        assert len(full) == K
        coded = turbo_encode(full, K)
        assert len(coded) == 3 * (K + 4)
        tx = rm_turbo_tx(coded, E, rv)
        assert len(tx) == E
        # perfect LLRs: bit 0 -> -1, bit 1 -> +1 (positive = bit 1)
        llrs = [1.0 if b else -1.0 for b in tx]
        demi = rm_turbo_rx(llrs, K, E, rv)
        dec = TurboDecoder(K)
        bits, niter = dec.decode(demi, iters=8)
        assert bits == full, "turbo decode failed K=%d rv=%d E=%d" % (K, rv, E)
        assert crc24a_check(bits)
        # noisy
        llrs_n = [l * 1.0 + rng.gauss(0, 0.8) for l in llrs]
        demi_n = rm_turbo_rx(llrs_n, K, E, rv)
        dec = TurboDecoder(K)
        bits_n, niter_n = dec.decode(demi_n, iters=12)
        assert bits_n == full, "noisy turbo decode failed K=%d rv=%d E=%d" % (K, rv, E)
        print("K=%4d rv=%d E=%4d: clean ok, noisy ok (%d iters)" % (K, rv, E, niter_n))

    # 4. Scrambling/QPSK round trip
    c_init = 0xFFFF * 16384 + 5 * 512 + 210
    bits = [rng.randrange(2) for _ in range(200)]
    sc = scramble(bits, c_init)
    syms = qpsk_mod(sc)
    soft = []
    for z in syms:
        soft += qpsk_soft(z.real, z.imag)
    inv = 1.0 / math.sqrt(2.0)
    assert all(abs(v - (inv if b else -inv)) < 1e-12 for v, b in zip(soft, sc))
    print("scramble/qpsk ok")
    print("ALL FEC SELF TESTS PASSED")


if __name__ == "__main__":
    _selftest()
