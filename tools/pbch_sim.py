#!/usr/bin/env python3
"""Host-side LTE PBCH/MIB reference: generator + decoder (36.211/36.212).

Purpose: de-risk the on-device PBCH/MIB stage before porting to C. The decoder
here mirrors the planned sdr5_cell.c implementation:
  - per-subcarrier 667-sample DFT at the 10 Msps capture rate (no FFT on device)
  - channel estimate from port-0 CRS in subframe symbols 8 and 12, linear
    interpolation across the 72 PBCH subcarriers
  - hard QPSK, unscramble, undo rate matching, tail-biting Viterbi, CRC-16
    check against the 1/2/4-port masks

Every spec detail was verified against TS 36.211 v19.1 (CRS 6.10.1, PBCH 6.6,
Gold 7.2) and TS 36.212 v19 (tail-biting conv 5.1.3.1, rate matching 5.1.4.2)
and cross-checked against srsRAN (pbch.c / rm_conv.c / convcoder.c).

Usage:
  pbch_sim.py            # self-test: encode/decode over PCI/bw/noise/offset
  pbch_sim.py --save /tmp/pbch.txt   # also dump one synthesized capture
"""
import cmath, math, sys
import numpy as np

# ---------------------------------------------------------------------------
# 36.211 7.2 Gold sequence
# ---------------------------------------------------------------------------
class Gold:
    def __init__(self, c_init):
        # x1(0)=1, x1(1..30)=0 ; x2(i) = bit i of c_init
        x1 = 1
        x2 = c_init & 0x7FFFFFFF
        # advance N_C = 1600 (c(n) = x(n+1600))
        for _ in range(1600):
            f1 = (x1 ^ (x1 >> 3)) & 1
            x1 = (x1 >> 1) ^ (f1 << 30)
            f2 = (x2 ^ (x2 >> 1) ^ (x2 >> 2) ^ (x2 >> 3)) & 1
            x2 = (x2 >> 1) ^ (f2 << 30)
        self.x1, self.x2 = x1, x2

    def bits(self, n):
        out = []
        for _ in range(n):
            out.append((self.x1 ^ self.x2) & 1)
            f1 = (self.x1 ^ (self.x1 >> 3)) & 1
            self.x1 = (self.x1 >> 1) ^ (f1 << 30)
            f2 = (self.x2 ^ (self.x2 >> 1) ^ (self.x2 >> 2) ^ (self.x2 >> 3)) & 1
            self.x2 = (self.x2 >> 1) ^ (f2 << 30)
        return out

# ---------------------------------------------------------------------------
# 36.212 9.1.1.2 MIB + 5.3.1 CRC/masks
# ---------------------------------------------------------------------------
BW_IDX = {6: 0, 15: 1, 25: 2, 50: 3, 75: 4, 100: 5, 200: 6}
BW_FROM_IDX = {0: 6, 1: 15, 2: 25, 3: 50, 4: 75, 5: 100, 6: 200}

def mib_pack(nb_prb, phich_dur=0, phich_res=2, sfn=0):
    assert sfn < 64
    # b0-b2 bw, b3 phich_dur, b4-b5 phich_res, b6-b13 sfn, b14-b23 spare(0)
    v = (BW_IDX[nb_prb] << 21) | (phich_dur << 20) | (phich_res << 18) | ((sfn & 0xFF) << 10)
    bits = [(v >> (23 - i)) & 1 for i in range(24)]
    return bits

CRC_MASKS = [
    [0]*16,                      # 1 antenna port
    [1]*16,                      # 2 antenna ports
    [i % 2 for i in range(16)],  # 4 antenna ports
]

def crc16_lte(bits):
    # G(D) = D^16 + D^12 + D^5 + D^4 + D^3 + D + 1
    reg = 0
    for b in bits:
        reg ^= (b << 15)
        for _ in range(16):
            reg = ((reg << 1) ^ 0x1063) & 0xFFFF if reg & 0x8000 else (reg << 1) & 0xFFFF
    return [(reg >> (15 - i)) & 1 for i in range(16)]

# ---------------------------------------------------------------------------
# 36.212 5.1.3.1 tail-biting rate-1/3 convolutional, K=7
# polys G1=0x6D G2=0x4F G3=0x57 (bit 0 = D^0)
# ---------------------------------------------------------------------------
POLYS = (0x6D, 0x4F, 0x57)

def conv_encode(bits):
    K = 7
    sr = 0
    for i in range(len(bits) - K + 1, len(bits)):
        sr = (sr << 1) | bits[i]
    out = []
    for i in range(len(bits)):
        sr = ((sr << 1) | bits[i]) & 0x7F
        for p in POLYS:
            v, c = sr & p, 0
            while v:
                c ^= v & 1
                v >>= 1
            out.append(c)
    assert len(out) == 3 * len(bits)
    return out

# ---------------------------------------------------------------------------
# 36.212 5.1.4.2 rate matching (matches srsRAN rm_conv_tx/rx)
# ---------------------------------------------------------------------------
P32 = [1, 17, 9, 25, 5, 21, 13, 29, 3, 19, 11, 27, 7, 23, 15, 31,
       0, 16, 8, 24, 4, 20, 12, 28, 2, 18, 10, 26, 6, 22, 14, 30]

def rm_tx(coded120, e_len):
    """coded120 = [v0[40], v1[40], v2[40]] -> e_len bits (1920 or 480)."""
    n_rows, n_cols = 2, 32
    k_p = n_rows * n_cols          # 64
    n_dummy = k_p - len(coded120) // 3   # 24
    tmp = [None] * (3 * k_p)
    k = 0
    for s in range(3):
        for j in range(n_cols):
            for i in range(n_rows):
                idx = i * n_cols + P32[j]
                if idx < n_dummy:
                    tmp[k] = None
                else:
                    tmp[k] = coded120[(idx - n_dummy) * 3 + s]
                k += 1
    out, j = [], 0
    while len(out) < e_len:
        if tmp[j] is not None:
            out.append(tmp[j])
        j = (j + 1) % len(tmp)
    return out

def rm_rx(soft):
    """soft (LLRs, any length multiple of the buffer traversal) -> 120 combined
    LLRs in coded order [v0(0),v1(0),v2(0), ...]. Exact inverse of rm_tx."""
    n_rows, n_cols = 2, 32
    k_p = n_rows * n_cols
    n_dummy = k_p - 40
    # build the null mask with the identical layout as rm_tx
    mask = [False] * (3 * k_p)
    k = 0
    for s in range(3):
        for j in range(n_cols):
            for i in range(n_rows):
                idx = i * n_cols + P32[j]
                mask[k] = (idx >= n_dummy)
                k += 1
    acc = [0.0] * (3 * k_p)
    pos = 0
    for bit in soft:
        while not mask[pos]:
            pos = (pos + 1) % (3 * k_p)
        acc[pos] += bit
        pos = (pos + 1) % (3 * k_p)
    out = [0.0] * (3 * 40)
    k = 0
    for s in range(3):
        for j in range(n_cols):
            for i in range(n_rows):
                idx = i * n_cols + P32[j]
                if idx >= n_dummy:
                    out[(idx - n_dummy) * 3 + s] = acc[k]
                k += 1
    return out

# ---------------------------------------------------------------------------
# 36.211 6.6 PBCH: 240 RE per frame, slot-1 symbols 0..3, freq-first
# ---------------------------------------------------------------------------
def pbch_re_map(v_shift):
    """Return list of (l, k) for the 240 PBCH elements, k relative to DC."""
    out = []
    for l in range(4):
        for k in range(-36, 36):
            if l < 2 and (k - v_shift) % 3 == 0:
                continue   # assumed CRS positions for ports 0-3
            out.append((l, k))
    assert len(out) == 240
    return out

def qpsk(bits):
    return [complex((1 - 2 * bits[2 * i]) / math.sqrt(2),
                    (1 - 2 * bits[2 * i + 1]) / math.sqrt(2))
            for i in range(len(bits) // 2)]

def pbch_frame_symbols(mib_bits, pci, frame_idx):
    """mib_bits: 24 -> the 240 QPSK symbols of one 10 ms frame (frame_idx 0..3)."""
    data = mib_bits + crc16_lte(mib_bits)          # 40
    # (mask applied per antenna count at the eNB; here 1 port = zeros)
    coded = conv_encode(data)                        # 120
    full = rm_tx(coded, 1920)                        # 1920
    g = Gold(pci)
    c = g.bits(1920)
    seg = [full[480 * frame_idx + i] ^ c[480 * frame_idx + i] for i in range(480)]
    return qpsk(seg)

# ---------------------------------------------------------------------------
# 36.211 6.10.1 CRS (port 0)
# ---------------------------------------------------------------------------
def crs_seq(ns, l, n_id, n_rb):
    """r(m) for m = 0..2*n_rb-1 (central window handled by caller)."""
    ncp = 1  # normal CP
    c_init = (1 << 10) * (7 * (ns + 1) + l + 1) * (2 * n_id + 1) + 2 * n_id + ncp
    g = Gold(c_init)
    b = g.bits(4 * 110)
    # m' = m + 110 - n_rb
    off = 110 - n_rb
    return [complex((1 - 2 * b[2 * (off + m)]) / math.sqrt(2),
                    (1 - 2 * b[2 * (off + m) + 1]) / math.sqrt(2))
            for m in range(2 * n_rb)]

def crs_re_positions(n_id, n_rb):
    """Port-0 CRS: (slot, l, [subcarriers rel to band start]) in one subframe."""
    v_shift = n_id % 6
    pos = []
    for slot in (0, 1):
        for l, v in ((0, 0), (4, 3)):
            subs = []
            m0 = (110 - n_rb) // 2            # central n_rb PRBs in 110-PRB numbering
            for m in range(m0, m0 + n_rb):
                o = (v + v_shift) % 6
                subs.append(6 * (m - m0) + o)
                subs.append(6 * (m - m0) + o + 1)
            pos.append((slot, l, subs))
    return pos

# ---------------------------------------------------------------------------
# OFDM rendering: central 110-PRB grid, 10 Msps, 667-sample symbols + CP
# ---------------------------------------------------------------------------
L = 667            # DFT window samples at 10 Msps
CP = 37           # normal CP samples
PERIOD = L + CP
FS = 10_000_000
SC = 15_000       # subcarrier spacing

def render_symbol(freq):
    """freq: dict subcarrier_index -> complex (relative to DC). Returns a
    PERIOD-sample numpy array (CP prepended)."""
    ks = np.array(sorted(k for k, v in freq.items() if v != 0), dtype=float)
    vs = np.array([freq[k] for k in sorted(freq) if freq[k] != 0])
    t = np.arange(L)
    ang = -2 * np.pi * np.outer(ks, t) * SC / FS   # (nsc, L)
    x = (vs[:, None] * np.exp(1j * ang)).sum(axis=0)
    return np.concatenate([x[-CP:], x])

# ---------------------------------------------------------------------------
# Simulated channel + impairments
# ---------------------------------------------------------------------------
def simple_channel(x, taps):
    out = [0j] * len(x)
    for d, g in taps:
        for i in range(d, len(x)):
            out[i] += g * x[i - d]
    return out

def add_offset(x, hz):
    t = np.arange(len(x))
    return x * np.exp(2j * np.pi * hz * t / FS)

def add_noise(x, snr_db):
    p = np.mean(np.abs(x) ** 2)
    np_ = p / (10 ** (snr_db / 10))
    rng = np.random.default_rng(1234)
    return x + (rng.standard_normal(len(x)) + 1j * rng.standard_normal(len(x))) * math.sqrt(np_ / 2)

# ---------------------------------------------------------------------------
# Decoder (mirrors the planned on-device algorithm)
# ---------------------------------------------------------------------------
def dft667(x, start, n_sc=72):
    """Per-subcarrier extraction: r_k = sum_t x[start+t] e^{+j2pi k t SC/FS}."""
    t = np.arange(L)
    ks = np.arange(-36, 36, dtype=float)
    ang = 2 * np.pi * np.outer(ks, t) * SC / FS
    W = np.exp(1j * ang)                      # (72, 667)
    return W @ np.asarray(x[start:start + L])

def interp_channel(measured):
    """Linear interpolation of H across 72 subcarriers from measured taps."""
    xs = sorted(measured)
    h = {}
    for k in range(-36, 36):
        if k in xs:
            h[k] = xs[k]
            continue
        if k < xs[0][0]:
            h[k] = xs[0][1]
        elif k > xs[-1][0]:
            h[k] = xs[-1][1]
        else:
            for (k0, h0), (k1, h1) in zip(xs, xs[1:]):
                if k0 <= k <= k1:
                    w = 0.0 if k1 == k0 else (k - k0) / (k1 - k0)
                    h[k] = h0 * (1 - w) + h1 * w
                    break
    return h

def branch_outs(sr):
    outs = []
    for p in POLYS:
        v, c = sr & p, 0
        while v:
            c ^= v & 1
            v >>= 1
        outs.append(c)
    return outs

def viterbi_tbc(llr, n=40):
    """Tail-biting rate-1/3 Viterbi. llr: 3*n floats, positive = bit 0 more
    likely. Free start (any initial state), best final state wins; the decoded
    bits are self-consistent because the encoder seeded the register with the
    last 6 input bits."""
    N = 1 << 6           # 6 memory bits
    NEG = float("-inf")
    metric = [0.0] * N            # free start
    path = [[None] * N for _ in range(n + 1)]
    for s in range(N):
        path[0][s] = []
    for i in range(n):
        b = llr[3 * i]          # systematic LLR
        p1, p2 = llr[3 * i + 1], llr[3 * i + 2]
        new = [NEG] * N
        newp = [None] * N
        for s in range(N):
            if metric[s] == NEG:
                continue
            for d in (0, 1):
                ns = ((s << 1) | d) & 0x3F
                outs = branch_outs((s << 1) | d)
                branch = metric[s]
                branch += b if outs[0] == 0 else -b
                branch += p1 if outs[1] == 0 else -p1
                branch += p2 if outs[2] == 0 else -p2
                if branch > new[ns]:
                    new[ns] = branch
                    newp[ns] = path[i][s] + [d]
        metric, path[i + 1] = new, newp
    end = max(range(N), key=lambda s: metric[s])
    return path[n][end]

def crc_check(data24, crc16bits, mask):
    chk = [crc16bits[i] ^ mask[i] for i in range(16)]
    return crc16_lte(data24) == chk

def estimate_cfo(iq, pss_sample, pci, n_frames=4, fs=FS, f_min=-60e3, f_max=60e3, step=250.0):
    """Coarse CFO estimate from the two port-0 CRS symbols (abs 7 and 11):
    grid-search offsets maximizing the coherence between the equalized
    channel of the two symbols (channel is quasi-static, so only the
    residual offset rotates the phase between them)."""
    # wide time baseline: first CRS symbol (frame 0, abs sym 7) vs last CRS
    # symbol (frame n_frames-1, abs sym 11) -> modulo ambiguity ~ FS/dt ~ 300 Hz
    base = pss_sample + PERIOD
    dt = (n_frames - 1) * 14 * PERIOD + 4 * PERIOD
    tA = np.arange(base, base + L, dtype=float)
    tB = np.arange(base + dt, base + dt + L, dtype=float)
    segA = np.asarray(iq[base:base + L])
    segB = np.asarray(iq[base + dt:base + dt + L])
    crsA = crs_seq(1, 0, pci, 110)
    crsB = crs_seq(1, 4, pci, 110)
    oA = (0 + pci % 6) % 6
    oB = (3 + pci % 6) % 6
    pairsA = [(mm, 6 * mm - 660 + oA) for mm in range(104, 116) if -36 <= 6 * mm - 660 + oA <= 35]
    pairsB = [(mm, 6 * mm - 660 + oB) for mm in range(104, 116) if -36 <= 6 * mm - 660 + oB <= 35]
    def score_at(f):
        rA = dft667(segA * np.exp(-2j * np.pi * f * tA / fs), 0)
        rB = dft667(segB * np.exp(-2j * np.pi * f * tB / fs), 0)
        hA = np.array([rA[k + 36] / crsA[mm] for mm, k in pairsA])
        hB = np.array([rB[k + 36] / crsB[mm] for mm, k in pairsB])
        a = hA * np.conj(hB)
        return abs(np.mean(a)) / (np.sqrt(np.mean(np.abs(hA) ** 2)) * np.sqrt(np.mean(np.abs(hB) ** 2)) + 1e-12)
    best_f, best_score = 0.0, -1.0
    for f in np.arange(f_min, f_max + 1, step):
        sc = score_at(f)
        if sc > best_score:
            best_score, best_f = sc, float(f)
    # fine refinement around the coarse optimum
    for f in np.arange(best_f - step, best_f + step + 1, step / 10):
        sc = score_at(f)
        if sc > best_score:
            best_score, best_f = sc, float(f)
    return best_f

def decode_mib(iq, pss_sample, pci, rate_mhz=10, n_frames=4, verbose=False):
    """pss_sample: absolute sample index where the PSS 667-sample symbol starts
    (as reported by sdr5_cell_find_pss). Returns dict or None."""
    # residual CFO correction (device: PSS/SSS stage does coarse CFO; this
    # mirrors that by estimating from the known port-0 CRS)
    cfo = estimate_cfo(iq, pss_sample, pci, n_frames)
    if verbose:
        print(f"  est cfo={cfo:.0f} Hz")
    t = np.arange(len(iq), dtype=float)
    iq = np.asarray(iq) * np.exp(-2j * np.pi * cfo * t / FS)

    v_shift = pci % 3
    re_map = pbch_re_map(v_shift)

    # symbol grid: PSS at absolute symbol 6 (slot 0 l=6); PBCH = slot 1
    # l=0..3 = absolute symbols 7..10; CRS port0 l=4 (slot1) = absolute 11.
    sub_sym = {
        5: pss_sample - PERIOD,       # SSS
        7: pss_sample + PERIOD,       # slot1 l=0 (PBCH + CRS v=0)
        8: pss_sample + 2 * PERIOD,
        9: pss_sample + 3 * PERIOD,
        10: pss_sample + 4 * PERIOD,
        11: pss_sample + 5 * PERIOD,  # slot1 l=4 (CRS v=3)
    }

    # Channel estimate from port-0 CRS. Spec: one RE per m at k = 6m + (v+v_shift)
    # mod 6; port 0 lives in slot0 l=0 (v=0) and slot1 l=4 (v=3). The central 72
    # holds ~12 taps per CRS symbol; we combine the 2 CRS symbols in EACH of the
    # n_frames (quasi-static channel) -> 4 x 2 x ~12 measurements per subcarrier.
    meas = {}
    cnt = {}
    for f in range(n_frames):
        base = sub_sym[7] + f * 14 * PERIOD
        # abs symbol 7 = slot1 l=0 (port0 v=0), abs symbol 11 = slot1 l=4 (v=3)
        for sym_off, (slot, l, v) in ((7, (1, 0, 0)), (11, (1, 4, 3))):
            r = dft667(iq, base + (sym_off - 7) * PERIOD)
            crs = crs_seq(slot, l, pci, 110)
            o = (v + pci % 6) % 6
            for m in range(104, 116):
                k = 6 * m - 660 + o
                if -36 <= k <= 35:
                    rv, cv = r[k + 36], crs[m]
                    if abs(cv) > 1e-9:
                        meas[k] = meas.get(k, 0j) + rv / cv
                        cnt[k] = cnt.get(k, 0) + 1
    meas = {k: meas[k] / cnt[k] for k in meas}
    H = interp_channel(list(meas.items()))
    if verbose:
        print(f"  ch-est taps={len(meas)}")

    g_seq = Gold(pci).bits(1920)
    frames = []
    for f in range(n_frames):
        base = sub_sym[7] + f * 14 * PERIOD  # rendered frame = 14 symbols
        # re-derive the four PBCH symbol positions for this frame
        pos = {7: base, 8: base + PERIOD, 9: base + 2 * PERIOD, 10: base + 3 * PERIOD}
        r = {l: dft667(iq, pos[7 + l]) for l in range(4)}
        # equalize + demod
        bits = []
        for (l, k) in re_map:
            h = H[k]
            y = r[l][k + 36] / h if abs(h) > 1e-9 else 0j
            bits += [0 if y.real >= 0 else 1, 0 if y.imag >= 0 else 1]
        # unscramble: need the sequence position of this frame within the period
        unsc = [bits[i] ^ g_seq[f * 480 + i] for i in range(480)]
        frames.append([2.0 * (1 - 2 * b) for b in unsc])
    # The 1920 bits are rate-matched ONCE across the whole 40 ms period
    # (10 traversals of the 192-bit buffer); combine then undo rate matching.
    all_soft = [b for fr in frames for b in fr]
    combined = rm_rx(all_soft)
    dec = viterbi_tbc(combined)
    data = [dec[i] for i in range(40)]     # 24 MIB + 16 CRC (mask 0 applied)
    mib = data[:24]
    crcb = data[24:]
    for ports, mask in ((1, CRC_MASKS[0]), (2, CRC_MASKS[1]), (4, CRC_MASKS[2])):
        if crc_check(mib, crcb, mask):
            v = 0
            for i in range(24):
                v = (v << 1) | mib[i]
            bw = BW_FROM_IDX[(v >> 21) & 7]
            phich_dur = (v >> 20) & 1
            phich_res = (v >> 18) & 3
            sfn8 = (v >> 10) & 0xFF
            if verbose:
                print(f"  MIB ok: ports={ports} bw={bw} PRB phich={phich_dur}/{phich_res} sfn8={sfn8}")
            return {"bw_prb": bw, "phich_dur": phich_dur, "phich_res": phich_res,
                    "sfn8": sfn8, "ports": ports}
    return None

# ---------------------------------------------------------------------------
# Test harness
# ---------------------------------------------------------------------------
def build_capture(pci, nb_prb, mib, taps, snr_db, offset_hz, n_frames=4):
    n_rb_win = 30                    # render a central 30-PRB window
    m_lo = (110 - n_rb_win) // 2     # absolute pair range: 2*PRB pairs
    mib_bits = mib_pack(nb_prb, 0, 2, mib)
    x = np.zeros(0)
    for f in range(n_frames):
        psym = pbch_frame_symbols(mib_bits, pci, f)
        re_map = pbch_re_map(pci % 3)
        grid = [dict() for _ in range(14)]
        for i, (l, k) in enumerate(re_map):
            grid[7 + l][k] = psym[i]
        v_shift = pci % 6
        for slot in (0, 1):
            # port-0 v (36.211 6.10.1.2): l=0 -> 0, l=4 -> 3, independent of slot
            for l, v in ((0, 0), (4, 3)):
                crs = crs_seq(slot, l, pci, 110)
                o = (v + v_shift) % 6
                # k = 6m + o : one CRS subcarrier per m (2 per RB)
                for m in range(2 * m_lo, 2 * (m_lo + n_rb_win)):
                    grid[slot * 7 + l][6 * m - 660 + o] = crs[m]
        for s in range(14):
            x = np.concatenate([x, render_symbol(grid[s])])
    x = simple_channel(x, taps)
    x = add_offset(x, offset_hz)
    x = add_noise(x, snr_db)
    pss = 6 * PERIOD + CP   # start of PSS useful part (device correlator peak)
    return x, pss

def selftest():
    cases = [
        # pci, prb, sfn, taps, snr, offset
        (210, 25, 17, [(0, 1.0)], 30, 0),
        (210, 25, 17, [(0, 1.0)], 15, 0),
        (0, 50, 3, [(0, 1.0), (5, 0.5)], 15, 0),
        (123, 100, 42, [(0, 1.0), (12, 0.4)], 12, 25000),
        (503, 6, 0, [(0, 0.9), (3, 0.6)], 10, -18000),
        (42, 200, 63, [(0, 1.0), (8, 0.5), (20, 0.3)], 10, 34000),
        (7, 15, 33, [(0, 1.0), (15, 0.5)], 8, 0),
    ]
    ok = 0
    for pci, prb, sfn, taps, snr, off in cases:
        cap, pss = build_capture(pci, prb, sfn, taps, snr, off)
        res = decode_mib(cap, pss, pci, n_frames=4)
        good = res and res["bw_prb"] == prb and res["sfn8"] == sfn
        ok += bool(good)
        print(f"PCI {pci:3d} {prb:3d} PRB sfn={sfn:2d} snr={snr} dB off={off/1000:+5.1f} kHz"
              f" taps={len(taps)} -> {res} {'OK' if good else 'FAIL'}")
    print(f"{ok}/{len(cases)} cases decoded")
    return ok == len(cases)

if __name__ == "__main__":
    if "--save" in sys.argv:
        p = sys.argv[sys.argv.index("--save") + 1]
        cap, pss = build_capture(210, 25, 17, [(0, 1.0), (8, 0.5)], 12, 25000)
        with open(p, "w") as f:
            f.write(f"# pss={pss}\n")
            for s in cap:
                f.write(f"{s.real:.6f} {s.imag:.6f}\n")
        print("saved", p, len(cap), "samples")
    if selftest():
        print("PBCH/MIB host reference: PASS")
    else:
        print("PBCH/MIB host reference: FAIL")
        sys.exit(1)
