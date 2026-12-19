#!/usr/bin/env python3
"""Host reference for the LTE SIB1 PDSCH PHY chain (subframe 5, FDD, normal CP).

Models the 3 MSps / FFT-200 test emitter (tools/gen_lte_tx.py) and the on-device
10 Msps receiver (667-sample DFT windows with exact 15 kHz spacing):

    TB (TBS bits) -> CRC-24A -> turbo -> rate match -> scramble (SI-RNTI)
    -> QPSK -> PDSCH RE map (subframe 5, 1 CRS port) -> OFDM (3 MSps)
    -> resample 10/3 -> 10 Msps waveform
    -> DFT -> CRS channel estimate -> equalize -> QPSK soft demap
    -> descramble -> rate dematch -> turbo decode -> CRC-24A -> TB bits
    -> SIB1 UPER parse (tools/sib1_uper_ref.py)

The cell parameters match the hardware test cell: 15 PRB (3 MHz), PCI 210
(NID1 70, NID2 0), SFN 17, 1 antenna port, CFI 2, allocation PRB 0..9
(rb_start 0, nprb 10), TBS index 0 -> TBS 256 (K 280), RV 0.

Run directly for the self test.
"""
import math
import sys
import os

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import lte_fec_ref as F

# ---- cell configuration ---------------------------------------------------

NB_PRB = 15
PCI = 210
NID1, NID2 = 70, 0
SFN = 17
CFI = 2
RB_START = 0
NPRB = 10
TBS_IDX = 0
RV = 0
SI_RNTI = 0xFFFF

# TS 36.213 table 7.1.7.2.1-1 (first rows needed here)
TBS_TABLE = [
    [16, 32, 56, 88, 120, 152, 176, 208, 224, 256, 288, 328, 336, 392, 440, 488,
     520, 552, 600, 632, 680, 720, 776, 808, 856, 904, 936, 984, 1032, 1080,
     1128, 1160, 1224, 1256, 1304, 1368, 1400, 1464, 1512, 1560, 1608, 1656,
     1704, 1752, 1800, 1848, 1896, 1944, 1992, 2040, 2088, 2136, 2184, 2232,
     2280, 2328, 2376, 2424, 2472, 2520, 2568, 2616, 2664, 2712, 2760, 2808,
     2856, 2904, 2952, 3000, 3048, 3096, 3144, 3192, 3240, 3288, 3336, 3384,
     3432, 3480, 3528, 3576, 3624, 3672, 3720, 3768, 3816, 3864, 3912, 3960,
     4008, 4056, 4104, 4152, 4200, 4248, 4296, 4344, 4392, 4440, 4488, 4536,
     4584, 4632, 4680, 4728, 4776, 4824, 4872, 4920, 4968, 5016],
]


def tbs_from_idx(tbs_idx, nprb):
    return TBS_TABLE[tbs_idx][nprb - 1]


# ---- 36.211 sequences -----------------------------------------------------

KS = [k for k in range(-31, 32) if k != 0]
U_OF_NID2 = {0: 34, 1: 29, 2: 25}


def pss_zc(u, length=63):
    return [complex(math.cos(-math.pi * u * n * (n + 1) / length),
                    math.sin(-math.pi * u * n * (n + 1) / length)) for n in range(length)]


def mseq31(offsets):
    x = [0, 0, 0, 0, 1]
    for n in range(5, 31):
        b = 0
        for k in offsets:
            b ^= x[n - k]
        x.append(b)
    return [1 - 2 * v for v in x]


def sss_values(nid1, nid2, sub5=False):
    s = mseq31([3, 5])
    c = mseq31([2, 5])
    z = mseq31([1, 3, 4, 5])
    qp = nid1 // 30
    q = (nid1 + qp * (qp + 1) // 2) // 30
    mp = nid1 + q * (q + 1) // 2
    m0 = mp % 31
    m1 = (m0 + mp // 31 + 1) % 31
    d = [0] * 62
    for n in range(31):
        d[2 * n] = s[(n + (m1 if sub5 else m0)) % 31] * c[(n + nid2) % 31]
        d[2 * n + 1] = (s[(n + (m0 if sub5 else m1)) % 31] * c[(n + nid2 + 3) % 31]
                        * z[(n + (m1 % 8 if sub5 else m0 % 8)) % 31])
    return d


def pss_values():
    x = pss_zc(U_OF_NID2[NID2])
    return [x[k + 31] for k in KS]


def values_by_k(seq_values):
    return {k: seq_values[j] for j, k in enumerate(KS)}


def gold_bits(c_init, n):
    return F.gold_bits(c_init, n)


def crs_ref(ns, l_in_slot, pci, m_prime):
    """Port-0 CRS symbol (a + jb)/sqrt(2) at sequence index m' (36.211 6.10.1)."""
    c_init = (1024 * (7 * (ns + 1) + l_in_slot + 1) * (2 * pci + 1) + 2 * pci + 1) & 0x7FFFFFFF
    b = gold_bits(c_init, 2 * (m_prime + 1))
    return complex((1 - 2 * b[2 * m_prime]) / math.sqrt(2),
                   (1 - 2 * b[2 * m_prime + 1]) / math.sqrt(2))


def crs_shift(pci, l_in_slot):
    v = 0 if l_in_slot == 0 else 3
    return (v + pci % 6) % 6


# ---- RE mapping / E -------------------------------------------------------

def pdsch_re_list(subframe, cfi, rb_start, nprb, nb_prb=NB_PRB, pci=PCI, ports=1):
    """Ordered list of (l, k_abs) PDSCH REs for a FDD normal-CP subframe.
    k_abs is the subcarrier index 0..nb_prb*12-1 (DC at nb_prb*6)."""
    nsc = nb_prb * 12
    central_lo, central_hi = nb_prb * 6 - 36, nb_prb * 6 + 36
    res = []
    for l in range(cfi, 14):
        is_crs_sym = l in (0, 4, 7, 11)
        central = (subframe in (0, 5)) and (
            (5 <= l <= 6) or (subframe == 0 and 7 <= l <= 10))
        if is_crs_sym:
            # l is the symbol within the subframe; slot-local l is l % 7
            lslot = l % 7
            v = 0 if lslot == 0 else 3
            shift = (v + pci % 6) % 6
            crs_ports = ports
        else:
            shift = 0
            crs_ports = 0
        for k in range(rb_start * 12, (rb_start + nprb) * 12):
            if central and central_lo <= k < central_hi:
                continue
            if is_crs_sym:
                if crs_ports == 1:
                    if (k - shift) % 6 == 0:
                        continue
                else:
                    # 2/4 ports: all mod-3 residues of the port-0/1 pair
                    if (k - pci % 6) % 3 == 0:
                        continue
            res.append((l, k))
    return res


def pdsch_e(subframe, cfi, rb_start, nprb, nb_prb=NB_PRB, pci=PCI, ports=1):
    return 2 * len(pdsch_re_list(subframe, cfi, rb_start, nprb, nb_prb, pci, ports))


# ---- SIB1 payload -> TB bits ---------------------------------------------

def sib1_bits_from_hex(h):
    data = bytes.fromhex(h)
    bits = []
    for byte in data:
        for i in range(7, -1, -1):
            bits.append((byte >> i) & 1)
    return bits


def make_tb(sib1_hex, tbs):
    bits = sib1_bits_from_hex(sib1_hex)
    assert len(bits) <= tbs
    return bits + [0] * (tbs - len(bits))


def encode_tb(tb_bits, E, rv=0, subframe=5, rnti=SI_RNTI, pci=PCI):
    K = len(tb_bits) + 24
    full = F.crc24a_attach(tb_bits)
    coded = F.turbo_encode(full, K)
    rm = F.rm_turbo_tx(coded, E, rv)
    cinit = (rnti << 14) + (subframe << 9) + pci
    scr = F.scramble(rm, cinit)
    syms = F.qpsk_mod(scr)
    return syms, K


def decode_llrs(llr, K, E, rv, iters=12):
    demi = F.rm_turbo_rx(llr, K, E, rv)
    dec = F.TurboDecoder(K)
    bits, niter = dec.decode(demi, iters=iters)
    return bits, niter, F.crc24a_check(bits)


# ---- OFDM waveform generation (3 MSps, FFT 200) ---------------------------

RATE3 = 3_000_000
FFT = 200
CP_LONG, CP_SHORT = 16, 14
SUBFRAME3 = 3000
SLOT3 = 1500
AMP = 60

SLOT_STARTS = [0, 216, 430, 644, 858, 1072, 1286]
SLOT_CPS = [CP_LONG, CP_SHORT, CP_SHORT, CP_SHORT, CP_SHORT, CP_SHORT, CP_SHORT]


def ofdm_symbol(grid, peak=AMP):
    bins = np.zeros(FFT, dtype=np.complex128)
    for k, v in grid.items():
        bins[k % FFT] += v
    sym = np.fft.ifft(bins) * FFT
    top = max(np.max(np.abs(sym.real)), np.max(np.abs(sym.imag)))
    g = peak / top if top else 0.0
    sym = sym * g
    # scale() in gen_lte_tx.py rounds each component to int
    sym = np.round(sym.real) + 1j * np.round(sym.imag)
    return sym


def build_subframe_grid(sf, sib1_syms, pbch_syms, pdsch_syms, ports=1):
    """Build the 14-symbol subcarrier grid for subframe sf of a 15 PRB cell.
    sf is the subframe index within the radio frame (0..9); only the relevant
    subcarriers are populated (k_rel -90..89 for a 15 PRB cell)."""
    grid = [dict() for _ in range(14)]
    ns0 = 2 * sf
    # CRS (port 0) in symbols 0, 4, 7, 11 for all subframes
    for l in (0, 4, 7, 11):
        slot = l // 7
        lslot = l % 7
        v = 0 if lslot == 0 else 3
        shift = (v + PCI % 6) % 6
        for m in range(0, 2 * NB_PRB):
            k_abs = 6 * m + shift
            if k_abs >= NB_PRB * 12:
                continue
            k_rel = k_abs - NB_PRB * 6
            m_prime = m + (110 - NB_PRB)
            grid[l][k_rel] = crs_ref(ns0 + slot, lslot, PCI, m_prime)
    # PSS/SSS in subframes 0 and 5
    if sf in (0, 5):
        for k in KS:
            grid[5][k] = sss_values(NID1, NID2, sub5=(sf == 5))[KS.index(k)]
            grid[6][k] = pss_values()[KS.index(k)]
    # PBCH in subframe 0 (symbols 7..10, central 72 subcarriers, 4-port holes)
    if sf == 0 and pbch_syms is not None:
        v_shift = PCI % 3
        i = 0
        for l in range(4):
            for k in range(-36, 36):
                if l < 2 and (k - v_shift) % 3 == 0:
                    continue
                grid[7 + l][k] = pbch_syms[i]
                i += 1
        assert i == 240
    # PDSCH in subframe 5
    if sf == 5 and pdsch_syms is not None:
        re_list = pdsch_re_list(sf, CFI, RB_START, NPRB, NB_PRB, PCI, ports)
        assert len(pdsch_syms) == len(re_list), (len(pdsch_syms), len(re_list))
        for (l, k_abs), v in zip(re_list, pdsch_syms):
            grid[l][k_abs - NB_PRB * 6] = v
    return grid


def render_frame_3ms(sib1_hex="404c424c1123400abcd08582010638", tbs=None):
    """Render one 10 ms frame at 3 MSps with SIB1 in subframe 5."""
    if tbs is None:
        tbs = tbs_from_idx(TBS_IDX, NPRB)
    tb = make_tb(sib1_hex, tbs)
    E = pdsch_e(5, CFI, RB_START, NPRB, NB_PRB, PCI, 1)
    syms, K = encode_tb(tb, E, RV)
    # PBCH segment 0 (MIB) -- only needed for realism; receiver's PBCH test uses it
    import importlib.util
    spec = importlib.util.spec_from_file_location(
        'pbch_sim', os.path.join(os.path.dirname(os.path.abspath(__file__)), 'pbch_sim.py'))
    sim = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(sim)
    mib = sim.mib_pack(NB_PRB, 0, 2, SFN)
    full = sim.rm_tx(sim.conv_encode(mib + sim.crc16_lte(mib)), 1920)
    g = gold_bits(PCI, 1920)
    pbch_syms = F.qpsk_mod([full[i] ^ g[i] for i in range(480)])
    block = np.zeros(10 * SUBFRAME3, dtype=np.complex128)
    for sf in range(10):
        grid = build_subframe_grid(sf, syms, pbch_syms, syms)
        for s in range(14):
            vals = grid[s]
            if not vals:
                continue
            sym = ofdm_symbol(vals)
            cp = SLOT_CPS[s % 7]
            sym_cp = np.concatenate([sym[-cp:], sym])
            pos = sf * SUBFRAME3 + (s // 7) * SLOT3 + SLOT_STARTS[s % 7]
            block[pos:pos + len(sym_cp)] = sym_cp
    return block, tb, syms, K, E


def resample_10(block3):
    """Bandlimited 10/3 resampling of a periodic 3 MSps block to 10 MSps."""
    n1 = len(block3)
    n2 = n1 * 10 // 3
    assert n1 * 10 % 3 == 0
    x = np.fft.fft(block3)
    y = np.zeros(n2, dtype=np.complex128)
    # bins 0..n1/2-1 -> same positive frequencies in n2
    h = n1 // 2
    y[:h] = x[:h]
    y[n2 - h + 1:] = x[n1 - h + 1:]
    y[n2 // 2] = x[n1 // 2]
    out = np.fft.ifft(y) * (n2 / n1)
    return out


# ---- receiver (10 Msps, 667-sample DFT) -----------------------------------

SYM_USEFUL_3 = [16, 230, 444, 658, 872, 1086, 1300, 1516, 1730, 1944, 2158, 2372, 2586, 2800]
PSS_USEFUL_3 = 1300  # symbol 6 useful start within a subframe
# symbol useful offsets relative to the PSS anchor at 10 Msps (exact 10/3 scale, rounded)
SYM_OFF10 = [int(round((u - PSS_USEFUL_3) * 10.0 / 3.0)) for u in SYM_USEFUL_3]

DFT_LEN = 667


def dft_grid(sig10, anchor, k_list, symbols):
    """Extract the 10 Msps DFT of the requested symbols at the requested
    subcarrier indices (k relative to DC). Returns dict symbol -> array over k_list."""
    ks = np.array(k_list, dtype=np.float64)
    t = np.arange(DFT_LEN, dtype=np.float64)
    # kernel exp(-j 2pi k t * 15000 / 1e7)
    W = np.exp(-2j * np.pi * (3.0 / 2000.0) * np.outer(ks, t))  # (nsc, 667)
    out = {}
    for l in symbols:
        pos = anchor + SYM_OFF10[l]
        seg = sig10[pos:pos + DFT_LEN]
        assert len(seg) == DFT_LEN
        out[l] = W @ seg
    return out


def interp_grid(k_list, grid_k, grid_h):
    """Linear interpolation of (grid_k, grid_h) onto k_list, holding the edges."""
    H = np.zeros(len(k_list), dtype=np.complex128)
    grid_k = sorted(grid_k)
    gmap = dict(zip(grid_k, grid_h))
    for i, k in enumerate(k_list):
        if k in gmap:
            H[i] = gmap[k]
            continue
        lo = None
        hi = None
        for g in grid_k:
            if g < k:
                lo = g
            elif g > k and hi is None:
                hi = g
        if lo is None:
            H[i] = gmap[hi]
        elif hi is None:
            H[i] = gmap[lo]
        else:
            a = (k - lo) / (hi - lo)
            H[i] = gmap[lo] * (1 - a) + gmap[hi] * a
    return H


def channel_estimate_syms(sig10, anchor, k_list, ns0, pci, ports=1):
    """Estimate H per CRS symbol (port-0 CRS, 6-subcarrier spacing, interpolated
    in frequency to k_list). Returns dict symbol -> H array."""
    crs_syms = [0, 4, 7, 11]
    d = dft_grid(sig10, anchor, k_list, crs_syms)
    out = {}
    for l in crs_syms:
        slot = l // 7
        lslot = l % 7
        v = 0 if lslot == 0 else 3
        shift = (v + pci % 6) % 6
        grid_k, grid_h = [], []
        for i, k in enumerate(k_list):
            if (k - shift) % 6 != 0:
                continue
            m_prime = (k - shift) // 6 + 110
            ref = crs_ref(ns0 + slot, lslot, pci, m_prime)
            grid_k.append(k)
            grid_h.append(d[l][i] * np.conj(ref))
        out[l] = interp_grid(k_list, grid_k, grid_h)
    return out


def channel_at_symbol(H_by_sym, l):
    """Channel estimate for PDSCH symbol l: linear interpolation in time between
    the surrounding CRS symbols (0,4,7,11), hold after the last one."""
    syms = sorted(H_by_sym.keys())
    if l <= syms[0]:
        return H_by_sym[syms[0]]
    if l >= syms[-1]:
        return H_by_sym[syms[-1]]
    lo = max(s for s in syms if s <= l)
    hi = min(s for s in syms if s >= l)
    if lo == hi:
        return H_by_sym[lo]
    a = (l - lo) / (hi - lo)
    return H_by_sym[lo] * (1 - a) + H_by_sym[hi] * a


def demod_pdsch(sig10, anchor, subframe, cfi, rb_start, nprb, rv, E,
                nb_prb=NB_PRB, pci=PCI, ports=1, rnti=SI_RNTI):
    """Demap the PDSCH and return E LLRs (positive = bit 1)."""
    nsc = nb_prb * 12
    k_abs_lo, k_abs_hi = rb_start * 12, (rb_start + nprb) * 12
    k_list = [k - nb_prb * 6 for k in range(k_abs_lo, k_abs_hi)]
    ns0 = 2 * subframe
    H_by_sym = channel_estimate_syms(sig10, anchor, k_list, ns0, pci, ports)
    d = dft_grid(sig10, anchor, k_list, list(range(0, 14)))
    k_index = {k: i for i, k in enumerate(k_list)}
    re_list = pdsch_re_list(subframe, cfi, rb_start, nprb, nb_prb, pci, ports)
    cinit = (rnti << 14) + (subframe << 9) + pci
    c = gold_bits(cinit, E)
    llr = []
    H_cache = {}
    for idx, (l, k_abs) in enumerate(re_list):
        k_rel = k_abs - nb_prb * 6
        i = k_index[k_rel]
        if l not in H_cache:
            H_cache[l] = channel_at_symbol(H_by_sym, l)
        H = H_cache[l]
        y = d[l][i] * np.conj(H[i]) / (np.abs(H[i]) ** 2 + 1e-12)
        # QPSK: I>0 -> bit0=0; positive LLR = bit 1
        l0 = -y.real * (1 - 2 * c[2 * idx])
        l1 = -y.imag * (1 - 2 * c[2 * idx + 1])
        llr.append(l0)
        llr.append(l1)
        if len(llr) >= E:
            break
    return llr[:E]


# ---- self test ------------------------------------------------------------

def _selftest():
    sib1_hex = "404c424c1123400abcd08582010638"  # tools/sib1_vectors.h "simple"
    tbs = tbs_from_idx(TBS_IDX, NPRB)
    print("cell: %d PRB PCI %d CFI %d alloc PRB %d..%d TBS %d"
          % (NB_PRB, PCI, CFI, RB_START, RB_START + NPRB - 1, tbs))
    E = pdsch_e(5, CFI, RB_START, NPRB, NB_PRB, PCI, 1)
    print("E =", E)
    block3, tb, syms, K, E = render_frame_3ms(sib1_hex, tbs)
    sig10 = resample_10(block3)
    # subframe 5 starts at 50000 samples at 10 Msps; PSS anchor = + round(1300*10/3)
    anchor = 50000 + int(round(1300 * 10.0 / 3.0))
    print("anchor", anchor, "peak", np.max(np.abs(sig10)))
    llr = demod_pdsch(sig10, anchor, 5, CFI, RB_START, NPRB, RV, E)
    bits, niter, ok = decode_llrs(llr, K, E, RV, iters=12)
    print("decode: niter", niter, "crc_ok", ok)
    assert ok, "CRC failed"
    payload = bits[:tbs]
    got_hex = "".join("%02x" % sum(payload[8 * i + k] << (7 - k) for k in range(8))
                      for i in range(len(sib1_hex) // 2))
    print("payload:", got_hex)
    assert got_hex == sib1_hex, (got_hex, sib1_hex)
    from sib1_uper_ref import decode_sib1
    info = decode_sib1(bytes.fromhex(got_hex))
    pl = info['plmns'][0]
    print("SIB1 parsed: mcc %s mnc %s tac %d cell %d"
          % (pl['mcc'], pl['mnc'], info['tac'], info['cell_id']))

    # blind search over CFI x nprb x rv using the same captured waveform
    found = None
    for cfi in (2, 1, 3):
        for nprb in (9, 10, 11, 12):
            e = pdsch_e(5, cfi, 0, nprb, NB_PRB, PCI, 1)
            for rv in (0, 1, 2, 3):
                l = demod_pdsch(sig10, anchor, 5, cfi, 0, nprb, rv, e)
                b, it, okk = decode_llrs(l, K, e, rv, iters=8)
                if okk:
                    found = (cfi, nprb, rv)
                    break
            if found:
                break
        if found:
            break
    print("blind search found:", found)
    assert found == (CFI, NPRB, RV), found
    print("ALL SIB1 PHY SELF TESTS PASSED")


if __name__ == "__main__":
    _selftest()
