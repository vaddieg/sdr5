#!/usr/bin/env python3
"""Validate the generated TX sync burst against the firmware's own references,
replaying sdr5_cell.c's arithmetic in float64 (no overflow).

Expected result if both generators are spec-correct: PSS peak on root u=34 (NID2=0),
5 ms periodicity ~1.0, and the SSS for NID1=70 winning one symbol BEFORE the PSS hit
(LTE FDD order), giving PCI 210.
"""
import sys, re
import numpy as np

sys.path.insert(0, "tools")
import gen_lte_tx as G
import gen_cell_tables as C
import sib1_phy_sim as S

TW = "src/main/sdr5/sdr5_cell_tw.h"
RX_MHZ = 10
LAG = RX_MHZ * 5000        # 5 ms at 10 Msps


def parse(name):
    s = open(TW).read()
    m = re.search(r"const int16_t " + name + r"\[\d+\] = \{(.*?)\};", s, re.S)
    return np.array([int(v) for v in m.group(1).split(",") if v.strip()], dtype=np.int64)


def build_block():
    """Build the current generator's sync-only 40 ms test waveform."""
    block = np.zeros(G.BLOCK, dtype=np.complex128)
    root = C.ROOTS[2 - G.NID2]
    sss_pos = pss_pos = None
    for frame in range(G.NFRAMES):
        for subframe in (0, 5):
            for symbol, values in (
                    (5, C.sss_values(G.NID1, G.NID2, sub5=(subframe == 5))),
                    (6, C.pss_values(root))):
                sym = S.ofdm_symbol(S.values_by_k(values), peak=G.AMP)
                cp = G.SLOT_CPS[symbol]
                sym_cp = np.concatenate([sym[-cp:], sym])
                pos = (frame * 10 + subframe) * G.SUBFRAME \
                    + (symbol // 7) * G.SLOT + G.SLOT_STARTS[symbol]
                block[pos:pos + len(sym_cp)] = sym_cp
                if frame == 0 and subframe == 0:
                    if symbol == 5:
                        sss_pos = G.SLOT_STARTS[symbol] + cp
                    else:
                        pss_pos = G.SLOT_STARTS[symbol] + cp
    return block, sss_pos, pss_pos


def rx_buffer(block, n):
    """Zero-order hold 3 -> 10 Msps; Q stored negated exactly as sdr5_cell.c does."""
    idx = (np.arange(n) * 3) // 10 % len(block)
    iv = np.array([v.real for v in block], dtype=np.float64)[idx]
    qv = -np.array([v.imag for v in block], dtype=np.float64)[idx]
    return np.stack([iv, qv], axis=1)


def pow_at(zr, zi, re, im, p):
    L = len(re)
    acc_re = np.dot(zr[p:p + L], re) - np.dot(zi[p:p + L], im)
    acc_im = np.dot(zr[p:p + L], im) + np.dot(zi[p:p + L], re)
    return acc_re * acc_re + acc_im * acc_im


def pow_at_sss(zr, zi, re, im, p):
    """sdr5_cell.c's sss_correlate() order of operations: ar = x*re + y*im,
    ai = y*re - x*im (i.e. correlation WITHOUT undoing the negated Q storage)."""
    L = len(re)
    ar = np.dot(zr[p:p + L], re) + np.dot(zi[p:p + L], im)
    ai = np.dot(zi[p:p + L], re) - np.dot(zr[p:p + L], im)
    return ar * ar / L + ai * ai / L


def search(zr, zi, re, im, lo, hi, stride, fn=None):
    fn = fn or pow_at
    best = (0.0, -1)
    tot = 0.0
    cnt = 0
    for p in range(lo, hi + 1, stride):
        v = pow_at(zr, zi, re, im, p)
        tot += v; cnt += 1
        if v > best[0]:
            best = (v, p)
    return best, (tot / cnt if cnt else 0.0)


def main():
    block, sss_pos, pss_pos = build_block()
    peak = max(max(abs(v.real), abs(v.imag)) for v in block)
    print(f"TX burst: SSS at {sss_pos}, PSS at {pss_pos} (slot boundary "
          f"{pss_pos + G.CP_SHORT + G.FFT}), PCI {3 * G.NID1 + G.NID2}, peak {peak} LSB")
    n = LAG + 6000
    z = rx_buffer(block, n)
    zr, zi = z[:, 0], z[:, 1]
    L = len(parse("sdr5_pss_re_25"))

    # convention cross-check: TX generator vs firmware reference (should be ~+/-1)
    hre, him = C.render(C.pss_values(C.ROOTS[2 - G.NID2]))
    fre, fim = parse("sdr5_pss_re_34").astype(np.float64), parse("sdr5_pss_im_34").astype(np.float64)
    cos = lambda a, b: float(np.dot(a - a.mean(), b - b.mean())
                             / (np.linalg.norm(a - a.mean()) * np.linalg.norm(b - b.mean())))
    print(f"convention: cos(re) {cos(np.array(hre, dtype=np.float64), fre):+.4f}"
          f" cos(im) {cos(np.array(him, dtype=np.float64), fim):+.4f}")

    # stage 1, firmware order of operations: coarse stride 8 then fine +-24
    refs = {u: (parse(f"sdr5_pss_re_{u}").astype(np.float64),
                parse(f"sdr5_pss_im_{u}").astype(np.float64)) for u in (25, 29, 34)}
    coarse = {}
    for u, (re, im) in refs.items():
        (pw, p), mean = search(zr, zi, re, im, 0, n - L, 8)
        coarse[u] = (pw, p, mean)
        print(f"  coarse u={u:2d}: peak {pw:.3e} at {p}, mean {mean:.3e}, ratio {pw/max(mean,1):.1f}")
    u = max(coarse, key=lambda k: coarse[k][0])
    pw, p, _ = coarse[u]
    fine = {}
    for uu, (re, im) in refs.items():
        fine[uu] = search(zr, zi, re, im, max(0, p - 24), min(n - L, p + 24), 1)[0]
    u = max(fine, key=lambda k: fine[k][0])
    pw, pos = fine[u]
    idx = (25, 29, 34).index(u)
    nid2 = 2 - idx          # corrected mapping: u=34 -> NID2=0
    print(f"  fine: u={u} -> NID2={nid2}, position {pos}, peak {pw:.3e}")

    re, im = refs[u]
    p2 = pos + LAG
    pw2 = pow_at(zr, zi, re, im, p2) if p2 + L <= n else 0.0
    print(f"  5 ms periodicity: {pw2:.3e} ({pw2/pw:.3f} of the first peak)")

    # stage 2: SSS one symbol BEFORE the PSS (LTE FDD), candidate NID1s
    tw_re = parse("sdr5_cell_tw_re").astype(np.float64)
    tw_im = parse("sdr5_cell_tw_im").astype(np.float64)
    def sss_ref(nid1):
        d = C.sss_values(nid1, G.NID2)
        re = np.zeros(L); im = np.zeros(L)
        for j in range(62):
            re += d[j] * tw_re[j * L:(j + 1) * L]
            im += d[j] * tw_im[j * L:(j + 1) * L]
        return re / 64.0, im / 64.0
    c = pos - L
    lo, hi = max(0, c - 100), min(n - L, c + 100)
    for name, fn in (("PSS convention (conj)", pow_at), ("firmware SSS convention", pow_at_sss)):
        print(f"  [{name}]")
        for nid1 in (69, 70, 71, 0):
            sre, sim = sss_ref(nid1)
            (pw_s, ps), _ = search(zr, zi, sre, sim, lo, hi, 1, fn)
            print(f"    SSS NID1={nid1:3d}: best {pw_s:.3e} at {ps} (TX SSS lands near "
                  f"{sss_pos * 10 // 3}, window {lo}..{hi})")


if __name__ == "__main__":
    main()
