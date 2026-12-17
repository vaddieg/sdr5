#!/usr/bin/env python3
"""Validate the EXACT on-device PBCH/MIB pipeline (integer, generated Q6 tables,
hardware conjugation convention) against a host-rendered capture.

The device convention (established by the working PSS/SSS stages): the captured
baseband z is the positive-exponent synthesis  z[t] = sum_k V[k] e^{+j2pi k t SC/FS},
and the per-subcarrier DFT extracts with the CONJUGATE kernel  r[k] = sum_t z[t]
e^{-j2pi k t SC/FS}  (i.e. C code: ar = x*wr + y*wi; ai = y*wr - x*wi with
W = wr + j*wi = e^{+j}). This is the opposite sign pair from tools/pbch_sim.py
(which is self-consistent in its own convention); both recover V[k] for their
respective buffers.

This script reads the REAL generated tables from src/main/sdr5/sdr5_cell_tw.h and
mirrors sdr5_cell.c's pbch_dft / crs_ab / rm / viterbi / crc bit-for-bit
(int32 arithmetic), so a pass here means the firmware logic is correct.
"""
import math, re, sys
import importlib.util

L = 667; Q = 64; SC = 15000; FS = 10_000_000
def i32(v):
    v &= 0xFFFFFFFF
    return v - 0x100000000 if v & 0x80000000 else v

def load_tables(path):
    h = open(path).read()
    def arr(name):
        m = re.search(rf'const \w+ {name}\[\d+\] = \{{(.*?)\}};', h, re.S)
        return [int(v) for v in m.group(1).split(',') if v.strip()]
    return arr('sdr5_pbch_dft_re'), arr('sdr5_pbch_dft_im'), \
           arr('sdr5_pbch_rm_idx'), arr('sdr5_pbch_rm_map')

def pbch_dft(z, pos, dft_re, dft_im):
    re_, im_ = [0]*72, [0]*72
    for k in range(72):
        ar = ai = 0
        base = k*L
        for t in range(L):
            x, y = z[pos+t].real, z[pos+t].imag
            ar = i32(ar + int(round(x*dft_re[base+t])) + int(round(y*dft_im[base+t])))
            ai = i32(ai + int(round(y*dft_re[base+t])) - int(round(x*dft_im[base+t])))
        re_[k] = ar >> 6
        im_[k] = ai >> 6
    return re_, im_

# ---- Gold / CRS / MIB / conv / rm (mirror of sdr5_cell.c) ----
def gold_bits(c_init, n):
    x1, x2 = 1, c_init & 0x7FFFFFFF
    out = []
    for _ in range(1600):
        f1 = (x1 ^ (x1 >> 3)) & 1; x1 = (x1 >> 1) ^ (f1 << 30)
        f2 = (x2 ^ (x2 >> 1) ^ (x2 >> 2) ^ (x2 >> 3)) & 1; x2 = (x2 >> 1) ^ (f2 << 30)
    for _ in range(n):
        out.append((x1 ^ x2) & 1)
        f1 = (x1 ^ (x1 >> 3)) & 1; x1 = (x1 >> 1) ^ (f1 << 30)
        f2 = (x2 ^ (x2 >> 1) ^ (x2 >> 2) ^ (x2 >> 3)) & 1; x2 = (x2 >> 1) ^ (f2 << 30)
    return out

def crs_ab(ns, l, pci, m):
    c_init = (1024*(7*(ns+1)+l+1)*(2*pci+1) + 2*pci + 1) & 0x7FFFFFFF
    b = gold_bits(c_init, 2)  # we only need 2 bits at position 2m; recompute below
    # replicate: advance 1600+2m, read two
    x1, x2 = 1, c_init
    for _ in range(1600 + 2*m):
        f1 = (x1 ^ (x1>>3)) & 1; x1 = (x1>>1) ^ (f1<<30)
        f2 = (x2 ^ (x2>>1) ^ (x2>>2) ^ (x2>>3)) & 1; x2 = (x2>>1) ^ (f2<<30)
    a = -1 if (x1 ^ x2) & 1 else 1
    f1 = (x1 ^ (x1>>3)) & 1; x1 = (x1>>1) ^ (f1<<30)
    f2 = (x2 ^ (x2>>1) ^ (x2>>2) ^ (x2>>3)) & 1; x2 = (x2>>1) ^ (f2<<30)
    b2 = -1 if (x1 ^ x2) & 1 else 1
    return a, b2

def render_symbol(freq, cp):
    """Positive-exponent synthesis (hardware convention) + CP."""
    ks = sorted(k for k, v in freq.items() if v != 0)
    vs = [freq[k] for k in ks]
    out = []
    for t in range(L):
        s = 0j
        for k, v in zip(ks, vs):
            s += v * complex(math.cos(2*math.pi*k*t*SC/FS), math.sin(2*math.pi*k*t*SC/FS))
        out.append(s)
    return out[-cp:] + out

def build(pci, nb_prb, sfn):
    spec = importlib.util.spec_from_file_location('sim', 'tools/pbch_sim.py')
    sim = importlib.util.module_from_spec(spec); spec.loader.exec_module(sim)
    mib = sim.mib_pack(nb_prb, 0, 2, sfn)
    v_shift = pci % 3
    remap = sim.pbch_re_map(v_shift)
    CP_SHORT, CP_LONG = 47, 53
    x = []
    pss = None
    for f in range(4):
        sym = sim.pbch_frame_symbols(mib, pci, f)
        grid = [dict() for _ in range(14)]
        for i, (l, k) in enumerate(remap):
            grid[7+l][k] = sym[i]
        # port-0 CRS: slot0 l0 (v0), slot1 l0 (v0), slot1 l4 (v3, extra)
        for slot, l, v in ((0,0,0), (1,0,0), (1,4,3)):
            o = (v + pci % 6) % 6
            for m in range(104, 116):
                k = 6*m - 660 + o
                if -36 <= k <= 35:
                    a, b = crs_ab(slot, l, pci, m)
                    grid[slot*7 + l][k] = complex(a/math.sqrt(2), b/math.sqrt(2))
        # layout: symbol 0 long CP, 1-6 short, 7 long, 8-13 short
        for s in range(14):
            cp = CP_LONG if s in (0, 7) else CP_SHORT
            sym_sig = render_symbol(grid[s], cp)
            if s == 6 and pss is None:
                pss = len(x) + cp          # start of symbol 6 useful part
            x += sym_sig
    return x, pss, mib

POLYS = (0x6D, 0x4F, 0x57)
def viterbi(llr, n=40):
    N = 64
    NEG = -32000
    met = [0]*N
    hist = [[0]*N for _ in range(n)]
    for i in range(n):
        b0, b1, b2 = llr[3*i], llr[3*i+1], llr[3*i+2]
        nmet = [NEG]*N
        for s in range(N):
            if met[s] == NEG: continue
            for d in (0, 1):
                sr = (s << 1) | d; ns = sr & 0x3F
                branch = met[s]
                for p, ll in zip(POLYS, (b0, b1, b2)):
                    v, c = sr & p, 0
                    while v: c ^= v & 1; v >>= 1
                    branch += -ll if c else ll
                if branch > nmet[ns]:
                    nmet[ns] = branch; hist[i][ns] = s
        met = nmet
    end = max(range(N), key=lambda s: met[s])
    out = [0]*n
    for i in range(n-1, -1, -1):
        out[i] = end & 1; end = hist[i][end]
    return out

def mib_crc16(bits24):
    reg = 0
    for b in bits24:
        reg ^= (b << 15)
        for _ in range(16):
            reg = ((reg << 1) ^ 0x1063) & 0xFFFF if reg & 0x8000 else (reg << 1) & 0xFFFF
    return reg

def main():
    dft_re, dft_im, rm_idx, rm_map = load_tables('src/main/sdr5/sdr5_cell_tw.h')
    PBCH_OFF = [720, 1434, 2148, 2862]
    CRS_OFF = [-4284, 720]
    CRS_NS = [0, 1]
    cases = [(210, 25, 17), (0, 50, 3), (123, 100, 42), (503, 6, 0), (42, 200, 63), (7, 15, 33)]
    ok = 0
    for pci, prb, sfn in cases:
        x, pss, mib = build(pci, prb, sfn)
        g = gold_bits(pci, 1920)
        llr = [0]*120
        anchors = [pss + f*10008 for f in range(4)]
        for f in range(4):
            h_re = [0]*72; h_im = [0]*72
            for c in range(2):
                re_, im_ = pbch_dft(x, anchors[f] + CRS_OFF[c], dft_re, dft_im)
                o = (pci % 6) % 6
                for m in range(104, 116):
                    k = 6*m - 660 + o
                    if -36 <= k <= 35:
                        a, b = crs_ab(CRS_NS[c], 0, pci, m)
                        h_re[k+36] += re_[k+36]*a + im_[k+36]*b
                        h_im[k+36] += im_[k+36]*a - re_[k+36]*b
            # linearly interpolate H between CRS taps (mirror of sdr5_cell.c)
            for k in range(72):
                if h_re[k] or h_im[k]: continue
                prev, nxt = k, k
                while prev >= 0 and not (h_re[prev] or h_im[prev]): prev -= 1
                while nxt < 72 and not (h_re[nxt] or h_im[nxt]): nxt += 1
                if prev < 0: h_re[k], h_im[k] = h_re[nxt], h_im[nxt]
                elif nxt >= 72: h_re[k], h_im[k] = h_re[prev], h_im[prev]
                else:
                    span = nxt - prev
                    h_re[k] = (h_re[prev]*(nxt-k) + h_re[nxt]*(k-prev)) // span
                    h_im[k] = (h_im[prev]*(nxt-k) + h_im[nxt]*(k-prev)) // span
            i = 0
            for l in range(4):
                re_, im_ = pbch_dft(x, anchors[f] + PBCH_OFF[l], dft_re, dft_im)
                for k in range(-36, 36):
                    if l < 2 and (k - (pci%3)) % 3 == 0: continue
                    y_re = i32(re_[k+36]*h_re[k+36] + im_[k+36]*h_im[k+36])
                    y_im = i32(im_[k+36]*h_re[k+36] - re_[k+36]*h_im[k+36])
                    bit0 = g[f*480 + i] ^ (0 if y_re >= 0 else 1)
                    bit1 = g[f*480 + i + 1] ^ (0 if y_im >= 0 else 1)
                    llr[rm_map[rm_idx[i % 120]]] += -1 if bit0 else 1
                    llr[rm_map[rm_idx[(i+1) % 120]]] += -1 if bit1 else 1
                    i += 2
        bits = viterbi(llr)
        dec = mib_crc16(bits[:24])
        decf = 0
        for i in range(16): decf = (decf << 1) | bits[24+i]
        masks = [0x0000, 0xFFFF, 0x5555]
        okp = next((p for p in range(3) if (dec ^ masks[p]) == decf), -1)
        v = 0
        for i in range(24): v = (v << 1) | bits[i]
        BW = [6,15,25,50,75,100,200]
        got_bw = BW[(v >> 21) & 7]
        got_sfn = (v >> 10) & 0xFF
        good = okp >= 0 and got_bw == prb and got_sfn == sfn
        ok += good
        print(f"PCI {pci:3d} {prb:3d} PRB sfn={sfn:2d} -> crc={'ok' if okp>=0 else 'FAIL'}"
              f" bw={got_bw} sfn={got_sfn} {'OK' if good else 'FAIL'}")
    print(f"{ok}/{len(cases)} decoded")
    sys.exit(0 if ok == len(cases) else 1)

if __name__ == '__main__':
    main()
