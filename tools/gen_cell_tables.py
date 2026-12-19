#!/usr/bin/env python3
"""Regenerate src/main/sdr5/sdr5_cell_tw.h - the LTE sync references used by the
on-device PSS/SSS detector (fixed 10 Msps capture rate, Q6 values).

Two defects in the previous tables are fixed here, both verified against 36.211:

1. Subcarrier indices. The old tables rendered the 62 sync subcarriers onto indices
   0..61 instead of the LTE indices -31..-1 and 1..31 (DC unused). That is a shift of
   +31 subcarriers = +465 kHz, so every reference was a sync-shaped burst sitting
   465 kHz off-centre and could not correlate with a real cell's sync channel.
   Measured: the old tables scored cos ~ 0 against a correctly-mapped PSS.

2. PSS sequence definition. The old PSS references were built from a length-63
   m-sequence with +-1 (BPSK) values. That is NR's PSS, not LTE's. LTE PSS (36.211
   6.11.3.2) is a Zadoff-Chu sequence of length 63, x(n) = exp(-j*pi*u*n*(n+1)/63)
   with u = 25, 29, 34, and the term n = 31 is dropped because it would land on DC.
   The values are complex, so a real-valued reference never matched a real cell.

Subcarrier mapping (both signals): d(k) for k = -31..-1 and 1..31 in ascending
frequency order, so row j of the table belongs to the j-th of those indices and
sdr5_cell.c's sss_seq() F[0..61] ordering stays correct.

u -> NID2: u = 34 for NID2 = 0, u = 29 for NID2 = 1, u = 25 for NID2 = 2 (the
u-difference between NID2 = 0 and NID2 = 2 is 34 - 25 = 9, which divides 63). The
array names keep the root numbers, so the firmware's mapping must read
NID2 = 2 - root_index over the order {25, 29, 34}.
"""
import math, sys

OUT = sys.argv[1] if len(sys.argv) > 1 else "src/main/sdr5/sdr5_cell_tw.h"
L = 667          # one 15 kHz-spaced sync symbol at 10 Msps (200 * 10/3 = 666.67)
Q = 64           # Q6 scaling, matching sdr5_cell.c's ">> 6"
KS = [k for k in range(-31, 32) if k != 0]     # 62 used subcarriers, ascending order
ROOTS = (25, 29, 34)                           # -> NID2 2, 1, 0


def pss_zc(u, length=63):
    """LTE PSS (36.211 6.11.3.2): complex Zadoff-Chu, term n=31 unused."""
    return [complex(math.cos(-math.pi * u * n * (n + 1) / length),
                    math.sin(-math.pi * u * n * (n + 1) / length)) for n in range(length)]


def pss_values(u):
    """Values for the 62 used subcarriers: index k carries d(n) with n = k + 31."""
    x = pss_zc(u)
    return [x[k + 31] for k in KS]


def mseq31(offsets):
    """Length-31 m-sequence as defined in 36.211: a 5-stage register with
    x(n) = XOR of x(n-k) for k in offsets, initial state x(0..3)=0, x(4)=1.
    Returns +-1 (0 -> +1, 1 -> -1). NOTE: an earlier version here ran the feedback
    through a 31-long register (bit = x[0]^x[t]) - that is a degree-31 LFSR with
    period 2^31-1, not the spec's 5-stage sequence, so every SSS value it produced
    was wrong. Measured consequence: the board's own LTE burst had a perfect PSS
    (root u=34 found, periodicity ok) but no SSS matched any of the 168 groups
    (best/median only 1.3) - the transmitted SSS simply was not an LTE SSS."""
    x = [0, 0, 0, 0, 1]
    for n in range(5, 31):
        b = 0
        for k in offsets:
            b ^= x[n - k]
        x.append(b)
    return [1 - 2 * v for v in x]


def sss_values(nid1, nid2, sub5=False):
    """SSS (36.211 6.11.2): interleaved BPSK pairs, ascending k order.
    s: x(n)=x(n-3)+x(n-5); c: x(n)=x(n-2)+x(n-5); z: x(n)=x(n-1)+x(n-3)+x(n-4)+x(n-5)
    (identical to the firmware's sss_init, so TX and RX agree)."""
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


def render(values):
    """sum_j values[j] * exp(j*2*pi*KS[j]*n/L) -> Q6 int16 (re, im)."""
    re = [0.0] * L
    im = [0.0] * L
    for j, v in enumerate(values):
        step = 2 * math.pi * KS[j] / L
        for n in range(L):
            ang = step * n
            c, s = math.cos(ang), math.sin(ang)
            re[n] += v.real * c - v.imag * s
            im[n] += v.real * s + v.imag * c
    return ([int(round(v * Q)) for v in re], [int(round(v * Q)) for v in im])


def emit_array(lines, name, vals, ctype="int16_t", per_line=14):
    lines.append(f"const {ctype} {name}[{len(vals)}] = {{")
    for i in range(0, len(vals), per_line):
        lines.append("    " + ",".join(str(v) for v in vals[i:i + per_line])
                     + ("," if i + per_line < len(vals) else ""))
    lines.append("};")


def main():
    tw_re, tw_im = [], []
    for k in KS:
        step = 2 * math.pi * k / L
        tw_re.extend(int(round(Q * math.cos(step * n))) for n in range(L))
        tw_im.extend(int(round(Q * math.sin(step * n))) for n in range(L))

    # PBCH per-subcarrier DFT extraction at 10 Msps: for each of the 72 central
    # subcarriers k = -36..35 and tap t = 0..666, W = exp(+j*2*pi*k*t*15000/1e7).
    # The kernel is the conjugate of the OFDM modulator (render() above).
    pbch_re, pbch_im = [], []
    for k in range(-36, 36):
        step = 2 * math.pi * k * 15000 / 10_000_000   # rad per tap at 10 Msps
        pbch_re.extend(int(round(Q * math.cos(step * n))) for n in range(L))
        pbch_im.extend(int(round(Q * math.sin(step * n))) for n in range(L))

    # PBCH rate-matching tables (36.212 5.1.4.2; identical to tools/pbch_sim.py):
    # sub-block interleaver K_pi = 64 (2 rows x 32 cols), 24 dummy, P32 column
    # permutation; 192-position circular buffer, 120 valid. rm_idx = collection
    # order of the valid positions; rm_map[pos] = coded bit index (0..119) or -1.
    P32 = [1, 17, 9, 25, 5, 21, 13, 29, 3, 19, 11, 27, 7, 23, 15, 31,
           0, 16, 8, 24, 4, 20, 12, 28, 2, 18, 10, 26, 6, 22, 14, 30]
    rm_map = [-1] * (3 * 64)
    rm_idx = []
    k = 0
    for s in range(3):
        for j in range(32):
            for i in range(2):
                idx = i * 32 + P32[j]
                if idx >= 24:
                    rm_map[k] = (idx - 24) * 3 + s
                    rm_idx.append(k)
                k += 1
    assert len(rm_idx) == 120
    lines = [
        "/* Auto-generated by tools/gen_cell_tables.py - do not edit by hand.",
        f" * LTE sync references for the fixed 10 Msps capture rate, Q6 (x{Q}).",
        " * Row j belongs to the j-th used subcarrier in ascending order (-31..-1, 1..31;",
        " * DC unused), so sdr5_cell.c's sss_seq() F[0..61] ordering stays correct.",
        f" * L = {L} samples = one 15 kHz-spaced sync symbol at 10 Msps (200 * 10/3).",
        " * PSS is the length-63 Zadoff-Chu of 36.211 6.11.3.2 (complex, n=31 dropped);",
        " * roots {25,29,34} mean NID2 = {2,1,0}, i.e. NID2 = 2 - array index.",
        " * All const -> flash (rodata), keeping the C5 internal BSS small. */",
        "#ifndef SDR5_CELL_TW_H",
        "#define SDR5_CELL_TW_H",
        "#include <stdint.h>",
        f"#define SDR5_CELL_TW_L {L}",
    ]
    emit_array(lines, "sdr5_cell_tw_re", tw_re)
    emit_array(lines, "sdr5_cell_tw_im", tw_im)
    emit_array(lines, "sdr5_pbch_dft_re", pbch_re)
    emit_array(lines, "sdr5_pbch_dft_im", pbch_im)
    emit_array(lines, "sdr5_pbch_rm_idx", rm_idx, ctype="uint8_t", per_line=20)
    emit_array(lines, "sdr5_pbch_rm_map", rm_map, ctype="int16_t", per_line=20)
    # On-the-fly per-subcarrier DFT phase LUT for the PDSCH: 2000 entries of
    # Q8 cos/sin, index i = angle 2*pi*i/2000. 15 kHz at 10 Msps advances
    # 3/2000 of a turn per sample, so for subcarrier k the per-tap index step is
    # (3*k) mod 2000 - exact, for any k. A 2000-entry table is 8 KB of flash.
    ph_n = 2000
    ph_q = 256
    ph_cos = [int(round(ph_q * math.cos(2 * math.pi * i / ph_n))) for i in range(ph_n)]
    ph_sin = [int(round(ph_q * math.sin(2 * math.pi * i / ph_n))) for i in range(ph_n)]
    emit_array(lines, "sdr5_dft_cos", ph_cos, ctype="int16_t", per_line=20)
    emit_array(lines, "sdr5_dft_sin", ph_sin, ctype="int16_t", per_line=20)
    for u in ROOTS:
        re, im = render(pss_values(u))
        emit_array(lines, f"sdr5_pss_re_{u}", re)
        emit_array(lines, f"sdr5_pss_im_{u}", im)
    lines.append("#endif")
    open(OUT, "w").write("\n".join(lines) + "\n")
    print(f"{OUT}: L={L}, rows={len(KS)}, shared {len(tw_re)} values, PSS roots {ROOTS}"
          f" (NID2 2/1/0), {len(lines)} lines")


if __name__ == "__main__":
    main()
