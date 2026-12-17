#!/usr/bin/env python3
"""Generate the LTE sync test waveform for the paced I/Q emitter
(src/main/sdr5/sdr5_tx_lte.h).

Why these numbers:
  - The emitter paces 3.0 MS/s and an FFT of 200 gives a subcarrier spacing of exactly
    15 kHz (3e6/200), which is LTE's spacing. A receiver sampling the same analog
    waveform at 10 MS/s sees one sync symbol as 200 * 10/3 = 667 samples and the 5 ms
    repetition as 50000 samples - exactly what the firmware's references
    (sdr5_cell_tw.h, L = 667) and the 5 ms frame timing assume. So emitting at 3 MS/s
    and receiving at 10 MS/s needs no reference change on the receiving side.
  - Sequences follow 36.211: PSS is the complex length-63 Zadoff-Chu with u = 34 for
    NID2 = 0 (n = 31 dropped because it would land on DC); SSS is the interleaved
    BPSK pair sequence for NID1 = 70, giving PCI = 3*70 + 0 = 210.
  - Symbol layout follows LTE FDD: in a subframe the SSS is symbol 5 and the PSS is
    symbol 6, the last symbol of slot 0 (so PSS ends exactly at 1.5 ms, the slot
    boundary). Normal cyclic prefix: the first symbol of each slot gets the longer CP.
    At 3 MS/s that is CP 16 for symbols 0 and 7 and CP 14 elsewhere, so a slot is
    216 + 6*214 = 1500 samples and a subframe 3000 samples.
  - The block is 5 ms (15000 samples = 5 subframes). Repeating it emits PSS and SSS
    every 5 ms like a real cell.
  - Q is negated in the packed words because the TX path inverts Q (measured), so the
    emitted RF spectrum matches the intended one. Amplitude is baked in: the DAC runs
    at full scale on this path, so the LSB values are the emitted power (measured:
    60 LSB tone = -45.4 dBFS, 250 LSB = -4.3 dBFS at the receiver's scale top). The
    symbols are scaled to a peak of AMP LSB (default 60). Measured with peak 30 the
    burst's subcarriers landed at ~-54 dBFS at the receiver (floor ~-63), which is
    thin margin for on-device correlation; 60 LSB puts them near the CW tone's
    ~-45 dBFS, still far below the scale top (250 LSB = -4.3 dBFS).

Usage: gen_lte_tx.py [out.h] [peak_lsb]
"""
import cmath, math, os, sys

AMP = int(sys.argv[2]) if len(sys.argv) > 2 else 60
OUT = sys.argv[1] if len(sys.argv) > 1 else "src/main/sdr5/sdr5_tx_lte.h"
RATE = 3_000_000
FFT = 200                 # 3e6 / 200 = 15 kHz exactly
CP_LONG = 16              # first symbol of each slot (16 * 200/204 rounded)
CP_SHORT = 14             # other symbols
SUBFRAME = RATE // 1000   # 1 ms = 3000 samples
BLOCK = 5 * SUBFRAME      # 5 ms = 15000 samples, PSS/SSS repeat every 5 ms
NID1, NID2 = 70, 0        # PCI 210
NB_PRB, SFN = 25, 17      # test MIB: 25 PRB bandwidth, SFN 17
U_OF_NID2 = {0: 34, 1: 29, 2: 25}
PSS_ROOT = U_OF_NID2[NID2]
KS = [k for k in range(-31, 32) if k != 0]


def pss_zc(u, length=63):
    """LTE PSS (36.211 6.11.3.2): complex Zadoff-Chu, n = 31 unused."""
    return [complex(math.cos(-math.pi * u * n * (n + 1) / length),
                    math.sin(-math.pi * u * n * (n + 1) / length)) for n in range(length)]


def mseq31(offsets):
    """Length-31 m-sequence exactly as 36.211 defines it: 5-stage register,
    x(n) = XOR of x(n-k) for k in offsets, initial x(0..3)=0, x(4)=1 -> +-1.
    Matches the firmware's sss_init. (An earlier version used a 31-long register with
    feedback x[0]^x[t], i.e. a degree-31 LFSR, so the burst's SSS was not an LTE SSS.)"""
    x = [0, 0, 0, 0, 1]
    for n in range(5, 31):
        b = 0
        for k in offsets:
            b ^= x[n - k]
        x.append(b)
    return [1 - 2 * v for v in x]


def sss_values(nid1, nid2, sub5=False):
    """SSS (36.211 6.11.2) as 62 BPSK values in ascending subcarrier order."""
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


def values_by_k(seq_values):
    """Ascending-order 62 values onto the LTE indices -31..-1, 1..31."""
    return {k: seq_values[j] for j, k in enumerate(KS)}


def pss_values():
    """PSS values in ascending subcarrier order: index k carries d(n), n = k + 31."""
    x = pss_zc(PSS_ROOT)
    return [x[k + 31] for k in KS]


def ofdm(vals):
    """Render subcarriers into FFT samples: sum_k V[k] exp(j*2*pi*k*m/FFT)."""
    out = []
    for m in range(FFT):
        acc = 0j
        for k, v in vals.items():
            e = cmath.exp(2j * math.pi * k * m / FFT)
            acc += v * e
        out.append(acc)
    return out


def scale(sym, peak):
    top = max(max(abs(z.real), abs(z.imag)) for z in sym)
    g = peak / top if top else 0.0
    return [(int(round(z.real * g)), int(round(z.imag * g))) for z in sym]


def with_cp(sym, cp):
    return sym[-cp:] + sym


def slot_layout():
    """Symbol start positions and CP lengths inside one 0.5 ms slot (7 symbols)."""
    starts, cps = [], []
    pos = 0
    for i in range(7):
        cp = CP_LONG if i == 0 else CP_SHORT
        starts.append(pos)
        cps.append(cp)
        pos += cp + FFT
    return starts, cps     # slot length = 1500 samples at this rate


def clamp10(v):
    return max(-512, min(511, v))


def qpsk(bits):
    """LTE QPSK (36.211 6.4.1): bit pair (b0, b1) -> (1-2 b0 + j (1-2 b1)) / sqrt(2)."""
    return [complex((1 - 2 * bits[2 * i]) / math.sqrt(2),
                    (1 - 2 * bits[2 * i + 1]) / math.sqrt(2)) for i in range(len(bits) // 2)]


def gold_bits(c_init, n):
    """36.211 7.2 Gold sequence: advance N_C = 1600, then n output bits."""
    x1, x2 = 1, c_init & 0x7FFFFFFF
    for _ in range(1600):
        f1 = (x1 ^ (x1 >> 3)) & 1; x1 = (x1 >> 1) ^ (f1 << 30)
        f2 = (x2 ^ (x2 >> 1) ^ (x2 >> 2) ^ (x2 >> 3)) & 1; x2 = (x2 >> 1) ^ (f2 << 30)
    out = []
    for _ in range(n):
        out.append((x1 ^ x2) & 1)
        f1 = (x1 ^ (x1 >> 3)) & 1; x1 = (x1 >> 1) ^ (f1 << 30)
        f2 = (x2 ^ (x2 >> 1) ^ (x2 >> 2) ^ (x2 >> 3)) & 1; x2 = (x2 >> 1) ^ (f2 << 30)
    return out


def crs_sym_m(ns, l, pci, m):
    """Port-0 CRS symbol (a + jb)/sqrt(2) for pair m (c_init per 36.211 6.10.1)."""
    c_init = (1024 * (7 * (ns + 1) + l + 1) * (2 * pci + 1) + 2 * pci + 1) & 0x7FFFFFFF
    b = gold_bits(c_init, 2 * (m + 1))
    return complex((1 - 2 * b[2 * m]) / math.sqrt(2), (1 - 2 * b[2 * m + 1]) / math.sqrt(2))


def pbch_re_map(v_shift):
    """240 PBCH REs (l, k), freq-first, holes at (k - v_shift) mod 3 == 0 for l = 0,1."""
    out = []
    for l in range(4):
        for k in range(-36, 36):
            if l < 2 and (k - v_shift) % 3 == 0:
                continue
            out.append((l, k))
    return out


def mib_frames(pci):
    """The four 480-bit scrambled PBCH segments of one 40 ms period (fixed test
    MIB). Real LTE rate-matches the 1920-bit sequence ONCE and sends a different
    480-bit segment in each 10 ms frame; the test cell repeats that period."""
    import importlib.util
    spec = importlib.util.spec_from_file_location('sim', os.path.join(os.path.dirname(__file__), 'pbch_sim.py'))
    sim = importlib.util.module_from_spec(spec); spec.loader.exec_module(sim)
    mib = sim.mib_pack(NB_PRB, 0, 2, SFN)
    full = sim.rm_tx(sim.conv_encode(mib + sim.crc16_lte(mib)), 1920)
    g = gold_bits(pci, 1920)
    return [qpsk([full[480 * f + i] ^ g[480 * f + i] for i in range(480)]) for f in range(4)]


def main():
    starts, cps = slot_layout()
    slot_len = starts[6] + cps[6] + FFT
    assert slot_len == SUBFRAME // 2, f"slot {slot_len} != {SUBFRAME // 2}"
    sss_start = starts[5]                    # symbol 5 of subframe 0 (CP included)
    pss_start = starts[6]                    # symbol 6, last of slot 0 (CP included)

    sss_sym = with_cp(scale(ofdm(values_by_k(sss_values(NID1, NID2))), AMP), cps[5])
    pss_sym = with_cp(scale(ofdm(values_by_k(pss_values())), AMP), cps[6])

    # PBCH + port-0 CRS symbols. Each of the five subframes is a full "subframe 0"
    # (sync + PBCH + CRS), so the receiver's PBCH decoder sees four consecutive
    # 10 ms frames, each carrying the same 1920-bit sequence (as a real cell does
    # across its 40 ms PBCH period). slot 0 l = 0 (ns = 0) and slot 1 l = 0
    # (ns = 1) carry the CRS the decoder estimates the channel from; slot 1 l = 4
    # (ns = 1, v = 3) is an extra port-0 symbol present in a real cell.
    pci = 3 * NID1 + NID2
    pbch_frames = mib_frames(pci)
    re_map = pbch_re_map(pci % 3)
    crs_v_shift = pci % 6

    def build_subframe(frame_idx):
        pbch_syms = pbch_frames[frame_idx % 4]
        grid = [dict() for _ in range(14)]
        for i, (l, k) in enumerate(re_map):
            grid[7 + l][k] = pbch_syms[i]
        for slot, l, v in ((0, 0, 0), (1, 0, 0), (1, 4, 3)):
            o = (v + crs_v_shift) % 6
            for m in range(104, 116):
                k = 6 * m - 660 + o
                if -36 <= k <= 35:
                    grid[slot * 7 + l][k] = crs_sym_m(slot, l, pci, m)
        # overlay the sync channel on symbols 5 (SSS) and 6 (PSS)
        for k in KS:
            grid[5][k] = sss_values(NID1, NID2)[KS.index(k)]
        for k in KS:
            grid[6][k] = pss_values()[KS.index(k)]
        return grid

    block = [(0, 0)] * BLOCK
    for sf in range(BLOCK // SUBFRAME):
        grid = build_subframe(sf)
        for s in range(14):
            vals = grid[s]
            if not vals:
                continue
            sym = with_cp(scale(ofdm(vals), AMP), cps[s % 7])
            pos = sf * SUBFRAME + (s // 7) * slot_len + starts[s % 7]
            for i, v in enumerate(sym):
                block[pos + i] = v

    words = [(clamp10(i_) & 0x3FF) | ((clamp10(-q_) & 0x3FF) << 10) for (i_, q_) in block]
    peak = max(max(abs(i_), abs(q_)) for (i_, q_) in block)

    lines = [
        "/* Auto-generated by tools/gen_lte_tx.py - do not edit by hand.",
        f" * LTE FDD sync burst, {RATE} samples/s, FFT {FFT} (spacing exactly 15 kHz),",
        " * normal cyclic prefix. SSS = symbol 5, PSS = symbol 6 (last symbol of slot 0):",
        f" *   PSS root u = {PSS_ROOT} (NID2 = {NID2}), SSS NID1 = {NID1} -> PCI {3 * NID1 + NID2}.",
        f" * Block is 5 ms ({BLOCK} samples), so repeating it puts PSS/SSS every 5 ms.",
        f" * Peak amplitude baked at {AMP} LSB of 10-bit; the DAC is at full scale on the",
        " * paced TX path, so these values are the emitted power. Q is negated because",
        " * the TX path inverts Q (measured). Received at 10 Msps the sync symbol is 667",
        " * samples and the period 50000 samples, matching sdr5_cell_tw.h. Const -> flash. */",
        "#ifndef SDR5_TX_LTE_H",
        "#define SDR5_TX_LTE_H",
        "#include <stdint.h>",
        f"#define SDR5_TX_LTE_RATE {RATE}",
        f"#define SDR5_TX_LTE_N {BLOCK}",
        f"#define SDR5_TX_LTE_SSS_POS {sss_start}",
        f"#define SDR5_TX_LTE_PSS_POS {pss_start}",
        f"#define SDR5_TX_LTE_PCI {3 * NID1 + NID2}",
        "const uint32_t sdr5_tx_lte_3ms[] = {",
    ]
    for i in range(0, len(words), 8):
        lines.append("    " + ",".join(str(w) for w in words[i:i + 8])
                     + ("," if i + 8 < len(words) else ""))
    lines += ["};", "#endif"]
    open(OUT, "w").write("\n".join(lines) + "\n")
    print(f"{OUT}: {BLOCK} samples (5 ms @ {RATE}), SSS at {sss_start} ({len(sss_sym)} samp),"
          f" PSS at {pss_start} ({len(pss_sym)} samp), PCI {3 * NID1 + NID2},"
          f" peak {peak} LSB, {len(lines)} lines")


if __name__ == "__main__":
    main()
