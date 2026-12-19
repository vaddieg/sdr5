#!/usr/bin/env python3
"""Generate the LTE SIB1 test waveform for the paced I/Q emitter
(src/main/sdr5/sdr5_tx_lte.h).

Why these numbers:
  - The emitter paces 3.0 MS/s and an FFT of 200 gives a subcarrier spacing of
    exactly 15 kHz (3e6/200), which is LTE's spacing. A receiver sampling the
    same analog waveform at 10 MS/s sees one symbol as 667 samples, a slot as
    5000 samples and a subframe as 10000 samples - exactly what the firmware's
    references (sdr5_cell_tw.h, L = 667) assume.
  - Sequences follow 36.211: PSS is the complex length-63 Zadoff-Chu with u = 34
    for NID2 = 0; SSS is the interleaved BPSK pair sequence for NID1 = 70
    (PCI 210). Normal cyclic prefix: CP 16 at 3 MS/s for the first symbol of
    each slot (0 and 7) and CP 14 elsewhere; slot = 1500 samples, subframe =
    3000 samples, radio frame = 30000 samples.
  - Cell: 15 PRB (3 MHz) as in the MIB, SFN 17, 1 antenna port, CFI 2.
    CRS (port 0) is emitted on all CRS REs of the 15 PRB cell in every
    subframe. PBCH (240 REs, symbols 7..10, holes for the 4-port CRS shift)
    is in subframe 0 of each radio frame; the four frames of the 40 ms period
    carry the four rate-matched PBCH segments. SIB1 is the PDSCH of subframe
    5: TBS 256 (TBS index 0, nprb 10), RV 0, SI-RNTI 0xFFFF, QPSK, scrambled
    with cinit = (0xFFFF << 14) + (5 << 9) + PCI, mapped onto the PDSCH REs of
    symbols 2..13 (CFI 2) of PRBs 0..9 (central 72 subcarriers of symbols 5/6
    excluded for SSS/PSS).
  - The block is 40 ms = 120000 samples (4 radio frames) = 480 KB of uint32
    words in flash. The paced emitter sends one whole table per chunk (40 ms
    continuous LTE, then a 2 ms yield gap, then repeats), so the receiver sees
    at least four consecutive PBCH frames (MIB) and the subframe-5 SIB1 PDSCH
    inside the same block.
  - Q is negated in the packed words because the TX path inverts Q (measured).
    Amplitude is baked in: the DAC runs at full scale on this path. Each symbol
    is scaled to a peak of AMP LSB (default 60; measured: 60 LSB tone is
    -45.4 dBFS at the receiver, 250 LSB is -4.3 dBFS).

Usage: gen_lte_tx.py [out.h] [peak_lsb]
"""
import importlib.util
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import sib1_phy_sim as S

AMP = int(sys.argv[2]) if len(sys.argv) > 2 else 60
OUT = sys.argv[1] if len(sys.argv) > 1 else "src/main/sdr5/sdr5_tx_lte.h"

RATE = 3_000_000
FFT = 200                 # 3e6 / 200 = 15 kHz exactly
CP_LONG = 16              # first symbol of each slot
CP_SHORT = 14             # other symbols
SUBFRAME = RATE // 1000   # 1 ms = 3000 samples
SLOT = SUBFRAME // 2      # 0.5 ms = 1500 samples
SLOT_STARTS = [0, 216, 430, 644, 858, 1072, 1286]
SLOT_CPS = [CP_LONG, CP_SHORT, CP_SHORT, CP_SHORT, CP_SHORT, CP_SHORT, CP_SHORT]
NFRAMES = 4               # 40 ms PBCH period
BLOCK = NFRAMES * 10 * SUBFRAME  # 120000 samples

NID1, NID2 = 70, 0
PCI = 3 * NID1 + NID2
NB_PRB, SFN = 15, 17
CFI, RB_START, NPRB, TBS_IDX, RV = 2, 0, 10, 0, 0
SIB1_HEX = "404c424c1123400abcd08582010638"
KS = [k for k in range(-31, 32) if k != 0]


def clamp10(v):
    return max(-512, min(511, v))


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


def qpsk(bits):
    return [complex((1 - 2 * bits[2 * i]) / math.sqrt(2),
                    (1 - 2 * bits[2 * i + 1]) / math.sqrt(2))
            for i in range(len(bits) // 2)]


def mib_frames():
    """The four 480-bit scrambled PBCH segments of one 40 ms period (fixed
    test MIB, SFN 17). Each 480-bit segment is 4 repetitions of the 120-bit
    coded bits, so the segments are identical (the decoder still accumulates
    them as four frames)."""
    spec = importlib.util.spec_from_file_location(
        'sim', os.path.join(os.path.dirname(os.path.abspath(__file__)), 'pbch_sim.py'))
    sim = importlib.util.module_from_spec(spec); spec.loader.exec_module(sim)
    mib = sim.mib_pack(NB_PRB, 0, 2, SFN)
    full = sim.rm_tx(sim.conv_encode(mib + sim.crc16_lte(mib)), 1920)
    g = gold_bits(PCI, 1920)
    return [qpsk([full[480 * f + i] ^ g[480 * f + i] for i in range(480)]) for f in range(4)]


def ofdm_symbol(vals, peak):
    """Render subcarriers into FFT samples (positive-exponent synthesis, the
    same convention sib1_phy_sim.py and the firmware DFT assume), scaled so
    max(|Re|,|Im|) = peak and rounded to integers."""
    bins = np.zeros(FFT, dtype=np.complex128)
    for k, v in vals.items():
        bins[k % FFT] += v
    sym = np.fft.ifft(bins) * FFT
    top = max(np.max(np.abs(sym.real)), np.max(np.abs(sym.imag)))
    g = peak / top if top else 0.0
    sym = sym * g
    return np.round(sym.real) + 1j * np.round(sym.imag)


def build_block():
    assert (S.NB_PRB, S.PCI, S.NID1, S.NID2) == (NB_PRB, PCI, NID1, NID2), \
        "sib1_phy_sim cell constants must match the emitter"
    # SIB1 PDSCH symbols for subframe 5.
    tbs = S.tbs_from_idx(TBS_IDX, NPRB)
    tb = S.make_tb(SIB1_HEX, tbs)
    E = S.pdsch_e(5, CFI, RB_START, NPRB, NB_PRB, PCI, 1)
    pdsch_syms, K = S.encode_tb(tb, E, RV, subframe=5, rnti=0xFFFF, pci=PCI)
    re_list = S.pdsch_re_list(5, CFI, RB_START, NPRB, NB_PRB, PCI, 1)
    assert len(pdsch_syms) == len(re_list) and K == 280
    pbch_frames = mib_frames()
    v_shift = PCI % 3
    sss0 = S.sss_values(NID1, NID2, sub5=False)
    sss5 = S.sss_values(NID1, NID2, sub5=True)
    pss = S.pss_values()

    block = np.zeros(BLOCK, dtype=np.complex128)
    for f in range(NFRAMES):
        for sf in range(10):
            grid = [dict() for _ in range(14)]
            ns0 = 2 * sf
            # Port-0 CRS on all CRS REs of the cell in every subframe.
            for l in (0, 4, 7, 11):
                slot, lslot = l // 7, l % 7
                v = 0 if lslot == 0 else 3
                shift = (v + PCI % 6) % 6
                for m in range(2 * NB_PRB):
                    k_abs = 6 * m + shift
                    if k_abs >= NB_PRB * 12:
                        continue
                    k_rel = k_abs - NB_PRB * 6
                    grid[l][k_rel] = S.crs_ref(ns0 + slot, lslot, PCI,
                                               m + (110 - NB_PRB))
            # SSS (symbol 5) and PSS (symbol 6) in subframes 0 and 5.
            if sf in (0, 5):
                vals = sss5 if sf == 5 else sss0
                for j, k in enumerate(KS):
                    grid[5][k] = vals[j]
                    grid[6][k] = pss[j]
            # PBCH (240 REs, symbols 7..10) in subframe 0.
            if sf == 0:
                syms = pbch_frames[f % 4]
                i = 0
                for l in range(4):
                    for k in range(-36, 36):
                        if l < 2 and (k - v_shift) % 3 == 0:
                            continue
                        grid[7 + l][k] = syms[i]
                        i += 1
                assert i == 240
            # SIB1 PDSCH in subframe 5.
            if sf == 5:
                for (l, k_abs), v in zip(re_list, pdsch_syms):
                    grid[l][k_abs - NB_PRB * 6] = v
            # Render symbols with cyclic prefixes.
            for s in range(14):
                vals = grid[s]
                if not vals:
                    continue
                sym = ofdm_symbol(vals, AMP)
                cp = SLOT_CPS[s % 7]
                sym_cp = np.concatenate([sym[-cp:], sym])
                pos = (f * 10 + sf) * SUBFRAME + (s // 7) * SLOT + SLOT_STARTS[s % 7]
                block[pos:pos + len(sym_cp)] = sym_cp
    return block


def main():
    block = build_block()
    # Pack IQ10 words (Q negated because the TX path inverts Q; measured).
    words = []
    peak = 0
    for z in block:
        i_ = clamp10(int(round(z.real)))
        q_ = clamp10(int(round(-z.imag)))
        peak = max(peak, abs(i_), abs(q_))
        words.append((i_ & 0x3FF) | ((q_ & 0x3FF) << 10))

    lines = [
        "/* Auto-generated by tools/gen_lte_tx.py - do not edit by hand.",
        f" * LTE FDD SIB1 test frame, {RATE} samples/s, FFT {FFT} (spacing exactly 15 kHz),",
        " * normal cyclic prefix. SSS = symbol 5, PSS = symbol 6 (last symbol of slot 0):",
        f" *   PSS root u = 34 (NID2 = {NID2}), SSS NID1 = {NID1} -> PCI {PCI}.",
        f" * Cell: {NB_PRB} PRB (MIB bandwidth), SFN {SFN}, 1 antenna port, CFI {CFI}.",
        f" * Block is 40 ms ({BLOCK} samples = 4 radio frames): PBCH in subframe 0 of",
        " * each frame (segments 0..3), SIB1 PDSCH in subframe 5 (TBS 256, nprb 10,",
        " * RV 0, SI-RNTI 0xFFFF, QPSK, scrambled with cinit = (0xFFFF<<14)+(5<<9)+PCI),",
        " * port-0 CRS on all CRS REs of the cell. Q is negated because the TX path",
        " * inverts Q (measured). Received at 10 Msps one symbol is 667 samples and",
        " * one subframe 10000 samples, matching sdr5_cell_tw.h. Const -> flash. */",
        "#ifndef SDR5_TX_LTE_H",
        "#define SDR5_TX_LTE_H",
        "#include <stdint.h>",
        f"#define SDR5_TX_LTE_RATE {RATE}",
        f"#define SDR5_TX_LTE_N {BLOCK}",
        f"#define SDR5_TX_LTE_SSS_POS {SLOT_STARTS[5] + SLOT_CPS[5]}",
        f"#define SDR5_TX_LTE_PSS_POS {SLOT_STARTS[6] + SLOT_CPS[6]}",
        f"#define SDR5_TX_LTE_PCI {PCI}",
        "const uint32_t sdr5_tx_lte_3ms[] = {",
    ]
    for i in range(0, len(words), 8):
        lines.append("    " + ",".join(str(w) for w in words[i:i + 8])
                     + ("," if i + 8 < len(words) else ""))
    lines += ["};", "#endif"]
    open(OUT, "w").write("\n".join(lines) + "\n")
    print(f"{OUT}: {BLOCK} samples (40 ms @ {RATE}), PCI {PCI}, {NB_PRB} PRB, "
          f"peak {peak} LSB, {len(lines)} lines")


if __name__ == "__main__":
    main()
