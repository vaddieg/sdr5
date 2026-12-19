#!/usr/bin/env python3
"""Generate a binary 10 Msps capture for tools/sib1_phy_c_test.c.

Renders the SIB1 test frame with tools/sib1_phy_sim.py (3 MSps FFT-200 OFDM,
resampled 10/3 to 10 Msps), then stores the DEVICE capture convention: the
captured baseband is the CONJUGATE of the emitted waveform (I = Re, Q = -Im),
quantised to int16. The C test feeds it straight to sdr5_cell_decode_sib1().

Usage: gen_sib1_phy_vectors.py [out.bin] [sib1_hex]
"""
import os
import struct
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import sib1_phy_sim as S


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else "/tmp/sib1_phy_vectors.bin"
    sib1_hex = sys.argv[2] if len(sys.argv) > 2 else "404c424c1123400abcd08582010638"
    snr_db = float(sys.argv[3]) if len(sys.argv) > 3 else None
    cfo_hz = float(sys.argv[4]) if len(sys.argv) > 4 else 0.0
    anchor_off = int(sys.argv[5]) if len(sys.argv) > 5 else 0
    seed = int(sys.argv[6]) if len(sys.argv) > 6 else 1
    cfi = int(sys.argv[7]) if len(sys.argv) > 7 else S.CFI
    rv = int(sys.argv[8]) if len(sys.argv) > 8 else S.RV
    S.CFI = cfi
    S.RV = rv
    tbs = S.tbs_from_idx(S.TBS_IDX, S.NPRB)
    block3, tb, syms, K, E = S.render_frame_3ms(sib1_hex, tbs)
    sig10 = S.resample_10(block3)
    if cfo_hz:
        n = np.arange(len(sig10))
        sig10 = sig10 * np.exp(2j * np.pi * cfo_hz * n / 1e7)
    if snr_db is not None:
        rng = np.random.default_rng(seed)
        p = np.mean(np.abs(sig10) ** 2)
        sigma = np.sqrt(p / (10 ** (snr_db / 10)) / 2)
        sig10 = sig10 + sigma * (rng.standard_normal(len(sig10))
                                 + 1j * rng.standard_normal(len(sig10)))
    # Device capture = conjugate of the emitted baseband.
    cap = np.conj(sig10)
    iq = np.empty(2 * len(cap), dtype=np.int16)
    iq[0::2] = np.round(cap.real).astype(np.int16)
    iq[1::2] = np.round(cap.imag).astype(np.int16)
    # Subframe 5 PSS anchor: subframe start (50000) + symbol 6 useful start (4333).
    anchor = 50000 + int(round(1300 * 10.0 / 3.0)) + anchor_off
    with open(out, "wb") as f:
        f.write(struct.pack("<iiiii", len(cap), anchor, S.NB_PRB, S.PCI, S.SFN))
        f.write(iq.tobytes())
    print("wrote %s: %d samples, anchor %d, %d PRB PCI %d snr=%s cfo=%s" %
          (out, len(cap), anchor, S.NB_PRB, S.PCI, snr_db, cfo_hz))


if __name__ == "__main__":
    main()
