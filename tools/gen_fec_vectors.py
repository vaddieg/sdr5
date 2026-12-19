#!/usr/bin/env python3
"""Generate binary test vectors for tools/fec_c_test.c.

Each case: random code block (K bits incl. CRC-24A), turbo encode, rate match
to E bits at rv, then add per-bit LLR noise. Stores the raw E LLR stream, the
Python reference dematched decoder input, the decoded K bits and the number
of iterations the Python reference decoder needed.

Usage: gen_fec_vectors.py <out.bin>
"""
import os
import random
import struct
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import lte_fec_ref as F

MAGIC = 0x46454331  # "FEC1"


def make_case(K, rv, E, snr_db, rng):
    # K bits including the 24-bit CRC
    payload = [rng.randint(0, 1) for _ in range(K - 24)]
    bits = F.crc24a_attach(payload)
    coded = F.turbo_encode(bits)
    tx = F.rm_turbo_tx(coded, E, rv)
    # BPSK LLR: positive = bit 1. Scale ~ 10 dB gives LLR magnitude ~ 9.
    amp = 10.0 ** (snr_db / 20.0)
    llrs = []
    for b in tx:
        v = (amp if b else -amp) + rng.gauss(0.0, 1.0)
        v = int(round(v))
        v = max(-127, min(127, v))
        llrs.append(v)
    demi = F.rm_turbo_rx(llrs, K, E, rv)
    dec = F.TurboDecoder(K)
    out, iters = dec.decode(demi, iters=8)
    assert F.crc24a_check(out), "reference decoder failed for K=%d rv=%d E=%d" % (K, rv, E)
    return llrs, demi, out, iters


def main():
    out_path = sys.argv[1] if len(sys.argv) > 1 else "/tmp/fec_vectors.bin"
    rng = random.Random(1234)
    cases = [
        # K, rv, E, snr_db
        (280, 0, 2496, 2.0),
        (280, 1, 2496, 2.0),
        (280, 2, 2496, 2.0),
        (280, 3, 2496, 2.0),
        (280, 0, 852, 6.0),
        (280, 2, 1704, 3.0),
        (280, 0, 3000, 1.0),
        (280, 1, 1200, 0.0),
        (40, 0, 240, 4.0),
        (344, 1, 2064, 2.0),
        (1024, 3, 3072, 3.0),
        (6144, 0, 9216, 4.0),
    ]
    with open(out_path, "wb") as f:
        f.write(struct.pack("<I", MAGIC))
        f.write(struct.pack("<I", len(cases)))
        for K, rv, E, snr in cases:
            llrs, demi, out, iters = make_case(K, rv, E, snr, rng)
            f.write(struct.pack("<iii", K, rv, E))
            f.write(struct.pack("<i", iters))
            f.write(struct.pack("<%dh" % E, *llrs))
            f.write(struct.pack("<%dh" % len(demi), *demi))
            f.write(struct.pack("<%dB" % K, *out))
    print("wrote %d cases to %s" % (len(cases), out_path))


if __name__ == "__main__":
    main()
