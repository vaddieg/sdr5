#!/usr/bin/env python3
"""Host-side LTE PSS/SSS cell-ID decoder.

The references are rendered at 667 samples (one 15 kHz-spaced sync symbol at
10 MS/s), matching ``gen_cell_tables.py`` and the on-device detector.  IQ files
contain interleaved int16 I,Q; the receiver stores the conjugate ``I - jQ``.
Both PSS and SSS therefore use the firmware's non-conjugate correlation.

Usage: python3 tools/decode_lte.py CAPTURE.iq
"""
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import gen_cell_tables as C

L = C.L
LAG = 50000                 # 5 ms at 10 MS/s
ROOTS = tuple(C.ROOTS)      # {25, 29, 34} -> NID2 {2, 1, 0}
_TW = None


def _twiddle():
    global _TW
    if _TW is None:
        _TW = np.exp(2j * np.pi * np.outer(C.KS, np.arange(L)) / L)
    return _TW


def _render(values):
    """Render subcarrier values like gen_cell_tables.render(), in float64."""
    return 64.0 * (np.asarray(values) @ _twiddle())


def _valid_correlate(a, b):
    """Valid real correlation sum(a[p+k] * b[k]), using FFT convolution."""
    if len(a) < len(b):
        return np.empty(0, dtype=float)
    nfft = 1 << (len(a) + len(b) - 2).bit_length()
    conv = np.fft.ifft(np.fft.fft(a, nfft) * np.fft.fft(b[::-1], nfft)).real
    return conv[len(b) - 1:len(a)]


def _power(zr, zi, ref, lo=0, hi=None):
    """Return non-conjugate correlation power and its first absolute position."""
    n = len(zr)
    if hi is None:
        hi = n - L
    lo = max(0, int(lo))
    hi = min(int(hi), n - L)
    if hi < lo:
        return np.empty(0, dtype=float), lo
    a = zr[lo:hi + L]
    b = zi[lo:hi + L]
    ar = _valid_correlate(a, ref.real) - _valid_correlate(b, ref.imag)
    ai = _valid_correlate(a, ref.imag) + _valid_correlate(b, ref.real)
    return ar * ar + ai * ai, lo


def _power_at(zr, zi, ref, pos):
    if pos < 0 or pos + L > len(zr):
        return 0.0
    a = zr[pos:pos + L]
    b = zi[pos:pos + L]
    ar = np.dot(a, ref.real) - np.dot(b, ref.imag)
    ai = np.dot(a, ref.imag) + np.dot(b, ref.real)
    return float(ar * ar + ai * ai)


def _best_for_ref(zr, zi, ref, windows):
    best_power, best_pos = 0.0, -1
    for lo, hi in windows:
        powers, base = _power(zr, zi, ref, lo, hi)
        if not powers.size:
            continue
        k = int(np.argmax(powers))
        if float(powers[k]) > best_power:
            best_power, best_pos = float(powers[k]), base + k
    return best_power, best_pos


def _sss_windows(pss_pos, n, sub5):
    """Cover both the measured and firmware-documented SSS alignments."""
    centers = [pss_pos - 713, pss_pos - (L + 713)]
    if sub5:
        centers += [c + LAG for c in centers]
    windows = []
    for center in centers:
        lo = max(0, center - 150)
        hi = min(n - L, center + 150)
        if hi >= lo and (lo, hi) not in windows:
            windows.append((lo, hi))
    return windows


def _search_sss_nid2(zr, zi, pss_pos, nid2):
    """Search all NID1 values for one NID2 and return the best SSS candidate."""
    n = len(zr)
    best = None
    for nid1 in range(168):
        for sub5 in (False, True):
            windows = _sss_windows(pss_pos, n, sub5)
            if not windows:
                continue
            ref = _render(C.sss_values(nid1, nid2, sub5))
            power, pos = _best_for_ref(zr, zi, ref, windows)
            if best is None or power > best["power"]:
                best = {"power": power, "pos": pos, "nid1": nid1,
                        "nid2": nid2, "sub5": sub5}
    if best is None:
        return None

    # Match the firmware's wrong-group baseline in the same windows.
    baseline = []
    for group in range(10, 40, 5):
        ref = _render(C.sss_values(group, nid2, False))
        windows = _sss_windows(pss_pos, n, False)
        power, _ = _best_for_ref(zr, zi, ref, windows)
        baseline.append(power)
    best["baseline"] = float(np.mean(baseline)) if baseline else 0.0
    best["ratio"] = best["power"] / (best["baseline"] + 1.0)
    return best


def decode_iq(samples, require_periodicity=False):
    """Decode an Nx2 int16 I/Q array and return cell-ID diagnostics.

    ``require_periodicity`` is optional for short diagnostic captures.  The
    normal PSS peak/mean gate is always applied; SSS must also exceed 8x its
    wrong-group baseline before a PCI is accepted.
    """
    samples = np.asarray(samples)
    if samples.ndim != 2 or samples.shape[1] != 2:
        raise ValueError("expected an Nx2 interleaved I/Q array")
    if len(samples) < 2 * L:
        raise ValueError("capture is too short for PSS/SSS decoding")
    zr = samples[:, 0].astype(np.float64)
    # The file stores I, -Q.  The firmware correlator forms x + j*y,
    # hence y is the stored (already negated) Q value, not its inverse.
    zi = samples[:, 1].astype(np.float64)
    n = len(zr)

    refs = {root: _render(C.pss_values(root)) for root in ROOTS}
    powers = {root: _power(zr, zi, ref)[0] for root, ref in refs.items()}
    total = sum(float(p.sum()) for p in powers.values())
    count = sum(p.size for p in powers.values())
    mean = total / count if count else 0.0

    # Coarse root/position selection, then the firmware's +/-24 fine pass.
    coarse = {root: int(np.argmax(p[::8]) * 8) for root, p in powers.items()}
    root = max(ROOTS, key=lambda r: powers[r][coarse[r]])
    coarse_pos = coarse[root]
    fine = {}
    for candidate in ROOTS:
        lo = max(0, coarse_pos - 24)
        hi = min(n - L, coarse_pos + 24)
        p, base = _power(zr, zi, refs[candidate], lo, hi)
        if p.size:
            k = int(np.argmax(p))
            fine[candidate] = (float(p[k]), base + k)
    root = max(ROOTS, key=lambda r: fine[r][0])
    peak, pss_pos = fine[root]
    pss_nid2 = 2 - ROOTS.index(root)
    pss_ratio = peak / mean if mean > 0 else float("inf")

    periodicity = 0.0
    if pss_pos + LAG + L <= n:
        periodicity = _power_at(zr, zi, refs[root], pss_pos + LAG) / peak if peak else 0.0
    sync_ok = peak > 12.0 * mean and peak > 1000.0
    if require_periodicity and periodicity < 0.25:
        sync_ok = False

    result = {
        "sync_ok": bool(sync_ok), "root": root, "nid2": pss_nid2,
        "pss_pos": pss_pos, "pss_ratio": pss_ratio,
        "periodicity_ratio": periodicity, "sss_ok": False,
        "nid1": -1, "pci": -1, "sss_ratio": 0.0, "sss_pos": -1,
    }
    if not sync_ok:
        return result

    # Usually the PSS-derived NID2 is sufficient.  If its SSS gate fails, try
    # the other two NID2 values because ZC roots can cross-correlate.
    candidates = []
    first = _search_sss_nid2(zr, zi, pss_pos, pss_nid2)
    if first is not None:
        candidates.append(first)
    if first is None or first["ratio"] <= 8.0:
        for nid2 in range(3):
            if nid2 == pss_nid2:
                continue
            candidate = _search_sss_nid2(zr, zi, pss_pos, nid2)
            if candidate is not None:
                candidates.append(candidate)
    if not candidates:
        return result
    best = max(candidates, key=lambda c: c["ratio"])
    result["sss_ratio"] = best["ratio"]
    result["sss_pos"] = best["pos"]
    if best["ratio"] > 8.0:
        result.update({
            "sss_ok": True, "nid1": best["nid1"], "nid2": best["nid2"],
            "pci": 3 * best["nid1"] + best["nid2"],
        })
    return result


def make_sync_capture(nid1=70, nid2=0):
    """Make a small synthetic 10 MS/s capture for host regression tests."""
    import sib1_phy_sim as S

    block = np.zeros(3000, dtype=np.complex128)
    root = ROOTS[2 - nid2]
    for symbol, values in ((5, C.sss_values(nid1, nid2, False)),
                           (6, C.pss_values(root))):
        sym = S.ofdm_symbol(S.values_by_k(values), peak=60)
        cp = 14
        sym_cp = np.concatenate([sym[-cp:], sym])
        pos = (symbol // 7) * 1500 + (1072 if symbol == 5 else 1286)
        block[pos:pos + len(sym_cp)] = sym_cp
    idx = (np.arange(10000) * 3) // 10 % len(block)
    z = block[idx]
    return np.stack([np.round(z.real), np.round(-z.imag)], axis=1).astype(np.int16)


def main():
    path = sys.argv[1] if len(sys.argv) > 1 else "/tmp/iq_1870.iq"
    data = np.fromfile(path, dtype=np.int16)
    if data.size % 2:
        raise ValueError("IQ file has an odd number of int16 values")
    result = decode_iq(data.reshape(-1, 2))
    print(f"loaded {data.size // 2} IQ samples")
    if not result["sync_ok"]:
        print("PSS: no plausible cell (peak/mean or periodicity gate failed)")
        return 1
    print(f"PSS: root={result['root']} -> NID(2)={result['nid2']} "
          f"at {result['pss_pos']}, peak/mean={result['pss_ratio']:.1f}x, "
          f"5 ms recurrence={result['periodicity_ratio']:.3f}")
    if not result["sss_ok"]:
        print(f"SSS: no accepted identity (best peak/base={result['sss_ratio']:.1f}x)")
        return 1
    print(f"SSS: NID(1)={result['nid1']} at {result['sss_pos']} "
          f"peak/base={result['sss_ratio']:.1f}x")
    print(f"=> PCI = 3*{result['nid1']} + {result['nid2']} = {result['pci']}")
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (OSError, ValueError) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        sys.exit(1)
