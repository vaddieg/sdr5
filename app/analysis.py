"""Spectral interpretation for non-experts: band database, Wi-Fi channel
occupancy, cellular coverage, and light signal-type heuristics.

Everything works on the power spectrum (dBFS) — no IQ — so this is
"what's present and how strong", not decoding.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Band:
    name: str
    low_mhz: float
    high_mhz: float
    kind: str        # "cellular" | "wifi" | "lora" | "gps" | "other"
    note: str = ""


# Practical receive-oriented occupancy regions for 400 MHz .. 6 GHz.
# FDD labels identify the relevant UL/DL regions; ranges follow 3GPP TS 36.101
# and TS 38.101-1. These are interpretation hints, not RX qualification.
BANDS: list[Band] = [
    Band("824-894 MHz (B5 cellular)", 824, 894, "cellular"),
    Band("880-960 MHz (B8 cellular / GSM)", 880, 960, "cellular"),
    Band("1710-1785 MHz (B3/B4 uplink)", 1710, 1785, "cellular"),
    Band("1805-1910 MHz (B3 downlink / B2 uplink)", 1805, 1910, "cellular"),
    Band("1920-1990 MHz (B1 uplink / B2 downlink)", 1920, 1990, "cellular"),
    Band("2110-2170 MHz (B1/B4 downlink)", 2110, 2170, "cellular"),
    Band("2300-2400 MHz (B40 4G LTE TDD)", 2300, 2400, "cellular"),
    Band("2496-2690 MHz (B7/B41 4G)", 2496, 2690, "cellular"),
    Band("3300-3800 MHz (n77/n78 5G)", 3300, 3800, "cellular"),
    Band("3800-4200 MHz (n77 5G)", 3800, 4200, "cellular"),
    Band("4400-5000 MHz (n79 5G)", 4400, 5000, "cellular"),
    Band("GPS L1", 1573.4, 1577.4, "gps", "satellite navigation"),
    Band("LoRa 868 (EU)", 863, 870, "lora", "LPWAN"),
    Band("LoRa 915 (US)", 902, 928, "lora", "LPWAN"),
    Band("LoRa 433 (EU)", 433, 434, "lora", "LPWAN"),
    Band("2.4 GHz ISM / Wi-Fi / BLE", 2400, 2483, "wifi"),
    Band("5 GHz UNII-1 (Wi-Fi)", 5150, 5250, "wifi"),
    Band("5 GHz UNII-2e (Wi-Fi/DFS)", 5250, 5350, "wifi"),
    Band("5 GHz UNII-2 (Wi-Fi)", 5470, 5725, "wifi"),
    Band("5.8 GHz ISM (Wi-Fi/UNII-3)", 5725, 5850, "wifi"),
    Band("6 GHz Wi-Fi (UNII-4/5/6)", 5925, 7125, "wifi", "Wi-Fi 6E/7"),
]

# 2.4 GHz Wi-Fi channels (1-14) center frequencies (MHz).
WIFI_24 = {
    1: 2412, 2: 2417, 3: 2422, 4: 2427, 5: 2432, 6: 2437, 7: 2442,
    8: 2447, 9: 2452, 10: 2457, 11: 2462, 12: 2467, 13: 2472, 14: 2484,
}
# 5 GHz UNII channels (20 MHz wide), representative subset.  The standard
# centre frequency is 5000 + 5 * channel MHz (including the UNII-2/2e bands).
WIFI_5 = {
    36: 5180, 40: 5200, 44: 5220, 48: 5240,
    52: 5260, 56: 5280, 60: 5300, 64: 5320,
    100: 5500, 104: 5520, 108: 5540, 112: 5560,
    116: 5580, 120: 5600, 124: 5620, 128: 5640,
    132: 5660, 136: 5680,
    149: 5745, 153: 5765, 157: 5785, 161: 5805, 165: 5825,
}


def bands_in_range(low_mhz: float, high_mhz: float) -> list[Band]:
    return [b for b in BANDS if b.high_mhz > low_mhz and b.low_mhz < high_mhz]


def nearest_band_name(f_mhz: float, margin_mhz: float = 30.0) -> str:
    """Band name containing f, else the closest band within margin, else ''."""
    for b in BANDS:
        if b.low_mhz <= f_mhz <= b.high_mhz:
            return b.name
    best, bestd = None, float("inf")
    for b in BANDS:
        d = min(abs(f_mhz - b.low_mhz), abs(f_mhz - b.high_mhz))
        if d < bestd:
            bestd, best = d, b
    if best is not None and bestd <= margin_mhz:
        return best.name
    return ""


def band_summary(freqs, peak) -> dict | None:
    """Summarise a full-band max-hold map: occupancy + strongest regions.

    Returns None if nothing has been captured yet. Otherwise a dict with
    occupancy (%), peak/floor dBFS, and a list of (freq_mhz, level_db, band).
    """
    peak = np.asarray(peak)
    freqs = np.asarray(freqs)
    valid = peak > -900
    if not valid.any():
        return None
    floor = int(peak[valid].min())
    top = int(peak[valid].max())
    thresh = floor + 15.0
    above = (peak >= thresh) & valid
    occ = float(above.sum() / max(1, valid.sum()) * 100.0)
    # local maxima among above-threshold points
    peaks = []
    i = 0
    n = len(peak)
    while i < n:
        if above[i]:
            j = i
            while j + 1 < n and above[j + 1]:
                j += 1
            k = i + int(np.argmax(peak[i:j + 1]))
            peaks.append((int(peak[k]), float(freqs[k])))
            i = j + 1
        else:
            i += 1
    peaks.sort(key=lambda x: x[0], reverse=True)
    regions = []
    for lvl, f in peaks:
        if len(regions) >= 12:
            break
        if all(abs(f - r[0]) > 25 for r in regions):
            regions.append((f, lvl, nearest_band_name(f)))
    regions.sort(key=lambda r: r[1], reverse=True)
    return {"occupancy": occ, "peak_db": top, "floor_db": floor, "regions": regions}


def _avg_power(spec, center_mhz, half_width_mhz, freqs_mhz):
    """Mean of the dBFS spectrum within +/- half_width of center (dB relative
    to the top of the frame)."""
    lo = center_mhz - half_width_mhz
    hi = center_mhz + half_width_mhz
    mask = (freqs_mhz >= lo) & (freqs_mhz <= hi)
    if not mask.any():
        return None
    v = spec[mask]
    return float(v.max())  # use peak, more representative of a signal's presence


def wifi_analysis(freqs_mhz, spec, center_mhz, span_mhz):
    """If the view covers 2.4 or 5 GHz, return per-channel occupancy."""
    low = center_mhz - span_mhz / 2
    high = center_mhz + span_mhz / 2
    out = []
    if high >= 2400 and low <= 2483:
        for ch, f in WIFI_24.items():
            p = _avg_power(spec, f, 2.0, freqs_mhz)
            if p is not None:
                out.append((2.4, ch, f, p))
    if high >= 5150 and low <= 5850:
        for ch, f in WIFI_5.items():
            p = _avg_power(spec, f, 2.0, freqs_mhz)
            if p is not None:
                out.append((5.0, ch, f, p))
    return out


def cellular_analysis(freqs_mhz, spec, center_mhz, span_mhz):
    """Bands in view that are cellular, with their peak level."""
    low = center_mhz - span_mhz / 2
    high = center_mhz + span_mhz / 2
    out = []
    for b in BANDS:
        if b.kind not in ("cellular", "gps", "lora"):
            continue
        if b.high_mhz <= low or b.low_mhz >= high:
            continue
        mid = (b.low_mhz + b.high_mhz) / 2
        p = _avg_power(spec, mid, max(2.0, (b.high_mhz - b.low_mhz) / 2), freqs_mhz)
        if p is not None:
            out.append((b.name, b.kind, p))
    return out


# C5 measurements show narrow LO-relative products at these offsets.  Keep the
# list explicit: a symmetric pair alone is not proof that a signal is a spur.
LO_SPUR_OFFSETS_MHZ = (3.0, 10.0, 20.0, 30.0, 40.0)


def _lo_spur_mask(freqs_mhz, spec, center_mhz, span_mhz):
    """Return a mask and offsets for conservative, symmetric narrow-spur pairs.

    A candidate must be a one- or two-bin run, stand at least 6 dB above its
    surroundings, and have a similarly powered partner at the same known LO
    offset.  Wide signals and asymmetric pairs are deliberately left alone.
    """
    freqs = np.asarray(freqs_mhz, dtype=float)
    values = np.asarray(spec, dtype=float)
    mask = np.zeros(values.shape, dtype=bool)
    if (freqs.ndim != 1 or values.ndim != 1 or freqs.size != values.size or
            values.size < 5 or span_mhz <= 0 or
            not np.all(np.isfinite(freqs)) or not np.all(np.isfinite(values)) or
            not np.all(np.diff(freqs) > 0)):
        return mask, []

    bin_width = float(np.median(np.diff(freqs)))
    if not bin_width > 0:
        return mask, []
    floor = float(values.min())
    above = values >= floor + 10.0
    found = []
    for offset in LO_SPUR_OFFSETS_MHZ:
        runs = []
        levels = []
        for target in (center_mhz - offset, center_mhz + offset):
            idx = int(np.argmin(np.abs(freqs - target)))
            if abs(freqs[idx] - target) > max(0.75 * bin_width, 0.01) or not above[idx]:
                break
            lo = idx
            hi = idx
            while lo > 0 and above[lo - 1]:
                lo -= 1
            while hi + 1 < values.size and above[hi + 1]:
                hi += 1
            if hi - lo + 1 > 2:
                break
            peak = lo + int(np.argmax(values[lo:hi + 1]))
            outside = []
            if lo > 0:
                outside.append(values[lo - 1])
            if hi + 1 < values.size:
                outside.append(values[hi + 1])
            baseline = max(outside) if outside else floor
            if values[peak] - baseline < 6.0:
                break
            runs.append((lo, hi))
            levels.append(float(values[peak]))
        if len(runs) == 2 and abs(levels[0] - levels[1]) <= 6.0:
            for lo, hi in runs:
                mask[lo:hi + 1] = True
            found.append(offset)
    return mask, found


def signal_heuristics(freqs_mhz, spec, center_mhz, span_mhz):
    """Light heuristics about what kind of signal dominates the view.

    Returns a short human-readable list of observations. Purely spectral
    (no decoding): it characterises shape, not identity. Conservative symmetric
    LO-spur pairs are masked and identified as possible receiver artifacts.
    """
    values = np.asarray(spec, dtype=float)
    if values.size == 0:
        return ["No spectrum samples to interpret."]
    obs = []
    spur_mask, spur_offsets = _lo_spur_mask(freqs_mhz, values, center_mhz, span_mhz)
    if spur_offsets:
        offsets = ", ".join(f"±{offset:g} MHz" for offset in spur_offsets)
        obs.append(f"Possible receiver LO spur pair ({offsets}); "
                   "excluded from signal classification.")
        values = values.copy()
        values[spur_mask] = float(values.min())

    top = float(values.max())
    floor = float(values.min())
    span_db = top - floor

    # Find the strongest contiguous "block" above (floor + 10 dB).
    thresh = floor + 10.0
    above = values >= thresh
    # width of the widest above-threshold run
    best = run = 0
    for a in above:
        run = run + 1 if a else 0
        best = max(best, run)
    width_mhz = best * span_mhz / values.size

    if span_db < 8:
        obs.append("Flat-ish across the view — looks like broadband noise "
                   "(no single dominant signal).")
    elif width_mhz < max(0.2, span_mhz * 0.02):
        obs.append("Very narrow, strong line — a continuous-wave / narrowband "
                   "transmitter (beacon, oscillator, or a strong single carrier).")
    elif width_mhz < max(1.0, span_mhz * 0.10):
        obs.append("Moderate-width bursty block — consistent with an OFDM "
                   "data signal (Wi-Fi / LTE / 5G).")
    else:
        obs.append("Wide spread energy — could be an OFDM signal, a wideband "
                   "radar, or overlapping transmitters.")

    if top > -6:
        obs.append("A very strong signal is present (near full-scale).")
    return obs
