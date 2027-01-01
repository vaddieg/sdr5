"""Whole-band sweep engine.

The device can only look at one narrow span at a time and has no memory to
accumulate, so the host does the survey: step centre-to-centre across the band,
take a small ACQUIRE burst at each step, and max-hold every bin into one fine
frequency grid. The result is a full-band occupancy map (400 MHz - 7.125 GHz) that
a handheld cannot produce.
"""
from __future__ import annotations

import threading
import numpy as np

from link import SPAN_TABLE


def nearest_span_index(span_mhz: float) -> int:
    return int(min(range(len(SPAN_TABLE)), key=lambda i: abs(SPAN_TABLE[i] - span_mhz)))


class BandSurvey:
    def __init__(self, link, fstart: float = 400, fstop: float = 7125,
                 span: float = 20.0, step: float = 10.0, frames: int = 4,
                 gain="AGC", grid_res_mhz: float = 1.0):
        self.link = link
        self.fstart = float(fstart)
        self.fstop = float(fstop)
        self.span = float(span)
        self.step = float(step)
        self.frames = int(frames)
        self.gain = gain
        self.grid_res = float(grid_res_mhz)

        n = int(round((self.fstop - self.fstart) / self.grid_res)) + 1
        self.freqs = self.fstart + np.arange(n) * self.grid_res   # grid centres, MHz
        self.peak = np.full(n, -999, dtype=np.int32)              # max-hold dBFS
        self.progress = 0.0
        self.current_mhz = float(self.fstart)
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self.done = True
        self.error: str | None = None
        self.stopped = False

    # ---- data ----
    def reset(self):
        self.peak[:] = -999
        self.progress = 0.0
        self.error = None
        self.stopped = False

    def add_capture(self, center: float, span: float, spec) -> None:
        """Fold one spectrum (span MHz, len(spec) bins) into the grid, max-hold."""
        n = len(spec)
        if n == 0:
            return
        bin_hz = span / n
        f0 = center - span / 2.0
        idx = np.round((f0 + np.arange(n) * bin_hz - self.freqs[0]) / self.grid_res).astype(np.int64)
        ok = (idx >= 0) & (idx < self.peak.size)
        idx = idx[ok]
        vals = np.asarray(spec, dtype=np.int32)[ok]
        if idx.size:
            np.maximum.at(self.peak, idx, vals)

    # ---- control ----
    def stop(self):
        self._stop.set()

    def running(self) -> bool:
        return self._thread is not None and self._thread.is_alive()

    def run(self, on_update=None, on_done=None) -> None:
        """Run a blocking sweep.

        ``on_update(progress, freqs, peak, current_mhz)`` is called after each
        complete step. ``on_done(error)`` is always called when the worker
        finishes; ``error`` is None for a complete or user-stopped sweep.
        Incomplete ACQUIRE bursts are errors, not successful captures.
        """
        self._stop.clear()
        self.reset()
        self.done = False
        try:
            span_idx = nearest_span_index(self.span)
            centers = np.arange(self.fstart, self.fstop + self.step / 2, self.step)
            total = max(1, len(centers))
            for k, c in enumerate(centers):
                if self._stop.is_set():
                    self.stopped = True
                    break
                self.current_mhz = float(c)
                try:
                    frames = self.link.acquire_burst(
                        self.frames, int(round(float(c))), span_idx, self.gain)
                except Exception as exc:
                    self.error = f"{c:.0f} MHz: ACQUIRE failed: {exc}"
                    break
                if self._stop.is_set():
                    self.stopped = True
                    break
                try:
                    count = len(frames)
                except TypeError:
                    count = -1
                if count != self.frames:
                    self.error = (f"{c:.0f} MHz: incomplete ACQUIRE burst "
                                  f"({count}/{self.frames} frames)")
                    break
                for (f, sp, spec) in frames:
                    self.add_capture(float(f), float(sp), spec)
                self.progress = (k + 1) / total
                if on_update:
                    try:
                        on_update(self.progress, self.freqs, self.peak, self.current_mhz)
                    except Exception:
                        pass
        except Exception as exc:
            self.error = f"survey failed: {exc}"
        finally:
            self.done = True
            if on_done:
                try:
                    on_done(self.error)
                except Exception:
                    pass

    def run_async(self, on_update=None, on_done=None) -> bool:
        if self.running():
            return False
        self._thread = threading.Thread(
            target=self.run, args=(on_update, on_done), daemon=True)
        self._thread.start()
        return True
