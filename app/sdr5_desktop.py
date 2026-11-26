#!/usr/bin/env python3
"""sdr5 desktop app: live spectrum + waterfall, peaks, and plain-language
interpretation (bands, Wi-Fi channels, cellular, signal shape).

Usage: python app/sdr5_desktop.py [port]
"""
from __future__ import annotations

import sys
import numpy as np
import pyqtgraph as pg
from PySide6.QtCore import QObject, Signal, Slot
from PySide6.QtCore import QTimer
from PySide6.QtWidgets import (
    QApplication, QMainWindow, QWidget, QVBoxLayout, QHBoxLayout,
    QComboBox, QLabel, QPlainTextEdit, QSplitter, QDoubleSpinBox, QSpinBox,
    QPushButton, QTableWidget, QTableWidgetItem, QHeaderView, QGroupBox, QCheckBox,
)

sys.path.insert(0, ".")
from link import SdrLink, SPAN_TABLE          # noqa: E402
import analysis                               # noqa: E402

pg.setConfigOptions(useOpenGL=False, background="#0e1116", foreground="#c9d1d9")


class FrameBridge(QObject):
    frame = Signal(float, float, object)   # freq_mhz, span_mhz, spec(np.int16)


class MainWindow(QMainWindow):
    def __init__(self, port: str):
        super().__init__()
        self.setWindowTitle("sdr5 — spectrum analyzer")
        self.resize(1040, 680)

        self.link = SdrLink(port)
        self.bridge = FrameBridge()
        self.bridge.frame.connect(self.on_frame)

        self._freqs = np.array([])
        self._spec = np.array([])
        self._wf = np.zeros((120, 320), dtype=np.uint8)  # waterfall, newest on top
        self._center = 400.0
        self._span = SPAN_TABLE[0]
        self._want = 0
        self._got = 0

        self._build_ui()
        self._color_lut()

    # ---------- UI ----------
    def _build_ui(self):
        root = QWidget()
        self.setCentralWidget(root)
        v = QVBoxLayout(root)
        v.setContentsMargins(8, 8, 8, 8)

        # --- control bar ---
        bar = QHBoxLayout()
        bar.addWidget(QLabel("Center:"))
        self.freq_sp = QDoubleSpinBox()
        self.freq_sp.setRange(400, 6000)
        self.freq_sp.setSingleStep(1)
        self.freq_sp.setValue(400)
        self.freq_sp.setSuffix(" MHz")
        self.freq_sp.valueChanged.connect(self._freq_changed)
        bar.addWidget(self.freq_sp)

        bar.addWidget(QLabel("Span:"))
        self.span_cb = QComboBox()
        for i, s in enumerate(SPAN_TABLE):
            self.span_cb.addItem(f"{s:g} MHz", i)
        self.span_cb.setCurrentIndex(0)
        self.span_cb.currentIndexChanged.connect(self._span_changed)
        bar.addWidget(self.span_cb)

        bar.addWidget(QLabel("Gain:"))
        self.gain_cb = QComboBox()
        for g in [10, 20, 30, 40, 50, 60, 70, 80, "AGC"]:
            self.gain_cb.addItem(str(g))
        self.gain_cb.setCurrentText("AGC")
        self.gain_cb.currentTextChanged.connect(self._gain_changed)
        bar.addWidget(self.gain_cb)

        self.cap_btn = QPushButton("Capture")
        self.cap_btn.clicked.connect(self._do_capture)
        bar.addWidget(self.cap_btn)

        bar.addWidget(QLabel("Frames:"))
        self.nframes_sp = QSpinBox()
        self.nframes_sp.setRange(1, 300)
        self.nframes_sp.setValue(15)
        bar.addWidget(self.nframes_sp)

        self.auto_cb = QCheckBox("auto")
        self.auto_cb.setChecked(True)
        self.auto_cb.stateChanged.connect(self._toggle_auto)
        bar.addWidget(self.auto_cb)

        self._auto_timer = QTimer(self)
        self._auto_timer.setInterval(2000)
        self._auto_timer.timeout.connect(self._do_capture)
        bar.addStretch(1)

        self.status = QLabel("connecting…")
        bar.addWidget(self.status)
        v.addLayout(bar)

        # --- plots + side panel ---
        split = QSplitter()

        plots = QWidget()
        pv = QVBoxLayout(plots)
        pv.setContentsMargins(0, 0, 0, 0)
        self.spec_plot = pg.PlotWidget()
        self.spec_plot.showGrid(x=True, y=True, alpha=0.25)
        self.spec_plot.setLabel("left", "dBFS")
        self.spec_plot.setLabel("bottom", "MHz")
        self.spec_line = self.spec_plot.plot(pen=pg.mkPen("#4fd6ff", width=1.4))
        self.spec_plot.setYRange(-80, 0)
        self.spec_plot.setMouseEnabled(y=False)

        self.wf_plot = pg.PlotWidget()
        self.wf_plot.hideAxis("left")
        self.wf_img = pg.ImageItem()
        self.wf_plot.addItem(self.wf_img)
        self.wf_plot.setLabel("bottom", "MHz")
        self.wf_plot.setMouseEnabled(False)

        pv.addWidget(self.spec_plot, 3)
        pv.addWidget(self.wf_plot, 2)

        side = QWidget()
        sv = QVBoxLayout(side)
        sv.setContentsMargins(0, 0, 0, 0)
        self.peaks = QTableWidget(0, 3)
        self.peaks.setHorizontalHeaderLabels(["MHz", "dBFS", "note"])
        self.peaks.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.peaks.verticalHeader().setVisible(False)
        self.peaks.setEditTriggers(QTableWidget.NoEditTriggers)
        self.analysis = QPlainTextEdit()
        self.analysis.setReadOnly(True)
        sv.addWidget(QLabel("Peaks"))
        sv.addWidget(self.peaks, 1)
        sv.addWidget(QLabel("Interpretation"))
        sv.addWidget(self.analysis, 2)

        split.addWidget(plots)
        split.addWidget(side)
        split.setSizes([760, 280])
        v.addWidget(split)

    def _color_lut(self):
        # simple inferno-ish LUT: black -> red -> orange -> yellow -> white
        stops = [
            (0.00, (5, 5, 10)), (0.30, (80, 20, 30)), (0.55, (190, 70, 20)),
            (0.75, (240, 160, 30)), (0.90, (255, 230, 90)), (1.0, (255, 255, 255)),
        ]
        lut = np.zeros((256, 3), dtype=np.uint8)
        for i in range(256):
            t = i / 255
            for (p0, c0), (p1, c1) in zip(stops, stops[1:]):
                if p0 <= t <= p1:
                    f = (t - p0) / max(1e-6, (p1 - p0))
                    lut[i] = [int(c0[k] + f * (c1[k] - c0[k])) for k in range(3)]
                    break
        self.lut = lut

    # ---------- controls ----------
    def _freq_changed(self, v):
        self._center = v
        self.link.set_freq(int(round(v)))

    def _span_changed(self, idx):
        self._span = SPAN_TABLE[idx]
        self.link.set_span(idx)

    def _gain_changed(self, txt):
        self.link.set_gain(txt if txt == "AGC" else int(txt))

    def _current_gain(self):
        txt = self.gain_cb.currentText()
        return txt if txt == "AGC" else int(txt)

    def _do_capture(self):
        """Ask the device to capture N frames at the current settings and
        stream them (they arrive via on_frame and update the display)."""
        if not self.link.connected:
            return
        n = int(self.nframes_sp.value())
        idx = self.span_cb.currentIndex()
        self._want = n
        self._got = 0
        self.status.setText(f"capturing {n} frames @ {int(round(self._center))} MHz …")
        self.link.acquire(n, int(round(self._center)), idx, self._current_gain())

    def _toggle_auto(self, state):
        if bool(state):
            self._auto_timer.start()
        else:
            self._auto_timer.stop()

    # ---------- data ----------
    @Slot(float, float, object)
    def on_frame(self, freq_mhz, span_mhz, spec):
        n = len(spec)
        self._freqs = freq_mhz - span_mhz / 2 + np.arange(n) * span_mhz / n
        self._spec = spec.astype(np.int32)
        self._center, self._span = freq_mhz, span_mhz

        # spectrum
        self.spec_line.setData(self._freqs, self._spec)
        self.spec_plot.setXRange(freq_mhz - span_mhz / 2, freq_mhz + span_mhz / 2, padding=0)

        # waterfall: level -> LUT index (relative to frame top)
        top = int(spec.max()); floor = int(spec.min())
        rng = max(1, top - floor)
        lvl = np.clip((spec.astype(np.int32) - floor) * 255 // rng, 0, 255).astype(np.uint8)
        self._wf = np.vstack([self._wf[1:], lvl])

        # peaks (top 6, de-duplicated by proximity)
        self._update_peaks()

        # analysis
        self._update_analysis()

        # render LUT colors
        img = self.lut[self._wf]
        self.wf_img.setImage(img)
        self.wf_plot.setXRange(freq_mhz - span_mhz / 2, freq_mhz + span_mhz / 2, padding=0)

        # capture bookkeeping
        self._got += 1
        if self._want and self._got >= self._want:
            self.status.setText(f"{self._got} frames @ {freq_mhz:.0f} MHz / {span_mhz:g} MHz")

    def _update_peaks(self):
        spec = self._spec
        n = len(spec)
        # simple local maxima, top by value
        order = np.argsort(spec)[::-1]
        peaks = []
        for i in order:
            if len(peaks) >= 6:
                break
            if all(abs(int(i) - p) > n / 100 for p in peaks):
                peaks.append(int(i))
        rows = []
        for i in sorted(peaks):
            f = self._freqs[i]
            note = self._nearest_band(f)
            rows.append((f, int(spec[i]), note))
        self.peaks.setRowCount(len(rows))
        for r, (f, db, note) in enumerate(rows):
            self.peaks.setItem(r, 0, QTableWidgetItem(f"{f:.3f}"))
            self.peaks.setItem(r, 1, QTableWidgetItem(f"{db}"))
            self.peaks.setItem(r, 2, QTableWidgetItem(note))

    def _nearest_band(self, f):
        best, bd = None, 1e9
        for b in analysis.BANDS:
            lo, hi = b.low_mhz, b.high_mhz
            d = 0 if lo <= f <= hi else min(abs(f - lo), abs(f - hi))
            if d < bd:
                bd, best = d, b
        return best.name if best else "—"

    def _update_analysis(self):
        low = self._center - self._span / 2
        high = self._center + self._span / 2
        lines = [f"View: {low:.1f}–{high:.1f} MHz", ""]

        in_view = analysis.bands_in_range(low, high)
        if in_view:
            lines.append("Bands in view:")
            for b in in_view:
                lines.append(f"  • {b.name}")
            lines.append("")

        wifi = analysis.wifi_analysis(self._freqs, self._spec, self._center, self._span)
        if wifi:
            wifi.sort(key=lambda x: -x[3])
            lines.append(f"Wi-Fi channels (busiest first): {len(wifi)}")
            for ghz, ch, f, p in wifi[:8]:
                lines.append(f"  {ghz:g} GHz ch {ch}  {f} MHz  peak {p} dBFS")
            lines.append("")

        cell = analysis.cellular_analysis(self._freqs, self._spec, self._center, self._span)
        if cell:
            lines.append("Cellular / GPS / LoRa present:")
            for name, kind, p in cell:
                lines.append(f"  • {name}  [{kind}]  peak {p} dBFS")
            lines.append("")

        lines.append("Reading:")
        for o in analysis.signal_heuristics(self._freqs, self._spec, self._center, self._span):
            lines.append(f"  • {o}")

        self.analysis.setPlainText("\n".join(lines))

    # ---------- lifecycle ----------
    def start(self):
        try:
            self.link.open(self.bridge.frame.emit)
            self.status.setText(f"connected on {self.link.port}; entering USB mode…")
            # put the device in USB mode (stops its live DSP, listens for commands)
            import time
            for _ in range(10):
                if self.link.set_usb_mode(True) == 0:
                    break
                time.sleep(0.2)
            self.status.setText(f"connected on {self.link.port} (USB mode)")
            self._do_capture()          # first capture
            self._toggle_auto(self.auto_cb.isChecked())
        except Exception as e:
            self.status.setText(f"failed to open {self.link.port}: {e}")

    def closeEvent(self, e):
        self._auto_timer.stop()
        try:
            self.link.set_usb_mode(False)
        except Exception:
            pass
        self.link.close()
        super().closeEvent(e)


def main():
    app = QApplication(sys.argv)
    port = sys.argv[1] if len(sys.argv) > 1 else "/dev/cu.usbmodem101"
    w = MainWindow(port)
    w.show()
    w.start()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
