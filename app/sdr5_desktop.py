#!/usr/bin/env python3
"""sdr5 desktop app — whole-band survey + analysis.

The device is a live narrow-span scanner; the host does what the device's CPU
and memory can't: a full 400 MHz - 7.125 GHz survey (step-and-dwell, max-hold), a
band-occupancy map, and plain-language analysis. A focused single-span capture
is available as a secondary view.

Usage: python app/sdr5_desktop.py [port]
"""
from __future__ import annotations

import sys
import numpy as np
import pyqtgraph as pg
from PySide6.QtCore import QObject, Signal, Slot, QTimer
from PySide6.QtWidgets import (
    QApplication, QMainWindow, QWidget, QVBoxLayout, QHBoxLayout, QGridLayout,
    QComboBox, QLabel, QPlainTextEdit, QSplitter, QSpinBox, QPushButton,
    QTableWidget, QTableWidgetItem, QHeaderView, QCheckBox, QProgressBar,
)

sys.path.insert(0, ".")
from link import SdrLink, SPAN_TABLE          # noqa: E402
from sweep import BandSurvey, nearest_span_index  # noqa: E402
import analysis                               # noqa: E402

pg.setConfigOptions(useOpenGL=False, background="#0e1116", foreground="#c9d1d9")

# range presets: (label, fstart, fstop)
RANGES = [
    ("Whole band 400 MHz-7125 MHz", 400, 7125),
    ("2.4 GHz ISM (2.4-2.5)", 2400, 2500),
    ("5 GHz (5.0-6.0)", 5000, 6000),
    ("6 GHz 6E (5.9-7.125)", 5900, 7125),
    ("Cellular + LTE/5G (700-3800)", 700, 3800),
]


class SurveyBridge(QObject):
    update = Signal(float, object, object, float)   # progress, freqs, peak, cur_mhz
    finished = Signal(str)                         # error, or empty on success/stop


class MainWindow(QMainWindow):
    def __init__(self, port: str):
        super().__init__()
        self.setWindowTitle("sdr5 — whole-band survey")
        self.resize(1180, 720)

        self.link = SdrLink(port)
        self.survey = BandSurvey(self.link)
        self.bridge = SurveyBridge()
        self.bridge.update.connect(self._on_survey_update)
        self.bridge.finished.connect(self._on_survey_finished)

        self._build_ui()
        self._color_lut()

    # ---------- UI ----------
    def _build_ui(self):
        root = QWidget()
        self.setCentralWidget(root)
        v = QVBoxLayout(root)
        v.setContentsMargins(8, 8, 8, 8)

        bar = QHBoxLayout()
        bar.addWidget(QLabel("Range:"))
        self.range_cb = QComboBox()
        for i, (label, *_ ) in enumerate(RANGES):
            self.range_cb.addItem(label, i)
        self.range_cb.currentIndexChanged.connect(self._range_changed)
        bar.addWidget(self.range_cb)

        bar.addWidget(QLabel("Step:"))
        self.step_cb = QComboBox()
        for s in (5, 10, 20, 40):
            self.step_cb.addItem(f"{s} MHz", s)
        self.step_cb.setCurrentIndex(1)
        bar.addWidget(self.step_cb)

        bar.addWidget(QLabel("Frames/step:"))
        self.frames_sp = QSpinBox()
        self.frames_sp.setRange(1, 20)
        self.frames_sp.setValue(4)
        bar.addWidget(self.frames_sp)

        self.survey_btn = QPushButton("Start survey")
        self.survey_btn.clicked.connect(self._toggle_survey)
        bar.addWidget(self.survey_btn)

        self.progress = QProgressBar()
        self.progress.setRange(0, 100)
        self.progress.setValue(0)
        self.progress.setFixedWidth(220)
        bar.addWidget(self.progress)

        self.status = QLabel("connecting…")
        bar.addWidget(self.status)
        v.addLayout(bar)

        split = QSplitter()

        left = QWidget()
        lv = QVBoxLayout(left)
        lv.setContentsMargins(0, 0, 0, 0)
        self.band_plot = pg.PlotWidget()
        self.band_plot.showGrid(x=True, y=True, alpha=0.25)
        self.band_plot.setLabel("left", "dBFS (max-hold)")
        self.band_plot.setLabel("bottom", "Frequency (MHz)")
        self.band_plot.setMouseEnabled(x=True, y=False)
        self.band_line = self.band_plot.plot(pen=pg.mkPen("#4fd6ff", width=1.4))
        self.band_plot.setYRange(-90, 0)
        lv.addWidget(self.band_plot, 3)

        # focused single-span view (secondary)
        frow = QHBoxLayout()
        frow.addWidget(QLabel("Focused:"))
        self.focused_sp = QSpinBox()
        self.focused_sp.setRange(400, 7125)
        self.focused_sp.setValue(2442)
        self.focused_sp.setSuffix(" MHz")
        frow.addWidget(self.focused_sp)
        frow.addWidget(QLabel("Span:"))
        self.fspan_cb = QComboBox()
        for i, s in enumerate(SPAN_TABLE):
            self.fspan_cb.addItem(f"{s:g} MHz", i)
        self.fspan_cb.setCurrentIndex(3)  # 40 MHz
        frow.addWidget(self.fspan_cb)
        self.focused_btn = QPushButton("Capture")
        self.focused_btn.clicked.connect(self._focused_capture)
        frow.addWidget(self.focused_btn)
        frow.addStretch(1)
        lv.addLayout(frow)

        self.spec_plot = pg.PlotWidget()
        self.spec_plot.setLabel("left", "dBFS")
        self.spec_plot.setLabel("bottom", "MHz")
        self.spec_plot.setYRange(-80, 0)
        self.spec_plot.setMouseEnabled(y=False)
        self.spec_line = self.spec_plot.plot(pen=pg.mkPen("#7ee787", width=1.3))
        self.wf_plot = pg.PlotWidget()
        self.wf_plot.hideAxis("left")
        self.wf_img = pg.ImageItem()
        self.wf_plot.addItem(self.wf_img)
        self.wf_plot.setLabel("bottom", "MHz")
        self.wf_plot.setMouseEnabled(False)
        lv.addWidget(self.spec_plot, 1)
        lv.addWidget(self.wf_plot, 1)

        side = QWidget()
        sv = QVBoxLayout(side)
        sv.setContentsMargins(0, 0, 0, 0)
        sv.addWidget(QLabel("Strongest signals"))
        self.regions = QTableWidget(0, 3)
        self.regions.setHorizontalHeaderLabels(["MHz", "dBFS", "band / service"])
        self.regions.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.regions.verticalHeader().setVisible(False)
        self.regions.setEditTriggers(QTableWidget.NoEditTriggers)
        sv.addWidget(self.regions, 2)
        sv.addWidget(QLabel("Interpretation"))
        self.analysis = QPlainTextEdit()
        self.analysis.setReadOnly(True)
        sv.addWidget(self.analysis, 3)

        split.addWidget(left)
        split.addWidget(side)
        split.setSizes([820, 360])
        v.addWidget(split)

    def _color_lut(self):
        stops = [(0.00, (5, 5, 10)), (0.30, (80, 20, 30)), (0.55, (190, 70, 20)),
                 (0.75, (240, 160, 30)), (0.90, (255, 230, 90)), (1.0, (255, 255, 255))]
        lut = np.zeros((256, 3), dtype=np.uint8)
        for i in range(256):
            t = i / 255
            for (p0, c0), (p1, c1) in zip(stops, stops[1:]):
                if p0 <= t <= p1:
                    f = (t - p0) / max(1e-6, (p1 - p0))
                    lut[i] = [int(c0[k] + f * (c1[k] - c0[k])) for k in range(3)]
                    break
        self.lut = lut

    # ---------- survey ----------
    def _range_changed(self, idx):
        label, lo, hi = RANGES[idx]
        self._survey_lo, self._survey_hi = lo, hi

    def _toggle_survey(self):
        if self.survey.running():
            self.survey.stop()
            self.survey_btn.setText("Start survey")
            return
        lo, hi = self._survey_lo, self._survey_hi
        self.survey = BandSurvey(
            self.link, fstart=lo, fstop=hi,
            span=20.0, step=float(self.step_cb.currentData()),
            frames=int(self.frames_sp.value()))
        self._survey_label_item = None
        self.survey_btn.setText("Stop")
        self.progress.setValue(0)
        self.status.setText(f"surveying {lo:.0f}-{hi:.0f} MHz …")
        self.survey.run_async(self._on_survey_update_thread,
                              self._on_survey_done_thread)

    def _on_survey_update_thread(self, progress, freqs, peak, cur):
        # called on the survey thread -> marshal to the GUI thread
        self.bridge.update.emit(progress, freqs, peak, cur)

    def _on_survey_done_thread(self, error):
        self.bridge.finished.emit(error or "")

    @Slot(float, object, object, float)
    def _on_survey_update(self, progress, freqs, peak, cur):
        self.progress.setValue(int(progress * 100))
        self.band_line.setData(freqs, peak)
        self.status.setText(f"surveying … {cur:.0f} MHz  ({int(progress*100)}%)")
        self._update_analysis(freqs, peak)

    def _on_survey_finished(self, error):
        self.survey_btn.setText("Start survey")
        if error:
            self.status.setText(f"survey failed: {error}")
        elif self.survey.stopped:
            self.status.setText("survey stopped")
        else:
            self.status.setText("survey complete")

    # ---------- focused capture ----------
    def _focused_capture(self):
        if self.link._busy or not self.link.connected:
            return
        f = int(self.focused_sp.value())
        idx = self.fspan_cb.currentIndex()
        self._focused_expected = 12
        self.status.setText(f"focused capture @ {f} MHz …")
        self.link.acquire(self._focused_expected, f, idx, "AGC",
                          on_frame=self._focused_on_frame,
                          on_done=lambda n: self._focused_done(n))

    def _focused_on_frame(self, freq, span, spec):
        n = len(spec)
        freqs = freq - span / 2 + np.arange(n) * span / n
        self.spec_line.setData(freqs, spec)
        self.spec_plot.setXRange(freq - span / 2, freq + span / 2, padding=0)
        top = int(spec.max()); floor = int(spec.min())
        rng = max(1, top - floor)
        lvl = np.clip((spec.astype(np.int32) - floor) * 255 // rng, 0, 255).astype(np.uint8)
        self._wf = np.vstack([self._wf[1:], lvl]) if hasattr(self, "_wf") else lvl[None, :]
        self.wf_img.setImage(self.lut[self._wf])
        self.wf_plot.setXRange(freq - span / 2, freq + span / 2, padding=0)
        observations = analysis.signal_heuristics(freqs, spec, freq, span)
        self.analysis.setPlainText("Focused capture:\n" + "\n".join(observations))

    def _focused_done(self, n):
        expected = getattr(self, "_focused_expected", 12)
        if n != expected:
            self.status.setText(f"focused: incomplete capture ({n}/{expected} frames)")
        else:
            self.status.setText(f"focused: {n} frames captured")

    # ---------- analysis ----------
    def _update_analysis(self, freqs, peak):
        summary = analysis.band_summary(freqs, peak)
        if not summary:
            return
        self.regions.setRowCount(len(summary["regions"]))
        for r, (f, lvl, name) in enumerate(summary["regions"]):
            self.regions.setItem(r, 0, QTableWidgetItem(f"{f:.0f}"))
            self.regions.setItem(r, 1, QTableWidgetItem(str(lvl)))
            self.regions.setItem(r, 2, QTableWidgetItem(name or "—"))

        lines = []
        lines.append(f"Band occupancy: {summary['occupancy']:.0f}% of the surveyed "
                     f"range shows a signal (≥15 dB above the noise floor).")
        lines.append(f"Strongest: {summary['peak_db']} dBFS.  Noise floor ≈ {summary['floor_db']} dBFS.")
        lines.append("")
        # group regions by kind
        bykind = {}
        for f, lvl, name in summary["regions"]:
            kind = _kind_of(name)
            bykind.setdefault(kind, []).append((f, lvl, name))
        kind_names = {"cellular": "Cellular / 4G / 5G", "wifi": "Wi-Fi / 2.4-5 GHz",
                      "lora": "LoRa / LPWAN", "gps": "GPS", "other": "Other / unknown"}
        for kind in ("wifi", "cellular", "gps", "lora", "other"):
            if kind in bykind and bykind[kind]:
                lines.append(f"{kind_names[kind]}:")
                for f, lvl, name in bykind[kind][:5]:
                    lines.append(f"  • {f:.0f} MHz  {lvl} dBFS   {name}")
                lines.append("")
        self.analysis.setPlainText("\n".join(lines))

    # ---------- lifecycle ----------
    def start(self):
        self._survey_lo, self._survey_hi = RANGES[0][1], RANGES[0][2]
        self._wf = np.zeros((1, 320), dtype=np.uint8)
        try:
            self.link.open()
            self.status.setText(f"connected on {self.link.port}; entering USB mode…")
            import time
            for _ in range(10):
                if self.link.set_usb_mode(True) == 0:
                    break
                time.sleep(0.2)
            self.status.setText("connected (USB mode) — ready to survey")
        except Exception as e:
            self.status.setText(f"failed to open {self.link.port}: {e}")

    def closeEvent(self, e):
        try:
            self.survey.stop()
            self.link.set_usb_mode(False)
        except Exception:
            pass
        self.link.close()
        super().closeEvent(e)


def _kind_of(name: str) -> str:
    for b in analysis.BANDS:
        if b.name == name:
            return b.kind
    return "other"


def main():
    app = QApplication(sys.argv)
    port = sys.argv[1] if len(sys.argv) > 1 else "/dev/cu.usbmodem101"
    w = MainWindow(port)
    w.show()
    w.start()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
