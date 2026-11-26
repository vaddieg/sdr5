"""USB link to the sdr5 device: read S5D1 spectrum frames, send S5C1 commands.

Runs a reader thread so the GUI stays responsive. Frames are emitted as
numpy arrays via a callback.
"""
from __future__ import annotations

import threading
import zlib
import numpy as np
import serial

# S5C1 command ids (must match src/main/sdr5/sdr5_control.h)
CMD_SET_FREQ = 0x01
CMD_SET_SPAN = 0x02
CMD_SET_GAIN = 0x03
CMD_SET_RUN = 0x04
CMD_SET_STREAM = 0x05

# Span index -> MHz (must match rates[] order in sdr5_app.c)
SPAN_TABLE = [80.0, 40.0, 20.0, 10.0, 5.0, 2.0, 1.0]


class SdrLink:
    def __init__(self, port: str, baud: int = 115200):
        self.port = port
        self.baud = baud
        self._ser: serial.Serial | None = None
        self._thread: threading.Thread | None = None
        self._stop = threading.Event()
        self._on_frame = None      # callback(freq_mhz, span_mhz, spectrum_i16)
        self._on_ack = None        # callback(cmd, status)
        self.connected = False

    def open(self, on_frame, on_ack=None):
        self._on_frame = on_frame
        self._on_ack = on_ack or (lambda *a: None)
        self._ser = serial.Serial(self.port, self.baud, timeout=1)
        self.connected = True
        self._stop.clear()
        self._thread = threading.Thread(target=self._read_loop, daemon=True)
        self._thread.start()

    def close(self):
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=1.0)
        if self._ser:
            try:
                self._ser.close()
            except Exception:
                pass
            self._ser = None
        self.connected = False

    # ---- host -> device ----
    @staticmethod
    def _command(cmd: int, args: bytes) -> bytes:
        body = bytes([cmd, len(args)]) + args
        return b"S5C1" + body + (zlib.crc32(body) & 0xFFFFFFFF).to_bytes(4, "little")

    def _write(self, data: bytes, retries: int = 3):
        """Send with a few retries: the device's USB-Serial-JTAG RX is only
        delivered to reads in clean windows, so re-sending raises the odds a
        command lands."""
        import time as _t
        if not self._ser:
            return
        for _ in range(max(1, retries)):
            try:
                self._ser.write(data)
                self._ser.flush()
            except Exception:
                pass
            _t.sleep(0.03)

    def set_freq(self, mhz: int):
        self._write(self._command(CMD_SET_FREQ, int(mhz).to_bytes(4, "little")))

    def set_span(self, index: int):
        self._write(self._command(CMD_SET_SPAN, bytes([index])))

    def set_span_mhz(self, mhz: float):
        idx = min(range(len(SPAN_TABLE)), key=lambda i: abs(SPAN_TABLE[i] - mhz))
        self.set_span(idx)

    def set_gain(self, gain: int | str):
        if gain == "AGC":
            self._write(self._command(CMD_SET_GAIN, bytes([255])))
        else:
            self._write(self._command(CMD_SET_GAIN, bytes([int(gain)])))

    def set_run(self, run: bool):
        self._write(self._command(CMD_SET_RUN, bytes([1 if run else 0])))

    def set_stream(self, on: bool):
        self._write(self._command(CMD_SET_STREAM, bytes([1 if on else 0])))

    # ---- reader ----
    def _read_loop(self):
        buf = bytearray()
        ser = self._ser
        while not self._stop.is_set():
            try:
                d = ser.read(4096)
            except Exception:
                break
            if d:
                buf += d
                self._parse(buf)
            else:
                self._stop.wait(0.05)
        # final drain
        self._parse(buf)

    def _parse(self, buf: bytearray):
        while True:
            i = buf.find(b"S5D1")
            if i < 0:
                if len(buf) > 16384:  # discard garbage
                    del buf[:]
                return
            if i > 0:
                del buf[:i]
            if len(buf) < 14:
                return
            n = int.from_bytes(buf[12:14], "little")
            total = 14 + 2 * n + 4
            if len(buf) < total:
                return
            frame = bytes(buf[:total])
            del buf[:total]
            crc = int.from_bytes(frame[total - 4:total], "little")
            if (zlib.crc32(frame[:total - 4]) & 0xFFFFFFFF) != crc:
                continue
            freq_mhz = int.from_bytes(frame[4:8], "little") / 1000.0
            span_mhz = int.from_bytes(frame[8:12], "little") / 1000.0
            spec = np.frombuffer(frame[14:14 + 2 * n], dtype="<i2").astype(np.int16)
            if self._on_frame:
                try:
                    self._on_frame(freq_mhz, span_mhz, spec)
                except Exception:
                    pass
