"""USB link to the sdr5 device.

Single reader thread owns the port. It parses S5D1 spectrum frames (emitted
via a callback) and S5A1 acks (used by send()). The host talks to the device
in a strict request-response flow:

  SET_USB   -> enter/exit USB mode (device stops its live DSP and listens)
  ACQUIRE   -> device captures N frames at the given params and streams them

No continuous streaming: the device is idle until an ACQUIRE is issued.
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
CMD_ACQUIRE = 0x06
CMD_SET_USB = 0x07

# Span index -> MHz (must match rates[] order in sdr5_app.c)
SPAN_TABLE = [80.0, 40.0, 20.0, 10.0, 5.0, 1.0]


class SdrLink:
    def __init__(self, port: str, baud: int = 115200):
        self.port = port
        self.baud = baud
        self._ser: serial.Serial | None = None
        self._thread: threading.Thread | None = None
        self._stop = threading.Event()
        self._on_frame = None
        self.connected = False
        # ack plumbing
        self._cv = threading.Condition()
        self._ack = None            # (cmd, status) or None

    # ---- lifecycle ----
    def open(self, on_frame):
        self._on_frame = on_frame
        self._ser = serial.Serial(self.port, self.baud, timeout=0.05)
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

    # ---- framing ----
    @staticmethod
    def _command(cmd: int, args: bytes) -> bytes:
        body = bytes([cmd, len(args)]) + args
        return b"S5C1" + body + (zlib.crc32(body) & 0xFFFFFFFF).to_bytes(4, "little")

    def send(self, cmd: int, args: bytes, timeout: float = 1.0, retries: int = 6) -> int:
        """Send a command and wait for its ACK. Returns the S5A1 status
        (0 = ok, 1 = unknown, 2 = out of range), or -1 if no ack in time.

        The device only delivers RX in clean windows, so we retry the send a
        few times; each retry is harmless (commands are idempotent)."""
        if not self._ser:
            return -1
        data = self._command(cmd, args)
        for _ in range(max(1, retries)):
            with self._cv:
                self._ack = None
            try:
                self._ser.write(data)
                self._ser.flush()
            except Exception:
                return -1
            with self._cv:
                ok = self._cv.wait_for(lambda: self._ack is not None, timeout=timeout)
            if ok:
                return self._ack[1]
        return -1

    # ---- commands ----
    def set_freq(self, mhz: int) -> int:
        return self.send(CMD_SET_FREQ, int(mhz).to_bytes(4, "little"))

    def set_span(self, index: int) -> int:
        return self.send(CMD_SET_SPAN, bytes([index & 0xFF]))

    def set_span_mhz(self, mhz: float) -> int:
        idx = min(range(len(SPAN_TABLE)), key=lambda i: abs(SPAN_TABLE[i] - mhz))
        return self.set_span(idx)

    def set_gain(self, gain: int | str) -> int:
        g = 255 if gain == "AGC" else int(gain)
        return self.send(CMD_SET_GAIN, bytes([g & 0xFF]))

    def set_run(self, run: bool) -> int:
        return self.send(CMD_SET_RUN, bytes([1 if run else 0]))

    def set_usb_mode(self, on: bool) -> int:
        """Enter/exit USB mode (device stops its live DSP and listens)."""
        return self.send(CMD_SET_USB, bytes([1 if on else 0]))

    def acquire(self, n_frames: int, mhz: int, span_index: int, gain) -> int:
        """Capture n_frames spectrum frames at the given centre/span/gain.
        gain = int 0..80 or 'AGC'. Frames arrive via the on_frame callback.
        Returns the S5A1 status."""
        g = 255 if gain == "AGC" else int(gain)
        arg = (int(n_frames) & 0xFFFF).to_bytes(2, "little") \
              + (int(mhz) & 0xFFFFFFFF).to_bytes(4, "little") \
              + bytes([span_index & 0xFF, g & 0xFF])
        return self.send(CMD_ACQUIRE, arg, timeout=2.0)

    # ---- reader (the only thing that reads the port) ----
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
                self._stop.wait(0.02)
        self._parse(buf)

    def _parse(self, buf: bytearray):
        while True:
            # an ack?
            ai = buf.find(b"S5A1")
            if ai == 0:
                if len(buf) >= 9:
                    status = buf[5]
                    with self._cv:
                        self._ack = (buf[4], status)
                        self._cv.notify_all()
                    del buf[:9]
                    continue
                del buf[:]
                continue
            # a data frame?
            i = buf.find(b"S5D1")
            if ai != -1 and (i == -1 or ai < i):
                # an ack is later in the buffer; drop up to it
                del buf[:ai]
                continue
            if i < 0:
                if len(buf) > 16384:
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
