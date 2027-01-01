"""USB link to the sdr5 device.

Strict request/response flow:
  SET_USB   -> enter/exit USB mode (device stops its live DSP and listens)
  ACQUIRE   -> device captures N frames at the given params and streams them

There is no persistent reader thread: an ACQUIRE is a bounded burst (N frames
over ~1 s), so each capture runs in a short-lived worker thread that reads the
port synchronously until it has N valid frames (or a timeout). This matches the
verified-working direct-read behaviour and keeps the GUI responsive.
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
CMD_SCAN = 0x08

# Span index -> MHz (must match rates[] order in sdr5_app.c)
SPAN_TABLE = [5.0, 10.0, 20.0, 40.0, 80.0, 240.0, 480.0, 960.0, 1920.0]


def _command(cmd: int, args: bytes) -> bytes:
    body = bytes([cmd, len(args)]) + args
    return b"S5C1" + body + (zlib.crc32(body) & 0xFFFFFFFF).to_bytes(4, "little")


def _ack_status(buf: bytearray, cmd: int):
    """Return a valid ACK status for cmd, or None if it is incomplete/invalid."""
    start = 0
    while True:
        i = buf.find(b"S5A1", start)
        if i < 0 or len(buf) < i + 10:
            return None
        ack = bytes(buf[i:i + 10])
        if (ack[4] == cmd and
                (zlib.crc32(ack[4:6]) & 0xFFFFFFFF) == int.from_bytes(ack[6:10], "little")):
            return ack[5]
        start = i + 4


def _scan_auth_str(auth: int) -> str:
    return {0: "OPEN", 1: "WEP", 2: "WPA", 3: "WPA2", 4: "WPA/WPA2", 5: "WPA2-ENT",
            6: "WPA3", 7: "WPA2/WPA3", 8: "WAPI", 9: "OWE", 10: "WPA3-192", 13: "DPP",
            14: "WPA3-ENT", 15: "WPA2/3-ENT", 16: "WPA-ENT"}.get(auth, "-")


def _channel_freq(ch: int) -> float:
    if 1 <= ch <= 13:
        return 2407 + 5 * ch
    if ch == 14:
        return 2484.0
    if 36 <= ch <= 165:
        return 5000 + 5 * ch
    return 0.0


def _valid_scan_frame(buf: bytearray, i: int):
    """Parse an S5S1 frame at i. Return (status, [ap dict]) or None if incomplete."""
    if buf[i:i + 4] != b"S5S1":
        return None
    if len(buf) < i + 6:
        return None
    status = buf[i + 4]
    count = buf[i + 5]
    o = i + 6
    aps = []
    for _ in range(count):
        if o >= len(buf):
            return None
        sl = buf[o]
        o += 1
        if o + sl + 3 > len(buf):
            return None
        ssid = bytes(buf[o:o + sl]).decode("utf-8", "replace")
        o += sl
        channel = buf[o]
        rssi = buf[o + 1] if buf[o + 1] < 128 else buf[o + 1] - 256
        auth = buf[o + 2]
        o += 3
        aps.append({"ssid": ssid, "channel": channel,
                    "freq_mhz": _channel_freq(channel), "rssi": rssi,
                    "auth": auth, "auth_str": _scan_auth_str(auth)})
    total = o + 4
    if len(buf) < total:
        return None
    crc = int.from_bytes(buf[total - 4:total], "little")
    if (zlib.crc32(bytes(buf[i:total - 4])) & 0xFFFFFFFF) != crc:
        return None
    return status, aps, total - i


def _valid_frame(buf: bytearray, i: int):
    """Return (spec_i16, total_len) if a valid S5D1 frame starts at i, else None."""
    if len(buf) < 14:
        return None
    n = int.from_bytes(buf[12:14], "little")
    total = 14 + 2 * n + 4
    if len(buf) < total or n > 4096:
        return None
    frame = bytes(buf[i:i + total])
    crc = int.from_bytes(frame[total - 4:total], "little")
    if (zlib.crc32(frame[:total - 4]) & 0xFFFFFFFF) != crc:
        return None
    spec = np.frombuffer(frame[14:14 + 2 * n], dtype="<i2").astype(np.int16)
    # S5D1 frequency and span fields are kHz on the wire.
    freq_mhz = int.from_bytes(frame[4:8], "little") / 1000.0
    span_mhz = int.from_bytes(frame[8:12], "little") / 1000.0
    return freq_mhz, span_mhz, spec


class SdrLink:
    def __init__(self, port: str, baud: int = 115200):
        self.port = port
        self.baud = baud
        self._ser: serial.Serial | None = None
        self.connected = False
        self._lock = threading.Lock()      # serial access (one worker at a time)
        self._busy = False

    def open(self, on_frame=None):
        self._ser = serial.Serial(self.port, self.baud, timeout=0.05)
        self.connected = True
        self._on_frame = on_frame

    def close(self):
        if self._ser:
            try:
                self._ser.close()
            except Exception:
                pass
            self._ser = None
        self.connected = False

    # ---- low-level ----
    def _read_until(self, stop, timeout: float):
        """Read from the port until stop(buf) is truthy or timeout. Returns buf."""
        import time as _t
        buf = bytearray()
        deadline = _t.time() + timeout
        ser = self._ser
        while _t.time() < deadline:
            d = ser.read(8192)
            if d:
                buf += d
                if stop(buf):
                    break
            else:
                _t.sleep(0.01)
        return buf

    def _drain(self):
        if not self._ser:
            return
        try:
            self._ser.reset_input_buffer()
        except Exception:
            pass

    def _send_command(self, cmd: int, args: bytes, retries: int = 8, wait: float = 0.15) -> int:
        """Send a command, retrying until an S5A1 ack is seen. Returns the
        status byte (0=ok, 1=unknown, 2=range) or -1 if no ack."""
        import time as _t
        if not self._ser:
            return -1
        data = _command(cmd, args)
        for _ in range(max(1, retries)):
            self._drain()
            try:
                self._ser.write(data)
                self._ser.flush()
            except Exception:
                return -1
            buf = self._read_until(lambda b: _ack_status(b, cmd) is not None, wait)
            status = _ack_status(buf, cmd)
            if status is not None:
                return status
        return -1

    # ---- commands ----
    def set_usb_mode(self, on: bool) -> int:
        return self._send_command(CMD_SET_USB, bytes([1 if on else 0]))

    def set_freq(self, mhz: int) -> int:
        return self._send_command(CMD_SET_FREQ, int(mhz).to_bytes(4, "little"))

    def set_span(self, index: int) -> int:
        return self._send_command(CMD_SET_SPAN, bytes([index & 0xFF]))

    def set_span_mhz(self, mhz: float) -> int:
        idx = min(range(len(SPAN_TABLE)), key=lambda i: abs(SPAN_TABLE[i] - mhz))
        return self.set_span(idx)

    def set_gain(self, gain: int | str) -> int:
        g = 255 if gain == "AGC" else int(gain)
        return self._send_command(CMD_SET_GAIN, bytes([g & 0xFF]))

    def set_run(self, run: bool) -> int:
        return self._send_command(CMD_SET_RUN, bytes([1 if run else 0]))

    def scan(self, timeout: float = 15.0):
        """Start a Wi-Fi SSID scan and wait for the S5S1 result frame.
        Returns (status, [ap dict]) or (status, None) on no ack/timeout."""
        import time as _t
        if not self._ser:
            return (1, None)
        status = self._send_command(CMD_SCAN, b"", retries=4, wait=0.4)
        if status == -1:
            return (1, None)
        ser = self._ser
        buf = bytearray()
        deadline = _t.time() + timeout
        while _t.time() < deadline:
            try:
                d = ser.read(8192)
            except Exception:
                break
            if d:
                buf += d
            i = buf.find(b"S5S1")
            if i != -1:
                if i > 0:
                    del buf[:i]
                res = _valid_scan_frame(buf, 0)
                if res is None:
                    if len(buf) > 4000:
                        del buf[:]
                    continue
                return (res[0], res[1])
            _t.sleep(0.01)
        return (status if status != -1 else 1, None)

    # ---- capture ----
    def acquire_burst(self, n_frames: int, mhz: int, span_index: int, gain,
                      timeout: float | None = None) -> list:
        """Capture n_frames spectrum frames at the given centre/span/gain.
        Synchronous: blocks until N valid frames arrive (or a timeout). Returns
        a list of (freq_mhz, span_mhz, spec_i16). gain = int 0..80 or 'AGC'."""
        import time as _t
        if not self._ser:
            return []
        g = 255 if gain == "AGC" else int(gain)
        arg = (int(n_frames) & 0xFFFF).to_bytes(2, "little") \
              + (int(mhz) & 0xFFFFFFFF).to_bytes(4, "little") \
              + bytes([span_index & 0xFF, g & 0xFF])
        ser = self._ser
        # ACQUIRE is one-shot. Never retry after a write or timeout: a lost ACK
        # does not prove that the device did not start the capture, and a retry
        # can start a second burst. Discard stale input before the single send.
        try:
            ser.reset_input_buffer()
            ser.write(_command(CMD_ACQUIRE, arg))
            ser.flush()
        except Exception:
            return []
        buf = bytearray()
        out = []
        deadline = _t.time() + (timeout or max(2.0, 0.12 * n_frames + 1.5))
        while _t.time() < deadline and len(out) < n_frames and self.connected:
            try:
                d = ser.read(8192)
            except Exception:
                break
            if d:
                buf += d
            while len(out) < n_frames:
                i = buf.find(b"S5D1")
                ai = buf.find(b"S5A1")
                if ai != -1 and (i == -1 or ai < i):
                    del buf[:ai + 9]          # drop an ack
                    continue
                if i < 0:
                    break
                if i > 0:
                    del buf[:i]
                res = _valid_frame(buf, 0)
                if res is None:
                    if len(buf) > 64000:       # guard against runaway garbage
                        del buf[:]
                    break
                out.append(res)
                del buf[:14 + 2 * len(res[2]) + 4]
            if not d:
                _t.sleep(0.01)
        return out

    def acquire(self, n_frames: int, mhz: int, span_index: int, gain,
                on_frame=None, on_done=None) -> bool:
        """Non-blocking wrapper for the GUI: runs acquire_burst in a worker
        thread, emitting each frame via on_frame and calling on_done(count)."""
        import time as _t
        if self._busy or not self._ser:
            return False
        self._busy = True

        def worker():
            try:
                frames = self.acquire_burst(n_frames, mhz, span_index, gain)
                for f in frames:
                    if on_frame:
                        try:
                            on_frame(*f)
                        except Exception:
                            pass
                if on_done:
                    on_done(len(frames))
            finally:
                self._busy = False

        threading.Thread(target=worker, daemon=True).start()
        return True
