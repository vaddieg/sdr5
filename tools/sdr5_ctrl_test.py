#!/usr/bin/env python3
"""sdr5 Phase 2 control test: exercise the S5C1 host->device protocol against
the live board over USB, and verify each command by observing the S5D1 stream.

    python3 tools/sdr5_ctrl_test.py /dev/cu.usbmodem101
"""
import sys, time, zlib
import serial

PORT = sys.argv[1] if len(sys.argv) > 1 else "/dev/cu.usbmodem101"

C_SET_FREQ, C_SET_SPAN, C_SET_GAIN, C_SET_RUN, C_SET_STREAM = 1, 2, 3, 4, 5

def cmd(cid, arg: bytes = b"") -> bytes:
    body = b"S5C1" + bytes([cid, len(arg)]) + arg
    return body + (zlib.crc32(body) & 0xFFFFFFFF).to_bytes(4, "little")

class Link:
    def __init__(self, port):
        self.s = serial.Serial(port, 115200, timeout=1)
        self.buf = b""
    def close(self): self.s.close()
    def _read(self, ms=300):
        d = self.s.read(4096); self.buf += d or b""; time.sleep(ms/1000)
    def last_frame(self, ms=800):
        """Return (freq_khz, span_khz, peak_dbfs) of the last clean frame."""
        end = time.time() + ms/1000
        last = None
        while time.time() < end:
            self._read(50)
            while len(self.buf) >= 14:
                if self.buf[:4] == b"S5D1":
                    n = int.from_bytes(self.buf[12:14], "little"); total = 14 + 2*n + 4
                    if len(self.buf) < total: break
                    freq = int.from_bytes(self.buf[4:8], "little")
                    span = int.from_bytes(self.buf[8:12], "little")
                    crc = int.from_bytes(self.buf[total-4:total], "little")
                    if zlib.crc32(self.buf[:total-4]) & 0xFFFFFFFF == crc:
                        dbs = [int.from_bytes(self.buf[14+2*i:16+2*i], "little", signed=True) for i in range(n)]
                        last = (freq, span, max(dbs))
                    self.buf = self.buf[total:]
                elif self.buf[:4] == b"S5A1":
                    self.buf = self.buf[10:]  # consume ack (we match by send)
                else:
                    i = self.buf.find(b"S5D1", 1)
                    self.buf = self.buf[i:] if i >= 0 else self.buf[1:]
        return last
    def send(self, cid, arg=b"", wait_ms=900):
        self.buf = b""
        self.s.write(cmd(cid, arg))
        self.s.flush()
        t0 = time.time()
        ack = None
        while time.time() - t0 < wait_ms/1000:
            d = self.s.read(256)
            if not d:
                time.sleep(0.01); continue
            self.buf += d
            i = self.buf.find(b"S5A1")
            if i >= 0 and i + 10 <= len(self.buf):
                a = self.buf[i:i+10]
                if zlib.crc32(a[:6]) & 0xFFFFFFFF == int.from_bytes(a[6:10], "little"):
                    ack = (a[4], a[5]); self.buf = self.buf[i+10:]
                    return ack
        return ack

def main():
    lk = Link(PORT)
    print(f"connected {PORT}")
    cur = lk.last_frame(1200)
    print(f"initial stream: {cur[0]/1000:.1f} MHz, span {cur[1]/1000:.0f} MHz, peak {cur[2]} dBFS" if cur else "no frames (is stream on?)")

    # 1. SET_FREQ 2500 MHz
    a = lk.send(C_SET_FREQ, (2500000).to_bytes(4, "little"))
    f = lk.last_frame()
    print(f"SET_FREQ 2500MHz -> ack={a}, stream now {f[0]/1000:.1f} MHz" if f else f"SET_FREQ -> ack={a}, no stream")

    # 2. SET_SPAN 20 MHz
    a = lk.send(C_SET_SPAN, (20000).to_bytes(4, "little"))
    f = lk.last_frame()
    print(f"SET_SPAN 20MHz -> ack={a}, stream span {f[1]/1000:.0f} MHz" if f else f"SET_SPAN -> ack={a}, no stream")

    # 3. SET_GAIN fixed 40
    a = lk.send(C_SET_GAIN, bytes([0, 40]))
    print(f"SET_GAIN fixed40 -> ack={a}")

    # 4. unknown command -> expect status 1
    a = lk.send(0x7F)
    print(f"unknown cmd 0x7F -> ack={a} (expect status 1)")

    # 5. restore a sane state: 2442 MHz, 80 MHz, AGC off
    lk.send(C_SET_FREQ, (2442000).to_bytes(4, "little"))
    lk.send(C_SET_SPAN, (80000).to_bytes(4, "little"))
    f = lk.last_frame()
    print(f"restore -> {f[0]/1000:.0f} MHz span {f[1]/1000:.0f} MHz" if f else "restore -> no stream")
    lk.close()

if __name__ == "__main__":
    main()
