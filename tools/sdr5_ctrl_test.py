#!/usr/bin/env python3
"""Test the current S5C1/S5A1 and S5D1 protocols over raw USB.

Usage: python3 tools/sdr5_ctrl_test.py PORT [--timeout SECONDS]

The test enters USB mode, checks SET_FREQ/SET_SPAN/SET_GAIN and an unknown
command, then requests one ACQUIRE frame. S5D1 frequency and span fields are
kHz; S5C1 commands use MHz and span indices. No TX command is sent. The test
changes the device's tuning, span, and gain settings.
"""
import argparse
import os
import select
import sys
import time
import zlib

C_SET_FREQ = 0x01
C_SET_SPAN = 0x02
C_SET_GAIN = 0x03
C_ACQUIRE = 0x06
C_SET_USB = 0x07


def command_frame(cid, args=b""):
    # CRC covers cmd + arglen + args, not the S5C1 magic.
    body = bytes([cid, len(args)]) + args
    return b"S5C1" + body + (zlib.crc32(body) & 0xFFFFFFFF).to_bytes(4, "little")


class Link:
    def __init__(self, path):
        self.fd = os.open(path, os.O_RDWR | os.O_NOCTTY)
        self.buf = bytearray()

    def close(self):
        if self.fd is not None:
            os.close(self.fd)
            self.fd = None

    def _write(self, data):
        while data:
            n = os.write(self.fd, data)
            if n <= 0:
                raise RuntimeError("USB write failed")
            data = data[n:]

    def _read(self, timeout=0.1):
        ready, _, _ = select.select([self.fd], [], [], max(0, timeout))
        if not ready:
            return False
        data = os.read(self.fd, 65536)
        if not data:
            raise RuntimeError("USB EOF")
        self.buf.extend(data)
        return True

    def _pop_ack(self, cid):
        while True:
            i = self.buf.find(b"S5A1")
            if i < 0 or len(self.buf) < i + 10:
                return None
            seg = bytes(self.buf[i:i + 10])
            # Remove only the ACK, preserving any spectrum frames before it.
            del self.buf[i:i + 10]
            crc_ok = (zlib.crc32(seg[4:6]) & 0xFFFFFFFF) == int.from_bytes(seg[6:10], "little")
            if seg[4] == cid and crc_ok:
                return seg[5]

    def _pop_spectrum(self):
        while True:
            i = self.buf.find(b"S5D1")
            if i < 0:
                # Keep a possible partial magic and bound garbage growth. Do
                # not discard a partial S5A1 while waiting for its CRC bytes.
                if len(self.buf) > 65536:
                    del self.buf[:-3]
                return None
            if i:
                del self.buf[:i]
            if len(self.buf) < 14:
                return None
            n = int.from_bytes(self.buf[12:14], "little")
            if n == 0 or n > 1024:
                del self.buf[:4]
                continue
            total = 14 + 2 * n + 4
            if len(self.buf) < total:
                return None
            frame = bytes(self.buf[:total])
            crc_ok = (zlib.crc32(frame[:-4]) & 0xFFFFFFFF) == int.from_bytes(frame[-4:], "little")
            if not crc_ok:
                del self.buf[:4]
                continue
            del self.buf[:total]
            freq_khz = int.from_bytes(frame[4:8], "little")
            span_khz = int.from_bytes(frame[8:12], "little")
            dbs = [int.from_bytes(frame[14 + 2 * j:16 + 2 * j], "little", signed=True)
                   for j in range(n)]
            return freq_khz, span_khz, dbs

    def command(self, cid, args=b"", timeout=3.0):
        self.buf.clear()
        self._write(command_frame(cid, args))
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            status = self._pop_ack(cid)
            if status is not None:
                return status
            self._read(min(0.1, deadline - time.monotonic()))
        return None

    def acquire(self, args, n_frames=1, timeout=5.0):
        self.buf.clear()
        self._write(command_frame(C_ACQUIRE, args))
        deadline = time.monotonic() + timeout
        ack = None
        frames = []
        while time.monotonic() < deadline:
            if ack is None:
                ack = self._pop_ack(C_ACQUIRE)
            frame = self._pop_spectrum()
            if frame is not None:
                frames.append(frame)
            if ack is not None and (ack != 0 or len(frames) >= n_frames):
                return ack, frames
            self._read(min(0.1, deadline - time.monotonic()))
        return ack, frames


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("port")
    ap.add_argument("--timeout", type=float, default=5.0)
    args = ap.parse_args()
    if args.timeout <= 0:
        ap.error("--timeout must be positive")

    link = Link(args.port)
    ok = True

    def expect(label, status, wanted):
        nonlocal ok
        print(f"{label}: ACK {status} (expected {wanted})")
        if status != wanted:
            ok = False

    try:
        expect("SET_USB 1", link.command(C_SET_USB, b"\x01"), 0)
        expect("SET_FREQ 2500 MHz", link.command(C_SET_FREQ, (2500).to_bytes(4, "little")), 0)
        expect("SET_SPAN index 4 (80 MHz)", link.command(C_SET_SPAN, bytes([4])), 0)
        expect("SET_GAIN 40", link.command(C_SET_GAIN, bytes([40])), 0)
        expect("unknown command", link.command(0x7F), 1)

        acquire_args = ((1).to_bytes(2, "little") + (2500).to_bytes(4, "little") +
                        bytes([4, 40]))
        ack, frames = link.acquire(acquire_args, n_frames=1, timeout=args.timeout)
        print(f"ACQUIRE: ACK {ack}, frames={len(frames)}")
        if ack != 0 or len(frames) != 1:
            ok = False
        else:
            freq_khz, span_khz, dbs = frames[0]
            print(f"frame: {freq_khz / 1000:.3f} MHz, span {span_khz / 1000:.1f} MHz, "
                  f"bins={len(dbs)}, peak={max(dbs)} dBFS")
            if freq_khz != 2500 * 1000 or span_khz != 80 * 1000:
                ok = False
    finally:
        try:
            expect("SET_USB 0", link.command(C_SET_USB, b"\x00"), 0)
        except (OSError, RuntimeError) as exc:
            print(f"SET_USB 0 failed: {exc}", file=sys.stderr)
            ok = False
        link.close()

    if not ok:
        sys.exit(1)


if __name__ == "__main__":
    try:
        main()
    except (OSError, RuntimeError) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        sys.exit(1)
