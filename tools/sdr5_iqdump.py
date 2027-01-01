#!/usr/bin/env python3
"""Capture raw RX IQ from Board A without resetting the USB serial port.

Usage: sdr5_iqdump.py PORT FREQ_MHZ [N_MS] [OUT.iq] [LPF] [GAIN] [BW]
       [--rate 80|40|20|10] [--timeout SECONDS] [--wire]

The optional BW is a signed analog bandwidth in MHz.  Omitting it preserves the
firmware's wide-BW default.  The S5IQ count is int16 I/Q values (two per complex
sample), so the output contains 2*nvals payload bytes.  The S5IQ header carries
centre frequency in MHz and rate in Hz.  Only SET_USB and IQDUMP commands are
sent; this utility has no transmitter access.
"""
import argparse
import os
import select
import sys
import time
import zlib
from pathlib import Path


class ProtocolError(RuntimeError):
    pass


class IQSession:
    """Incremental S5IQ/S5ID/S5IE parser with CRC and frame-boundary checks."""

    def __init__(self):
        self.buf = bytearray()
        self.pos = 0
        self.header = None
        self.iq = bytearray()
        self.frames = 0
        self.end = False

    @staticmethod
    def _crc_ok(frame, crc_at, start=0):
        return (zlib.crc32(frame[start:crc_at]) & 0xFFFFFFFF) == int.from_bytes(
            frame[crc_at:crc_at + 4], "little")

    def feed(self, data):
        self.buf.extend(data)
        if not self.end:
            self._process()

    def _process(self):
        while not self.end:
            if self.header is None:
                i = self.buf.find(b"S5IQ", self.pos)
                if i < 0:
                    if len(self.buf) > 3:
                        del self.buf[:-3]
                        self.pos = 0
                    return
                if len(self.buf) < i + 20:
                    return
                frame = bytes(self.buf[i:i + 20])
                if not self._crc_ok(frame, 16, 4):
                    self.pos = i + 4
                    continue
                nvals = int.from_bytes(frame[12:16], "little")
                if nvals <= 0 or nvals & 1:
                    raise ProtocolError("invalid S5IQ int16-value count: %d" % nvals)
                self.header = {
                    "freq_mhz": int.from_bytes(frame[4:8], "little"),
                    "rate_hz": int.from_bytes(frame[8:12], "little"),
                    "nvals": nvals,
                }
                self.pos = i + 20

            # Search only between validated frames.  IQ payload can contain the
            # ASCII bytes S5IE, so never treat that as an end marker blindly.
            i_id = self.buf.find(b"S5ID", self.pos)
            i_end = self.buf.find(b"S5IE", self.pos)
            if i_end >= 0 and (i_id < 0 or i_end < i_id):
                if len(self.buf) < i_end + 8:
                    return
                frame = bytes(self.buf[i_end:i_end + 8])
                if not self._crc_ok(frame, 4, 4):
                    self.pos = i_end + 4
                    continue
                self.end = True
                self.pos = i_end + 8
                return
            if i_id < 0:
                if len(self.buf) > 3:
                    del self.buf[:-3]
                    self.pos = 0
                return
            if len(self.buf) < i_id + 6:
                return
            ln = int.from_bytes(self.buf[i_id + 4:i_id + 6], "little")
            if ln == 0 or ln & 1 or ln > 4096:
                self.pos = i_id + 4
                continue
            total = 10 + 2 * ln
            if len(self.buf) < i_id + total:
                return
            frame = bytes(self.buf[i_id:i_id + total])
            if not self._crc_ok(frame, total - 4, 4):
                self.pos = i_id + 4
                continue
            self.iq.extend(frame[6:-4])
            self.frames += 1
            self.pos = i_id + total
            if self.pos > 65536:
                del self.buf[:self.pos]
                self.pos = 0


def _command(fd, cid, args):
    body = bytes([cid, len(args)]) + args
    frame = b"S5C1" + body + (zlib.crc32(body) & 0xFFFFFFFF).to_bytes(4, "little")
    while frame:
        n = os.write(fd, frame)
        frame = frame[n:]


def _drain(fd):
    while select.select([fd], [], [], 0)[0]:
        try:
            if not os.read(fd, 65536):
                return
        except OSError:
            return


def _wait_ack(fd, cid, timeout=4.0):
    buf = bytearray()
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        ready, _, _ = select.select([fd], [], [], max(0, end - time.monotonic()))
        if not ready:
            break
        data = os.read(fd, 65536)
        if not data:
            raise ProtocolError("USB EOF while waiting for ACK")
        buf.extend(data)
        while True:
            i = buf.find(b"S5A1")
            if i < 0 or len(buf) < i + 10:
                break
            seg = bytes(buf[i:i + 10])
            if ((zlib.crc32(seg[4:6]) & 0xFFFFFFFF) ==
                    int.from_bytes(seg[6:10], "little")):
                del buf[i:i + 10]
                if seg[4] == cid:
                    return seg[5]
            else:
                del buf[i:i + 4]
    return None


def _int(value):
    return int(value, 0)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("port")
    ap.add_argument("freq_mhz", type=_int)
    ap.add_argument("n_ms", nargs="?", default=150, type=_int)
    ap.add_argument("out", nargs="?")
    ap.add_argument("lpf", nargs="?", default=8, type=_int)
    ap.add_argument("gain", nargs="?", default=40, type=_int)
    ap.add_argument("bw", nargs="?", default=None, type=_int)
    ap.add_argument("--rate", type=_int, choices=(80, 40, 20, 10), default=10,
                    help="receiver sample rate in MS/s (default: 10)")
    ap.add_argument("--timeout", type=float, default=180.0)
    ap.add_argument("--wire", action="store_true", help="save the raw USB wire log")
    args = ap.parse_args()
    out = args.out or "iq_%d.iq" % args.freq_mhz
    if not (400 <= args.freq_mhz <= 7125):
        ap.error("IQDUMP frequency must be 400..7125 MHz (u32 MHz wire field)")
    if not (1 <= args.n_ms <= 400 and args.timeout > 0):
        ap.error("N_MS must be 1..400 and timeout positive")
    if args.lpf not in (-1, 0, 4, 8, 12):
        ap.error("LPF must be -1 (auto), 0, 4, 8, or 12")
    if not 0 <= args.gain <= 255:
        ap.error("GAIN must be 0..255 (255=AGC)")
    if args.bw is not None and not -128 <= args.bw <= 127:
        ap.error("BW must fit signed int8")

    fd = os.open(args.port, os.O_RDWR | os.O_NOCTTY)
    parser = IQSession()
    wire = None
    saved = False
    cleanup_ok = True
    try:
        if args.wire:
            wire = open(out + ".wire", "wb")
        _drain(fd)
        _command(fd, 0x07, bytes([1]))  # SET_USB 1: stop live DSP
        ack = _wait_ack(fd, 0x07)
        if ack != 0:
            raise ProtocolError("SET_USB 1 ACK missing/failed: %r" % ack)
        _drain(fd)
        iq_args = (args.freq_mhz.to_bytes(4, "little") +
                   args.n_ms.to_bytes(2, "little") +
                   bytes([(args.lpf + 1) & 0xFF, args.gain]))
        # Preserve the original optional-BW command layout.  When a non-default
        # rate is requested, append the rate after BW (wide=0 if BW was omitted).
        if args.bw is not None or args.rate != 10:
            bw_arg = args.bw if args.bw is not None else 0
            rate_code = {80: 0, 40: 1, 20: 2, 10: 3}[args.rate]
            iq_args += bytes([bw_arg & 0xFF, rate_code])
        print("IQDUMP %d MHz, %d ms, LPF %d, gain %d, BW %s, rate %d MS/s" %
              (args.freq_mhz, args.n_ms, args.lpf, args.gain,
               "default" if args.bw is None else args.bw, args.rate), flush=True)
        _command(fd, 0x0A, iq_args)
        deadline = time.monotonic() + args.timeout
        while not parser.end and time.monotonic() < deadline:
            left = max(0, deadline - time.monotonic())
            ready, _, _ = select.select([fd], [], [], min(1.0, left))
            if not ready:
                continue
            data = os.read(fd, 65536)
            if not data:
                raise ProtocolError("USB EOF before S5IE")
            if wire:
                wire.write(data)
                wire.flush()
            parser.feed(data)
        if not parser.end:
            raise ProtocolError("timeout after %d frames, %d payload bytes" %
                                (parser.frames, len(parser.iq)))
        if parser.header is None:
            raise ProtocolError("no valid S5IQ header")
        expected = 2 * parser.header["nvals"]
        if len(parser.iq) < expected:
            raise ProtocolError("incomplete IQ payload: %d/%d bytes" %
                                (len(parser.iq), expected))
        payload = bytes(parser.iq[:expected])
        Path(out).write_bytes(payload)
        saved = True
        h = parser.header
        print("saved %s: %d complex samples (%d int16 values), %d valid frames, "
              "freq=%.3f MHz, rate=%g Msps" %
              (out, len(payload) // 4, h["nvals"], parser.frames,
               h["freq_mhz"], h["rate_hz"] / 1e6), flush=True)
    finally:
        try:
            _drain(fd)
            _command(fd, 0x07, bytes([0]))  # SET_USB 0: restore normal UI
            ack = _wait_ack(fd, 0x07)
            print("SET_USB 0 ACK:", ack, flush=True)
            if ack != 0:
                cleanup_ok = False
        except Exception as exc:
            cleanup_ok = False
            print("SET_USB 0 failed:", exc, file=sys.stderr, flush=True)
        if wire:
            wire.close()
        os.close(fd)
    if not saved or not cleanup_ok:
        raise SystemExit(1)


if __name__ == "__main__":
    try:
        main()
    except (OSError, ProtocolError, ValueError) as exc:
        print("ERROR: %s" % exc, file=sys.stderr)
        raise SystemExit(1)
