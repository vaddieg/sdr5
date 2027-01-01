#!/usr/bin/env python3
"""sdr5 Phase 1 stream checker.

Reads the sdr5 spectrum stream from the XIAO-ESP32-C5 over its USB Serial/JTAG
port and prints/optionally saves frames. Also serves as the reference for the
Phase 2 desktop app's parser.

    pip install pyserial
    python3 tools/sdr5_sniff.py /dev/cu.usbmodem*          # live readout
    python3 tools/sdr5_sniff.py PORT -o capture.json        # save N frames

Frame layout (little-endian):
    'S5D1' | freq_khz u32 | span_khz u32 | n u16 | n * i16 dBFS | crc32 u32
crc32 = zlib.crc32 over everything before it.
"""
import argparse
import json
import sys
import time
import zlib


def parse(buf: bytes):
    """Return (freq_khz, span_khz, [db...]) for one frame at buf[0:], else None.
    Consumes nothing: caller advances by the frame length returned."""
    if len(buf) < 14:
        return None
    if buf[0:4] != b"S5D1":
        return None
    freq = int.from_bytes(buf[4:8], "little")
    span = int.from_bytes(buf[8:12], "little")
    n = int.from_bytes(buf[12:14], "little")
    total = 14 + 2 * n + 4
    if len(buf) < total or n == 0 or n > 1024:
        return None
    payload = buf[: total - 4]
    crc = int.from_bytes(buf[total - 4: total], "little")
    if zlib.crc32(payload) & 0xFFFFFFFF != crc:
        return None
    dbs = [int.from_bytes(buf[14 + 2 * i: 16 + 2 * i], "little", signed=True) for i in range(n)]
    return freq, span, dbs, total


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("port", help="serial port, e.g. /dev/cu.usbmodem1101 or COM5")
    ap.add_argument("--baud", type=int, default=115200, help="ignored by USB-JTAG, default 115200")
    ap.add_argument("-o", "--save", help="save the first N frames to a JSON file")
    ap.add_argument("-n", type=int, default=30, help="frames to save with -o (default 30)")
    args = ap.parse_args()

    try:
        import serial
    except ImportError:
        sys.exit("pyserial is required: pip install pyserial")

    ser = serial.Serial(args.port, args.baud, timeout=1)
    print(f"reading {args.port} ... (re-plug the board if it was in boot mode)")

    buf = b""
    frames = []
    t0 = time.time()
    while True:
        chunk = ser.read(4096)
        if chunk:
            buf += chunk
            # Drop runaway buffers (resync on magic).
            if len(buf) > 64 * 1024:
                i = buf.find(b"S5D1", 4)
                buf = buf[i:] if i >= 0 else b""
            while True:
                r = parse(buf)
                if not r:
                    # look for next candidate header
                    i = buf.find(b"S5D1", 1) if buf.startswith(b"S5D1") else buf.find(b"S5D1")
                    buf = buf[i:] if i >= 0 else b""
                    break
                freq_khz, span_khz, dbs, size = r
                buf = buf[size:]
                freq_mhz = freq_khz / 1000.0
                span_mhz = span_khz / 1000.0
                pk = max(dbs)
                pk_x = dbs.index(pk)
                pk_f_mhz = freq_mhz - span_mhz / 2 + span_mhz * pk_x / len(dbs)
                age = time.time() - t0
                print(f"\r{freq_mhz:8.3f} MHz  span {span_mhz:5.1f} MHz  "
                      f"peak {pk:5d} dBFS @ {pk_f_mhz:8.3f} MHz  "
                      f"floor ~{sorted(dbs)[len(dbs)//4]:4d}   {len(frames)} frames   ", end="")
                if args.save and len(frames) < args.n:
                    frames.append({"freq_khz": freq_khz, "span_khz": span_khz, "db": dbs, "t": age})
                    if len(frames) == args.n:
                        with open(args.save, "w") as f:
                            json.dump(frames, f)
                        print(f"\nsaved {len(frames)} frames -> {args.save}")
                        if not args.save:
                            break
        else:
            time.sleep(0.01)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\ndone")
