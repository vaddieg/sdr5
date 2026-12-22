#!/usr/bin/env python3
"""Serial test tool for the sdr5 Wi-Fi SSID scan feature.

Sends the SCAN command (S5C1 cmd 0x08) to the device, waits for the S5S1
result frame, and prints the nearby networks as a table (SSID, channel,
frequency, signal, encryption).

Usage:
    python tools/sdr5_scan.py [PORT] [options]

    PORT                 serial port (default: first /dev/cu.usbmodem*)
    --span MHZ           also show which networks fall within a span centred at
                         --freq (default off)
    --freq MHZ           centre frequency for the --span filter
    --timeout SECONDS    how long to wait for the scan result (default 20)
    --verbose            print the raw S5S1 frame (hex) too
"""
from __future__ import annotations

import glob
import sys
import time
import zlib

try:
    import serial
except ImportError:
    sys.exit("pyserial is required:  pip install pyserial")


def default_port() -> str:
    ports = sorted(glob.glob("/dev/cu.usbmodem*"))
    if not ports:
        sys.exit("no /dev/cu.usbmodem* found (is the device connected?)")
    return ports[0]


def channel_freq(ch: int) -> float:
    if 1 <= ch <= 13:
        return 2407 + 5 * ch
    if ch == 14:
        return 2484.0
    if 36 <= ch <= 165:
        return 5000 + 5 * ch
    return 0.0


def auth_str(auth: int) -> str:
    return {0: "OPEN", 1: "WEP", 2: "WPA", 3: "WPA2", 4: "WPA/WPA2",
            5: "WPA2-ENT", 6: "WPA3", 7: "WPA2/WPA3", 8: "WAPI", 9: "OWE",
            10: "WPA3-192", 13: "DPP", 14: "WPA3-ENT", 15: "WPA2/3-ENT",
            16: "WPA-ENT"}.get(auth, "-")


def send_scan(ser: "serial.Serial") -> None:
    body = bytes([0x08, 0x00])  # cmd=SCAN, arglen=0
    ser.reset_input_buffer()
    ser.write(b"S5C1" + body + (zlib.crc32(body) & 0xFFFFFFFF).to_bytes(4, "little"))
    ser.flush()


def wait_ack(ser: "serial.Serial", timeout: float = 3.0) -> int | None:
    buf = bytearray()
    deadline = time.time() + timeout
    while time.time() < deadline:
        d = ser.read(512)
        if d:
            buf += d
        i = buf.find(b"S5A1")
        if i != -1 and i + 10 <= len(buf):
            seg = bytes(buf[i:i + 10])
            if seg[4] == 0x08 and (zlib.crc32(seg[4:6]) & 0xFFFFFFFF) == int.from_bytes(seg[6:10], "little"):
                return seg[5]
            del buf[i:i + 4]
        time.sleep(0.01)
    return None


def read_scan_frame(ser: "serial.Serial", timeout: float) -> tuple[int, list[dict]] | None:
    buf = bytearray()
    deadline = time.time() + timeout
    while time.time() < deadline:
        d = ser.read(8192)
        if d:
            buf += d
        i = buf.find(b"S5S1")
        if i == -1:
            time.sleep(0.01)
            continue
        if i > 0:
            del buf[:i]
        if len(buf) < 6:
            time.sleep(0.01)
            continue
        status = buf[4]
        count = buf[5]
        o = 6
        aps: list[dict] = []
        complete = True
        for _ in range(count):
            if o >= len(buf):
                complete = False
                break
            sl = buf[o]
            o += 1
            if o + sl + 3 > len(buf):
                complete = False
                break
            ssid = bytes(buf[o:o + sl]).decode("utf-8", "replace")
            o += sl
            ch = buf[o]
            rssi = buf[o + 1]
            if rssi >= 128:
                rssi -= 256
            auth = buf[o + 2]
            o += 3
            aps.append({"ssid": ssid, "channel": ch, "freq": channel_freq(ch),
                        "rssi": rssi, "auth": auth, "auth_str": auth_str(auth)})
        if not complete:
            if len(buf) > 4000:
                del buf[:]
            time.sleep(0.01)
            continue
        total = o + 4
        if len(buf) < total:
            time.sleep(0.01)
            continue
        crc = int.from_bytes(buf[total - 4:total], "little")
        if (zlib.crc32(bytes(buf[:total - 4])) & 0xFFFFFFFF) != crc:
            print("S5S1 CRC mismatch — ignoring frame", file=sys.stderr)
            del buf[:]
            continue
        return status, aps
    return None


def main() -> None:
    args = sys.argv[1:]
    verbose = "--verbose" in args
    timeout = 20.0
    if "--timeout" in args:
        i = args.index("--timeout")
        timeout = float(args[i + 1])
        del args[i:i + 2]
    span = freq = None
    if "--span" in args:
        i = args.index("--span")
        span = float(args[i + 1])
        del args[i:i + 2]
    if "--freq" in args:
        i = args.index("--freq")
        freq = float(args[i + 1])
        del args[i:i + 2]
    port = args[0] if args else default_port()

    ser = serial.Serial(port, 115200, timeout=0.05)
    print(f"port: {port}")
    print("sending SCAN ...")
    send_scan(ser)
    ack = wait_ack(ser)
    print(f"ack: {'ok' if ack == 0 else ('busy/err' if ack in (1, 2) else 'none')}")
    if ack not in (0,):
        # still try to read a frame in case the ack and frame crossed
        pass

    print("waiting for scan result ...")
    res = read_scan_frame(ser, timeout)
    ser.close()

    if res is None:
        print("no S5S1 frame received (timeout)", file=sys.stderr)
        sys.exit(1)
    status, aps = res
    print(f"\nstatus={status}  networks={len(aps)}\n")
    if not aps:
        print("(no networks found in range)")
        return

    header = f"{'SSID':<22} {'CH':>4} {'MHz':>6} {'RSSI':>5}  {'ENCRYPTION':<12}"
    print(header)
    print("-" * len(header))
    for a in aps:
        name = a["ssid"] if a["ssid"] else "(hidden)"
        name = (name[:21] + "…") if len(name) > 22 else name.ljust(22)
        inspan = ""
        if span is not None and freq is not None and a["freq"]:
            if abs(a["freq"] - freq) <= span / 2.0:
                inspan = "  <== in span"
        print(f"{name:<22} {a['channel']:>4} {a['freq']:>6.0f} {a['rssi']:>5}  {a['auth_str']:<12}{inspan}")


if __name__ == "__main__":
    main()
