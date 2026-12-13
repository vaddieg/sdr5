#!/usr/bin/env python3
"""Capture raw IQ from the device to a .iq file (int16 interleaved I,Q).

Usage: sdr5_iqdump.py PORT FREQ_MHZ [N_MS] [OUT.iq]
"""
import sys, time, zlib, serial

def cmd(s, cid, args=b""):
    body = bytes([cid, len(args)]) + args
    s.write(b"S5C1" + body + (zlib.crc32(body) & 0xFFFFFFFF).to_bytes(4, "little"))
    s.flush()

def main():
    port = sys.argv[1]
    freq_mhz = int(sys.argv[2])
    n_ms = int(sys.argv[3]) if len(sys.argv) > 3 else 150
    out = sys.argv[4] if len(sys.argv) > 4 else f"iq_{freq_mhz}.iq"
    # optional: lpf (byte6), gain (byte7). defaults lpf=8, gain=40.
    lpf = int(sys.argv[5]) if len(sys.argv) > 5 else 8
    gain = int(sys.argv[6]) if len(sys.argv) > 6 else 40

    s = serial.Serial(port, 115200, timeout=0.2)
    s.dtr = False; s.rts = True; time.sleep(0.1); s.rts = False
    time.sleep(1.5); s.reset_input_buffer()
    cmd(s, 0x0A, freq_mhz.to_bytes(4, "little") + n_ms.to_bytes(2, "little")
        + bytes([(lpf+1) & 0xff, gain & 0xff]))

    # Just accumulate bytes fast (drain the host side), parse afterwards.
    data = bytearray()
    hdr = None
    t0 = time.time()
    done = False
    while time.time() - t0 < 120:
        d = s.read(65536)
        if d:
            data += d
            if data.count(b"S5ID") > 0 and b"S5IE" in data:
                done = True
                break
        if hdr is not None and b"S5IE" in data:
            break
    s.close()

    # Parse: find header, then all S5ID frames.
    i = data.find(b"S5IQ")
    if i < 0:
        print("ERROR: no S5IQ header"); sys.exit(1)
    freq_hz = int.from_bytes(data[i+4:i+8], "little")
    rate_hz = int.from_bytes(data[i+8:i+12], "little")
    n = int.from_bytes(data[i+12:i+16], "little")

    iq = bytearray()
    j = i + 16  # skip magic+12 payload; there's a 4-byte crc after
    # actually header = magic(4) + payload(12) + crc(4) = 20 bytes
    j = i + 20
    while len(iq) < 2 * n:
        k = data.find(b"S5ID", j)
        if k < 0:
            break
        if k + 10 + 2 > len(data):
            break
        ln = int.from_bytes(data[k+4:k+6], "little")
        payload = bytes(data[k+4:k+6+ln*2])
        crc = int.from_bytes(data[k+6+ln*2:k+10+ln*2], "little")
        j = k + 10 + ln*2
        if (zlib.crc32(payload) & 0xFFFFFFFF) == crc:
            iq += data[k+6:k+6+ln*2]
        else:
            print(f"crc mismatch at frame, got {len(iq)//2} samples")

    iq = bytes(iq[:2*n])
    with open(out, "wb") as f:
        f.write(iq)
    print(f"saved {out}: {len(iq)//2}/{n} samples, freq={freq_hz//1000} MHz, rate={rate_hz/1e6} Msps, {len(iq)} bytes")

if __name__ == "__main__":
    main()
