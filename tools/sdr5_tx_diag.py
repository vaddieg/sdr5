#!/usr/bin/env python3
"""Paced I/Q diagnostics: where does a positive-frequency tone land (Q sign), and how
does word amplitude map to received level (the DAC runs at full scale, so the word
value is the power control).

Board B emits at 2500 MHz (quiet band), Board A receives at 2502 MHz / 10 MHz span. On/off is
scheduled inside one long capture so quiet and keyed windows are attributed by
arrival time. A tone at +khz showing at -2+khz MHz means positive frequencies stay
above centre; showing at -2-khz means the TX path negates Q.
"""
import serial, time, zlib, statistics

TX_PORT, RX_PORT = "/dev/cu.usbmodem11201", "/dev/cu.usbmodem11101"
SET_FREQ, ACQUIRE, TXIQ = 0x01, 0x06, 0x0C
TX_MHZ, RX_MHZ, SPAN_MHZ, SPAN_IDX, GAIN, NBINS = 2500, 2502, 10, 1, 50, 320
FRAMES = 1024


def cmd(s, cid, args=b""):
    body = bytes([cid, len(args)]) + args
    try:
        s.write(b"S5C1" + body + (zlib.crc32(body) & 0xFFFFFFFF).to_bytes(4, "little"))
        s.flush(); return True
    except Exception:
        return False


def open_port(p):
    s = serial.Serial(p, 115200, timeout=0.2)
    s.dtr = False; s.rts = True; time.sleep(0.1); s.rts = False
    time.sleep(1.2); s.reset_input_buffer()
    return s


def drain(s, secs=2.0):
    t0 = time.time()
    while time.time() - t0 < secs: s.read(4096)


def variant(tx, rx, label, args_on):
    cmd(tx, TXIQ, bytes([0])); time.sleep(1.0); drain(rx)
    cmd(rx, ACQUIRE, bytes([FRAMES & 0xFF, FRAMES >> 8]) + RX_MHZ.to_bytes(4, "little")
          + bytes([SPAN_IDX, GAIN]))
    frames = []; buf = bytearray(); t_first = None; t0 = time.time()
    sched = [(5.0, True), (24.0, False)]; pi = 0
    while time.time() - t0 < 60 and len(frames) < FRAMES:
        d = rx.read(4096); now = time.time()
        if t_first and pi < len(sched) and now - t_first >= sched[pi][0]:
            cmd(tx, TXIQ, bytes([1] + args_on) if sched[pi][1] else bytes([0]))
            pi += 1
        if not d: continue
        buf += d
        i = 0
        while True:
            i = buf.find(b"S5D1", i)
            if i < 0:
                if len(buf) > 60000: buf = buf[-200:]
                break
            if len(buf) < i + 14: break
            nb = int.from_bytes(buf[i + 12:i + 14], "little"); total = 14 + 2 * nb + 4
            if len(buf) < i + total: break
            seg = bytes(buf[i:i + total])
            ok = zlib.crc32(seg[:total - 4]) & 0xFFFFFFFF == int.from_bytes(seg[total - 4:], "little")
            if ok:
                f = int.from_bytes(seg[4:8], "little"); sp = int.from_bytes(seg[8:12], "little")
                if f == RX_MHZ * 1000 and sp == SPAN_MHZ * 1000 and nb == NBINS:
                    t_first = t_first or now
                    frames.append((now - t_first, [int.from_bytes(seg[14 + 2 * k:16 + 2 * k], "little", signed=True)
                                                   for k in range(nb)]))
                buf = buf[i + total:]; i = 0
            else:
                i += 4
    cmd(tx, TXIQ, bytes([0]))
    step = SPAN_MHZ * 1e6 / NBINS
    def win(a, b):
        sel = [f for (t, f) in frames if a <= t < b]
        if len(sel) < 10: return None
        return [sum(f[k] for f in sel) / len(sel) for k in range(NBINS)], len(sel)
    print(f"--- {label}: {len(frames)} frames over {frames[-1][0]:.1f} s")
    for name, a, b in (("quiet ", 1.0, 4.5), ("keyed ", 9.0, 22.0)):
        r = win(a, b)
        if not r: print(f"    {name}: too few frames"); continue
        avg, cnt = r
        med = statistics.median(avg)
        top = sorted(range(NBINS), key=lambda k: -avg[k])[:4]
        print(f"    {name} ({cnt} fr) floor {med:+6.1f} dB | " +
              " | ".join(f"{(k - NBINS//2)*step/1e6:+6.3f}MHz {avg[k]:+6.1f}" for k in top))


TX_PORT, RX_PORT = "/dev/cu.usbmodem11201", "/dev/cu.usbmodem11101"
tx = open_port(TX_PORT); rx = open_port(RX_PORT)
cmd(tx, SET_FREQ, TX_MHZ.to_bytes(4, "little")); time.sleep(2.0)
VARIANTS = [
    ("tone 500 kHz amp 60",  [1, 500 & 0xFF, 500 >> 8, 60, 0]),
    ("tone 500 kHz amp 15",  [1, 500 & 0xFF, 500 >> 8, 15, 0]),
    ("tone 500 kHz amp 4",   [1, 500 & 0xFF, 500 >> 8, 4, 0]),
    ("tone 500 kHz amp 1",   [1, 500 & 0xFF, 500 >> 8, 1, 0]),
    ("tone 1200 kHz amp 60", [1, 1200 & 0xFF, 1200 >> 8, 60, 0]),
    ("comb default",         [0, 0, 0, 0, 0]),
]
for label, args in VARIANTS:
    variant(tx, rx, label, args)
tx.close(); rx.close()
