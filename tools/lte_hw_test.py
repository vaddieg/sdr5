#!/usr/bin/env python3
"""Step-3 hardware validation (reconnect-safe): Board B emits the LTE sync burst
(PCI 210) at 2500 MHz, Board A must decode it with its own on-device detector and
report an S5CE frame.

The C5 USB port disappears now and then ("Device not configured"), so both sides
reconnect: the TX board re-keys after a reconnect (a reboot stops the emitter), and
the RX board re-issues the probe if it rebooted before answering.
"""
import glob, serial, time, zlib

TX_WANT, RX_WANT = "/dev/cu.usbmodem11201", "/dev/cu.usbmodem11101"
SET_FREQ, CELLULAR, TXIQ = 0x01, 0x09, 0x0C
MHZ, GAIN = 2500, 60


def cmd(s, cid, args=b""):
    body = bytes([cid, len(args)]) + args
    try:
        s.write(b"S5C1" + body + (zlib.crc32(body) & 0xFFFFFFFF).to_bytes(4, "little"))
        s.flush(); return True
    except Exception:
        return False


def open_exact(p, other):
    """Open the wanted port; if it vanished, take any other C5 port (renumbered)."""
    for _ in range(60):
        if glob.glob(p):
            s = serial.Serial(p, 115200, timeout=0.2)
            s.dtr = False; s.rts = True; time.sleep(0.1); s.rts = False
            time.sleep(2.0); s.reset_input_buffer()
            return s
        alt = [x for x in glob.glob("/dev/cu.usbmodem*") if x != other]
        if alt:
            s = serial.Serial(alt[0], 115200, timeout=0.2)
            s.dtr = False; s.rts = True; time.sleep(0.1); s.rts = False
            time.sleep(2.0); s.reset_input_buffer()
            print(f"   (using {alt[0]} instead)")
            return s
        time.sleep(1.0)
    return None


def open_with(p, other):
    return open_exact(p, other)


def parse_cell(buf):
    out = []
    i = 0
    while True:
        i = buf.find(b"S5CE", i)
        if i < 0:
            break
        if len(buf) < i + 25:
            break
        seg = bytes(buf[i:i + 25])
        if zlib.crc32(seg[:21]) & 0xFFFFFFFF != int.from_bytes(seg[21:], "little"):
            i += 4; continue
        out.append(dict(status=seg[4], freq=int.from_bytes(seg[5:9], "little"),
                        pci=int.from_bytes(seg[9:11], "little", signed=True),
                        nid1=int.from_bytes(seg[11:13], "little", signed=True),
                        nid2=int.from_bytes(seg[13:15], "little", signed=True),
                        flags=seg[15], bw=seg[16]))
        buf = buf[i + 25:]; i = 0
    return out


def key_tx(tx):
    cmd(tx, SET_FREQ, MHZ.to_bytes(4, "little")); time.sleep(2.0)
    return cmd(tx, TXIQ, bytes([1, 3]))


tx = open_exact(TX_WANT, RX_WANT)
print("TX keyed:", key_tx(tx))
rx = open_exact(RX_WANT, TX_WANT)
print("probe sent:", cmd(rx, CELLULAR, bytes([1, MHZ & 0xFF, MHZ >> 8, GAIN])))
buf = bytearray(); results = []; t0 = time.time(); probe_sent = time.time()
while time.time() - t0 < 240 and not results:
    try:
        d = rx.read(4096)
    except Exception:
        print("   RX port lost, reconnecting...")
        try: rx.close()
        except Exception: pass
        rx = open_exact(RX_WANT, TX_WANT)
        if rx:
            print("   probe re-sent:", cmd(rx, CELLULAR, bytes([1, MHZ & 0xFF, MHZ >> 8, GAIN])))
        continue
    if d:
        buf += d
        results += parse_cell(buf)
        if len(buf) > 8000: buf = buf[-200:]
        txt = bytes(b for b in d if 32 <= b < 127 or b == 10).decode("ascii", "replace")
        for line in txt.splitlines():
            if "pss" in line or "cell" in line:
                print("   log:", line.strip())
    # keep the emitter keyed: a TX reboot would silently stop it
    if time.time() - probe_sent > 20:
        if not cmd(tx, TXIQ, bytes([1, 3])):
            print("   TX port lost, reconnecting...")
            try: tx.close()
            except Exception: pass
            tx = open_exact(TX_WANT, RX_WANT)
            if tx: key_tx(tx)
        probe_sent = time.time()

for r in results:
    print(f"S5CE: status={r['status']} freq={r['freq']} MHz pci={r['pci']} nid1={r['nid1']} "
          f"nid2={r['nid2']} flags=0x{r['flags']:02x} (pss {r['flags'] & 1}, sss {(r['flags'] >> 1) & 1})")
if not results:
    print("no S5CE frame arrived")
print("expected: pci=210 nid1=70 nid2=0 flags=0x03")
cmd(tx, TXIQ, bytes([0]))
try: tx.close(); rx.close()
except Exception: pass
