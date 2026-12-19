#!/usr/bin/env python3
"""Step-3 hardware validation: Board B emits the LTE sync burst (PCI 210) at
2500 MHz; Board A decodes it on-device and answers with an S5CE frame.

Usage: lte_hw_test.py [rxPort] [txPort] [gain] [--reset-b]

Two boards, two I/O methods, because they misbehave differently:

* Board A (receiver) is opened with a plain file descriptor (`O_RDWR | O_NOCTTY`) and
  never reset by this script. Opening it with pyserial asserts DTR/RTS, which the C5
  USB Serial/JTAG turns into a reset (`rst:0x15 USB_UART_HPSYS`), and Board A has been
  seen rebooting several times before reaching the scan state (endless boot loop on
  another host). A reset mid-search cuts the capture apart: the search then reports a
  huge PSS peak over a tiny mean but periodic=0, i.e. a meaningless result.
* Board B (transmitter) is keyed through a descriptor too, but it is ALWAYS reset with
  a handshake pulse when the run ends (and also when it stops answering). A descriptor
  close does not reset the C5 and the paced emitter keeps running as long as its task
  lives, so without this pulse the board is left transmitting after the script exits -
  which happened twice here. Silence is then verified on Board A, not assumed.

Frame parsing accepts interleaved console text on both ports.
"""
import os, select, serial, sys, time, zlib

RX_PORT = sys.argv[1] if len(sys.argv) > 1 else "/dev/cu.usbmodem1101"
TX_PORT = sys.argv[2] if len(sys.argv) > 2 else "/dev/cu.usbmodem1201"
GAIN = int(sys.argv[3]) if len(sys.argv) > 3 and sys.argv[3].isdigit() else 80
RESET_B = "--reset-b" in sys.argv

SET_FREQ, ACQUIRE, CELLULAR, TXIQ = 0x01, 0x06, 0x09, 0x0C
# 2515 MHz, not 2500: 2500 MHz carries strong external energy (measured -28 dBFS at the
# receiver's centre bin while nothing was keyed), which masks the test signal.
MHZ = 2515


class Raw:
    """Descriptor-level serial: no termios ioctls, therefore no reset pulse."""

    def __init__(self, port):
        self.fd = os.open(port, os.O_RDWR | os.O_NOCTTY)
        self.buf = b""
        self.rebooted = False
        self.drain()

    def cmd(self, cid, args=b""):
        body = bytes([cid, len(args)]) + args
        os.write(self.fd, b"S5C1" + body + (zlib.crc32(body) & 0xFFFFFFFF).to_bytes(4, "little"))

    def poll(self, secs=0.0):
        """Read whatever arrived, keep binary frames intact, collect console lines."""
        lines = []
        end = time.time() + secs
        while True:
            left = max(0.0, end - time.time())
            if left <= 0:
                return lines
            r, _, _ = select.select([self.fd], [], [], left)
            if r:
                try:
                    self.buf += os.read(self.fd, 8192)
                except OSError:
                    return lines
            else:
                return lines

    def drain(self):
        return self.poll(0.0) + self._flush()

    def _flush(self):
        lines = []
        while True:
            r, _, _ = select.select([self.fd], [], [], 0.0)
            if not r:
                break
            try:
                self.buf += os.read(self.fd, 8192)
            except OSError:
                break
        return lines

    def take_text(self):
        """Pull printable console text out of the buffer (binary frames stay inside)."""
        out = []
        i = 0
        keep = b""
        for chunk in self.buf.split(b"\n"):
            tag = chunk[:4]
            if tag in (b"S5D1", b"S5CE", b"S5S1", b"S5A1", b"S5IQ", b"S5ID", b"S5IE"):
                keep += chunk + b"\n"
                continue
            txt = bytes(b for b in chunk if 32 <= b < 127).decode("ascii", "replace").strip()
            if txt:
                out.append(txt)
                if "ESP-ROM" in txt or "boot:" in txt:
                    self.rebooted = True
        self.buf = keep
        return out


def acks(raw, cid):
    """Find an ACK (S5A1 | cmd | status | crc32 over those 2 bytes) for `cid`."""
    i = 0
    while True:
        i = raw.buf.find(b"S5A1", i)
        if i < 0:
            return None
        if len(raw.buf) < i + 10:
            return None
        seg = raw.buf[i:i + 10]
        if zlib.crc32(seg[4:6]) & 0xFFFFFFFF == int.from_bytes(seg[6:10], "little"):
            if seg[4] == cid:
                raw.buf = raw.buf[i + 10:]
                return seg[5]
        i += 4


def wait_ack(raw, cid, secs=3.0):
    end = time.time() + secs
    while time.time() < end:
        raw.poll(0.3)
        st = acks(raw, cid)
        if st is not None:
            return st
    return None


def parse_cell(raw):
    out = []
    i = 0
    while True:
        i = raw.buf.find(b"S5CE", i)
        if i < 0 or len(raw.buf) < i + 25:
            return out
        seg = raw.buf[i:i + 25]
        if zlib.crc32(seg[:21]) & 0xFFFFFFFF != int.from_bytes(seg[21:], "little"):
            i += 4; continue
        out.append(dict(status=seg[4], freq=int.from_bytes(seg[5:9], "little"),
                        pci=int.from_bytes(seg[9:11], "little", signed=True),
                        nid1=int.from_bytes(seg[11:13], "little", signed=True),
                        nid2=int.from_bytes(seg[13:15], "little", signed=True),
                        flags=seg[15], bw=seg[16],
                        mcc=int.from_bytes(seg[17:19], "little", signed=True),
                        mnc=int.from_bytes(seg[19:21], "little", signed=True)))
        raw.buf = raw.buf[i + 25:]; i = 0


def reset_tx(port):
    """Explicit reset for the TX board (handshake pulse) - used only for B.

    A descriptor close never resets the C5, and the paced emitter keeps running for
    as long as its task lives. So the script must ALWAYS finish a TX board with this
    pulse (or the board is left transmitting after the script exits - which is what
    happened twice: Board B stayed keyed in TX after the run ended."""
    s = serial.Serial(port, 115200)
    s.dtr = False; s.rts = True; time.sleep(0.1); s.rts = False
    s.close(); time.sleep(2.5)


def quiet_check(rx, secs=4.0):
    """Ask Board A for a few spectrum frames and report the strongest bin, so TX
    silence after the final reset is verified instead of assumed. The C5 port can
    vanish at any moment, so this reports None instead of raising - the cleanup must
    never mask the decode result."""
    best = None
    try:
        rx.cmd(ACQUIRE, bytes([4, 0]) + (MHZ + 2).to_bytes(4, "little") + bytes([1, 50]))
        end = time.time() + secs
        while time.time() < end:
            rx.poll(0.3)
            i = rx.buf.find(b"S5D1")
            if i >= 0 and len(rx.buf) >= i + 14:
                n = int.from_bytes(rx.buf[i + 12:i + 14], "little")
                tot = 14 + 2 * n + 4
                if len(rx.buf) >= i + tot:
                    seg = rx.buf[i:i + tot]
                    if zlib.crc32(seg[:-4]) & 0xFFFFFFFF == int.from_bytes(seg[-4:], "little"):
                        bins = [int.from_bytes(seg[14 + 2*j:16 + 2*j], "little", signed=True)
                                for j in range(n)]
                        best = max(bins)
                    rx.buf = rx.buf[i + tot:]
                    break
    except OSError:
        return None
    return best


def key_burst(tx):
    tx.cmd(SET_FREQ, MHZ.to_bytes(4, "little"))
    st = wait_ack(tx, SET_FREQ)
    if st is None:
        return False
    time.sleep(1.5)
    tx.cmd(TXIQ, bytes([1, 3]))
    return wait_ack(tx, TXIQ) is not None


def main():
    global RESET_B
    rx = Raw(RX_PORT)
    print(f"RX {RX_PORT} opened through a descriptor (no reset)")
    tx = Raw(TX_PORT)
    print(f"TX {TX_PORT} opened through a descriptor")
    results = []; invalid = False
    try:
        if RESET_B:
            print("explicit TX reset requested"); os.close(tx.fd)
            reset_tx(TX_PORT); tx = Raw(TX_PORT)

        if not key_burst(tx):
            print("TX board did not answer -> resetting it and retrying")
            os.close(tx.fd); reset_tx(TX_PORT); tx = Raw(TX_PORT)
            print("TX keyed after reset:", key_burst(tx))
        else:
            print("LTE burst keyed")

        rx.cmd(CELLULAR, bytes([1, MHZ & 0xFF, MHZ >> 8, GAIN]))
        print("cellular probe sent to Board A (no reset involved)")
        t0 = time.time(); keep = time.time()
        while time.time() - t0 < 240 and not results:
            rx.poll(0.4)
            for ln in rx.take_text():
                if any(t in ln for t in ("pss", "cell", "sss", "mib", "sib1", "cfo", "wide", "anchor")):
                    print("   log:", ln)
            if rx.rebooted:
                print("   !! Board A rebooted mid-run: the capture was cut, result is meaningless")
                invalid = True
                break
            results += parse_cell(rx)
            if time.time() - keep > 30:
                if not key_burst(tx):
                    print("   TX stopped answering -> resetting Board B")
                    os.close(tx.fd); reset_tx(TX_PORT); tx = Raw(TX_PORT); key_burst(tx)
                keep = time.time()
    finally:
        for r in results:
            print(f"S5CE: status={r['status']} freq={r['freq']} MHz pci={r['pci']} nid1={r['nid1']} "
                  f"nid2={r['nid2']} flags=0x{r['flags']:02x} "
                  f"(pss {r['flags'] & 1}, sss {(r['flags'] >> 1) & 1}, mib {(r['flags'] >> 2) & 1}, "
                  f"plmn {(r['flags'] >> 3) & 1}) bw={r['bw']} mcc={r['mcc']:03d} mnc={r['mnc']}")
        if not results:
            print("no S5CE frame arrived")
        print("expected: pci=210 nid1=70 nid2=0 flags=0x0f (pss+sss+mib+plmn) bw=15 mcc=310 mnc=260",
              "| INVALID (A rebooted)" if invalid else "")
        # The emitter must never outlive this script: stop it, confirm with an ACK, then
        # hard-reset Board B regardless of how the run ended.
        try:
            tx.cmd(TXIQ, bytes([0]))
            ack = wait_ack(tx, TXIQ)
            print(f"TXIQ stop ack: {'ok' if ack is not None else 'NO ACK - relying on the reset'}")
        except OSError:
            print("TX port gone before the stop command - relying on the reset")
        try: os.close(tx.fd)
        except OSError: pass
        reset_tx(TX_PORT)
        peak = quiet_check(rx)
        print(f"quiet check on Board A after reset: strongest bin {peak} dBFS "
              f"({'silent, floor level' if peak is not None and peak < -65 else 'CHECK - energy still present' if peak is not None else 'no frames'})")
        try: os.close(rx.fd)
        except OSError: pass


if __name__ == "__main__":
    main()
