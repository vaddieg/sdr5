#!/usr/bin/env python3
"""Reset a flashed C5 board with the proven DTR/RTS pulse and verify a clean boot.

This replaces esptool's post-flash reset (hard-reset via the RTS pin), which has
left Board A in a boot loop: after flashing, the board is left in the download
bootloader (`--after no-reset`) and we reboot it the way that has always worked
reliably — the proven Board B pyserial DTR/RTS pulse:

    s.dtr = False; s.rts = True; sleep(0.1); s.rts = False

Do NOT re-assert DTR afterwards; that extra edge was seen to kick off extra
reboot cycles.

Verifies by (1) counting ROM boot cycles in the boot log (a clean boot shows
exactly one) and (2) asking the app for an ACK (S5A1) to a SET_FREQ command.

Usage: verify_boot.py <port>
Exit code 0 = clean boot + ACK, 1 = problem (details printed).
"""
import sys, time, zlib
import serial

port = sys.argv[1] if len(sys.argv) > 1 else "/dev/cu.usbmodem1101"

s = serial.Serial(port, 115200, timeout=1)
# The reset pulse.
s.dtr = False
s.rts = True
time.sleep(0.1)
s.rts = False

# Capture the boot log (the app logs nothing once up; ROM/IDF lines stream first).
end = time.time() + 15
buf = b""
err = None
while time.time() < end:
    try:
        c = s.read(4096)
        if c:
            buf += c
    except Exception as e:
        err = e
        break
s.close()
if err:
    print(f"verify_boot: read error: {err}")
txt = buf.decode("utf-8", "replace")

rom = txt.count("ESP-ROM")
apps = txt.count("Project name")
crash = txt.count("Guru Meditation") + txt.count("assert failed")
print(f"verify_boot: ROM cycles={rom} app_main={apps} crashes={crash}")
if crash:
    i = txt.find("Guru Meditation") if "Guru Meditation" in txt else txt.find("assert failed")
    print(txt[i:i + 800])

# Ask the app for an ACK to prove it is serving (raw fd: no termios, no reset).
import os, select
ok_ack = False
try:
    fd = os.open(port, os.O_RDWR | os.O_NOCTTY)
    body = bytes([0x01, 4]) + (2515).to_bytes(4, "little")  # SET_FREQ 2515 MHz
    os.write(fd, b"S5C1" + body + (zlib.crc32(body) & 0xFFFFFFFF).to_bytes(4, "little"))
    acc = b""
    end = time.time() + 5
    while time.time() < end:
        r, _, _ = select.select([fd], [], [], 0.2)
        if r:
            try:
                acc += os.read(fd, 8192)
            except OSError:
                break
    i = acc.find(b"S5A1")
    if i >= 0 and len(acc) >= i + 10:
        seg = acc[i:i + 10]
        crc_ok = (zlib.crc32(seg[4:6]) & 0xFFFFFFFF) == int.from_bytes(seg[6:10], "little")
        ok_ack = crc_ok and seg[4] == 0x01 and seg[5] == 0
        print(f"verify_boot: ACK {'valid' if ok_ack else 'invalid'} "
              f"(cmd=0x{seg[4]:02x}, status={seg[5]}, crc_ok={crc_ok})")
    os.close(fd)
except OSError as e:
    print(f"verify_boot: could not re-open port for ACK: {e}")

good = rom == 1 and apps >= 1 and crash == 0 and ok_ack
print("verify_boot:", "PASS" if good else "FAIL")
sys.exit(0 if good else 1)
