#!/usr/bin/env python3
"""Checksum/IDF-gated experimental binary patch for esp32c5 libphy.a.

Target: phy_rfpll.o, .text.phy_wait_rfpll_cal_end_new+0x54
    addi a0,a0,-125  (f8350513)  ->  addi a0,a0,-255  (f0150513 / LE 130515f0)

The convergence test computes (0x63:11 - 125) & 0xff and rejects 0..5,
i.e. VCO cap-search codes 0x7d..0x82; every other code, including 0xff,
is accepted. In the 2038..2124 MHz gap 0x63:11 saturates at 0xff and the wait
exits immediately. Changing -125 to -255 makes the test reject 0x00..0x04
and 0xff instead, forcing the saturated state through settling polls. It also
changes behavior for low-cap codes, so it is experimental and was rejected.

All payload application is now disabled: these experiments failed RF
validation. Gates remain documented for recovery; --revert restores the
original archive from libphy.a.sdr5-orig. Never touches "esp-sdr/"
(see docs/C5-PHY.md §14).

Payloads (--payload):
  wait   : phy_rfpll.o .text.phy_wait_rfpll_cal_end_new+0x54
           (-125 -> -255; reject 0x00..0x04 and 0xff; rejected experimentally)
  mask68 : phy_i2c.o .rodata.CSWTCH.81+0x0e, block 0x68 read-mask
           0x0008 -> 0x0000, to test host writability of 0x68:3 (coarse
           capacitor bank step).
  band1cap : phy_i2c.o .text.phy_get_vco_init_new+0x5e, band-1 (3000..5499)
             init-cap offset -86 -> -110 (-24 cap codes); boot 2412 MHz uses
             the freq<=2999 branch and is unchanged.
"""
import argparse
import hashlib
import os
import shutil
import struct
import subprocess
import sys
from pathlib import Path

IDF_COMMIT = "25fe69f946311abdaf9ad56591f25fedbc20ac98"
LIBPHY_SHA256 = "dbf33c418c8d408d4005c849d12a1432deea82e2e5e57de3c8ddf914d104fffb"
PATCHED_SHA256 = {
    "wait": "fc916879d48164f5a5c2de1c03aa893dea501016cacdaaefb774e0a141510931",
    "mask68": "fe63ac182d574e0d4cb6c0fb430d28916f7fb8bb22f6c5b56a1420e172d06815",
    "band1cap": "7e1c2e909504bd312576f6f83ad43304cf999fc517d40bf5022ea5f95bb3787d",
}
PAYLOADS = {
    "wait": ("phy_rfpll.o/", ".text.phy_wait_rfpll_cal_end_new", 0x54,
             bytes.fromhex("130535f8"), bytes.fromhex("130515f0")),
    "mask68": ("phy_i2c.o/", ".rodata.CSWTCH.81", 0x0e,
               bytes.fromhex("0800"), bytes.fromhex("0000")),
    "band1cap": ("phy_i2c.o/", ".text.phy_get_vco_init_new", 0x5e,
                 bytes.fromhex("1305a5fa"), bytes.fromhex("130525f9")),
}


def sha256(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def parse_ar(data: bytes):
    if not data.startswith(b"!<arch>\n"):
        raise ValueError("not an ar archive")
    out, i = [], 8
    while i + 60 <= len(data):
        hdr = data[i:i + 60]
        size = int(hdr[48:58].decode("ascii").strip())
        body = data[i + 60:i + 60 + size]
        if len(body) != size:
            raise ValueError("truncated archive member")
        out.append((hdr, body))
        i += 60 + size + (size % 2)
    return out


def pack_ar(members) -> bytes:
    out = bytearray(b"!<arch>\n")
    for hdr, body in members:
        out += hdr + body
        if len(body) % 2:
            out += b"\n"
    return bytes(out)


def section_offset(elf: bytes, name: str):
    if elf[:4] != b"\x7fELF" or elf[4] != 1 or elf[5] != 1:
        raise ValueError("not ELF32 little-endian")
    shoff, = struct.unpack_from("<I", elf, 32)
    shentsize, shnum, shstrndx = struct.unpack_from("<HHH", elf, 46)
    strtab_off, = struct.unpack_from("<I", elf, shoff + shstrndx * shentsize + 16)
    for n in range(shnum):
        base = shoff + n * shentsize
        name_off, = struct.unpack_from("<I", elf, base)
        end = elf.find(b"\x00", strtab_off + name_off)
        if elf[strtab_off + name_off:end].decode("ascii") == name:
            return struct.unpack_from("<II", elf, base + 16)
    raise ValueError(f"section {name} not found")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--idf", default=os.environ.get("IDF_DIR", str(Path.home() / "esp/esp-idf")))
    ap.add_argument("--commit", default=IDF_COMMIT)
    ap.add_argument("--force", action="store_true", help="skip IDF commit check")
    ap.add_argument("--payload", choices=PAYLOADS, default="mask68")
    ap.add_argument("--revert", action="store_true")
    args = ap.parse_args()
    if not args.revert:
        sys.exit("error: rejected experimental libphy payloads are disabled; "
                 "use --revert only to restore a backup")

    lib = Path(args.idf) / "components/esp_phy/lib/esp32c5/libphy.a"
    backup = lib.with_name("libphy.a.sdr5-orig")
    if not lib.is_file():
        sys.exit(f"error: {lib} not found")

    if not args.force:
        got = subprocess.run(["git", "-C", args.idf, "rev-parse", "HEAD"],
                             capture_output=True, text=True).stdout.strip()
        if got != args.commit:
            sys.exit(f"error: ESP-IDF HEAD {got} != pinned {args.commit}; refusing to patch")

    if args.revert:
        if not backup.is_file():
            sys.exit("error: no backup found at libphy.a.sdr5-orig")
        shutil.copy2(backup, lib)
        print(f"restored {lib} from backup (sha256 {sha256(lib.read_bytes())})")
        return

    data = lib.read_bytes()
    h = sha256(data)
    if h == LIBPHY_SHA256:
        if backup.is_file() and sha256(backup.read_bytes()) != LIBPHY_SHA256:
            sys.exit("error: stale/foreign backup exists; refusing to proceed")
        if not backup.is_file():
            shutil.copy2(lib, backup)
    elif h == PATCHED_SHA256.get(args.payload):
        print("already patched; nothing to do")
        return
    else:
        sys.exit(f"error: libphy.a sha256 {h} != pinned {LIBPHY_SHA256}; refusing to patch")

    member, section, offset, old, new = PAYLOADS[args.payload]
    members = parse_ar(data)
    hit = False
    for idx, (hdr, body) in enumerate(members):
        if hdr[:16].decode("ascii").strip() != member:
            continue
        off, size = section_offset(body, section)
        if offset + len(old) > size:
            sys.exit("error: patch offset outside section")
        cur = body[off + offset:off + offset + len(old)]
        if cur != old:
            sys.exit(f"error: bytes at {section}+0x{offset:x} are {cur.hex()}, expected {old.hex()}")
        patched = bytearray(body)
        patched[off + offset:off + offset + len(new)] = new
        members[idx] = (hdr, bytes(patched))
        hit = True
        break
    if not hit:
        sys.exit(f"error: archive member {member} not found")

    out = pack_ar(members)
    lib.write_bytes(out)
    print(f"patched {lib} [{args.payload}] ({section}+0x{offset:x}: {old.hex()} -> {new.hex()})")
    print(f"sha256: {h} -> {sha256(out)}  (backup: {backup})")


if __name__ == "__main__":
    main()
