#!/usr/bin/env python3
"""Checksum/version gate for the optional C5 VCO init-cap linker hook.

Verifies the exact ESP-IDF commit and the exact unpatched esp32c5 libphy.a
SHA256 before `build.sh` enables `-DSDR5_C5_VCO_HACK=ON`. Does NOT modify
ESP-IDF or libphy.a. Exits nonzero on any mismatch so the hook can never be
compiled against an unverified PHY library.
"""
import argparse
import hashlib
import os
import subprocess
import sys
from pathlib import Path

IDF_COMMIT = "25fe69f946311abdaf9ad56591f25fedbc20ac98"
LIBPHY_SHA256 = "dbf33c418c8d408d4005c849d12a1432deea82e2e5e57de3c8ddf914d104fffb"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--idf", default=os.environ.get("IDF_DIR", str(Path.home() / "esp/esp-idf")))
    args = ap.parse_args()
    lib = Path(args.idf) / "components/esp_phy/lib/esp32c5/libphy.a"
    if not lib.is_file():
        sys.exit(f"error: {lib} not found")
    got = subprocess.run(["git", "-C", args.idf, "rev-parse", "HEAD"],
                         capture_output=True, text=True).stdout.strip()
    if got != IDF_COMMIT:
        sys.exit(f"error: ESP-IDF HEAD {got} != pinned {IDF_COMMIT}")
    h = hashlib.sha256(lib.read_bytes()).hexdigest()
    if h != LIBPHY_SHA256:
        sys.exit(f"error: libphy.a sha256 {h} != pinned {LIBPHY_SHA256}")
    print(f"c5_phy_gate: OK (IDF {got[:8]}, libphy.a {h[:12]})")


if __name__ == "__main__":
    main()
