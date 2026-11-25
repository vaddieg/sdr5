#!/usr/bin/env bash
# sdr5 build script:
#   1. clones ESPARGOS/esp-sdr (pinned commit) into ./esp-sdr
#   2. applies patches/sdr5-c5.patch (the on-device C5 front end)
#   3. sets up ESP-IDF (pinned commit) in $IDF_DIR if not already present
#   4. builds the firmware for the XIAO-ESP32-C5
#
# Result: esp-sdr/build/esp_sdr.bin
# Flash:  ./build.sh flash   (adds: idf.py -p <port> flash)
set -euo pipefail
cd "$(dirname "$0")"

ESP_SDR_COMMIT=3ab3b65bb62f2d9427ee33c2c3b627427e729294
IDF_COMMIT=25fe69f946311abdaf9ad56591f25fedbc20ac98
IDF_DIR="${IDF_DIR:-$HOME/esp/esp-idf}"

echo "==> esp-sdr"
if [ ! -d esp-sdr/.git ]; then
    git clone https://github.com/ESPARGOS/esp-sdr esp-sdr
    git -C esp-sdr checkout -q "$ESP_SDR_COMMIT"
fi
git -C esp-sdr submodule update --init --depth 1
git -C esp-sdr checkout -q "$ESP_SDR_COMMIT" 2>/dev/null || true
# Re-apply the patch if the working tree is clean (fresh clone / reset).
if ! grep -q ESP_SDR_SDR5 esp-sdr/CMakeLists.txt; then
    echo "==> applying patches/sdr5-c5.patch"
    git -C esp-sdr apply ../patches/sdr5-c5.patch
fi

echo "==> esp-idf"
if [ ! -d "$IDF_DIR/.git" ]; then
    git clone --recursive https://github.com/espressif/esp-idf "$IDF_DIR"
fi
git -C "$IDF_DIR" fetch -q origin "$IDF_COMMIT" 2>/dev/null || true
git -C "$IDF_DIR" checkout -q "$IDF_COMMIT"
git -C "$IDF_DIR" submodule update --init --recursive
# shellcheck disable=SC1091
. "$IDF_DIR/export.sh" >/dev/null

echo "==> sync sdr5 sources (src/main/sdr5 -> esp-sdr/main/sdr5)"
# The project compiles from esp-sdr/main/sdr5, a copy of the source of truth in
# src/main/sdr5. Keep them in sync so edits never go stale (this bit us once).
mkdir -p esp-sdr/main/sdr5
cp -f src/main/sdr5/*.c src/main/sdr5/*.h esp-sdr/main/sdr5/

echo "==> build"
cd esp-sdr
idf.py -B build -DIDF_TARGET=esp32c5 \
    -DSDKCONFIG=build/sdkconfig \
    -DSDKCONFIG_DEFAULTS="sdkconfig.defaults.esp32c5;../sdkconfig.defaults.sdr5" \
    -DESP_SDR_SDR5=ON build

if [ "${1:-}" = "flash" ]; then
    echo "==> flash (port: ${2:-/dev/cu.usbmodem*})"
    idf.py -p "${2:-/dev/cu.usbmodem0}" flash monitor
fi

echo "==> done: esp-sdr/build/esp_sdr.bin"
