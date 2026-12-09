#!/usr/bin/env bash
# sdr5 build script:
#   1. clones ESPARGOS/esp-sdr (pinned commit) into ./esp-sdr
#   2. applies patches/sdr5-c5.patch (the on-device C5 front end)
#   3. sets up ESP-IDF (pinned commit) in $IDF_DIR if not already present
#   4. builds the firmware for the selected board
#
# Boards (Kconfig: SDR5_BOARD_XIAO / SDR5_BOARD_MINI):
#   xiao  Seeed XIAO-ESP32-C5, 2.4" 320x240, 8 MB flash + PSRAM  (default)
#   mini  Mini ESP32-C5 devboard, 1.69" 280x240, 4 MB flash, no PSRAM
#
# Usage:
#   ./build.sh                build the XIAO board
#   ./build.sh mini           build the Mini board (build-mini/)
#   ./build.sh [board] flash  build, then flash + monitor (port: 2nd non-board arg)
#
# Result: esp-sdr/build/esp_sdr.bin (xiao) or esp-sdr/build-mini/esp_sdr.bin (mini)
# Flash:  ./build.sh [board] flash [port]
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

# Board selection: first arg may be "mini" (else XIAO); "flash" enables flashing;
# any /dev/... arg is the serial port.
BOARD="xiao"
FLASH=0
PORT="/dev/cu.usbmodem0"
for arg in "$@"; do
    case "$arg" in
        mini)  BOARD="mini" ;;
        flash) FLASH=1 ;;
        /dev/*) PORT="$arg" ;;
    esac
done
if [ "$BOARD" = "mini" ]; then
    SDR5_DEFAULTS="sdkconfig.defaults.sdr5mini"
    BUILD_DIR="build-mini"
else
    SDR5_DEFAULTS="sdkconfig.defaults.sdr5"
    BUILD_DIR="build"
fi

echo "==> build (board: $BOARD)"
cd esp-sdr
idf.py -B "$BUILD_DIR" -DIDF_TARGET=esp32c5 \
    -DSDKCONFIG="$BUILD_DIR/sdkconfig" \
    -DSDKCONFIG_DEFAULTS="sdkconfig.defaults.esp32c5;../$SDR5_DEFAULTS" \
    -DESP_SDR_SDR5=ON build

if [ "$FLASH" = "1" ]; then
    echo "==> flash (board: $BOARD, port: $PORT)"
    idf.py -B "$BUILD_DIR" -p "$PORT" flash monitor
fi

echo "==> done: esp-sdr/$BUILD_DIR/esp_sdr.bin"
