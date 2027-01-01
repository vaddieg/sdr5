#!/usr/bin/env bash
# sdr5 build script:
#   1. clones ESPARGOS/esp-sdr (pinned commit) into ./esp-sdr
#   2. verifies patches/sdr5-c5.patch is applied (the on-device C5 front end)
#   3. sets up ESP-IDF (pinned commit) in $IDF_DIR if not already present
#   4. builds the firmware for the selected board
#
# Existing esp-sdr checkouts are never reset or cleaned. After source changes,
# regenerate the patch in a clean worktree; the build refuses unexpected dirt.
#
# Boards (Kconfig: SDR5_BOARD_XIAO / SDR5_BOARD_MINI):
#   xiao  Seeed XIAO-ESP32-C5, 2.4" 320x240, 8 MB flash + PSRAM  (default)
#   mini  Mini ESP32-C5 devboard, 1.69" 280x240, 4 MB flash, no PSRAM
#
# Usage:
#   ./build.sh [xiao|mini]    build (default: xiao)
#   ./build.sh [xiao|mini] flash [port]
#                           build, then flash and verify a clean reboot
#
# Rejected experimental C5 RF hooks are disabled. Setting any of these
# variables refuses the build rather than changing RF behavior:
#   SDR5_C5_VCO_HACK, SDR5_C5_PHY_WAIT_PATCH, SDR5_C5_PHY_MASK_PATCH,
#   SDR5_C5_PHY_BAND1CAP_PATCH
# The checksum-gated tools remain available for integrity checks and recovery.
#
# Result: esp-sdr/build/esp_sdr.bin (xiao) or esp-sdr/build-mini/esp_sdr.bin (mini)
# Flash:  ./build.sh [xiao|mini] flash [port]
set -euo pipefail
cd "$(dirname "$0")"
ROOT="$PWD"

ESP_SDR_COMMIT=3ab3b65bb62f2d9427ee33c2c3b627427e729294
IDF_COMMIT=25fe69f946311abdaf9ad56591f25fedbc20ac98
IDF_DIR="${IDF_DIR:-$HOME/esp/esp-idf}"

# Fail closed before touching the checkouts for every rejected RF experiment.
# Do not enable these through environment variables or direct CMake options.
for hack_var in SDR5_C5_VCO_HACK SDR5_C5_PHY_WAIT_PATCH \
                SDR5_C5_PHY_MASK_PATCH SDR5_C5_PHY_BAND1CAP_PATCH; do
    if [ "${!hack_var:-0}" != "0" ]; then
        echo "error: $hack_var enables a rejected experimental RF patch; refusing build" >&2
        exit 2
    fi
done

echo "==> esp-sdr"
CUR_BRANCH="$(git rev-parse --abbrev-ref HEAD 2>/dev/null || echo '')"
if [ ! -d esp-sdr/.git ]; then
    git clone https://github.com/ESPARGOS/esp-sdr esp-sdr
    git -C esp-sdr checkout -q "$ESP_SDR_COMMIT"
    git -C esp-sdr submodule update --init --depth 1
    git -C esp-sdr apply ../patches/sdr5-c5.patch
    printf '%s\n' "$CUR_BRANCH" > esp-sdr/patched_from.txt
    git -C esp-sdr add -A
fi

# Never reset or clean an existing checkout. It is buildable only when it is at
# the pinned commit and its complete diff matches the committed patch. This
# detects stale patches and unrelated dirty files without destroying work.
ACTUAL_COMMIT="$(git -C esp-sdr rev-parse HEAD)"
if [ "$ACTUAL_COMMIT" != "$ESP_SDR_COMMIT" ]; then
    echo "error: esp-sdr HEAD is $ACTUAL_COMMIT, expected $ESP_SDR_COMMIT; refusing to modify it" >&2
    exit 1
fi
SDR5_MARKER="esp-sdr/patched_from.txt"
if [ ! -f "$SDR5_MARKER" ] || [ "$(cat "$SDR5_MARKER")" != "$CUR_BRANCH" ]; then
    echo "error: esp-sdr patch marker does not match branch '$CUR_BRANCH'; prepare a clean worktree and apply patches/sdr5-c5.patch" >&2
    exit 1
fi
PATCH_CHECK="$(mktemp)"
trap 'rm -f "$PATCH_CHECK"' EXIT
git -C esp-sdr diff HEAD -- . ':(exclude)patched_from.txt' > "$PATCH_CHECK"
if ! cmp -s "$PATCH_CHECK" patches/sdr5-c5.patch; then
    echo "error: esp-sdr changes do not match patches/sdr5-c5.patch; regenerate the patch in a clean worktree (existing tree left unchanged)" >&2
    exit 1
fi
if [ -n "$(git -C esp-sdr ls-files --others --exclude-standard)" ]; then
    echo "error: untracked files in esp-sdr; refusing to build an unverified tree" >&2
    exit 1
fi
rm -f "$PATCH_CHECK"
trap - EXIT

echo "==> esp-idf"
if [ ! -d "$IDF_DIR/.git" ]; then
    git clone --recursive https://github.com/espressif/esp-idf "$IDF_DIR"
fi
git -C "$IDF_DIR" fetch -q origin "$IDF_COMMIT" 2>/dev/null || true
git -C "$IDF_DIR" checkout -q "$IDF_COMMIT"
git -C "$IDF_DIR" submodule update --init --recursive
# shellcheck disable=SC1091
. "$IDF_DIR/export.sh" >/dev/null

# A default build must never silently use a previously patched PHY archive.
echo "==> C5 PHY integrity check"
"$ROOT/.venv/bin/python" "$ROOT/tools/c5_phy_gate.py" --idf "$IDF_DIR"

echo "==> sync sdr5 sources (src/main/sdr5 -> esp-sdr/main/sdr5)"
# The project compiles from esp-sdr/main/sdr5, a copy of the source of truth in
# src/main/sdr5. Keep them in sync so edits never go stale (this bit us once).
mkdir -p esp-sdr/main/sdr5
cp -f src/main/sdr5/*.c src/main/sdr5/*.h esp-sdr/main/sdr5/

# Board selection: accept explicit xiao/mini names (default remains xiao);
# "flash" enables flashing and any /dev/... arg is the serial port.
BOARD="xiao"
FLASH=0
TX_ENABLED=OFF
PORT="/dev/cu.usbmodem0"
for arg in "$@"; do
    case "$arg" in
        xiao)  BOARD="xiao" ;;
        mini)  BOARD="mini" ;;
        tx)    TX_ENABLED=ON ;;
        flash) FLASH=1 ;;
        /dev/*) PORT="$arg" ;;
        *) echo "unknown argument '$arg' (use xiao, mini, flash, or /dev/...)" >&2; exit 2 ;;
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
    -DESP_SDR_SDR5=ON -DSDR5_ENABLE_TX="$TX_ENABLED" -DSDR5_C5_VCO_HACK=OFF build

if [ "$FLASH" = "1" ]; then
    echo "==> flash (board: $BOARD, port: $PORT)"
    case "$BOARD" in
        mini) FSIZE=4MB ;;
        *)    FSIZE=8MB ;;
    esac
    # Leave the board in the download bootloader (--after no-reset): esptool's own
    # post-flash reset (hard-reset via the RTS pin) has been seen to leave Board A
    # in a boot loop. We reboot it with the proven pyserial DTR/RTS pulse instead.
    python -m esptool --chip esp32c5 -b 460800 -p "$PORT" \
        --before default-reset --after no-reset \
        write-flash -fm dio -fs "$FSIZE" -ff 80m \
        0x2000 "$BUILD_DIR/bootloader/bootloader.bin" \
        0x8000 "$BUILD_DIR/partition_table/partition-table.bin" \
        0x10000 "$BUILD_DIR/esp_sdr.bin"
    echo "==> reboot (DTR/RTS pulse) + verify boot"
    ../.venv/bin/python ../tools/verify_boot.py "$PORT"
fi

echo "==> done: esp-sdr/$BUILD_DIR/esp_sdr.bin"
