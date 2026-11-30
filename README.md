# 2.4–5 GHz spectrum analyzer based on ESP32-C5

Pocket spectrum analyzer + waterfall for the **Seeed Studio XIAO-ESP32-C5**,
using the chip's own Wi-Fi radio as the receiver (no extra RF hardware).
Built on [ESPARGOS/esp-sdr](https://github.com/ESPARGOS/esp-sdr), which
officially supports the ESP32-C5 (80/40/20/10 MS/s, 100–6000 MHz tuning,
5 GHz receive). The UI pattern follows
[dieron/esp-sdr-lilka](https://github.com/dieron/esp-sdr-lilka)
(referenced in the original notes), adapted for:

- a 2.4" ST7789V 240x320 display (landscape 320x240)
- **EC11 rotary encoder + push button** instead of gamepad buttons
- **5 GHz band presets** (Wi-Fi UNII-2/3, 5.8 GHz ISM, n77/n78)
- **sub-GHz (LoRa) presets** (433/868/915 MHz) — the tuning floor is set to
  **400 MHz** (below ~433 MHz the C5 RX chain is unverified)
- **screen brightness control** (BL pin, PWM)
- **data streaming over serial** (USB Serial/JTAG, documented below)
- SD card / screenshot features dropped

Phase 1 (this repo) = firmware + hardware bring-up. Phase 2 = desktop app for
displaying/analyzing the streamed data.

## Hardware

| Part | Notes |
| --- | --- |
| XIAO-ESP32-C5 | [Seeed](https://www.seeedstudio.com/Seeed-Studio-XIAO-ESP32C5-p-6609.html), 8 MB flash |
| TFT SPI ST7789V 240x320 2.4" (8-pin) | DC/CS/SCK/MOSI/RST/BL |
| Rotary encoder EC11 with push button (5-pin) | A/B/SW + VCC/GND |
| 2x 10 kΩ resistors | external pull-ups for the encoder (optional – the firmware also enables the C5's internal pull-ups; use the external ones if A/B lines are open-drain or noisy) |
| Passive piezo buzzer + 100 Ω resistor | audio feedback: encoder ticks and the detection chirp (driven by LEDC PWM, TIMER_1/CH_1) |

## Component interconnection

XIAO-C5 edge pins: `D0=GPIO1 D1=GPIO0 D2=GPIO25 D3=GPIO7 D4=GPIO23
D5=GPIO24 D6=GPIO11 D7=GPIO12 D8=GPIO8 D9=GPIO9 D10=GPIO10`.
`D1 (GPIO0)` drives the encoder push button (an RTC GPIO, so it can wake the chip from
deep sleep). It is a boot-strap pin: don't hold it low during power-up, or the
C5 boots into download mode instead of running the firmware.
`D0 (GPIO1)` is the passive buzzer (via a 100 Ω current-limiting resistor).

| Signal | XIAO pin | GPIO | Other side |
| --- | --- | --- | --- |
| SPI SCK | D4 | GPIO23 | Display SCK |
| SPI MOSI | D3 | GPIO7 | Display SDI/MOSI |
| LCD CS | D5 | GPIO24 | Display CS |
| LCD DC | D8 | GPIO8 | Display DC (RS) |
| LCD RST | D9 | GPIO9 | Display RES |
| Backlight | D10 | GPIO10 | BL anode (cathode to GND) |
| Encoder A | D6 | GPIO11 | EC11 A |
| Encoder B | D7 | GPIO12 | EC11 B |
| Encoder SW | D1 | GPIO0 | EC11 SW (to GND) — RTC GPIO, wakes from deep sleep |
| Buzzer | D0 | GPIO1 | passive piezo; one lead to 3V3, other through 100 Ω to this pin |
| — | 3V3 | 3.3 V | Display VCC, Encoder VCC, buzzer |
| — | GND | GND | Display GND, Encoder GND |

The encoder A/B/SW lines rely on internal pull-ups in the firmware (the 10 kΩ
resistors are a safety net for open-drain encoders). USB-C is the C5's native
USB (Serial/JTAG): flashing **and** the data stream both go over it.

## Project structure

Three layers, from *what you edit* to *what gets built*.

| Path | What it is | In our repo? |
| --- | --- | --- |
| `src/main/sdr5/` | **Our code** — the screen front end: UI, FFT/DSP, encoder, display, battery, USB control, serial stream. **You edit here.** | tracked |
| `patches/sdr5-c5.patch` | **The build recipe** — a self‑contained diff that turns stock upstream `esp-sdr` into the product: adds the `ESP_SDR_SDR5` build option, adds the `sdr5/` sources to the build, hooks the C5 `app_main` to run our UI, plus small RX/tuning tweaks. It also snapshots our code, so it builds on its own. | tracked |
| `esp-sdr/` | **Upstream radio stack** — [ESPARGOS/esp-sdr](https://github.com/ESPARGOS/esp-sdr): the DSP + RDL3671E/AD9361 receiver that does the actual SDR. Cloned at a pinned commit by `build.sh`. | gitignored |
| `build.sh` | **Glue** — clone esp‑sdr → apply patch → copy `src/main/sdr5/` in → build. | tracked |
| `app/`, `tools/` | Phase‑2 desktop app (Python) + protocol test tools. | tracked |

**How a build combines them:**

```
git clone <this repo>
build.sh:
  1. git clone ESPARGOS/esp-sdr  (pinned commit)        -> esp-sdr/
  2. git apply patches/sdr5-c5.patch                     (wires our code in)
  3. cp src/main/sdr5/*.c *.h -> esp-sdr/main/sdr5/     (your latest edits win)
  4. idf.py build  -> esp-sdr/build/esp_sdr.bin
```

**Two sources of truth — keep them in sync:**

- `src/main/sdr5/` is the source of truth for **editing** (our code lives here).
- `patches/sdr5-c5.patch` is the source of truth for the **built product**: it is
  self‑contained and, applied to a fresh pinned clone, reproduces the firmware
  exactly (verified with a clean apply + a full build).

Because step 3 overwrites the patch's copy of the `sdr5/` files, the *effective*
`src/main/sdr5/` code is whatever is in `src/`. After editing `src/` (or the
CMake/receiver wiring), **regenerate the patch** so it stays a faithful,
self‑contained snapshot:

```sh
./build.sh   # (or: cp src/main/sdr5/*.c src/main/sdr5/*.h esp-sdr/main/sdr5/)
cd esp-sdr && git add -A && git diff --cached HEAD > ../patches/sdr5-c5.patch
# sanity: it must still apply cleanly to a fresh pinned clone
rm -rf /tmp/es && git clone -q https://github.com/ESPARGOS/esp-sdr /tmp/es \
  && git -C /tmp/es checkout -q 3ab3b65bb62f2d9427ee33c2c3b627427e729294 \
  && git -C /tmp/es apply --check ../patches/sdr5-c5.patch && echo "patch OK"
```

## Build & flash (Phase 1 firmware)

Requires: git, python 3.10+. The script clones everything else.

```sh
./build.sh            # clones esp-sdr (pinned), applies the patch,
                      # installs ESP-IDF (pinned commit) into ~/esp/esp-idf,
                      # builds -> esp-sdr/build/esp_sdr.bin
./build.sh flash      # also flashes + opens the monitor
```

Flash manually (any port the board shows):

```sh
cd esp-sdr
source ~/esp/esp-idf/export.sh
idf.py -B build -p /dev/cu.usbmodemXXX flash
```

## Using it

| Control | Action |
| --- | --- |
| Turn | tune ±1 MHz per detent (×10 after ~8 s of continuous scroll; reverts after 4 s idle) |
| Press (short) | open menu / activate item |
| Press (hold ≥ 0.8 s) | close menu, or pause/resume |

Menu: **Presets** (2.4 GHz + 5 GHz list), **Span** 80/40/20/10 MHz,
**Gain** (AGC by default; fixed 10–80 steps → AGC), **Peak hold**,
**Ref level**, **Brightness**, **Sound** (buzzer on/off),
**Bandwidth/LPF/DC notch**, **USB MODE** on/off, **Guard mode**, **Detect**
(WIDE / NARROW / INTERMITTENT / HUNT / RADAR), **User presets** 1–8,
**Power off** (deep sleep; wake on button).

Fixed gain uses an **absolute dBFS scale** (bottom −65, top 0, shifted by Ref)
so changing gain visibly moves the signal up/down; **AGC** tracks the floor.
Brightness and Sound are remembered across reboots (NVS).

**Guard mode** watches the current freq+span for a *new* signal: it first
averages a per‑bin baseline (so static spurs don't count), then flags a signal
that rises above *its own* baseline. The **Detect** pattern sets the level,
width, and steadiness thresholds per what you're hunting (see the GUARDING
screen for the active values). **RADAR** is the highest‑margin pattern
(~20 dB, ~1 MHz wide, intermittent) and is the default on the DFS presets
(ch 52 / 100) for catching radar sweeps.

Notes:

- Levels are uncalibrated dBFS — compare signals, don't measure them.
- The spike at the centre of the span (DC/LO leakage) is notched out.
- The C5 PLL locks best around 2.4 GHz and 5 GHz; expect weak or no
  reception far from those windows.
- Good first tests: Wi-Fi channels (2.4 GHz ISM preset, or 5 GHz ch
  36 / 52 / 100 / 149 / 161), a microwave on the 2.4 GHz ISM preset.

## Serial stream (Phase 2 interface)

One binary record per frame on the USB port (console + stream share the
port; the desktop app resyncs on the magic):

```
offset  size  field
------  ----  ---------------------------------------------------------
0       4     magic "S5D1"
4       4     centre frequency, Hz, little-endian u32
8       4     span, Hz, little-endian u32
12      2     number of bins (320), little-endian u16
14      2*n   bins, little-endian i16, dBFS (uncalibrated)
...     4     CRC32 (zlib/ROM crc32, init 0) over all preceding bytes
```

Control (host → device) uses a separate magic, `S5C1`, with a matching ack `S5A1`:

```
command : "S5C1" | cmd u8 | arglen u8 | args[arglen] | crc32 u32 LE
ack     : "S5A1" | cmd u8 | status u8  | crc32 u32 LE     (0 ok, 1 unknown, 2 range)

  cmd   args
  ----  --------------------------------------------------------------
  0x01  u32 LE centre frequency, MHz
  0x02  u8 span index (0=80M 1=40M 2=20M 3=10M 4=5M 5=1M)
  0x03  u8 gain (0..80, or 255 = AGC)
  0x04  u8 run (1=run, 0=pause)
  0x06  u16 LE n_frames, u32 LE centre MHz, u8 span index, u8 gain
        -> capture exactly n_frames spectra and stream them, then stop
  0x07  u8 USB mode (1=on: stop DSP & listen, 0=off: back to live)
```

The device is idle (streaming off) until an ACQUIRE; it only receives commands
while idle, so it never has to receive while streaming.

Phase 1 test tool (prints live readout, optionally saves frames):

```sh
pip install pyserial
python3 tools/sdr5_sniff.py /dev/cu.usbmodemXXX -o capture.json
```

### Desktop app (Phase 2)

`app/` — Python + PySide6 + pyqtgraph. The device is a live narrow‑span
scanner; the app does what the device's CPU and memory can't:

- **Whole‑band survey** — step across the band (default 400 MHz–6 GHz), max‑hold
  every bin into one frequency grid, and show a **band‑occupancy map**:
  where the air is busy, how strong, and which service is likely (Wi‑Fi /
  cellular / GPS / LoRa). Range presets, step size, and frames‑per‑step are
  adjustable; a focused single‑span capture is available as a secondary view.

```bash
pip install -r app/requirements.txt
python app/sdr5_desktop.py /dev/cu.usbmodemXXX
```

The app drives the device in a **request/response** flow (no continuous
streaming):

1. On connect it sends `SET_USB` (0x07) to put the device in **USB mode** —
   the live DSP stops and the device listens for commands. (You can do the same
   from the device menu: **USB MODE**.)
2. **Capture** sends `ACQUIRE` (0x06) with the centre/span/gain and a frame
count; the device retunes, captures that many spectrum frames and streams them
back as `S5D1` records, then returns to its idle screen. An **auto** checkbox
re‑captures every couple of seconds to keep the waterfall live.

Because the C5's USB‑Serial‑JTAG only delivers RX reliably when the device is
not streaming, the device only ever *receives* while idle and *sends* only in
the bounded ACQUIRE burst — so there's no full‑duplex contention. Commands are
still sent with a few retries; if a capture comes back short, just Capture
again. The device streams **power spectrum only** (dBFS), so the app
characterises what's present and how strong — it cannot decode SSIDs, cell
IDs, modulation, or throughput.

```sh
python3 tools/sdr5_ctrl_test.py /dev/cu.usbmodemXXX   # raw protocol test
```

## Layout

```
sdr5/
├── README.md
├── build.sh                    # one-shot build (IDF + esp-sdr + patch)
├── sdkconfig.defaults.sdr5     # 8 MB flash / PSRAM for the XIAO-C5
├── patches/
│   └── sdr5-c5.patch           # build recipe: src/ + CMake/receiver wiring (self-contained)
├── src/main/sdr5/              # OUR CODE — the sdr5 front end (source of truth for editing)
│   ├── sdr5_board.h            # pin map + panel geometry
│   ├── sdr5_display.c/h        # polling-SPI ST7789 + backlight PWM + sleep
│   ├── sdr5_encoder.c/h        # EC11 quadrature + button polling
│   ├── sdr5_font.c/h           # 5x7 bitmap font
│   ├── sdr5_rx.h               # on-device receiver API (implemented in esp-sdr)
│   ├── sdr5_battery.c/h        # battery ADC + curve-fitting calibration
│   ├── sdr5_control.c/h        # host->device command parser (S5C1)
│   ├── sdr5_stream.c/h         # "S5D1" serial frame (device->host)
│   └── sdr5_app.c              # UI, DSP (int FFT), presets, guard mode, menus
├── app/                        # Phase-2 desktop app (Python)
│   ├── sdr5_desktop.py         # main app (PySide6 + pyqtgraph)
│   ├── link.py                 # USB protocol (S5C1/S5D1)
│   ├── analysis.py             # band-occupancy + service heuristics
│   ├── sweep.py                # whole-band survey engine
│   └── requirements.txt
├── tools/
│   ├── sdr5_sniff.py           # Phase 1 stream checker / protocol reference
│   └── sdr5_ctrl_test.py       # raw control-protocol test
└── esp-sdr/                    # UPSTREAM — cloned by build.sh (pinned commit, gitignored)
```

## License

esp-sdr is GPL-3.0-or-later; the code in `src/` builds on it and is
therefore released under **GPL-3.0-or-later** as well. The capture
mechanism itself is not covered by copyright.
