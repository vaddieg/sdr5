# Technical details

Wiring, project structure, the serial protocol, and the desktop app.
See [README.md](../README.md) for the overview and quick start.

Receiver PLL/LO architecture, calibration, and RX-range expansion notes:
[C5-PHY.md](C5-PHY.md), [C5-PHY-DECODE.md](C5-PHY-DECODE.md).

## Component interconnection

XIAO-C5 edge pins: `D0=GPIO1 D1=GPIO0 D2=GPIO25 D3=GPIO7 D4=GPIO23
D5=GPIO24 D6=GPIO11 D7=GPIO12 D8=GPIO8 D9=GPIO9 D10=GPIO10`.

- `D1 (GPIO0)` drives the encoder push button (an RTC GPIO, so it can wake the
  chip from deep sleep). It is a boot‑strap pin: don't hold it low during
  power‑up, or the C5 boots into download mode instead of running the firmware.
- `D0 (GPIO1)` is the passive buzzer (via a 100 Ω current‑limiting resistor).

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
| Buzzer | D0 | GPIO1 | passive piezo; one lead to GND, other through 100 Ω to this pin |
| — | 3V3 | 3.3 V | Display VCC, Encoder VCC |
| — | GND | GND | Display GND, Encoder GND, buzzer |

The encoder A/B/SW lines use the C5's internal pull-ups. USB-C is the C5's
native USB (Serial/JTAG): flashing **and** the data stream both go over it.

## Second hardware variant: Mini ESP32-C5 (implemented)

A smaller sibling build from the same codebase, selected at build time (Kconfig
`SDR5_BOARD_XIAO` / `SDR5_BOARD_MINI`, no runtime detection — the pins differ):

| | Board A (XIAO) | Board B (Mini) |
| --- | --- | --- |
| MCU | XIAO-ESP32-C5 | Mini ESP32-C5 devboard |
| Flash | 8 MB | 4 MB |
| PSRAM | 8 MB | none |
| Display | ST7789V 2.4", 320×240 | ST7789V 1.69", **280×240** |
| Battery sense | on-board divider, gated by TPS22916 | 2:1 divider (2×100k) on GPIO6, no load switch |
| Charger / supply | Onboard Li-ion charge controller | TP4056 Li-ion charger module: 5 V input; feeds the C5 Mini 3V3 line through a Schottky diode |

Build it with `./build.sh mini` (uses `sdkconfig.defaults.sdr5mini`, output in
`esp-sdr/build-mini/`). Board A is the default (`./build.sh`).

Board data extracted from the schematic (`docs/c5mini.png`):

- Two 9-pin headers: **[5V, GND, 3V3, EN, IO4, IO3, IO2, IO1, IO0]** and
  **[IO5, IO6, IO7, IO8, IO9, IO10, RXD, TXD, IO15]**.
- USB-C: D−/D+ on **IO13/IO14** (22 Ω series) — the C5 USB Serial/JTAG, so
  flashing and the spectrum stream work exactly as on the XIAO.
- User LED on IO23 (1 kΩ to 3V3, active-low); boot button on IO28 with 10 kΩ
  pull-up (strapping pin — download-mode button; do not reuse).
- ME6211 3.3 V LDO from USB 5 V; 32.768 kHz crystal present (RTC works, so
  deep-sleep wake is fine).
- Same diplexer (LFD182G45) 2.4G/5G RF front end as the XIAO.
- No PSRAM; **IO11/IO12 are not broken out** (encoder A/B must move).
- Strapping pins on the C5: GPIO7/25/26/27/28. Board B uses IO7 only for the
  validated encoder-B input; the other strapping pins remain unused by firmware.

Board B pin map (as implemented in `src/main/sdr5/sdr5_board.h`). The 1.69"
module's header is labelled `GND VCC SCL SDA RES DC CS BLK`; **`SCL` and `SDA`
are the SPI clock and data, not I2C** (the same misleading labelling as the
larger panel — wire by function, not by name):

| Signal | Display pin | Board B GPIO | Note |
| --- | --- | --- | --- |
| SPI clock (SCK) | SCL | IO4 | "SCL" = SPI clock |
| SPI data (MOSI) | SDA | IO3 | "SDA" = SPI data |
| LCD CS | CS | IO10 | |
| LCD DC | DC | IO8 | |
| LCD RST | RES | IO9 | |
| Backlight | BLK | IO15 | anode; cathode to GND (1 kΩ if needed) |
| Encoder A | — | IO5 | EC11 A |
| Encoder B | — | IO7 | EC11 B (IO6 measured stuck low, 0.3 V) |
| Encoder SW | — | IO0 | kept: RTC GPIO, wakes from deep sleep |
| Buzzer | — | IO1 | kept: free pin, LEDC TIMER_1/CH_1 |
| Battery sense | — | IO6 | ADC1_CH5 (same pin/channel as Board A, where it works); 2:1 divider (2×100k); no load switch. **IO2 (ADC1_CH1) was tried first and reads garbage (radio-dependent, far off a meter) — abandoned. Don't use IO2 for the sense.** |

Unused/avoided by firmware: IO13/IO14 (USB), IO23 (LED), IO28 (boot button),
RXD/TXD (UART0). IO7 is used for encoder B as documented above.

ADC note: the C5's ADC1 lives on **GPIO1–GPIO6 only** (IO1=CH0 … IO6=CH5);
GPIO0 is *not* an ADC pin on the C5 (unlike the C3).

Notes and decisions:

- **No PSRAM**: the waterfall history (120 rows × 280 × 2 B ≈ 66 KB) falls back
  to internal SRAM. `sdr5_early_init()` tries PSRAM, then internal, and if even
  internal is tight it stores fewer history rows (halved, down to 16) rather
  than crash — the ring logic uses the runtime `app->wf_rows`.
- **Board selection** is a Kconfig choice (`SDR5_BOARD_XIAO` default /
  `SDR5_BOARD_MINI`), set by the matching `sdkconfig.defaults` and a `build.sh`
  variant — no runtime detection (the pins differ).
- **Display offsets**: the 1.69" panel's controller RAM is 240×320 but only
  280×240 is bonded (portrait rows 20..299). With MADCTL 0xA0 the portrait
  row axis becomes the landscape x axis, so the offset is `LCD_X_OFFSET 20`
  (CASET), not a RASET offset — verified on the panel (2026-12-10).
  `W`/`H` are per-board macros; the battery icon and splash text are derived
  from `W` (the splash subtitle is shortened for the 280-wide panel).
- **Feature matrix**: everything in the app is shared; the battery path is
  compiled for both (mini: direct divider, `SDR5_BATT_SENSE_EN < 0` skips the
  load-switch enable); buzzer on both.

## Project structure

Three layers, from *what you edit* to *what gets built*.

| Path | What it is | In our repo? |
| --- | --- | --- |
| `src/main/sdr5/` | **Our code** — the screen front end: UI, FFT/DSP, encoder, display, battery, USB control, serial stream. **You edit here.** | tracked |
| `patches/sdr5-c5.patch` | **The build recipe** — a self‑contained diff that turns stock upstream `esp-sdr` into the product: adds the `ESP_SDR_SDR5` build option, adds the `sdr5/` sources to the build, hooks the C5 `app_main` to run our UI, plus small RX/tuning tweaks. It also snapshots our code, so it builds on its own. | tracked |
| `esp-sdr/` | **Upstream radio stack** — [ESPARGOS/esp-sdr](https://github.com/ESPARGOS/esp-sdr): the receiver + DSP that does the actual SDR (on the C5 it uses the chip's Wi‑Fi radio). Cloned at a pinned commit by `build.sh`. | gitignored |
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

## Serial protocol

One binary spectrum record per frame on the USB port (console + stream share
the port; the desktop app resyncs on the magic).

### Spectrum frame (device → host)

```
offset  size  field
------  ----  ---------------------------------------------------------
0       4     magic "S5D1"
4       4     centre frequency, kHz, little-endian u32
8       4     span, kHz, little-endian u32
12      2     number of bins (W: 320 on XIAO, 280 on mini), little-endian u16
14      2*n   bins, little-endian i16, dBFS (uncalibrated)
...     4     CRC32 (zlib/ROM crc32, init 0) over all preceding bytes
```

S5D1 frequency and span fields are kHz. The separate S5IQ/S5ID raw-IQ protocol
uses MHz for its frequency field and Hz for its rate field.

### Control (host → device)

A separate magic `S5C1`, with a matching ack `S5A1`:

```
command : "S5C1" | cmd u8 | arglen u8 | args[arglen] | crc32 u32 LE
ack     : "S5A1" | cmd u8 | status u8  | crc32 u32 LE     (0 ok, 1 unknown, 2 range)

  cmd   args
  ----  --------------------------------------------------------------
  0x01  u32 LE centre frequency, MHz
  0x02  u8 span index (ascending: 0=5M 1=10M 2=20M 3=40M 4=80M
        5=240M 6=480M 7=960M 8=1920M)
  0x03  u8 gain (0..80, or 255 = AGC)
  0x04  u8 run (1=run, 0=pause)
  0x06  u16 LE n_frames, u32 LE centre MHz, u8 span index, u8 gain
        -> capture exactly n_frames spectra and stream them, then stop
  0x07  u8 USB mode (1=on: stop DSP & listen, 0=off: back to live)
  0x08  (none) -> start a Wi-Fi SSID scan; result arrives as an S5S1 frame
  0x0A  u32 LE centre MHz, u16 LE duration ms, u8 LPF+1, u8 gain,
        optional i8 analog BW MHz (omitted = wide)
  0x0B  u8 on/off, u8 attenuation (0.25 dB units; 0 = keep current)
        -> toggle the development CW carrier at the tuned centre
```

The device is idle (streaming off) until an ACQUIRE; it only receives commands
while idle, so it never has to receive while streaming.

### CW test carrier (development only)

Transmitter support is excluded from default release builds; the menu item and
TXCW command are present only in transmitter-enabled development builds.

The **TX CW TEST** menu item and `TXCW` command key the vendor tone generator at
the currently tuned frequency. The default attenuation is **88** (0.25 dB units);
the optional second argument changes it without reflashing. Use short keying and
conducted coupling with a 30–60 dB attenuator, and observe the carrier on the
other board. TX and RX share the modem resources, so the transmitting board's
capture is frozen while the carrier is active.

Host utility:

```sh
python3 tools/sdr5_tx.py PORT ON|OFF [FREQ_MHZ] [BACKOFF]
```

### Raw IQ dump (RX only)

`IQDUMP` (0x0A) captures raw IQ through the normal receiver API and streams
`S5IQ` (frequency MHz, rate Hz, int16-value count), `S5ID` data frames, and `S5IE`.
The count is int16 I/Q values, two per complex sample. S5IQ/S5IE CRCs cover their
payloads; S5ID CRC covers length plus payload. The host utility uses raw USB
descriptors, enters USB mode, validates frames, and restores normal UI mode:

```sh
python3 tools/sdr5_iqdump.py PORT FREQ_MHZ [N_MS] [OUT.iq] [LPF] [GAIN] [BW] [--rate 80|40|20|10] [--wire]
```

`N_MS` is 1–400 ms and the default/rate-limited slowest rate is 10 MS/s.  The
firmware streams each receiver snapshot in small frames, so it does not need a
whole-capture PSRAM allocation and can be used on the mini board.  These are
bounded snapshots, not a gapless RF stream.  The frequency is carried as u32 MHz,
allowing the full 400–7125 MHz tuning range.  This is a development RX capture
path, not an LTE network scanner.

### Wi-Fi SSID scan (device → host)

`SCAN` (0x08) makes the device run a Wi-Fi scan and, when it lands, emit one
result frame:

```
"S5S1" | status u8 | count u8 |
       [ ssid_len u8 | ssid[ssid_len] | channel u8 | rssi i8 | auth u8 ]* | crc32
```

`status` 0 = ok, 1 = failed; a successful scan with no APs returns status 0
with count 0. `auth` is the driver's `wifi_auth_mode_t`.
The scan temporarily hands the radio to the Wi-Fi driver (STA mode), then
restores the SDR burst path. On-screen, networks in span are labelled at their
frequency (red = open, yellow = WPA3, orange = WPA2/other) with RSSI + type.

Test tool:

```sh
python3 tools/sdr5_scan.py [port] [--timeout N]
```

#### Scan regulatory domain (country code)

The channels a scan can see are set by a **build-time** ISO country code
(Kconfig `SDR5_WIFI_COUNTRY`, default `"DE"`), applied via
`esp_wifi_set_country_code()`. That API derives the allowed 2.4 GHz and 5 GHz
channel ranges from the code, so the code is what determines which channels
the SSID scan covers. Change it in `sdkconfig.defaults.sdr5` / `.sdr5mini`
(or `menuconfig` → *sdr5 board* → *Wi-Fi regulatory country code*) and rebuild.

Codes accepted by the ESP-IDF Wi-Fi driver:

```
"01" (world-safe)  AT AU BE BG BR CA CH CN CY CZ DE DK EE ES FI FR GB GR HK
HR HU IE IN IS IT JP KR LI LT LU LV MT MX NL NO NZ PL PT RO SE SI SK TW US
```

Representative 2.4 GHz channel sets (5 GHz ranges also differ by country):

| code | region     | 2.4 GHz channels |
|------|------------|------------------|
| 01   | world-safe | 1–11             |
| US   | FCC        | 1–11             |
| DE/GB| ETSI       | 1–13             |
| CN   | China      | 1–13             |
| JP   | MIC        | 1–14             |

Pick the code for the region you operate in. The supplied build defaults to
`"DE"` (2.4 GHz ch 1–13). The world-safe `"01"` mode exposes only ch 1–11.

Phase 1 test tool (prints live readout, optionally saves frames):

```sh
pip install pyserial
python3 tools/sdr5_sniff.py /dev/cu.usbmodemXXX -o capture.json
```

## Desktop app (Phase 2)

`app/` — Python + PySide6 + pyqtgraph. The device is a live narrow‑span
scanner; the app does what the device's CPU and memory can't:

- **Whole‑band survey** — step across the band (default 400 MHz–7125 MHz), max‑hold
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
   the live DSP stops and the device listens for commands. Host tools manage
   this mode automatically; a short button press returns to the live UI.
2. **Capture** sends `ACQUIRE` (0x06) with the centre/span/gain and a frame
   count; the device retunes, captures that many spectrum frames and streams them
   back as `S5D1` records, then returns to its idle screen. An **auto** checkbox
   re‑captures every couple of seconds to keep the waterfall live.

Because the C5's USB‑Serial‑JTAG only delivers RX reliably when the device is
not streaming, the device only ever *receives* while idle and *sends* only in
the bounded ACQUIRE burst — so there's no full‑duplex contention. Commands are
still sent with retries where safe; ACQUIRE itself is sent only once because a
lost ACK does not prove whether a capture started. If a capture comes back
short, start a new Capture explicitly. The device streams **power spectrum only** (dBFS), so the app
characterises what's present and how strong — it cannot decode SSIDs, cell
IDs, modulation, or throughput.

```sh
python3 tools/sdr5_ctrl_test.py /dev/cu.usbmodemXXX   # raw protocol test
```
