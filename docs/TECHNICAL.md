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
  0x09  u8 cellular (1 = start the LTE sync search, 0 = stop), optional u16 LE
        centre MHz (0 = walk the band list), optional u8 PHY gain (0 = default 40,
        255 = AGC); every candidate answered with an S5CE frame
  0x0A  u32 LE centre MHz, u16 LE duration ms, u8 LPF+1, u8 gain,
        optional i8 analog BW MHz (omitted = wide), optional rate code
  0x0B  u8 on/off, u8 attenuation (0.25 dB units; 0 = keep current)
        -> toggle the development CW carrier (TX-enabled builds only)
  0x0C  u8 txiq (1 = start the paced I/Q signal, 0 = stop), u8 waveform
        (0 = two-tone comb, 1 = single tone, 2 = constant word, 3 = LTE sync),
        u16 LE tone kHz, u8 amplitude/I, i8 Q (TX-enabled builds only)
```

The device is idle (streaming off) until an ACQUIRE; it only receives commands
while idle, so it never has to receive while streaming.

### CW test carrier (development only)

Transmitter support is excluded from default release builds; use an explicit
TX-enabled development build and short conducted tests with a 30–60 dB attenuator.

`TXCW` (0x0B) keys the vendor tone generator at the currently tuned centre. The
carrier level is the vendor attenuation in **0.25 dB units**: the default is
**88 units**, which IDF's convention puts at 22 dB below the chip's ~19 dBm
conducted maximum (about -3 dBm). `byte0`: 1 = on, 0 = off; optional `byte1` sets
the attenuation (0 = keep the current level), so the level is settled by
measurement without reflashing. The menu item `TX CW TEST` does the same from the
encoder, and `tools/sdr5_tx.py PORT ON|OFF [FREQ_MHZ] [BACKOFF]` drives it over USB.

Levels measured (Board B keyed at 2450 MHz, Board A receiving at 2452 MHz, RX gain
50, frames attributed by arrival time so a frame can never be confused with a
different TX state): TX off **−70.0 dBFS** with a −71.3 dB floor (nothing emitted),
76 units **−40.0 dBFS**, 88 units **−44.9 dBFS**. So the higher attenuation reads
**4.9 dB quieter** - at least half the power, which is why 88 is the default. The
absolute dBm values remain unverified until a conducted measurement through an
attenuator anchors them. Re-keying without a full release in between makes the
level ignore the argument entirely (readings jumped between ~−15 and ~−40 dBFS), so
a level change is only meaningful after `tone(0)` + `esp_phy_test_start_stop(0)` and
a fresh key.

Measured with **Board B transmitting and Board A receiving** (Board A is the only
board that can decode cellular): keying 2450 MHz appeared at **-2.03 MHz** from a
2452 MHz receiver and keying 2456 MHz at **+3.97 MHz**, so the vendor's `chan`
argument is a whole **MHz** value on the C5, not a Wi-Fi channel number despite
the header comment. Keying settles within about **1 s**; the carrier bin stands
**25 dB above the floor** while keyed and returns to the floor after release.
Turning the carrier off calls both `esp_phy_wifi_tx_tone(0,…)` and
`esp_phy_test_start_stop(0)`, because IDF documents the latter as the way to "end
TX/RX state".

Two earlier numbers are **withdrawn**: "the tone stop alone leaves a ~16 dB
residual" and ">30 dB image rejection". Both came from runs whose frames were
attributed to phases by request order, and this device answers an `ACQUIRE` several
seconds later - so a reply can land inside the next phase's window and be counted
for the wrong TX state. All trustworthy TX numbers here attribute frames by
**arrival time** during one long capture. Image rejection and the exact release
profile still need a clean re-measurement.

TX owns the modem SRAM bank, so the transmitting board **freezes its own
capture** — the test signal is meant to be observed on the other board. Stopping
the carrier re-runs the RX prepare + DC calibration, so the display recovers.

**The emitted range is not the receiver's range.** The software clamp that used to
restrict keying to "2140–2716 MHz and 5180–5885 MHz" was removed and the real range
measured, keyed frequency by frequency (Board B transmitting, Board A receiving at
keyed + 2 MHz, TX toggled inside one long capture so frames are attributed by
arrival time):

| keyed MHz | carrier-bin change when keyed | emits? |
|---|---|---|
| 1800, 1845 | −2.0 dB, +0.1 dB | **no** |
| 2100 | −0.2 dB | no |
| 2140, 2200, 2300 | +18.0, +29.3, +20.1 dB | yes |
| 2450, 2500, 2600, 2700 | +23.6, +30.9, +31.0, +16.1 dB | yes |
| 2750, 2900, 3000, 3300 | +7.3, −0.2, +3.1, +2.5 dB | **no** |
| 4734 | −0.1 dB | no |
| 5000 | +10.8 dB | yes |
| 5100–5800 | 0…+5 dB | unresolved (real 5 GHz signals sit exactly at the measurement position, and the returned level is weaker than at 2.4 GHz) |

So the transmitter works roughly over **2140–2716 MHz** and in the 5 GHz region
(≥5000 MHz proven), while the receiver tunes 400–6000 MHz. **Cellular bands cannot
be transmitted in** — 1.8 GHz is silent — which is why the LTE-shaped test signal
lives at 2.4 GHz. Those two windows (**2140–2716** and **4734–5900 MHz**) are the
characterised ranges for *both* directions and are declared once in
`sdr5_bands.h`; nothing is blocked outside them — instead the **frequency counter
turns grey** while tuned outside, which marks the reading as experimental (the
receiver's reach down to 400 MHz was always experimental) while keying outside them
simply emits nothing. Prefer **conducted** coupling: coax plus a 30–60 dB attenuator
between the boards. Raw IQ emission is not a compliant Wi-Fi waveform, so keep
keying short, stay off the 5.6–5.72 GHz radar band, and treat a board that has run
TX code as tainted for certified use.

### Paced I/Q test signal (TX, step 2)

A single CW line cannot exercise the receiver's passband, image response or any
decoder, so `TXIQ` (0x0C, menu item `TX IQ COMB`) keys the TX chain and then feeds
baseband samples **by hand** at a CPU-paced rate. `sdr5_tx_iq.c` does this:

* `esp_phy_wifi_tx_tone(1,…)` powers the TX chain and sets the LO, then the vendor
  `phy_stop_tx_tone(1)` switches the tone generator off while leaving the chain
  powered — it clears bit 18 of `0x600a041c`/`0x600a0420`, sets bits 1..0 of
  `0x600a040c` and tail-calls `phy_dac_scale_set(1)`, which writes `0xFF` into the
  I (bits 23..16) and Q (bits 15..8) scale fields of `0x600a0c04`. So the DAC runs at
  **full scale** and the word value alone sets the emitted amplitude.
* Samples go to `0x600a0c08` (TXDC): one packed word per write, I in bits 9..0 and
  Q in bits 19..10, two's-complement 10-bit — the same layout the RX dump produces.
  Bit 26 of that register selects manual injection instead of the Wi-Fi TX FSM; bit
  25 is the band/IQ swap the PHY picked for the tuned band, so a burst preserves the
  upper bits, sets bit 26, and restores the register exactly when it ends.
* Timing comes from the CPU cycle counter: 240 MHz / 3 MS/s = exactly **80 cycles
  per sample**, and the loop waits for the deadline instead of delaying. Emitting
  runs in chunks of ~4 ms with interrupts off, then the task yields so the tick,
  flash and USB drivers keep running.
* The word table is one millisecond long (3000 samples) and its tones are whole
  multiples of 1 kHz, so chunk boundaries are seamless.

Measured with **Board B emitting at 2500 MHz, Board A receiving at 2502 MHz**, gain
50, on/off switched inside one long capture (arrival-time attribution):

| waveform | received position | level over floor |
|---|---|---|
| constant word I=250 | exactly the carrier (−2.0 MHz) | **−4.3 dBFS — at the top of the receiver's scale, never use amplitudes near full scale** |
| tone +500 kHz, 60 LSB | −1.531 MHz (i.e. 2500.5 MHz) | +36.5 dB |
| tone +500 kHz, 15 LSB | −1.531 MHz | +14.8 dB |
| tone +500 kHz, 4 LSB / 1 LSB | not distinguishable from the floor | ~0 dB |
| comb +500 kHz 12 LSB + +1200 kHz 8 LSB | −1.531 MHz and −3.250→−0.844 MHz | +13.7 dB and ~10 dB |

Two conclusions: the pacing holds (tones land on their exact offsets, not smeared),
and amplitude behaves as a linear power control — 4× amplitude measured 13 dB, as
the expected 12 dB. 60 LSB matches the CW tone at attenuation 88 (−45.4 vs −44.9
dBFS), so the default comb amplitudes (12/8 LSB) sit roughly 14 dB below that.

**The TX path inverts Q.** A tone built as an analytic signal (I = sin, Q = cos, so
it sits above the carrier) arrived *below* the carrier — at 2499.47 MHz for a
+500 kHz tone — and the +1.2 MHz tone arrived at 2498.75 MHz. That is the same
convention as the RX dump, which stores Q negated. `pack10()` therefore negates Q so
the callers can describe spectra in the usual "positive frequency = above carrier"
sense; after that fix the tones measured at 2500.5 MHz and 2501.2 MHz.

Retuning is held while an emitter runs (moving the LO mid-burst would drag the
emission away from the frequency the other board is watching), and CW and I/Q keying
are mutually exclusive — TX owns one modem SRAM bank and one LO.

#### Cellular scan band list
`cell_bands[]` in `sdr5_app.c` is the list the `CELLULAR` scan walks, one centre per
LTE band. It now holds only the bands at or above 2 GHz (**B1 2100 DL 2140 MHz, B7
2600 DL 2655 MHz**): every sub-2 GHz candidate was measured and is dead here — the
terminated-antenna sweep shows a clean RX front end, the sub-2 GHz energy is one
broadband external emitter (1.45–2.18 GHz) with no PSS anywhere, and the one band
checkable against a phone (B3, EARFCN 1600 → 1845 MHz, PCI 210) showed no downlink
reaching the antenna. Since each candidate costs minutes of on-device correlation,
dropping B2/B3/B8/B20/B28 makes the whole scan several times faster. Tuning presets
are untouched — this list only drives the cellular scan.

### LTE sync test burst (TX, step 3)

A CW line or a two-tone comb cannot exercise the sync decoder, so the emitter can
also replay a real LTE sync waveform. `tools/gen_lte_tx.py` writes
`src/main/sdr5/sdr5_tx_lte.h`: a **5 ms block (15000 samples at 3 MS/s, FFT 200 =
exactly 15 kHz spacing, normal CP)** containing **SSS in symbol 5** and **PSS in
symbol 6** - the last symbol of slot 0, which is where LTE FDD puts them - with
PSS root **u = 34** (NID2 = 0) and **SSS NID1 = 70**, i.e. **PCI 210**, the
identity of the cell the phone reports. Peak amplitude is baked at 30 LSB (the DAC
is at full scale on this path, so the LSB values are the emitted power). Repeating
the block emits PSS/SSS every 5 ms, exactly like a cell.

Why 3 MS/s: a receiver sampling that waveform at 10 MS/s sees each sync symbol as
`200 * 10/3 = 667` samples and the repetition as 50000 samples, which is precisely
what the on-device references (`sdr5_cell_tw.h`, L = 667) and the 5 ms frame timing
assume. So the receiving board needs no reference change - the received burst is
shaped like a real cell's.

Selected with `TXIQ` (0x0C) `byte1 = 3`, or the menu item `TX LTE SYNC`. The table
is const rodata (60 KB flash), so it costs no RAM, and emitting reads it directly -
safe even inside the interrupt-masked chunk, because the flash driver masks
interrupts itself during writes, so no write can be in flight.

Host-side proof (`/tmp/lte_tx_check.py` style replay of the firmware's arithmetic on
the generated block, resampled 3 -> 10 MS/s with Q stored negated like `sdr5_cell.c`):

```
convention: cos(re) +1.0000 cos(im) +1.0000
coarse u=34: peak 4.33e+13, ratio over mean 1585
fine: u=34 -> NID2=0, position 4335
5 ms periodicity: 1.000 of the first peak
SSS NID1=70 wins one symbol BEFORE the PSS hit (LTE FDD order)
```

SSS cross-correlation between neighbouring NID1 values is only ~1.2 dB apart
(36.211's SSS set is near-orthogonal, not orthogonal), so "best candidate wins" is
the correct decision rule - not a threshold.

#### The LTE references were wrong (fixed), and earlier cellular conclusions are withdrawn

`tools/gen_cell_tables.py` regenerates `sdr5_cell_tw.h`. Two defects were found and
fixed, both verified against 36.211:

1. **Subcarrier indices.** The old tables rendered the 62 sync subcarriers onto
   indices `0..61` instead of `-31..-1, 1..31` (DC unused) - a shift of +31
   subcarriers = **+465 kHz**, so every reference sat 465 kHz off-centre and could
   not correlate with a real cell's sync channel. Measured: cos ≈ 0 between the old
   tables and a correctly-mapped PSS.
2. **PSS definition.** The old PSS references were built from a length-63
   **m-sequence** with ±1 values - that is NR's PSS. LTE's PSS (6.11.3.2) is the
   **complex length-63 Zadoff-Chu** `x(n) = exp(-j·pi·u·n·(n+1)/63)`, u = 25/29/34,
   with `n = 31` dropped because it would land on DC.

Also fixed in `sdr5_cell.c`: the root-to-NID2 mapping. Roots stored in the order
{25, 29, 34} mean NID2 = {2, 1, 0}, so `NID2 = 2 - root_index` (the old code used
`(index + 1) % 3`, which swapped 25 and 29). PSS detection now also requires
**periodicity**: the same root must recur at lag `rate × 5 ms` with at least a
quarter of the first peak's power - a lone spike is not a cell.

**Consequence, stated plainly:** every earlier "no LTE cell anywhere in the band"
result was produced with those broken references, so it proves nothing about real
cells. Those conclusions are **withdrawn**; the band sweep has to be re-run with the
corrected tables before anything is claimed again. What still stands is the
terminated-antenna measurement (a clean RX front end, and the 1.45-2.18 GHz energy
arriving through the antenna).

#### Hardware decode: two more real bugs (CFO and SSS conjugation), now fixed

With the corrected references the on-device decoder still failed on the board's own
transmitted burst - PSS locked (u=34) but SSS reported nid1=102/17 instead of 70, with
peak/base 3.2 against its gate of 8. The TX table was **not** the cause: its PSS/SSS
subcarriers match the RX references at **cos = 1.0** (an earlier "cos 0.107" reading
came from comparing against the *conjugate* reference, which is the wrong comparison -
see below). Two independent bugs were found by replicating the firmware's exact integer
arithmetic on the host and confirmed on hardware:

1. **Carrier frequency offset.** Board A and board B run on independent crystals; the
   measured offset at 2.5 GHz is **~34 kHz**. A sync symbol is 667 samples, so 34 kHz is
   several full phase turns across one symbol - the 667-tap SSS matched filter then
   suffers a Dirichlet (sinc) loss of ~9x, which is exactly the missing peak/base.
   PSS survived only because its gate is looser (16x over the mean). Fix:
   `sdr5_cell_cfo_estimate()` slides the **non-conjugate** PSS correlation over both
   symbol position (anchor ±96, step 4 - with a large offset the PSS correlation peak
   sits tens of samples off the true symbol, so a fixed window locks onto a Dirichlet
   alias) and frequency (coarse ±120 kHz step 2 kHz, fine ±2 kHz step 200 Hz); then
   `sdr5_cell_derotate()` multiplies the window by the conjugate ramp in place (Q32
   phase accumulator, 256-entry Q15 tables in the new const-flash `sdr5_trig.h`).
   On the real capture the estimator returned **-34 000 Hz**, the measured offset.
2. **SSS conjugation mismatch.** `sdr5_cell_capture` stores `s_iq = I - j*Q_raw`,
   which is the **conjugate** of the received baseband (the Q negation done at `pack10`
   and in the IQ dump is undone at capture). A matched filter must therefore correlate
   **non-conjugate** (`sum z*ref`) to line up with a conjugated signal. The PSS pass
   already did this - which is why it found u=34 correctly - but the SSS pass used the
   conjugate form (`sum z*conj(ref)`), which is only right for a non-conjugated signal,
   so on this buffer it maximised over the wrong group. Making SSS non-conjugate,
   identical arithmetic to PSS, fixed it. On the host: conjugate gave nid1=17 ratio 2.9
   (rejected); non-conjugate gave nid1=70 ratio 13.7 (accepted, PCI 210).

A useful diagnostic rule fell out of this: **two correlation stages that disagree on
conjugation can never both decode the same buffer.** PSS locking while SSS failed was
the clue. Hardware now answers `S5CE pci=210 nid1=70 nid2=0 flags=0x03` at 2515 MHz
(2500 MHz carries strong external energy at the centre bin and is unsuitable).

`0x09` with a MHz argument probes one centre frequency. The receiver tunes in whole
MHz, while an LTE carrier sits anywhere on the 100 kHz EARFCN raster - so a real cell
is almost never exactly centred. The detector covers that with the wide search below.

#### Wide frequency-offset search (off-centre carriers)

The narrow CFO trim spans only ±120 kHz, but whole-MHz tuning can put the carrier up
to ±500 kHz off DC, and the test emitter has been driven ±1 MHz. Crucially, the
Zadoff-Chu PSS correlation is **invariant to carrier offset** (ideal periodic
autocorrelation), so `find_pss` locks even a MHz away - it is the SSS (a plain BPSK
sequence) that dies, which is what triggers the rescue:

1. **Narrow path** (always first): PSS → CFO estimate (±120 kHz) → derotate the SSS
   window → SSS matched filter. If the SSS gate passes, done.
2. **Wide rescue** (only when the SSS gate rejects): re-capture a clean buffer (the
   narrow pass already derotated a window of the first one), then:
   - *anchor*: lag autocorrelation `z[p+k]·conj(z[p+k+lag])` - the offset is a
     constant phase factor, so the magnitude is exactly offset-immune. The lag is
     searched 4–9 ms in 0.2 ms steps: a real cell repeats its sync every 5 ms, the
     CPU-paced test emitter every ~8.2 ms (flash reads while interrupts are masked
     slow the pacing below 3 MS/s).
   - *offset estimate*: full 667-tap derotated-PSS correlation over a ±1.25 MHz grid
     at 15 kHz, position ±1100 around the anchor at stride 8, all 3 roots; refined
     ±7.5 kHz / 500 Hz. Full taps matter: a 134-tap partial correlation is not
     discriminative (TX chunk-edge artifacts beat the true replica ~200×).
   - *verification*: the same (hz, root) must reproduce at pos ± lag (searched ±100
     for the emitter's per-chunk pacing jitter). A greedy 2-D grid otherwise locks
     spurious peaks that are stronger than the true one.
   - then derotate the whole buffer and re-run PSS → CFO → SSS.

Measured on hardware (emitter keyed at 2515 MHz): probe 2516 → `wide est -1039500
Hz` → SSS 15.1× → PCI 210; probe 2514 → `wide est +959500 Hz` → SSS 14.8× → PCI 210.
Validated on the host against the real capture at ±1 MHz / −500 kHz / +250 kHz
offsets (`/tmp/sim_wide.py` mirrors the firmware grids exactly).

Result frame to the host, one per candidate searched:

```
"S5CE" | status u8 (0 = search ran, 1 = capture failed) | freq u32 LE MHz |
       pci i16 | nid1 i16 | nid2 i16 | flags u8 (bit0 pss, bit1 sss, bit2 mib,
       bit3 plmn) | bw_rbs u8 | mcc i16 | mnc i16 | crc32 LE over the preceding bytes
```

`0x09` with a MHz argument probes one centre frequency (the detector correlates
baseband; see the wide search above for off-centre carriers), which is how the
test burst is validated at a few MHz away.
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

**Internal-RAM budget — why a scan can _find_ networks yet still report failure.**
This build runs with the internal heap nearly empty: the Wi-Fi driver/PHY plus the SDR
app's static allocations consume most of the C5's internal SRAM.
`esp_wifi_scan_get_ap_records()` needs an internal-RAM burst to copy the driver's cached
results out, and with the heap exhausted it returns `ESP_FAIL` even though the scan
already found the networks — the app then shows "SCAN FAIL". The cellular feature's extra
internal BSS (`s_re`/`s_im` DSP scratch) was the last straw that pushed an already-tight
heap under that threshold. Fix: keep both result buffers out of internal BSS — the
persistent AP array `sdr5_ap_t s_aps[SDR5_SCAN_MAX]` (~3.5 KB) and the transient
`wifi_ap_record_t` list come from **PSRAM** (`MALLOC_CAP_SPIRAM`), returning ~3.4 KB of
internal heap for the driver's burst (free internal at the call 167 B → ~4.9 KB; `er`
257 → 0). `s_aps` is allocated _lazily in `sdr5_scan_start()`, not at boot_ — a
`MALLOC_CAP_SPIRAM` allocation during early boot hangs the board, whereas at scan time
PSRAM is already proven working. Board B (mini) has no PSRAM, so both fall back to
`MALLOC_CAP_INTERNAL`; that is net-neutral there, because moving `s_aps` out of BSS frees
exactly the bytes the heap then allocates.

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
