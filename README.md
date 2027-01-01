# 400 MHz–7.125 GHz spectrum analyzer based on ESP32-C5

Pocket spectrum analyzer + waterfall for the **Seeed Studio XIAO-ESP32-C5**,
using the chip's own Wi‑Fi radio as the receiver (no extra RF hardware). Built
on [ESPARGOS/esp-sdr](https://github.com/ESPARGOS/esp-sdr).

Features:

- 2.4" ST7789V 240×320 display — live spectrum + scrolling waterfall
- Easy rotary encoder controls
- Tuning **400 MHz – 7125 MHz** (incl. experimental Wi-Fi 6E); spans 5/10/20/40/80 MHz and sweep spans
  240/480/960/1920 MHz
- Presets: Wi‑Fi (2.4 + 5 GHz incl. DFS ch 52/100), LoRa, satellite, cellular, FPV 1.3 GHz
- **Guard mode** — detect a *new* signal, with per‑band patterns (WIDE / NARROW /
  INTERMITTENT / HUNT / **RADAR**)
- AGC or fixed gain (fixed gain uses an absolute dBFS scale)
- Buzzer feedback
- Deep‑sleep power‑off, battery level, brightness + sound remembered (NVS)
- Streams spectra over USB to a Phase‑2 desktop app

Wiring, project structure, the serial protocol, and the desktop app are in
[docs/TECHNICAL.md](docs/TECHNICAL.md). The Mini ESP32-C5 variant is also
available (280×240, no PSRAM).

## Supported frequency ranges

<img src="docs/frequency-map.svg" alt="ESP32-C5 RX frequency coverage map" width="900">

Tuning remains possible across **400–7125 MHz**, but the UI marks only windows
where the C5 VCO capacitor calibration converges on Board A (50 Ω):
**1842–2037**, **2130–2725**, **2825–4148**, and **5175–7125 MHz**. Coloured
gaps are excluded because the 8-bit fine capacitor register (`0x63:11`)
saturates — `0xff` (required capacitance exceeds 8 bits) in 1250–1675,
2038–2129 and 4150–5174 MHz, or `0x00` with the coarse bank pinned in
2750–2824 MHz. Below 1250 MHz the radio falls back to a coarse-bank regime
with 3 MHz PLL reference spurs (a real 869.618 MHz LoRa signal was not
received); 4000/4001 MHz is the hard band-0/band-1 edge (reference divider
9→12, 5 GHz LO path activates). Gated `libphy.a` cap-constant patches could
not remove these gaps. Above 6000 MHz (including Wi‑Fi 6E up to 7125 MHz) only 50 Ω register and
noise-floor response are verified; no 6 GHz test signal was available for
sensitivity validation, so treat 6E reception as experimental. Full register
evidence: [docs/C5-PHY.md](docs/C5-PHY.md).

<img src="docs/c5-mini-assembled.png" alt="Assembled Mini ESP32-C5 variant" width="300">

## Hardware

| Part | Notes |
| --- | --- |
| XIAO-ESP32-C5 | [Seeed](https://www.seeedstudio.com/Seeed-Studio-XIAO-ESP32C5-p-6609.html), 8 MB flash; onboard Li-ion charge controller |
| TFT SPI ST7789V 2.4" 240×320 (8‑pin) | DC/CS/SCK/MOSI/RST/BL |
| Rotary encoder EC11 with push button | A/B/SW + VCC/GND |
| Passive piezo buzzer + 100 Ω | encoder ticks + detection chirp (LEDC PWM) |
| Battery | a single flat Li-ion cell |

## Build & flash

Requires Git and Python 3.10+; the script clones/installs the rest.

```sh
./build.sh xiao       # build the XIAO-ESP32-C5 (the default if omitted)
./build.sh mini       # build the Mini ESP32-C5 variant (280x240, no PSRAM)
./build.sh xiao flash /dev/cu.usbmodemXXX
./build.sh mini flash /dev/cu.usbmodemXXX

# Flash uses --after no-reset, then verify_boot.py performs the proven DTR/RTS
# reboot and checks the boot log plus a valid SET_FREQ ACK.
```
XIAO-ESP32-C5 rev 1.0 has a known issue with entering a boot loop after
flashing. To recover, unplug it from USB for a few seconds and plug it back in.

## Using it

| Control | Action |
| --- | --- |
| Turn | tune ±1 MHz / detent (×10 after ~8 s of continuous scroll; reverts after 4 s idle) |
| Press (short) | open menu / activate item |
| Press (hold ≥ 0.8 s) | close menu, or pause/resume |

Menu: **Presets**, **Span**, **Gain**,
**Peak hold**, **Ref level**, **Brightness**, **Sound**,
**Bandwidth/LPF/DC notch**, **Guard mode**, **Detect**
(WIDE / NARROW / INTERMITTENT / HUNT / RADAR), **User presets** 1–8,
**Power off** (deep sleep; wake on button).

## Layout

```
sdr5/
├── README.md
├── case.scad                     # enclosure (OpenSCAD)
├── build.sh                      # one-shot build (IDF + esp-sdr + patch)
├── sdkconfig.defaults.sdr5       # 8 MB flash / PSRAM for the XIAO-C5
├── sdkconfig.defaults.sdr5mini   # 4 MB flash / no PSRAM, board B selection
├── docs/TECHNICAL.md             # wiring, structure, serial protocol, app
├── src/main/sdr5/                # OUR CODE — the front end (source of truth)
├── patches/sdr5-c5.patch         # build recipe (self-contained)
├── app/                          # Phase-2 desktop app (Python)
├── tools/                        # protocol test tools
└── esp-sdr/                      # UPSTREAM (cloned by build.sh, gitignored)
```

## License

esp-sdr is GPL‑3.0‑or‑later; the code in `src/` builds on it and is therefore
released under **GPL‑3.0‑or‑later** as well.
