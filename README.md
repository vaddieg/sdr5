# 400 MHz–6 GHz spectrum analyzer based on ESP32-C5

Pocket spectrum analyzer + waterfall for the **Seeed Studio XIAO-ESP32-C5**,
using the chip's own Wi‑Fi radio as the receiver (no extra RF hardware). Built
on [ESPARGOS/esp-sdr](https://github.com/ESPARGOS/esp-sdr).

Features:

- 2.4" ST7789V 240×320 display — live spectrum + scrolling waterfall
- EC11 rotary encoder + push button
- Tuning **400 MHz – 6 GHz**; spans 5/10/20/40/80 MHz and sweep spans
  240/480/960/1920 MHz
- Presets: Wi‑Fi (2.4 + 5 GHz incl. DFS ch 52/100), LoRa, satellite, cellular, FPV 1.3 GHz
- **Guard mode** — detect a *new* signal, with per‑band patterns (WIDE / NARROW /
  INTERMITTENT / HUNT / **RADAR**)
- AGC or fixed gain (fixed gain uses an absolute dBFS scale)
- Buzzer feedback (encoder ticks + detection chirp), Sound toggle
- Deep‑sleep power‑off, battery level, brightness + sound remembered (NVS)
- Streams spectra over USB to a Phase‑2 desktop app

Wiring, project structure, the serial protocol, the desktop app, and the
planned Mini ESP32-C5 (280×240, no PSRAM) variant are in
[docs/TECHNICAL.md](docs/TECHNICAL.md).

## Hardware

| Part | Notes |
| --- | --- |
| XIAO-ESP32-C5 | [Seeed](https://www.seeedstudio.com/Seeed-Studio-XIAO-ESP32C5-p-6609.html), 8 MB flash |
| TFT SPI ST7789V 2.4" 240×320 (8‑pin) | DC/CS/SCK/MOSI/RST/BL |
| Rotary encoder EC11 with push button | A/B/SW + VCC/GND |
| Passive piezo buzzer + 100 Ω | encoder ticks + detection chirp (LEDC PWM) |

## Build & flash

Requires git and Python 3.10+; the script clones/installs the rest.

```sh
./build.sh xiao       # build the XIAO-ESP32-C5 (the default if omitted)
./build.sh mini       # build the Mini ESP32-C5 variant (280x240, no PSRAM)
./build.sh xiao flash /dev/cu.usbmodemXXX
./build.sh mini flash /dev/cu.usbmodemXXX

# Flash uses --after no-reset, then verify_boot.py performs the proven DTR/RTS
# reboot and checks the boot log plus a valid SET_FREQ ACK.
```

Use the scripted flash commands above for a safe flash. They select the correct
flash size, leave the board in the download bootloader with `--after no-reset`,
and run `tools/verify_boot.py` for the DTR/RTS reboot and ACK check.

## Using it

| Control | Action |
| --- | --- |
| Turn | tune ±1 MHz / detent (×10 after ~8 s of continuous scroll; reverts after 4 s idle) |
| Press (short) | open menu / activate item |
| Press (hold ≥ 0.8 s) | close menu, or pause/resume |

Menu: **Presets**, **Span**, **Gain** (AGC by default; fixed 10–80 steps),
**Peak hold**, **Ref level**, **Brightness**, **Sound** (buzzer on/off),
**Bandwidth/LPF/DC notch**, **Guard mode**, **Detect**
(WIDE / NARROW / INTERMITTENT / HUNT / RADAR), **User presets** 1–8,
**Power off** (deep sleep; wake on button).

**Guard mode** learns a per‑bin baseline (so static spurs don't count), then
flags anything that rises above *its own* baseline. The **Detect** pattern sets
the level/width/steadiness thresholds; **RADAR** is the highest‑margin pattern
and the default on the DFS presets (ch 52 / 100).

Notes:

- Levels are uncalibrated dBFS — compare signals, don't measure them.
- Fixed gain shows an absolute dBFS scale (bottom −65, top 0, shifted by Ref);
  AGC tracks the floor.
- The C5 locks best around 2.4 GHz and 5 GHz.
- Good first tests: Wi‑Fi channels (2.4 GHz ISM preset, or 5 GHz ch 36 / 52 /
  100 / 149 / 161), a microwave on the 2.4 GHz ISM preset.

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
