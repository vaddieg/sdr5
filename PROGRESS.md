# SDR5 — working state (handoff)

Snapshot for the move to the Linux agent host. Everything below is true as of the
commit that carries this file (branch `cellular`).

## What the project is

A pocket SDR + 2.4/5 GHz analyser on **ESP32-C5**, with two boards working as a pair:

| board | hardware | role now | USB port (macOS) |
|---|---|---|---|
| **A** | Seeed XIAO ESP32-C5, 2.2" ST7789V 320×240, 8 MB PSRAM | **receive + cellular decode** | `/dev/cu.usbmodem11101` |
| **B** | Mini ESP32-C5 devboard, 1.69" ST7789V 280×240, **no PSRAM** | **transmit (test signal)** | `/dev/cu.usbmodem11201` |

On Linux the ports will be `/dev/ttyACM*` (or `ttyUSB*`); the scripts take the port as
an argument, so nothing else has to change. TX and RX cannot run on one board (shared
modem SRAM bank + LO), so the transmitting board freezes its own capture and the
signal is always observed on the other board.

## Build / flash

```sh
./build.sh            # full board A  -> esp-sdr/build/
./build.sh mini       # mini board B   -> esp-sdr/build-mini/
cd esp-sdr && . ~/esp/esp-idf/export.sh
idf.py -B build      -p <portA> flash
idf.py -B build-mini -p <portB> flash
```

* `idf.py` must run from `esp-sdr/`, not the repo root.
* `build.sh` copies `src/main/sdr5/*.{c,h}` into `esp-sdr/main/sdr5/` and patches the
  pinned upstream tree. `src/main/sdr5/` is the **source of truth**; `esp-sdr/` is a
  separate repo pinned at `3ab3b65bb62f2d9427ee33c2c3b627427e729294`.
* Pins inside `build.sh`: `ESP_SDR_COMMIT=3ab3b65b…`, `IDF_COMMIT=25fe69f946311abdaf9ad56591f25fedbc20ac98`
  (ESP-IDF v6.1-dev), `IDF_DIR=${IDF_DIR:-$HOME/esp/esp-idf}`.
* **After every code change**: `cd esp-sdr && git add -A && git diff --cached HEAD > ../patches/sdr5-c5.patch`
  and verify it applies on a fresh no-checkout clone of `3ab3b65b…`:
  `git clone --no-checkout … && git checkout 3ab3b65b… && git apply --check ../patches/sdr5-c5.patch`.
  Current patch: **36 277 lines**, verified clean.
* Board B: delete `esp-sdr/build-mini/sdkconfig` whenever `sdkconfig.defaults.sdr5mini` changes.
* Board sizes now: A `1 140 784` B, B `947 328` B. Board A's app partition is 4 MB
  (cellular flash tables live in rodata — the C5 BSS guard
  `ASSERT(_bss_end <= 0x40820000)` rejects putting them in RAM).

## Git state

* remote `git@github.com:vaddieg/sdr5.git`
* `main` = `8082d65` (clean baseline, == origin/main)
* `cellular` = current branch, where all TX + cellular work lives:
  `84ca836` cellular split → `d30eba1` build.sh branch-aware patching → `19cce11` TX step 1
  → `29a8db8` Board B boot-fix (2 KB USB ring + Wi-Fi pool cuts) → `b81873a` `chan` = whole MHz
  → `40682ea` clamp removed + emitted range measured, backoff 76→88 → `d3adc7c` grey frequency
  counter → `d4eb7a6` TX step 2 paced I/Q → then step 3 + reference fixes (this commit)
* `calib` = `7608c68` (parked calibrations 1/2/4 — no visible improvement, not shipped)
* Only `main` was pushed so far.

## Feature list (device)

Spectrum + waterfall with FFT/waterfall speed modes, sweep spans (240/480/960/1920 MHz
stitched), presets (Wi-Fi 5 GHz channels, sub-GHz, FPV), encoder tuning with burst
speed-up, guard/HUNT/RADAR detection, fixed-gain absolute dBFS vs AGC, Wi-Fi SSID scan
(`S5S1`), battery, buzzer, deep-sleep power-off, NVS settings, IQ dump (`S5IQ`),
cellular LTE search (Board A), TX test paths below. Menu scrolls (17 rows).
The frequency counter turns **grey** outside the characterised windows
(`sdr5_bands.h`: **2140–2716 MHz** and **4734–5900 MHz**) — tuning is never blocked.

## TX test signal — measured facts

**Step 1, CW tone** (`sdr5_tx.c`, `TXCW` 0x0B, menu `TX CW TEST`):
`esp_phy_wifi_tx_tone(start, chan, backoff)` where **`chan` is whole MHz** on the C5
(despite the IDF header comment). Key with `esp_phy_test_start_stop(3)` before, stop
with `tone(0)` + `esp_phy_test_start_stop(0)`. Default backoff **88** (measured 4.9 dB
quieter than 76 ⇒ ≥ half the power). Keying settles in ~1 s. Emitted range (measured,
frequency by frequency): 2140/2200/2300/2450/2500/2600/2700 and 5000 MHz emit;
**1800/1845/2100/2750/2900/3000/3300/4734 are silent** ⇒ cellular bands cannot be
keyed, so the LTE test signal lives at 2.4/2.5 GHz. No software clamp — out-of-range
keying just emits nothing.

**Step 2, CPU-paced I/Q** (`sdr5_tx_iq.c`, `TXIQ` 0x0C, menu `TX IQ COMB`):
* TXDC register `0x600a0c08`: one packed sample per write, **I bits 9..0, Q bits 19..10**
  (same layout as the RX dump). **Bit 26** = manual injection, bit 25 = band IQ swap —
  bursts preserve the upper bits and restore the register exactly.
* `phy_stop_tx_tone(1)` (private blob symbol) leaves the chain powered and calls
  `phy_dac_scale_set(1)` → writes `0xFF` into I (bits 23..16) and Q (bits 15..8) of
  `0x600a0c04` ⇒ **DAC at full scale ⇒ the word LSB value is the power control**.
* Timing = CPU cycle counter: 240 MHz / 3 MS/s = exactly 80 cycles/sample; emitting runs
  in ~4 ms interrupt-masked chunks then yields. The word index wraps, so a cyclic table
  plays seamlessly. Reading the table from flash inside the chunk is safe (the flash
  driver masks interrupts itself during writes, so no write can be in flight).
* Measured (B emits 2500 MHz, A receives 2502 MHz, gain 50, arrival-time attribution):
  tone 60 LSB = **−45.4 dBFS**, 15 LSB = **−58.5 dBFS**, 4/1 LSB = invisible, constant
  word 250 LSB = **−4.3 dBFS (top of the receiver's scale — never use near-full scale)**.
  ×4 amplitude measured 13 dB ⇒ linear. Default comb amps 12/8 LSB ≈ −59 dBFS.
* **The TX path inverts Q**: an analytic tone (+500 kHz) arrived *below* the carrier
  (2499.47 MHz). `pack10()` negates Q, after which tones measured at 2500.5 / 2501.2 MHz.

**Step 3, LTE sync burst** (`sdr5_tx_lte.h` generated by `tools/gen_lte_tx.py`, `TXIQ`
`byte1 = 3`, menu `TX LTE SYNC`, kind 3 needs no RAM — const rodata, 60 KB flash):
5 ms / 15000 samples at **3 MS/s, FFT 200 ⇒ exactly 15 kHz spacing**, normal CP
(symbol 0 and 7 of each slot get CP 16, others 14 ⇒ slot = 1500 samples), **SSS in
symbol 5 (pos 1072), PSS in symbol 6 (pos 1286 = end of slot 0)** as LTE FDD does,
**PSS root u = 34 (NID2 = 0)**, **SSS NID1 = 70 ⇒ PCI 210** (the identity the phone
reports), peak amplitude baked 30 LSB, Q negated. Received at 10 MS/s the sync symbol
is 667 samples and the period 50000 samples — exactly what the firmware references use,
so the receiving side needs no reference change.
Host-side replay of the firmware arithmetic: cos(re/im) **+1.0000** against the flash
references, coarse PSS picks u=34 with ratio **1585** over the mean, **5 ms periodicity
1.000**, and SSS for NID1=70 wins one symbol *before* the PSS hit. SSS neighbours only
differ by ~1.2 dB (36.211's SSS set is near-orthogonal) ⇒ best-candidate-wins is right.

**Step 3 CONFIRMED on hardware: the on-device decoder returns PCI 210.**
`tools/lte_hw_test.py /dev/cu.usbmodem1101 /dev/cu.usbmodem1201 60` at **2515 MHz**
(2500 MHz carries strong external energy): B keys `TXIQ kind 3`, A probes `CELLULAR`
0x09 (gain 60) and answers `S5CE status=0 freq=2515 pci=210 nid1=70 nid2=0 flags=0x03`
(×3). Console: `pss … root=2 clusters=1 clag=8204us found=1` then
`sss nid2=0 nid1=70 sf=0 peak/base=14.1 ok=1`. Two real bugs blocked this — **neither
was the TX table**, which is correct (its PSS/SSS subcarriers match the RX references
at cos = 1.0; an earlier "broken table / cos 0.107" read came from comparing against
the *conjugate* reference):

1. **CFO.** The two boards run independent crystals; ~14 ppm at 2.5 GHz is ~34 kHz.
   Over one 667-sample sync symbol that is several phase turns, costing the SSS matched
   filter ~9× (Dirichlet loss ⇒ peak/base 3.2 < the 8 gate) while the looser PSS gate
   still passed. Fix: `sdr5_cell_cfo_estimate()` slides the *non-conjugate* PSS
   correlation (detected root — valid for every NID2) over position (anchor ±96, step 4)
   and frequency (±120 kHz step 2 kHz, then ±2 kHz step 200 Hz); `sdr5_cell_derotate()`
   removes the ramp in place. Q32 phase accumulator + 256-entry Q15 tables in the new
   `sdr5_trig.h` (**const flash** — `tools/gen_trig.py`; the C5 BSS guard leaves ~170 B,
   and the SSS `re/im` scratch buffers are reused for the derotated reference).
2. **SSS conjugation mismatch.** `sdr5_cell_capture` stores `s_iq = I − j·Q_raw`, the
   **conjugate** of the received baseband. The PSS pass is non-conjugate (`Σ z·ref`) so
   it locked correctly (u=34), but the SSS pass was conjugate (`Σ z·conj(ref)`) — only
   correct for a non-conjugated signal — so on this buffer it picked the wrong group
   (nid1=102/17, never 70). Fix: SSS is now non-conjugate too, identical arithmetic to
   PSS. Validated end-to-end on the host (synthetic burst *and* the old 2515 MHz
   capture): conjugate → nid1=17 ratio 2.9; non-conjugate → nid1=70 ratio 13.7, PCI 210.

## Cellular — what was fixed here (important)

`tools/gen_cell_tables.py` regenerates `sdr5_cell_tw.h`. Two real defects were found:

1. Sync subcarriers were mapped to indices **0..61** instead of **−31..−1, 1..31**
   (DC unused) ⇒ every reference was shifted by **+465 kHz** and could not correlate
   with a real cell. Measured cos ≈ 0 between old tables and a correct PSS.
2. PSS references were a **real-valued length-63 m-sequence** — that is **NR's** PSS.
   LTE PSS is the **complex length-63 Zadoff-Chu** `exp(-j·pi·u·n·(n+1)/63)`,
   u = 25/29/34, `n = 31` dropped (DC).

Also fixed in `sdr5_cell.c`: **root → NID2 mapping** (roots {25,29,34} mean NID2 {2,1,0}
⇒ `NID2 = 2 - root_index`; the old `(index+1)%3` swapped 25/29), and PSS detection now
requires **5 ms periodicity** (`lag = rate_mhz × 5000` samples, ≥ ¼ of the first peak)
on top of the peak-vs-mean gate. `sdr5_cell_scan(freq, gain, result)` takes a gain now.
`CELLULAR` 0x09 accepts a single-frequency probe + gain, supports stop, and each
candidate answers with an **`S5CE`** frame (see `docs/TECHNICAL.md`). The band list
`cell_bands[]` is cut to **B1 2140 + B7 2655** (sub-2 GHz candidates measured dead, and
each candidate costs minutes of correlation) — tuning presets were NOT touched.

**Retraction:** all earlier "no LTE cell anywhere / no PSS anywhere" results were made
with the broken references ⇒ they prove nothing and are withdrawn. Still valid: the
50 Ω-terminated sweep (RX front end clean; the 1.45–2.18 GHz broadband energy arrives
through the antenna). Re-run the band sweep with the corrected tables before claiming
anything about real cells.

## Protocol (short)

Command frame: `S5C1` + cmd u8 + len u8 + args + CRC32LE (`esp_rom_crc32_le` = `zlib.crc32`
over the body). ACK: `S5A1` + cmd + status + CRC32 over those 2 bytes (10 B).

```
0x01 u32 LE MHz | 0x02 u8 span idx | 0x03 u8 gain (255=AGC) | 0x04 u8 run
0x06 u16 LE n_frames, u32 LE MHz, u8 span idx, u8 gain  -> ACQUIRE
0x07 u8 usb | 0x08 scan | 0x09 u8 on/off, u16 LE MHz, u8 gain (cellular)
0x0A iqdump | 0x0B u8 on/off, u8 backoff (CW) | 0x0C u8 on/off, u8 kind (0 comb,
       1 tone, 2 constant word, 3 LTE sync), u16 LE kHz, u8 amp, i8 Q
```

Frames: `S5D1` spectrum (freq Hz u32, span Hz u32, n u16, n×i16 dBFS, crc32 over all),
`S5S1` Wi-Fi, `S5CE` cellular result, `S5IQ/S5ID/S5IE` raw IQ. Device is idle (streaming
off) until an ACQUIRE; opening the port **resets** the board (boot log appears on the
same port — console logs are readable there, useful for `pss peak=… periodic=…` lines).

## Diagnostic rules that keep biting

* **Attribute TX/RX phases by arrival time inside one long capture** — `ACQUIRE` replies
  arrive seconds later (>9 s after big frequency jumps), so request-order attribution is
  wrong. Two numbers were withdrawn because of it (tone-stop residual, ">30 dB image").
* `ACQUIRE` `n_frames` is **little-endian u16** — `[4,0]` means 4, not 1024.
* A carrier exactly at the receiver's centre is **erased** by mean subtraction + DC notch
  ⇒ receive ~2 MHz off-centre. But cellular detection correlates *baseband*, so there the
  receiver must sit **exactly** on the carrier.
* While a cellular scan runs, spectrum streaming is suppressed (until 0x09 byte0=0 stops
  it or the list finishes).
* USB ports vanish intermittently ⇒ any long test needs reconnect logic (`tools/lte_hw_test.py`
  has it, including re-keying the TX board after its reboot).
* **Deep sleep unpowers the C5's digital GPIO domain**: every pad config (LEDC
  routing, level, pulls) vanishes and the pins float while the panel keeps its
  LDO supply — that was the power-off backlight bug (0.7 V leaked onto Board B's
  BLK/IO15). Fix: latch pads with `gpio_hold_en()` before `esp_deep_sleep_start()`
  (the C5 keeps holds through deep sleep per pin — `SOC_GPIO_SUPPORT_HOLD_SINGLE_IO_IN_DSLP`,
  there is no global `gpio_deep_sleep_hold_en()`), and `gpio_hold_dis()` them at
  init because config writes to a held pad are silently ignored.
* Single captures are not evidence; instrumentation via `--wrap`, never edit the PHY blob.
* **A Wi-Fi scan can _find_ networks yet still report "SCAN FAIL"**: `get_ap_records()`
  needs an internal-RAM burst, and this build runs with the internal heap nearly empty
  (Wi-Fi driver/PHY + app statics; the cellular `s_re`/`s_im` BSS was the last straw). At
  ~167 B free it returns `ESP_FAIL` despite 24–30 APs found. Fix: keep `s_aps`/`recs` in
  PSRAM, allocated _lazily at scan start_ (a boot-time `MALLOC_CAP_SPIRAM` alloc hangs the
  board). Board B (no PSRAM) falls back to SRAM — net-neutral. See docs/TECHNICAL.md.
* **The ZC PSS correlation is offset-invariant** — it locks even a MHz off-centre, so
  `find_pss` succeeding does NOT mean the carrier is centred. The SSS (plain BPSK) is
  what exposes a large carrier offset; the wide rescue triggers on SSS rejection, not on
  PSS failure. Never gate an off-centre carrier search on PSS failure.

## Linux host state (recreated here)

* `.venv` recreated (pyserial 3.5 + numpy + pillow); apt deps + ESP-IDF installed:
  `~/esp/esp-idf` @ `25fe69f9` (submodules complete), toolchain via `install.sh esp32c5`
  (aarch64 works). `esp-sdr/` cloned @ `3ab3b65b` + esp-dsp submodule, patch applied,
  `patched_from.txt = cellular`.
* Board B flashed from this host and verified (boot log + confirmed power-off fix).
  Only one board attached at handoff time (`/dev/ttyACM0` = Board B).
* On Linux a plain port open does **not** always reset the USB-JTAG board — pulse
  DTR+RTS high then low (like esptool `--after hard-reset`) to get the boot log.

## Next steps (in order)

1. **Step 3 hardware decode: DONE** — the on-device detector returns PCI 210 at
   2515 MHz (CFO estimate + de-rotation, SSS made non-conjugate; see above). The decode
   chain PSS → CFO → SSS → PCI is proven end-to-end on hardware.
1b. **Wide frequency-offset search: DONE** — the receiver tunes in whole MHz but a real
   cell sits anywhere on the 100 kHz raster. Because the Zadoff-Chu PSS correlation is
   offset-invariant, `find_pss` locks even a MHz off-centre; it is the SSS that dies.
   The scan now tries the narrow path first and, on SSS rejection, re-captures and runs
   a wide search (lag-autocorrelation anchor 4–9 ms → full-tap derotated-PSS grid
   ±1.25 MHz → periodicity verification → derotate whole buffer → re-run). Verified on
   hardware: emitter at 2515 MHz decodes at probe 2516 (+1 MHz, est −1039.5 kHz) and
   2514 (−1 MHz, est +959.5 kHz), both PCI 210. This removes the "centre-probe can't
   find real cells" blocker for blind scanning. See docs/TECHNICAL.md.
1c. **Step 4 hardware decode: PBCH/MIB — DONE.** The on-device decoder now recovers the
   MIB from PBCH. On hardware: `S5CE status=0 freq=2515 pci=210 nid1=70 nid2=0
   flags=0x07` with `bw=25` (the test cell's 25 PRB / SFN 17), console `mib ok (phase
   N): 1 antenna port(s), 25 PRB, sfn 17`. Chain: PSS anchor → narrow CFO (grid +
   two-occurrence phase refinement, ±1 kHz guard) → full-span de-rotation → SSS as the
   quality gate → PBCH DFT (72 central subcarriers, generated Q6 tables) → per-frame
   port-0 CRS channel estimate (slot0 l0 + slot1 l0) → linear interpolation → QPSK
   demod → Gold de-scramble → rate-match combine (16×) → tail-biting Viterbi (64 states)
   → CRC-16 with antenna-port masks. Two real bugs blocked this: (1) the rate-matched
   1920-bit stream is split into four 480-bit segments and the capture start is
   arbitrary, so the first detected PSS can sit anywhere in the segment cycle — the
   decoder now collects up to 7 anchors and tries each of the four cycle phases, letting
   the CRC pick the one whose first anchor carries segment 0 (phases 0–2 fail, the true
   phase passes); (2) the CFO grid argmax jitters several kHz at weak SNR, so a
   phase-based refinement (phase difference of two PSS occurrences over Δt) pins it,
   gated to ±1 kHz so a spurious second peak can never override the grid. All integer
   (no FPU on the C5). Host references: `tools/pbch_sim.py` (float reference, 7/7) and
   `tools/pbch_ccheck.py` (bit-exact mirror of the C pipeline, 6/6).
1d. **SIB1 UPER parser — DONE (host-validated).** `src/main/sdr5/sdr5_sib1.c` is a pure
   integer UPER decoder for the SIB1 transport block (PLMN list with MCC inheritance,
   2/3-digit MNC, TAC, 28-bit cell ID, barred/intra-freq, CSG, q-RxLevMin(+offset),
   p-Max, band, scheduling window/period/SIB mapping, TDD, value tag). The exact UPER
   conventions were pinned down against **asn1tools** (Wireshark's engine) and the
   36.331 V11.3.0 ASN.1: (a) a SEQUENCE encodes presence bits for *all* its OPTIONAL
   members first, in declaration order, then the present members; (b) `SEQUENCE OF
   SIZE(min..max)` encodes `(count−min)` in `bit_length(max−min)` bits; (c) an
   ENUMERATED **with an extension marker (`...`)** is 1 marker bit + `bit_length(n−1)`
   (so SIB-Type is 5 bits, not 4); (d) MCC/MNC digits are 4-bit BCD. Ranges from the
   ASN.1: Q-RxLevMin `−70..−22` (6 bits), p-Max `−30..33` (6 bits), band `1..64` (6),
   tag `0..31` (5). Reference decoder `tools/sib1_uper_ref.py` (12/12 vs asn1tools)
   and the C port validated by `tools/sib1_c_test.c` + generated `tools/sib1_vectors.h`
   (12/12). `tools/gen_sib1_vectors.py` regenerates the vectors.
   **Still to do:** the SIB1 *PHY* chain (PDCCH SI-RNTI search → PDSCH QPSK → turbo →
   CRC → SIB1 RBs) feeding this parser. See next steps.
2. Then SIB1 (PLMN / MCC+MNC, then operator name) — the next decode milestone now that
   sync + MIB are solid. **The UPER layer is DONE (1d above): `sdr5_sib1.c` parses the
   decoded SIB1 transport block.** Remaining: the PDCCH/PDSCH PHY chain that produces
   the SIB1 transport block (search space 0, SI-RNTI, DCI-1A-style grant; PRB-level
   DFT, PDCCH CCE/REG demapping, PDSCH rate-matched TB + turbo) — a larger stage than MIB.
3. Clean re-measurements: TX release profile and image rejection (time-attributed).
4. Step 4: modem-SRAM DMA replay (`0x600a900c`) for gapless 40/80 MS/s playback +
   host-uploaded waveforms.
5. Use the known TX signal for what the terminator could not give: absolute dBm anchor,
   gain slope in dB, LPF passband shape, clip onset.
6. Re-run the cellular band sweep (B1 2140 / B7 2655) with corrected references, on
   Board A, and see whether real cells now appear.
7. **Host cell-ID decoder: DONE.** `tools/decode_lte.py` now uses the 667-sample
   references and firmware-compatible non-conjugate PSS/SSS correlation.
   `tests/test_lte_decode.py` covers PCI 210, other NID2 values, and zero input.
8. Safety rules for TX: conducted coupling (coax + 30–60 dB attenuator) during
   development, ≤ half the home-Wi-Fi allowance (default backoff 88, comb amps 12/8 LSB,
   LTE burst peak 30 LSB), short keying, stay off 5.6–5.72 GHz, treat a TX board as
   tainted for certified use.

## Files to know

* `src/main/sdr5/`: `sdr5_app.c` (UI, menu, host commands), `sdr5_rx.h`, `sdr5_tx.c/.h`,
  `sdr5_tx_iq.c/.h`, `sdr5_tx_lte.h` (generated), `sdr5_cell.c/.h`, `sdr5_cell_tw.h`
  (generated), `sdr5_bands.h`, `sdr5_scan.c/.h`, `sdr5_stream.c/.h` (frames),
  `sdr5_control.c/.h`, `sdr5_board.h`, `sdr5_display.c/.h`, `sdr5_font.c/.h`,
  `sdr5_encoder.c/.h`, `sdr5_battery.c/.h`, `sdr5_buzzer.c/.h`, `sdr5_sib1.c/.h`
  (SIB1 UPER parser, host-validated).
* `tools/`: `gen_cell_tables.py`, `gen_lte_tx.py` (generators — run them, don't hand-edit
  the headers), `old_sdr5_cell_tw_broken.h` (evidence of the old broken tables, not built),
  `sdr5_tx.py` (CW/IQ keying), `sdr5_tx_diag.py` (level + Q-sign ladder, time-attributed),
  `lte_tx_check.py` (host-side proof of the LTE waveform vs firmware references),
  `lte_hw_test.py` (hardware decode test), `sdr5_scan.py`, `sdr5_iqdump.py`, `decode_lte.py`,
  `sdr5_sniff.py`, `sib1_uper_ref.py` (SIB1 UPER reference decoder), `gen_sib1_vectors.py`
  (generates `sib1_vectors.h`), `sib1_c_test.c` (host test for `sdr5_sib1.c`).
* `docs/TECHNICAL.md` — protocol, TX steps 1–3 with numbers, the reference defect write-up,
  band ranges, board-B wiring quirks (encoder on IO7, battery IO6, `SCL/SDA` labels are SPI).
* Python venv: `.venv` (pyserial + numpy + pillow + **asn1tools** — the UPER gold reference).
  On Linux recreate it:
  `python3 -m venv .venv && .venv/bin/pip install pyserial numpy pillow asn1tools`.
  The 36.331 V11.3.0 ASN.1 used for SIB1 is cached at `/tmp/sib1ref/lte-rrc.asn`
  (`tools/sdr5_iqdumP.py` was mis-named; it is now `tools/sdr5_iqdump.py`.)
