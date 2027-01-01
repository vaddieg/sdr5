# ESP32-C5 RX PHY findings (LO, PLL, calibration, and widening the RX range)

This document records an investigation into the ESP32-C5 receiver front end,
motivated by the question of whether the ESP32-C6 "unofficial RX ranges"
project ([kbeckmann/esp32-multiband-sdr](https://github.com/kbeckmann/esp32-multiband-sdr))
can be ported to widen our RX tuning range. For reconstructed C code
decoded from the pristine `libphy.a`, see [C5-PHY-DECODE.md](C5-PHY-DECODE.md).

**Short answer:** the C6 trick is not portable as-is. C5 has a different PLL/LO
architecture (48 MHz crystal, two band/multiplier regimes, no writable
`0x62:16:3` LO-divider bit). The front end responds to tuning commands across
essentially the whole 400–6000 MHz range. Current supported/UI windows are
**1842–2037, 2130–2725, 2825–4148, and 5175–7125 MHz**; these are not a blanket
sensitivity qualification, and 5925–7125 MHz remains 50 Ω register/noise-floor
verified only. Older figures in this document are historical measurements.
Any wider range must be established by a new calibration and measurement
campaign, not by copying C6 register writes.

**Terminology/safety correction:** `0x6a:0[7:4]` is a **VCO band/regulator
code** (stock values 9 and 12), not a general reference-divider control. Earlier
references to a “reference divider” are historical; do not repeat broad sweeps
of this field. See §22 for the latest negative tuning-path results.

## Evidence classes

- **Verified** — measured on Board A (Seeed XIAO-ESP32-C5, ESP32-C5HR8 rev1.0,
  8 MB PSRAM, 48 MHz crystal) or proven by disassembly of the exact binaries
  used by our build.
- **Inferred** — consistent with the disassembly and register behaviour but not
  directly observed on silicon.
- **Unverified** — plausible hypothesis with no measured RF/sensitivity proof.

Binaries inspected: ESP-IDF `v6.1-dev-6376-g25fe69f9463`
(`components/esp_phy/lib/esp32c5/libphy.a`) and ROM ELF
`esp32c5_rev0_rom.elf` from `esp-rom-elfs/20241011`. Board-A probing used a
temporary diagnostic build of the pinned `esp-sdr` tree with an opt-in
`LO_DIVIDER_PROBE` command set (`DUMP`, `LO`, `LO?`, `SETDIV`, `HOP`, `REG`),
analog I2C reads/writes via the ROM `phy_chip_i2c_readReg` /
`phy_i2c_writeReg` API, and `SPEC` captures. Board A was restored to normal
sdr5 firmware afterwards (`verify_boot`: ROM cycles=1, app_main=1, crashes=0,
ACK valid).

## 1. Why the C6 trick does not apply

The C6 project's key write is:

```c
r = rom_chip_i2c_readReg(0x62, 1, 16);
rom_chip_i2c_writeReg(0x62, 1, 16, r | 8); /* LO ratio 6/6 -> 5/6 */
```

It relies on C6's LO clock ratio `4/6 + 2/6 = 6/6` becoming `4/6 + 1/6 = 5/6`,
creating usable harmonic-mixing responses at `1/6` (433/446 MHz verified with
a nearby PMR446 handheld) and `−11/6` (5190 MHz Wi-Fi verified with a nearby
phone). C6's PLL locks ~2141–2931 MHz and its front-end calibration tolerates
off-band PLL settings.

On C5:

| Observation | Evidence |
|---|---|
| `phy_chip_i2c_readReg(0x62, 1, 16)` and every register `0..20` in that bank return `0xff` | Verified on Board A |
| C5 ROM `phy_chip_i2c_readReg_org` / `writeReg` remap literal block `0x62` to `0x65` in the I2C command word, but `phy_get_i2c_read_mask_` (table at `0x4004a958`: `0x62` mask `0x0008`, `0x65` mask `0x0400`) and `phy_get_i2c_hostid_` select different analog banks for `0x62` and `0x65` | Verified by ROM disassembly |
| `phy_chip_i2c_readReg(0x65, 1, 16)` returns `0x00` in both 2.4 GHz and 5 GHz bands; writing `0x08` or `0xff` to `0x65:16` (any host argument) reads back `0x00` | Verified on Board A |
| Writing the C6-equivalent `phy_i2c_writeReg(0x62, 1, 16, 0x08)` reads back `0xff` and produces no change in the 2412/2437/2462 MHz spectra; strong center signals remain at DC (a 6/6→5/6 switch would shift the LO by ~400 MHz) | Verified on Board A |
| C5 `libphy` writes to `0x65:16` only mask bits `2:0` and `6:4` via `phy_i2c_writeReg_Mask`; bit 3 is never used | Verified by `libphy.a` disassembly |
| Our `esp-sdr/main/common/rx_lo.h` qualifies the 6/5 alternate LO plan only for ESP32/S2/S3/C2/C3/C6; `CONFIG_IDF_TARGET_ESP32C5` hits `#error Unqualified alternate LO selector` | Verified in tree |

**Conclusion:** there is no C5 equivalent of the C6 `0x62:16:3` divider. The
`0x65` register block is instead the **5 GHz-band LO path** (see §3).

## 2. C5 PLL / LO architecture (disassembly + register map)

Key `libphy.a` and ROM entry points:

- `phy_set_chanfreq(mhz, mode)` — sets `phy_param[42]` band flag at **3001 MHz**
  (`0x1000-1095`) and calls `phy_chip_set_chan(mhz, mode)`.
- `phy_chip_set_chan(mhz, mode)` — stores `phy_param[288]=mhz`, `phy_param[290]`,
  `phy_param[291]`, calls `phy_band_change`, `phy_set_rf_freq_offset`,
  `phy_wait_rfpll_cal_end_new`, and the digital channel setup.
- `phy_set_channel_rfpll_freq_new` — derives a band flag from
  `phy_chan_to_freq()` at **4001 MHz** (`0x1000-95`), writes `phy_param[288]`,
  calls `phy_band_change`, `phy_set_rf_freq_offset`, `phy_wait_rfpll_cal_end_new`.
- `phy_set_freq_i2c_new(freq)` — programs the analog PLL:
  - `0x63:21[7:4]` = `phy_get_dcap_degen()`
  - `0x6a:0[7:4]` = **9** if `freq < 4000 MHz`, **12** if `freq >= 4000 MHz`
    (reference/VCO divider selection)
  - `0x63:7[7:0]` = `phy_get_xtal_code(freq)`
  - `0x63:27` = `phy_get_vco_init_new(freq)`
  - `0x63:23[7:4]` = 15
- `phy_rfpll_set_freq()` — computes a 64-bit fractional PLL code via `__divdi3`
  with a different branch for `freq >= 4000 MHz` (3× scaled numerator).
- `phy_wait_rfpll_cal_end_new()` — polls `phy_i2c_readReg(0x63, 1, 11)` for VCO
  capacitor-search convergence (max 10 attempts).
- `phy_band_change()` — calls `phy_band_i2c_set()` (`0x6a:1:1 = 0x7f`),
  `phy_band_reg()` (digital band registers `0x600a0434`, `0x600a0888`,
  `0x600a7848`), `phy_iq_swap_set()`, `phy_tatget_pwr_band()`.
- `phy_freq_to_index()` ROM thresholds: 5240, 5320, 5560, 5640, 5720, 5805 MHz
  (5 GHz calibration-table indices).
- `phy_get_rx_freq()` ROM divides the frequency word by **48** for the 2.4 GHz
  path (48 MHz crystal confirmed by esptool: `Crystal frequency: 48MHz`).

### Live register relationship measured on Board A

`DUMP` reads all non-`0x00`/`0xff` analog registers for blocks `0x61..0x70`,
host `0` and `1` (both hosts return identical values; the host parameter does
not select a register bank on C5 for these blocks). Key findings:

| Frequency | `phy_param[42]` band | `0x63:03` (PLL word low byte) | `0x6a:0` | `0x65:00..04` |
|---:|---:|---:|---:|---|
| 400 | 0 | 0x64 | 0x9f | 00 00 00 00 00 |
| 1000 | 0 | 0xfa | 0x9f | 00 00 00 00 00 |
| 1842 | 0 | 0xcc | 0x9f | 00 00 00 00 00 |
| 2140 | 0 | 0x17 | 0x9f | 00 00 00 00 00 |
| 2400 | 0 | 0x58 | 0x9f | 00 00 00 00 00 |
| 2716 | 0 | 0xa7 | 0x9f | 00 00 00 00 00 |
| 3000 | 0 | 0xee | 0x9f | 00 00 00 00 00 |
| 4000 | 0 | 0xe8 | 0x9f | 00 00 00 00 00 |
| 4500 | 1 | 0xf4 | 0xcf | 30 08 10 08 0d |
| 5000 | 1 | 0x2b | 0xcf | 30 08 10 08 0d |
| 5200 | 1 | 0x41 | 0xcf | 30 08 10 08 0d |
| 5900 | 1 | 0x8f | 0xcf | 30 08 10 08 0d |
| 6000 | 1 | 0x9a | 0xcf | 30 08 10 08 0d |

(inferred from measured slope, not proven as a physical multiplier):

- Below 4000 MHz: `0x63:03 ≈ (freq_MHz / 4) mod 256`, `0x6a:0[7:4] = 9`.
- Above 4000 MHz: `0x63:03 ≈ (freq_MHz / 9) mod 256`, `0x6a:0[7:4] = 12`,
  and block `0x65:0..4` carries a fixed 5 GHz LO setup
  (`30 08 10 08 0d`).
- Frequency-dependent registers: `0x61:9,10`, `0x63:3,4,5,10,11,15,19,21,27`,
  `0x66:4`, `0x68:2,3`, `0x6b:2`, plus `0x6a:0` on band change.

Unlike C6's fixed `6/6 → 5/6` LO divider, C5 changes its reference divider
(`9 → 12`) and activates a different LO path (`0x65`) at 4 GHz. That is a
band switch, not a harmonic-ratio multiplier.

### Calibration and gain ladder (from `src/main/sdr5`, `rx_recalibration.c`)

- Band 0 (`phy_param[42] == 0`, ~2.4 GHz): stock
  `phy_set_rx_gain_cal_dc` + `phy_adc_rate_cal_rxdc`; runtime gain ladder
  `{64,100,93,94,107,119,124,125,127}`.
- Band 1 (`phy_param[42] != 0`, >4 GHz): our custom `sdr5_rx_dc_cal_band1()`
  replaces the vendor's 7× redundant calibration with one real-LO, 9-bin pass
  using the band-1 ladder `{24,20,0,65,97,162,354,419,487}`; TX loopback IQ
  calibration is skipped to avoid emitting a carrier.
- Calibration tables are band- and frequency-index-specific (`phy_freq_to_index`
  boundaries 5240/5320/5560/5640/5720/5805 MHz on 5 GHz; `phy_param+312/+348`,
  `+384/+912` DC/IQ tables). Reusing a 2.4 GHz or 5 GHz calibration table in
  the gap bands is **not** valid.

## 3. Writability and direct PLL manipulation (Board A)

`LO <block> <host> <reg> <val>` / `LO?` readback tests:

| Register | Band | Writable? | Notes |
|---|---|---|:---|
| `0x67:6,7` analog LPF cap (I/Q) | both | yes | Used by `rx_analog_apply()`; sanity check |
| `0x63:03` PLL word | both | yes | Writing `0x50` at 2437 MHz raised noise floor from 19.6 to 32.7 (detuned LO without VCO recalibration) |
| `0x6a:0` ref/band control | both | yes | Writing `0xcf` at 2437 MHz (ref divider 12) did not restore lock by itself |
| `0x65:0..4` 5 GHz LO setup | band 1 only | yes | Reads/writes ignored in band 0; verified at 5190 MHz (`0x30`, `0x08`, `0x0c` stick) |
| `0x62:16` / `0x65:16` (C6 divider bit) | both | no | `0xff` / `0x00` readback respectively; no RF effect |
| `0x61:09` | both | masked | Wrote `0x22`, read back `0x18` |

Direct register writes bypass VCO capacitor search, DC/IQ calibration and gain
table selection — they are a diagnostic handle only, not a usable tuning API.

## 4. Coarse RX response sweep (Board A, unqualified regions)

`FREQEX` + `DUMP` + 30 ms mean `SPEC` (1024-FFT, 80 MS/s, AGC) from 400 to
6000 MHz:

- **400–4000 MHz (band 0):** front end powers up, PLL registers follow the
  requested frequency, mean spectrum power ~17–20 code (no gain collapse) at
  every tested point, including 400–2100 and 2716–4000 MHz outside our
  qualified 2140–2716 MHz window.
- **4001–6000 MHz (band 1):** block `0x65` activates and mean spectrum rises
  (23–38 code), including 4001–4734 MHz below our qualified 4734–5900 window.
- **Important:** spectrum power in an uncalibrated band is **not** evidence of
  PLL lock, sensitivity, image rejection, or valid receive gain. No controlled
  conducted tone comparison was performed in this investigation, so no new
  range is claimed as usable.

Specific negative checks:

- **C6-style crystal-harmonic reception:** Board A's 48 MHz crystal multiples
  were tested at 2304–2736 MHz (48×48..57) and at midpoints; no reproducible
  tone at DC correlated with `48*k`, unlike C6 where crystal harmonics were
  13–24 dB below the main response. No external-signal harmonic-mixing response
  was demonstrated.
- **OTA Wi-Fi scan (2400–2500 MHz):** only clock/spur products at fixed
  baseband offsets (±10, ±20, ±30, ±40 MHz) and one weak 2442 MHz cluster;
  Board A has no reliable strong local transmitter coupled to its antenna.

## 5. Paths to widen RX ranges (ranked, with validation gates)

1. **Extend band-0 PLL/calibration to adjacent sub-bands** — e.g. 1842–2140
   MHz (cellular) and 2716–3000/4000 MHz. `phy_set_freq_i2c_new` already
   programs `0x6a:0[7:4]=9` and the PLL words in this whole span. Required:
   - confirm VCO capacitor-search convergence (`0x63:11` via
     `phy_wait_rfpll_cal_end_new`) at every new center;
   - build band-specific DC/IQ calibration and gain table for each new segment
     (modeled on `sdr5_rx_dc_cal_band1()`, never reuse 2.4/5 GHz tables);
   - verify PLL phase noise, image rejection and gain vs a conducted known tone;
   - update `sdr5_bands.h`, `rx_tuning.h` (both `RANGE` reply and `rx_frequency_valid`), UI/host/sweep clamps, and tests.
2. **Explore the band-1 LO path (`0x65`) at intermediate RF** — block `0x65`
   is only configured by the PHY above 4 GHz, but it is writable there. Whether
   its 12× reference / LO multiplier can be combined with a lower VCO setting
   to cover 2716–4734 MHz is **unverified**; would require full PLL/calibration
   characterization before any claim.
3. **Harmonic mixing (C6-style square-wave LO)** — theoretically possible in
   any square-wave mixer, but on C5:
   - no usable divider bit to create the strong 1/6 (433/446 MHz) or −11/6 (5190 MHz) responses;
   - no observed crystal-harmonic leakage suitable as a calibration reference;
   - antenna/LNA/SAW/match are designed for 2.4 and 5 GHz;
   - C6's own verified low-band reception needed a nearby transmitter and was
     13–24 dB down on the main response.
   Practical low-band reception would need RF front-end hardware changes plus a
   spur-rejection strategy, not just firmware.
4. **Do not claim FM/airband/marine VHF or verified low-band reception.** Our
   400 MHz lower software clamp exists because the C5 front end is inherently
   insensitive below ~433 MHz.

## 6. Validation protocol before enlarging `RX_FREQ_MIN` / `RX_FREQ_MAX` / `sdr5_band_supported`

For each candidate sub-band, with a known tone source (conducted coupling,
30–60 dB attenuator, short keying, explicit approval for any TX-related test):

1. Measure VCO/PLL lock status (`0x63:11` cap search) and settle time across
   the segment and temperature.
2. Measure conducted sensitivity (dBm for required SNR), gain ladder vs
   frequency, and DC/IQ calibration convergence at representative points.
3. Measure image rejection and spurious responses from strong Wi-Fi/cellular
   blockers at each candidate LO ratio.
4. Verify the on-device capture path (`SDR_MAX_SAMPLES 16380`, `IQ_WORDS 16380`,
   `IQ_BUFFER 0x40830000` with 4 sentinel words must not change).
5. Update `src/main/sdr5/sdr5_bands.h`, `esp-sdr/main/common/rx_tuning.h`,
   presets, host tools/tests (including `test_tuning.py`'s expected `RANGE`
   string) and README/TECHNICAL docs only after 1–4 pass.
6. Never copy C5/C2/C6 divider selectors or multipliers to C5, and never treat
   ACKs, successful builds, frame counts or register reads as RF-performance
   evidence.

## 7. Reproducibility / artifacts

- Diagnostic copy (outside the repo): `/tmp/c5_lo_probe/esp-sdr` with
  `main/diagnostics/lo_probe.h` and `-DLO_DIVIDER_PROBE=ON`.
- Logs: `/tmp/c5_lo_probe/dump_bands.log`, `sweep-coarse.log`, `divider_test.log`,
  `pll_test.py`, `xtal.py`, `scan_ota.log`, `restore_board_a.log`.
- Pinned `esp-sdr/` in this repo remains at `3ab3b65bb62f2d9427ee33c2c3b627427e729294`
  with `patches/sdr5-c5.patch` regenerated only for the stage‑1 band‑0 UI change below.

## 8. Band‑0 stage‑1 expansion: 1842–3000 MHz

Board A with a **50 Ω termination** on the active RF port (no PCB antenna on
XIAO‑C5; nearby Wi‑Fi sources leak weakly into the measurement) was swept from
1800 to 4000 MHz in 100 MHz steps (`/tmp/c5_lo_probe/band0-coarse.log`) and
probed with `CAP16` IQ captures (`/tmp/c5_lo_probe/iqcheck.log`):

- `FREQEX` returned `OK` in ~50–55 ms at every step 1800–4000 MHz (no VCO
  calibration retries or timeouts).
- `GAIN?` reported the same maximum gain index (**77**) at every step, including
  the formerly unqualified 1800–2140 and 2716–4000 MHz spans.
- Analog PLL word `0x63:03` follows `freq/4` and VCO init cap `0x63:27` tracks
  frequency monotonically (`0x4f` at 1800 MHz → `0x0c` at 4000 MHz).
- Mean spectrum power stayed ~17.8–21.8 code across the span; captured IQ had
  no clipping, std ≈ 2.2–2.7 (occasionally ~5.5–6.2 depending on AGC state),
  and small DC offsets indistinguishable from the qualified 2140–2716 window.
- Repeating a 2140 ↔ 1842 ↔ 1920 ↔ 2716 ↔ 2900 MHz retune cycle three times
  produced repeatable IQ statistics with no calibration drift or collapse.
- Band flag `phy_param[42]` stays 0 through 4000 MHz (band switch at 4001 MHz),
  and `0x6a:0[7:4]` remains the band‑0 reference divider 9 throughout.

### Antenna-coupled edge test (2030–2160 MHz, antenna connected)

A fine 1–10 MHz sweep with the antenna connected (`/tmp/c5_lo_probe/antenna_edge.log`)
confirmed the two edges observed on the device waterfall:

- **2037 → 2038 MHz (intrinsic):** median spectrum power jumps **6 → 42** and
  IQ std **3.4 → 23.2** in a single MHz, matching the `0x63:27` VCO-cap wrap
  past `0xff` and the `0x68:2/3` clock-gen register step seen with the 50 Ω
  load. Writing individual `0x63:27` cap values at 2100 MHz did not restore the
  quiet baseline, so this is a calibration/VCO-bank transition, not a single
  writable byte.
- **2124 → 2125 MHz (external / blocker):** with the antenna, the median drops
  back to 6 at 2125–2126 MHz and recognizable signal bars appear at
  ~2128–2170 MHz (LTE B1 downlink). In 2038–2124 MHz the LO sits 6–90 MHz
  below strong downlink carriers and the front end is desensed / flooded with
  wideband noise. With the 50 Ω terminator there is **no register step** at
  2124/2125 MHz, confirming an antenna-coupled blocker rather than a PHY limit.

### Resulting stage‑1 UI window

`src/main/sdr5/sdr5_bands.h` therefore marks two supported band‑0 segments:
**1842–2037 MHz** and **2125–3000 MHz** (2038–2124 MHz excluded because of the
VCO-init wrap). Band‑1 remains 4734–5900 MHz. Tuning remains allowed across
400–6000 MHz; the blue frequency counter is only a UI hint. Repairing the
2038–2124 MHz VCO calibration (manual capacitor step / cap-search restart) could
close the gap and is the next investigation if full contiguous 1842–3000 MHz
coverage is wanted.

**Not yet proven:** conducted sensitivity (dBm), PLL phase noise/lock margin
and image rejection in the newly added 1842–2037 and 2716–3000 segments.
These are the gates before promoting stage‑1 from "calibration‑clean" to
"sensitivity‑qualified" (§6). The upper band‑0 segment 3000–4000 MHz was
also clean in these tests but is held back pending a separate conducted check.

## 9. Attempted repair of the 2038–2124 MHz VCO gap (negative result)

Disassembly of `phy_vco_init_cal()`, `phy_get_vco_init_new()`,
`phy_restart_cal()` and `phy_wait_rfpll_cal_end_new()` shows:

- `phy_vco_init_cal()` stores the boot VCO cap from `0x63:11` into
  `phy_param[1056]` and sets `phy_param[1055]=1`; `phy_get_vco_init_new()`
  extrapolates an **8-bit** (`zext.b`) init cap into `0x63:27`, wrapping
  0x00 → 0xff at 2037/2038 MHz.
- VCO capacitor search is restarted by toggling `0x63:0` bit 0
  (`phy_restart_cal`), and `phy_wait_rfpll_cal_end_new()` polls read-only
  `0x63:11`, rejecting only the excluded window 125–130 (`0x7d–0x82`).
- Board A (50 Ω): `0x63:11` is `0x7f` (in the excluded window) at 2037 MHz,
  then `0xff` (accepted as success despite saturation) across 2038–2124 MHz;
  it only leaves `0xff` near 2130.

Repair attempts (diagnostic commands `VCAL`, `RCAL`, `LO`, logs
`/tmp/c5_lo_probe/vcal_test.log`, `vco_bit7.log`, `vco_init_repair.log`,
`vco_init_cap_sweep.log`):

- Calling `phy_vco_init_cal()` / `VCAL` at 2037–2120 MHz always reloads the
  same boot intercept (`p1055=1`, `p1056=0x004d`), never a new one for the gap.
- `0x63:11` is read-only: writes always read back `0xff` in the gap and `0x7f`
  at 2037 MHz; no bit-7 / bank override is available through this register.
- Sweeping `0x63:27` init cap (0x00..0xff) plus `RCAL` at 2100 MHz only
  converges when forced far from the correct cap (e.g. `0x00 → 0x7f`), which
  yields worse noise; values near the extrapolated 0xeb leave `0x63:11=0xff`
  with no convergence.
- Restoring the pre-2038 `0x68:2/3` values (0x16/0x5d) plus `RCAL` does not
  restore convergence either.

**Verdict:** with the pinned C5 PHY/ROM, 2038–2124 MHz is a real
VCO-calibration gap (init-cap 8-bit wrap + failed cap search), compounded by
the strong antenna-coupled LTE B1 downlink just above 2125 MHz. It cannot be
repaired by a simple register override; a real fix would require patching the
PHY's 9-bit VCO capacitor handling in the binary library, which is out of scope
for the handheld firmware. The exclusion in `sdr5_bands.h` stands.

## 10. Rough software-hack feasibility (negative)

Two additional bounded hack attempts (`/tmp/c5_lo_probe/fband_test.log` and the
`0x6a:0` reference-divider sweep at 2100 MHz) confirm that no simple hardcoded
constant or register override recovers 2038–2124 MHz:

- Forcing `phy_param[42]` band flag to 1 with the band‑1 `0x65` LO setup while
  targeting 2038–2125 MHz left `0x63:11 = 0xff` (no cap convergence) and did
  not reduce noise.
- Overriding `0x6a:0[7:4]` reference divider through every value 6–15 at
  2100 MHz + `RCAL` also left `0x63:11 = 0xff` in every case.
- Together with §9 (all `0x63:27` init caps swept, `0x63:11` read-only,
  `phy_vco_init_cal()` always reloading the same boot intercept), this shows
  the failure is a VCO capacitor-bank/hardware calibration gap at these LO
  frequencies, not a wrong constant in `phy_get_vco_init_new()`.

A genuine fix would require patching the PHY's 9-bit VCO capacitor calibration
in the binary `libphy.a`/ROM — outside the scope of the handheld firmware and
not recommended. Keeping 2038–2124 MHz excluded from the UI-supported window
is the honest outcome.

## 11. Gated `libphy.a` binary-patch attempt (rejected: boot crash)

A checksum/version-gated binary patch to ESP-IDF's C5 `libphy.a` was built and
tested as an opt-in experiment, gated on exact IDF commit
`25fe69f946311abdaf9ad56591f25fedbc20ac98` and unpatched `libphy.a` SHA256
`dbf33c418c8d408d4005c849d12a1432deea82e2e5e57de3c8ddf914d104fffb`
(patched SHA256 `1c962e0e41ca691d827d08c1845a06ebecb360bd1f4b0149b6d5fe1c108ded30`).
It changed one instruction in `phy_i2c.o`’s `.text.phy_get_vco_init_new+0x30`:
`addi a5,a5,-1612` (K=2484, cap wrap at 2037 MHz) → `addi a5,a5,-1720`
(K=2376, wrap moved to ~1929 MHz).

**Result: rejected.** The global constant change also alters the boot/2412 MHz
VCO init cap, and the resulting firmware crashed immediately at boot with a
Load access fault in PHY init (`verify_boot: ROM cycles=6 app_main=5 crashes=5`,
`MEPC 0x4205ef2c`). The IDF library was restored from its backup and the
unpatched firmware reflashed. The binary patcher and its `build.sh` hook were
removed; no binary patch to `libphy.a` is shipped.

### Rejected linker hook (disabled)

**Current status:** both modes are disabled. `build.sh` and CMake refuse to
enable them, and `sdr5_vco_hack.c` is an inert pass-through stub. The historical
experiment is described below for traceability.

Instead of modifying `libphy.a`, `src/main/sdr5/sdr5_vco_hack.c` provides
`__wrap_phy_get_vco_init_new()` linked via `-Wl,--wrap=phy_get_vco_init_new`
only when `SDR5_C5_VCO_HACK=1`:

- **Gate**: `build.sh` runs `tools/c5_phy_gate.py`, which verifies the exact
  ESP-IDF commit `25fe69f946311abdaf9ad56591f25fedbc20ac98` and `libphy.a`
  SHA256 `dbf33c418c8d408d4005c849d12a1432deea82e2e5e57de3c8ddf914d104fffb`
  before enabling `-DSDR5_C5_VCO_HACK=ON`. No files in ESP-IDF are modified.
- **Scope**: frequencies outside 2038–2124 MHz return `__real_phy_get_vco_init_new(freq)`
  unchanged, so boot/2412 MHz and 5 GHz cannot be affected (boot verified:
  `ROM cycles=1 app_main=1 crashes=0`, ACK valid).
- **Modes** (`SDR5_C5_VCO_HACK_MODE`, default `8`): `8` evaluates the stock cap
  formula at `freq + 108 MHz` (wrap moved to ~1929 MHz); `3` subtracts `0x80`
  from the wrapped cap.
- **Measured 50 Ω comparison** (fixed gain 40, 10 MS/s, 3× 80 ms IQDUMP per
  frequency, mean IQ std): stock `2038=5.41, 2050=3.43, 2100=5.45,
  2120=2.92, 2124=2.96` (avg 4.03); mode 8 `2.94, 5.13, 5.06, 3.04, 2.91`
  (avg 3.82); mode 3 `5.26, 2.96, 4.25, 3.52, 5.07` (avg 4.21).
- **Antenna A/B** (same 3× 80 ms method, wideband antenna attached;
  `/tmp/c5_lo_probe/ant_stock.log` vs `ant_hook8.log`): stock gap mean
  `2038=4.60, 2050=4.04, 2100=5.86, 2120=3.88, 2124=6.43` (avg 4.96);
  mode 8 `5.13, 6.28, 5.88, 5.75, 5.32` (avg 5.67). The unmodified control
  frequency 2412 MHz drifted `4.50 -> 7.87` between runs, indicating
  environmental/AGC variance larger than the hook's effect; the A/B cannot
  establish a reliable improvement.

No mode is a consistent improvement, and hardware cap search (`0x63:11`) still
does not converge. The 2038–2124 MHz exclusion in `sdr5_bands.h` remains in
effect and the hook is OFF in default builds.

**Later disassembly correction (§19):** `--wrap=phy_get_vco_init_new` does not
intercept the intra-object call inside `phy_i2c.o`, so modes 8/3 above changed
no actual tuning init cap — the small A/B differences were noise.

### Clamp hook trial — rejected (see §20)

`--wrap=phy_set_freq_i2c_new` does intercept the cross-object call from
`phy_rfpll.o`, and a clamped `init_cap=0x00` build was flashed for user testing,
but the resulting `0x63:11=0x7f` is **inside the excluded 125–130 window**
and does not represent PLL cap lock. The hook was reverted to the stock
ineffective wrapper (`e0..e9`/`sdr5_vco_hack.c`, OFF by default); see §20.

## 12. Stage-2 sub-GHz expansion (868..1250 MHz, experimental)

With a 50 Ω terminator, a fine 25 MHz sweep of 400..1850 MHz plus register reads
(`/tmp/c5_lo_probe/low_fine_50ohm.log`, `low_reg_sweep4.log`) shows:

- `phy_freq_to_index()` (disassembled from `phy_rfpll.o`) uses thresholds
  5240/5320/5560/5640/5755/5835 MHz and returns **index 0 for all frequencies
  below 5240 MHz**. Band-0 DC/IQ calibration tables are shared across 400–5240
  MHz; there is no separate calibration index required for 868 or 915 MHz.
- `0x63:03` tracks `freq/4 mod 256` linearly through 400..1850 MHz,
  `0x6a:0[7:4]` stays at 9 (band-0 reference divider), and `FREQEX` retune
  time remains ~50–55 ms throughout.
- The VCO init register `0x63:27` has **three 8-bit wrap regions** across
  400..2124 MHz: `500→525` (`0x00→0xf8`), `1250→1275` (`0x06→0xfe`), and
  `2037→2038` (`0x00→0xff`). The first wrap leaves `0x63:11 = 0x00` and
  noise low; the second (`1275..1650 MHz`) shows elevated mean spectrum
  (up to 22.8) and IQ std (up to 11.7); the third is the documented
  2038..2124 gap. `1675..1750 MHz` is moderately elevated (IQ std ~9–10).
- **868 MHz** sits in the quiet first segment: `0x63:11 = 00`, `0x63:27 = 0x85`,
  mean spectrum 18.2, IQ std 3.4 (2.45–2.48 on repeat retunes, comparable to
  2412 MHz's 2.48–3.45), and gain ladder max index remains 77.
- IQDUMP through the normal protocol succeeds at 434/868/915/2412 MHz
  (`/tmp/c5_lo_probe/iq_*.iq`). Median 1024-bin spectrum power at 868 MHz
  (~13.2k) is slightly below 2412 MHz (~14.7k); the higher mean power at
  868/915/434 comes from a static DC offset (~5.7 counts at 868, ~13.5 dB
  above noise in bin 0) that the existing digital DC notch can cancel.

**UI window stage-2:** `sdr5_band_supported()` now includes `868..1250 MHz`
(LoRa ISM 868/915), while excluding `1275..1675` and `2038..2124 MHz`.
No `libphy.a` patch is required for 868..1250 MHz.

**Pending validation:** conducted known-tone sensitivity, LO accuracy, gain
ladder and image rejection at 868/915 MHz (e.g. SX1262 CW/LoRa source through
a 30–60 dB attenuator, with explicit TX approval). Noise-floor similarity is
not proof of usable LoRa reception.

### Stage-2 sub-GHz verdict: not usable on stock C5 PHY

Although the 50 Ω noise floor at 868 MHz looks quiet, a real on-air test with a
nearby Meshtastic EU-narrow repeater (**869.618 MHz, 62.5 kHz BW, ~2 m away**)
showed that stock band-0 cannot receive it:

- Two strong narrowband lines appear at **LO − ~0.75 MHz ± 3.0 MHz** (3 MHz =
  48 MHz crystal ÷ 16, PLL reference spur). They track the receiver LO 1:1
  across 433–950 MHz, are present with a 50 Ω terminator, and **persist with
  the repeater switched OFF** (`/tmp/c5_lo_probe/repeater_off.log`, SNR 16–21).
  Thus the "mirror stripes around 868" are receiver-generated, not the repeater.
- Tuned to 869 MHz, a 300 s IQDUMP monitor (`/tmp/c5_lo_probe/eunarrow_sync.log`,
  ~40 packets expected) showed **no packet energy at 869.618 MHz** (bins 57–70,
  1.1–1.2× noise floor) at fixed gain 40, LPF 8; AGC + LPF 4 (`eunarrow_agc.log`)
  only amplified the ±3 MHz spurs without revealing a LoRa signal.
- The provisional `868..1250 MHz` UI window has therefore been **reverted**;
  sub-GHz remains unqualified. The band-0 calibration tables (`phy_freq_to_index`
  index 0 for <5240 MHz) and the 400–5240 MHz PLL/VCO setup are designed for
  2.4 GHz operation and cannot be assumed valid at sub-GHz.

A future attempt would need to suppress the 3 MHz PLL reference spur (e.g. by
changing the sub-GHz reference divider / charge-pump or PLL mode via a gated
`libphy.a` or register patch) before sub-GHz sensitivity can be evaluated.

## 13. Careful 2.1 GHz follow-up (contamination control, negative)

After the empirical register/constant attempts, two artefacts had to be
separated from real calibration convergence:

- **Contaminated state:** raw analog writes to `0x61` (especially `0x61:00`,
  boot value `0x1f`) can kill the receiver (`CAP16` std `1.00`, `0x63:11=0x00`)
  or latch the PHY into `0x63:11=0xf0` with high noise (~22) across subsequent
  `FREQEX` calls; `0x61:03/04` writes do not stick (masked readback `0x4d`/`0xbf`).
  Any sweep that writes analog registers without a full PHY re-init between
  candidates produces false "hits" from this latched state.
- **Clean recovery protocol:** flash default sdr5 (full PHY calibration) →
  verify `ROM cycles=1 app_main=1 crashes=0` + ACK → flash diagnostic harness
  with `--after hard-reset`; erase `phy_init` (`0xf000, 0x1000`) only if boot
  calibration was itself corrupted. Clean baseline: `FREQEX 2037` gives
  `0x63:11=7f`, `0x63:27=00`; `FREQEX 2100` gives `0x63:11=ff`.
- **Calibration retries and `VCAL`:** 10× `RCAL` at 2100 left `0x63:11=0xff`
  every time. `VCAL 2100` (stock `phy_set_chanfreq` → `phy_vco_init_cal` →
  `phy_restart_cal` → `phy_wait_rfpll_cal_end_new`) sets `0x63:11=0x4d`,
  `0x63:27=0x6b` (boot intercept `phy_param[1056]=0x004d`, always the same
  regardless of frequency), stable under later `RCAL`s — **but `CAP16` std
  rises to 46–80 vs 2.8–7.2 on normal `FREQEX`** across 2037–2125
  (`/tmp/c5_lo_probe/vcal_eval.log`). The non-`0xff` status is therefore a
  forced wrong cap, not VCO lock.

**Conclusion (unchanged):** no clean register sequence, calibration retry,
init-cap hook, or boot-constant patch bridges 2038–2124 MHz without detuning
the VCO. The gap remains excluded; Board A is left on default sdr5 with the
VCO hook OFF.

## 14. Capacitor register map and binary-weight model

### 14.1 Register roles (Board A, 50 Ω, diagnostic `LO`/`LO?` probes)

| Register | Access | Meaning |
|---|---|---|
| `0x63:27` | **host-writable** (8-bit) | `phy_get_vco_init_new()` initial VCO cap code written by `phy_set_freq_i2c_new()` before hardware cap search |
| `0x63:11` | read-only | VCO fine capacitor code produced by the analog cap search; source of the `phy_wait_rfpll_cal_end_new()` convergence window |
| `0x68:2`, `0x68:3` | **read-only from host** (`LO 68 0/1 2/3` writes never stick) | coarse VCO capacitor-bank / trim code set by the PHY state machine; three distinct bank families observed (see below) |
| `0x63:03` | writable | PLL SDM word (`freq/4 mod 256` below 4000 MHz; `freq/9` above); detunes LO without recalibration |
| `0x63:21` | masked | `phy_get_dcap_degen()` (0x9e in band 0) |
| `0x6a:0[7:4]` | writable | reference/VCO divider (9 below 4000 MHz, 12 above) |

### 14.2 Exact `phy_get_vco_init_new()` formula (`phy_i2c.o`)

With boot intercept `phy_param[1056] = 0x004d` (77), `phy_param[1055] = 1`,
integer division truncating toward zero, and final 8-bit `zext.b`:

```
freq <= 2999 :  cap = ((2484 - freq) / 3  + 107) & 0xff
3000 <= freq <= 5499 : cap = ((5180 - freq) / 12 - 86) & 0xff
freq >= 5500 :  cap = ((5500 - freq) / 12 + 110) & 0xff
```

Verified bit-exact against all measured `0x63:27` values: 400→0x21, 500→0x00,
525→0xf8, 868→0x85, 1250→0x06, 1275→0xfe, 1842→0x41, 2037→0x00,
2038→0xff, 2100→0xeb, 2124→0xe3, 2412→0x83, 2999→0xc0, 3001→0x5f,
4000→0x0c, 5000→0xb9, 5499→0x90, 5500→0x6e, 5900→0x4d.

The three **8-bit wrap discontinuities** occur where the untruncated result
crosses 256/0: **500→525**, **1250→1275**, and **2037→2038 MHz**. At
2037→2038 the init cap jumps `0x00 → 0xff` (all capacitors enabled), seeding
the failing cap search.

### 14.3 Is it one capacitor per bit? (Binary-weighted parallel array)

Fine sweep 1025–2475 MHz (`/tmp/c5_lo_probe/cap_map.log`) gives the converged
`0x63:11` code vs frequency. For an LC VCO, `1/f² ∝ C_total`, so:

- `corr(1/f², numeric code)` = **0.997–0.999** within each coarse-bank segment.
- `corr(1/f², popcount(code))` = **0.40–0.88** (much worse).

Therefore **`0x63:11` is a binary-weighted switched capacitor code**:
bit *i* switches in a capacitor ≈ `2^i · C_LSB` in parallel with the fixed
tank capacitance; lighting all bits (`0xff`) connects every capacitor in
parallel → maximum capacitance → minimum VCO frequency. It is **not** one
equal-value capacitor per bit (that would make `1/f²` linear in popcount).

Fits of `(1e6/f_MHz)² = A + B·code` (RMS residual <1% of A):

| Coarse bank (`0x68:2/3`) | Segment | C₀/C_LSB | `C_LSB` (L=1 nH, VCO=RF) | `C₀` |
|---|---|---|---|---|
| ~`0x10/0x67..0x70` | 1050–1250 MHz | 25.4 | ~100.9 fF | ~2.56 pF |
| ~`0x0a..0x13/0x68..0x71` | 1675–2025 MHz | 118.3 | ~24.3 fF | ~2.88 pF |
| ~`0x06..0x0e/0x66..0x79` | 2150–2475 MHz | 341.1 | ~9.9 fF | ~3.37 pF |

(Absolute fF/pF values scale inversely with assumed tank inductance; the
~9.9 fF / 24 fF / 101 fF steps are consistent with coarse capacitor-bank
switching and a ~1 nH on-chip tank. At 2150 MHz the model gives
`C_total ≈ 3.37 + 214·0.0099 ≈ 5.5 pF`, which resonates at ~2.15 GHz with
1 nH.)

### 14.4 Why 2038–2124 MHz saturates (bank mismatch)

At 2037 MHz the PHY uses coarse bank `0x13/0x70` (fit predicts code 132 for
2038, 118 for 2100, 112 for 2124 — all well inside 8 bits). At 2038 MHz it
switches to coarse bank `0x06/0x65`, whose larger tuning range needs code
**276 at 2038** and **268 at 2050** — **beyond the 8-bit maximum 255**. The
fine cap therefore saturates at `0xff` from 2038 through 2124 MHz; only at
~2150 MHz does the required code fall back below 255 (214 observed).

The second saturated region 1275–1650 MHz shows the same signature: coarse
bank stuck at minimum `0x06/0x65` and `0x63:11=0xff`, whereas the adjacent
1675–2025 MHz segment uses the finer `0x0a..0x13` bank with codes 247→131.

**Implication:** the blind spot is an **8-bit fine-cap range limit caused by
the coarse bank choice**, not merely the init-cap formula. A real repair would
make `0x68:2/3` (or the PHY's bank-selection path) choose the finer bank for
2038–2124 MHz — the `0x68:2/3` registers are read-only via host I2C writes,
so a checksum-gated `libphy.a` patch to the bank-selection or I2C read-mask
table (`phy_get_i2c_read_mask_`, 14×16-bit table at `phy_param`-relative
`0x408125e8` in the diagnostic ELF; block `0x68` entry `0x0080`) is the next
candidate experiment. The existing `tools/c5_phy_patch.py` / `SDR5_C5_PHY_WAIT_PATCH`
patch (window `-125 → -255` in `phy_rfpll.o`) was tested and **rejected**:
`0x63:11` stayed `0xff` and bracketed 50 Ω A/B noise was worse
(5.16 vs 3.20 / 3.10, `/tmp/c5_lo_probe/ab_*.log`). Payload application is now
disabled; only `--revert` remains available for recovery.

### 14.5 Minimum tuneable frequency from maximum capacitance

With `code_max = 0xff = 255`, `f_min = 1e6 / sqrt(A + 255·B)` (equivalently
`f = 1/(2π√(L·C_max))` with `C_max = C₀ + 255·C_LSB`, assuming L ≈ 1 nH):

| Coarse bank | C₀ + 255·C_LSB | Predicted `f_min` at `0xff` | Observed saturation edge |
|---|---|---|---|
| A (`0x10/0x67..0x70`, 1050–1250) | 28.28 pF | **946.4 MHz** | <1050 MHz uses a different lower bank |
| C (`0x0a..0x13/0x68..0x71`, 1675–2025) | 9.08 pF | **1669.9 MHz** | 1675 MHz (cap 247 → escapes 255) |
| B (`0x06/0x66`, 2150–2475) | 5.90 pF | **2073.0 MHz** | sub-bank `0x65` saturates through 2124; `0x66` allows 2150+ |

The 1669.9 MHz prediction matches the observed 1675 MHz escape within 5 MHz,
validating the LC/binary-weight model. For the bank-B family chosen above
2038 MHz, reaching 2038 MHz requires code **275.6** — **20.6 LSB (~0.20 pF)
more capacitance than 0xff**, i.e. ~2 coarse-bank steps (`0x68:3` 0x65→0x67,
each step lowering `f_min` by ~50 MHz). Thus the blind spot is the gap
between bank C's upper edge (~2025 MHz) and bank B's lower edge (~2073–2125
MHz), caused by insufficient capacitance in the selected 8-bit bank, not by
the PLL SDM word or LO divider.

Absolute fF/pF and MHz numbers scale as `1/√L` with tank inductance; the
required excess of ~21 fine-cap LSBs at 2038 MHz is inductance-independent.

### 14.6 Search for a compensating capacitance bit (negative)

To test the "light up a bit in another register" hypothesis at 2100 MHz
(50 Ω, diagnostic harness, clean calibration, immediate restore and
receiver-health check after every bit):

- **Writability map** (`/tmp/c5_lo_probe/writemap.log`): 87 register MSBs are
  host-writable across `0x61`, `0x63`, `0x66`, `0x67`, `0x68`, `0x69`;
  **`0x68:2` and `0x68:3` (coarse capacitor bank) are hard read-only**.
- **Single-bit capacitance hunt** (`bit_hunt_68.log`, `bit_hunt_69.log`,
  `bit_hunt_66.log`, `bit_hunt_63.log`, `bit_hunt_61.log`): no single bit in
  any writable analog register made `0x63:11` leave `0xff`. Many bits only
  lowered broadband noise (bias/filter effects), and two single-bit writes
  killed the receiver (`0x66:04 bit5`, `0x61:05`), wedging USB.
- **Gated `mask68` binary patch** (`tools/c5_phy_patch.py --payload mask68`,
  patched SHA256 `fe63ac18…`): zeroed block `0x68`'s entry in the 14×16-bit
  read-mask table in `phy_i2c.o` `.rodata.CSWTCH.81+0x0e` (`0x0008 → 0x0000`).
  Result: `0x68:2/3` read back `0xff` and host writes still did not stick —
  **rejected**. The mask controls analog read behavior, not host write access
  to the coarse bank.

**Conclusion:** the missing ~0.20 pF (~21 fine-cap LSBs) at 2038–2124 MHz is
in the **hardware-autonomous coarse bank (`0x68:2/3`)**, which firmware can
read but cannot write. No firmware-writable bit compensates it; the gap
requires hardware/ROM-level VCO bank changes. Both patch payloads (`wait`,
`mask68`) were rejected experimentally; payload application is disabled in
`tools/c5_phy_patch.py`, and only recovery via `--revert` remains.

### 14.7 Tuning path trace: 868 MHz vs 1600 MHz

Both frequencies use the same band-0 firmware path, with 50 Ω (`/tmp/c5_lo_probe/trace868_1600.log`):

`sdr_tune()` → `phy_set_chanfreq()` (`phy_param[42]=0`) → `phy_band_change()` →
`phy_set_channel_rfpll_freq_new()` → `phy_set_freq_i2c_new()` (writes
`0x63:21=0x9e`, `0x6a:0=0x9f`, `0x63:7`, **`0x63:27=phy_get_vco_init_new(f)`**,
`0x63:23=0xf2`, then `phy_rfpll_set_freq()` writes `0x63:3..6`) → `0x63:0`
starts hardware cap search → `phy_wait_rfpll_cal_end_new()` polls `0x63:11`.
The analog search sets the coarse bank `0x68:2/3` and fine cap `0x63:11`.

| f | `0x63:03` | `0x63:27` (init) | `0x63:11` (fine) | `0x68:2/3` (coarse) |
|---|---|---|---|---|
| 400 | 0x64 | 0x21 | 0x00 | 0x31/0x7f |
| **868** | 0xd9 | **0x85** | **0x00** | **0x0d/0x78** |
| 915 | 0xe4 | 0x76 | 0x00 | 0x1a/0x7a |
| 1000 | 0xfa | 0x59 | 0x00 | 0x25/0x7f |
| 1025 | 0x00 | 0x51 | 0x53 | 0x16/0x79 |
| 1275–1650 | … | … | **0xff** | **0x06/0x66** |
| **1600** | 0x90 | **0x91** | **0xff** | **0x06/0x66** |
| 1675 | 0xa2 | 0x78 | 0xf7 | 0x06/0x66 |
| 2038–2124 | … | 0xff…0xe3 | **0xff** | **0x06/0x66** |
| 2150 | 0x19 | 0xda | 0xd6 | 0x06/0x67 |

**868 MHz — different regime, does NOT follow the fine-cap LC model:**
`0x63:11=0x00` (minimum fine cap) across the entire 400–1000 MHz range;
tuning there is carried by the coarse `0x68:2/3` bank (`0x31/0x7f` at 400 →
`0x0d/0x78` at 868 → `0x25/0x7f` at 1000), with `0x63:27=0x85` from the
exact init-cap formula but overridden by the low-frequency hardware search.
Extrapolating any of the §14.3 fine-cap fits to `code=0` gives
~2740–3145 MHz (the *maximum* frequency of that fine-cap bank), not
868 MHz — so 868 belongs to a **separate low-frequency
bank regime** (which also exhibits the 3 MHz PLL reference spurs of §12).

**1600 MHz — YES, obeys the fine-cap LC model (second saturation gap):**
Similarly to 2038–2124, the coarse bank is parked at minimum `0x06/0x66`
and the fine cap saturates at `0xff`. Bank C's §14.3 fit
(`1e6/f_MHz² = 113645.8 + 960.62·code`, `f_min=1669.9 MHz` at `0xff`)
predicts code **288.3** for 1600 MHz — **33.3 LSB above the 8-bit max**,
matching the observed `0x63:11=0xff` and the escape at 1675 MHz (247 observed,
model ~253 at 1675). Thus 1600 MHz and 2038–2124 MHz are
**two instances of the same 8-bit fine-capacitance overrun**, at different
coarse-bank/frequency boundaries.

**Summary:** the fine-cap LC model applies only in the converged fine-cap
segments (~1025–1250, 1675–2025, 2150–2475 MHz); 868 MHz is below its
validity (coarse-bank regime, fine cap 0), while 1600 MHz is inside its
predicted saturation region (~1275–1669 MHz, fine cap 0xff).

### 14.8 UI reflection and the "~94 MHz" question

Fine sweep 2124–2156 MHz at 50 Ω (`LO? 63 1 11`) shows the 2.1 GHz
capacitance overrun ends at **2128 → 2130 MHz** (`0xff` through 2128, `0xe0`
at 2130, tracking `0x63:27=0xe1`). Combined with the 1275–1675 MHz overrun,
`sdr5_band_supported()` now marks only `1842..2037`, `2130..3000` and
`4734..5900 MHz` as supported UI windows (tuning remains possible 400..6000,
but overrun regions produce unreliable, saturated-capacitance spectra).
OTA LTE B1 downlink can still desense 2130..2170 MHz.

**Can we tune down to ~94 MHz while preserving the LC model? No.** The
earlier "~94–100 MHz" figure was a unit/square-root slip: the fits give
`f(code=0) = 1e6/√A`, i.e. the **maximum** frequency of each fine-cap bank:
**3144 MHz (A), 2966 MHz (C), 2740 MHz (B)** — not 94 MHz. With
`code=0` the fine cap is already at minimum (`C₀`), so the LC model cannot
reach lower than `f(code=255)` in each bank (946 / 1670 / 2073 MHz). At
L ≈ 1 nH, 94 MHz would require `C ≈ 2.87 nF`, roughly **100–1000× the entire
on-chip fine-cap bank** (2.5–28 pF max including coarse banks). The
400–1000 MHz operation therefore *abandons* the fine-cap LC model (`0x63:11`
parked at `0x00`) and relies on a separate coarse-bank/PLL regime with strong
3 MHz reference spurs (§12) — not a tunable low-frequency LC VCO.

## 15. Band-0 upper bound (3000–4000 MHz)

Fine 25 MHz sweep 2400–4000 MHz at 50 Ω (`/tmp/c5_lo_probe/band0_upper2.log`)
and `DUMP` at the 4000/4001 boundary show:

- **Hard band edge: 4000 → 4001 MHz.** At 4000: `phy_param[42]=0`,
  `0x6a:0=0x9f` (ref divider 9), `0x65:0..4=0`. At 4001: `phy_param[42]=1`,
  `0x6a:0=0xcf` (ref divider 12), `0x65:0..4=48 08 10 08 0d`, `0x63:11=0x8b`.
- `0x63:03` tracks `freq/4 mod 256` continuously through 4000 MHz
  (`0x58` at 2400 → `0xe8` at 4000), and `0x6a:0` remains `0x9f` throughout.
- 2400–2725 MHz: fine cap decreases `0x66 → 0x02` with coarse bank climbing
  `0x0c/0x76 → 0x31/0x7f` (bank-B LC regime, SPEC 19–28).
- **2750–2800 MHz: fine-cap minimum overrun** — `0x63:11=0x00` with coarse
  bank pinned at max `0x32/0x7f`, SPEC 22–23 and elevated IQ std (6.9–13.2).
  At 2825 MHz the bank resets to `0x06/0x6c` and `0x63:11=0x9d`, std 2.84.
- **2825–4000 MHz:** fine cap stays at `0x00` (coarse-bank regime, same
  style as 400–1000 MHz) while `0x68:2/3` climbs monotonically
  `0x06/0x6c → 0x39/0x7f`; no `0xff` saturation and SPEC stays flat at
  ~21.5–24.5 (comparable to 2412 MHz), IQ std typically 4–10 with sporadic
  higher frames. Fine-cap LC model does not apply here.

**UI update:** `sdr5_band_supported()` now includes `2130..2725` and
`2825..4000 MHz` (excluding the 2750..2824 overrun). This confirms band-0
receives above 3 GHz to its 4000 MHz boundary; conducted known-tone
sensitivity and image rejection for 3000–4000 MHz remain pending.

## 16. Band-1 lower edge (4001–6000 MHz)

Fine 25 MHz sweeps 4001–5900 MHz plus 2 MHz edge sweeps at 4100–4160 and
5150–5185, and 5900–6000 check, at 50 Ω (`/tmp/c5_lo_probe/band1_lower.log`,
`band1_upper.log`):

- **Band-1 lower edge: 4001 MHz.** `phy_param[42]=1`, `0x6a:0=0xcf`
  (ref divider 12), `0x65:0..2=30/08/10`, `0x63:03 ≈ (3·freq)/9 mod 256`,
  gain ladder max index 83 (vs 77 in band 0).
- **4001–4148 MHz is converged and usable:** `0x63:11` descends
  `0x8b → 0x7f`, `0x63:27` `0x0c → 0x00`, CAP std 4.9–14, SPEC ~20.
- **4150–5174 MHz is a hard capacitance overrun:** at 4148→4150 `0x63:27`
  wraps `0x00 → 0xff` and `0x63:11` pins at `0xff` with CAP std **~103–110**
  (int8 saturation / unusable IQ) from 4150 through 4800; `0x63:11` escapes
  `0xff` at 4825 (`0xf9`) but noise only recovers gradually, reaching
  CAP std ~3 at **5175 MHz**. This ~1 GHz overrun includes the previously
  assumed Zephyr-derived 4734–5900 window's lower half (4734–5174).
- **5175–6000 MHz is converged and quiet:** `0x63:11` descends `0xaf → 0x35`,
  CAP std typically 2.5–15, SPEC ~18.5–22.2. Band-1 `0x65:2` steps down
  `0x10→0x0e→0x08→0x06→0x04→0x02→0x00` at ~5250/5325/5575/5650/5775/5850
  (calibration-index boundaries), and no degradation occurs up to the
  6000 MHz tuning API limit.

**UI update:** `sdr5_band_supported()` now marks `1842..2037`, `2130..2725`,
`2825..4148` (crossing the clean 4000/4001 band edge) and `5175..6000 MHz`
as supported, excluding 4150..5174 MHz. Conducted known-tone sensitivity
and image rejection for the new 4001..4148 and 5175..6000 segments remain
pending; the band-1 DC/IQ calibration ladder is band-specific (§4).

### 16.1 Re-verification with confirmed 50 Ω load

After a report that the previous band-1 sweep might have had the antenna
attached, the full 4001–6001 MHz sweep was repeated with the 50 Ω terminator
confirmed (`/tmp/c5_lo_probe/band1_50ohm.log`): results reproduce within a
few std counts — 4001–4148 converged (std 2.9–7.6), **4150–4801 `0x63:11=0xff`
with CAP std ~100–106**, gradual recovery 4826–5151, clean 5175–6001 (std
2.3–6.6). Erasing `phy_init` (`0xf000, 0x1000`) for a fresh calibration did
not change the lower band-1 edge: 4734→`ff`/100.4, 4800→`ff`/106.7,
5000→`d1`/44.2, 5175→`af`/9.1, 5180→`ae`/8.8, 5190→`ac`/8.7.

Thus the 4150–5174 MHz overrun is **intrinsic to this chip/ROM/libphy
combination**, not external antenna overdrive. The published 4734–5900 MHz
"lock range" (Zephyr) reflects a different PHY/calibration path or theoretical
VCO range; on Board A with this firmware the usable 5 GHz band begins at
**~5175 MHz** (aligning with Wi-Fi channel 36 = 5180 MHz) and extends to the
6000 MHz API limit. The UI windows from §16 stand unchanged.

## 17. Can cap-register hacking remove the 4734–5174 MHz band-1 gap? (No)

Fitting `1/f²` to the converged band-1 segment 5175–6001 MHz
(`/tmp/c5_lo_probe/band1_50ohm.log`) gives `A=23806.6`, `B=81.84`,
`f(code=0)=6481 MHz`, **`f(code=255)=4731.1 MHz`** — essentially Zephyr's
4734 MHz figure. The required fine cap at 4734 MHz is ~254 (0xfe), nominally
inside 8 bits, while stock `phy_get_vco_init_new()` gives
`((5180-f)/12 - 86) & 0xff` = `0xcf` there (wrapped negative).

Two direct tests show the init-cap seed is **not** the cause:

1. **All-value init-cap sweep** at 4734 MHz (`0x63:27` = 0xEA–0xFF, including
   the LC-predicted 0xFE) and 4800 MHz (0xDB–0xFF), each with `RCAL`
   (`/tmp/c5_lo_probe/band1_cap_repair.log`): `0x63:11` stayed `0xff` and CAP
   std ~100 in every case. At 5000/5100/5175 init-cap changes had no effect
   on the recovering cap code.
2. **Checksum-gated `libphy.a` patch** (`--payload band1cap`, patched SHA256
   `7e1c2e90…`, `phy_i2c.o .text.phy_get_vco_init_new+0x5e`:
   `addi a0,a0,-86 → -110`, −24 cap codes in the 3000–5499 branch; boot
   2412 MHz unchanged): rebuilding the diagnostic harness and sweeping
   (`/tmp/c5_lo_probe/band1_patch_check.log`) showed 4001–4148 now also
   saturated (`0xff`, std ~95), while 4734–4800 remained `0xff`/std ~95–100
   and recovery still started near 5000–5175. **Rejected.**

**Conclusion:** the 4734–5174 MHz gap is an intrinsic band-1 VCO
capacitor-bank / calibration range limit (like 2038–2124 in band 0), not a
wrong init-cap constant. The Zephyr 4734 MHz bound is the theoretical
`code=0xff` resonance of that tank, but the deployed calibration path only
settles cleanly from ~5175 MHz (Wi-Fi ch36). No firmware cap-register or
init-cap-formula patch recovers the gap; the UI window `5175..6000 MHz` stands.

## 18. Above 6 GHz (diagnostic-only probe)

The production firmware/host clamps tuning to **400–6000 MHz**
(`rx_tuning.h`, `sdr5_app.c`, `sdr5_iq.c`), but the diagnostic harness was
temporarily extended to 12000 MHz (`/tmp/c5_lo_probe/esp-sdr`, not packaged)
and swept 6000–12000 MHz at 50 Ω (`above6g.log`, `above7500.log`,
`above8500.log`, `above10000.log`):

| Segment | `0x63:11` (fine cap) | `0x63:27` (init) | CAP std | SPEC |
|---|---|---|---|---|
| 6000–6400 | `0x35 → 0x02` | `0x45 → 0x23` | 1.8–5.4 | 18.4–21.9 |
| 6450–6800 | `0x00` (coarse-bank regime) | `0x1f → 0x02` | 1.8–4.7 | 18.4–19.6 |
| 6850–8750 | `0xa1 → 0x07` (converged after wrap `0x02→0xfe`) | `0xfe → 0x64` | 1.8–6.8 | 19–23.4 |
| 8800–9900 | `0x00` (coarse-bank regime) | `0x5b → 0x00` | 1.6–4.1 | 17.9–19.4 |
| 10000–11500 | `0x9a → 0x26` (converged after wrap `0x00→0xf7`) | `0xf7 → 0x83` | 2.1–7.4 | 20.3–23.3 |
| 11600–12000 | `0xff` (saturated) | `0x72 → 0x51` | 3.9–5.3 | 21.1–22.1 |

`0x6a:0 = 0xcf` (ref divider 12) and `0x65:0..2 = 30/08/00` stay constant;
`0x63:03` tracks `freq/9 mod 256` continuously through 12000 MHz.

**Interpretation:** the C5 band-1 PLL/VCO path responds and produces quiet
50 Ω noise far beyond the 6000 MHz API limit — including the entire **Wi-Fi 6E
5925–7125 MHz band** (6000–7125: CAP std 1.8–6.8, SPEC 18–23, converged cap),
with further clean segments to ~8800 and ~11500 MHz and another init-cap wrap
at ~9900/10000 that converges cleanly (unlike the 2038–2129 and 4150–5174
gaps). The VCO cap calibration finally saturates around 11600 MHz.

**Caveat:** this is register convergence plus a quiet terminator noise floor,
**not** validated RF sensitivity, PLL phase-noise/lock margin, or front-end
matching. ESP32-C5 is designed for 2.4/5 GHz Wi-Fi; the LNA/filter/gain above
6 GHz are uncharacterised, and band-1 calibration indices end at 5835 MHz
(`phy_freq_to_index`). Extending the UI/API toward 6E (7125 MHz) would require
known-tone/OTA validation (e.g. a 6 GHz Wi-Fi 6E AP) first.

Per user request the shipped tuning limit was raised from 6000 to **7125 MHz**
(`rx_tuning.h`, `sdr5_app.c`, `sdr5_iq.c`, `sdr5_bands.h`, host/app clamps), so
the whole Wi‑Fi 6E band is reachable via encoder/SET_FREQ/ACQUIRE. Verified on
Board A: `SET_FREQ 7125` ACK 0, `SET_FREQ 7126` ERR_RANGE, and `ACQUIRE` at
7125 MHz returns CRC-valid `S5D1` frames. IQDUMP now carries frequency in u32 MHz
and accepts the same 7125 MHz limit; this protocol change is not RF sensitivity
or lock validation. Without a 6 GHz signal source, sensitivity/lock margin above
6000 MHz remain unverified.

## 19. Confirmed init-cap wrap mechanism (50 Ω diagnostic, 2027-01-01)

Full C reconstructions and the hardware register map are in
[C5-PHY-DECODE.md](C5-PHY-DECODE.md). Two decisive findings from the pristine
`libphy.a` disassembly and controlled Board A tests (50 Ω terminator, no
`libphy.a` modification, no raw analog writes):

1. `phy_wait_rfpll_cal_end_new()` accepts every code for which
   `(uint8_t)(0x63:11 - 125) > 5`; equivalently, it rejects only `125..130`.
   Fine-cap saturation at `0xff` and low codes are therefore reported as
   convergence, with **no upper limit**.
   `0x63:12` is a constant `0x60` (fixed sanity flag, not a coarse-bank
   readout); the actual coarse bank is `0x68:2/3` (latched) and `0x63:11`.
2. At `2037→2038` and `4148→4150`, `phy_get_vco_init_new()` wraps from `0x00`
   to `0xff`, forcing the hardware coarse bank into its low extreme
   (`0x68:2/3=0x06/0x65` in band 0; low bank in band 1) and causing
   `0x63:11=0xff` with CAP16 std ~100 (4150–4800). A **temporary compile-time
   wrapper around `phy_set_freq_i2c_new()`** (a cross-object call that `--wrap`
   does reach) clamping `init_cap` to `0x00` produced a quiet 50 Ω noise floor
   (initially mistaken for convergence; see §20 for the corrected result):

| Window | Stock (`0x63:11`, std) | Clamp `init_cap=0` (`0x63:11`, std) |
|---|---|---|
| 2038–2129 | `0xff` throughout, 2.9–4.3 | `0x7f`, `0x68:2/3≈0x0d–0x11/0x70`, 2.4–7.7 |
| 4150–5174 | `0xff` 4150–4800 (std 98–106), then `0xd2→0xaf` | `0x7f` throughout, 2.9–4.0 |

Logs: `coarse_probe.log`, `clamp_aba.log`, `clamp_b1.log` in
`/tmp/c5_lo_probe/`. **Not shipped:** transitioning from clamped back to stock
wrapped init at 2130/5175 latches the low coarse bank (`0x63:11=0xff` even at
2412); a deployable fix needs smooth boundary handling and known-tone
validation. Clean software-only recovery (verified repeatedly, no power cycle):
`esptool erase-region 0xf000 0x1000` followed by `./build.sh xiao flash PORT`,
restoring exact stock baseline (`2412: 0x63:11=0x61, 0x63:27=0x83,
0x68:2/3=0x0d/76`). Board A is left on default sdr5 firmware with pristine
`libphy.a` (`verify_boot PASS`).

## 20. Clamp experiment rejected — quiet noise floor is not PLL lock

User feedback while sweeping the clamped windows: *cap value and resulting RX
frequency appear stuck; the spectrum shape stops moving as the tune frequency
changes.* A fine 5 MHz sweep with clamp enabled (`/tmp/c5_lo_probe/fine_clamp.log`)
confirms this:

- `0x63:11` stays **constant `0x7f` (127)** across 2040–2125 and 4150–5170,
  while the PLL SDM word `0x63:2..5` does advance with frequency
  (e.g. `0x00fe0000` at 2040 → `0x01134000` at 2125; `0x00cd1c71` at 4150 →
  `0x013e71c7` at 5170) and the coarse bank `0x68:2/3` only wiggles between
  two settings (`0x0d/0x70 ↔ 0x0e/0x71`) in band 0.
- `phy_wait_rfpll_cal_end_new()` rejects `125..130`; **127 is in that excluded
  window and never passes**. The hardware cap search therefore runs all 10
  retries and fails (its `phy_printf("error: pll_cal fail!!!")` is silent in
  this build). The receiver
  is not calibration-locked; the earlier low CAP16 std (2.9–4.0 at 50 Ω) was
  simply a quiet ADC noise floor from a terminated input, not evidence of PLL
  lock or tuned-frequency reception.

**Conclusion:** clamping the init cap does **not** unlock these blind spots;
the clamp hook was reverted and stock firmware restored
(`verify_boot PASS`, `libphy.a` pristine, `phy_init` erased and regenerated).
The fundamental issue remains the 8-bit fine-cap/code and coarse-bank limit:
`phy_wait_rfpll_cal_end_new()` accepts `0xff` as success without detecting
saturation, and no init-cap constant or single register bit can supply the
missing coarse capacitance. Any future attempt must prove genuine PLL
convergence (`0x63:11` in the valid 131..254 range, ideally near mid-scale and
**tracking** frequency) plus known-tone LO accuracy, not just a quiet 50 Ω
noise floor. See [C5-PHY-DECODE.md](C5-PHY-DECODE.md) §14 for the corrected
interpretation.

## 21. Deeper disassembly and flash-hook search (negative)

See [C5-PHY-DECODE.md](C5-PHY-DECODE.md) §10 correction and §15 for the full
hookability map and analog write trace. Summary:

- **Hook boundary:** linker `--wrap` reaches flash→ROM calls only. Both
  `phy_set_freq_i2c_new` and `phy_band_change` are reachable and fire **once per
  cap-search attempt**; `phy_wait_rfpll_cal_end_new`, `phy_restart_cal`,
  `phy_write_rfpll_sdm`, `phy_i2c_sdm_en`, `phy_wr_freq_mem`,
  `phy_freq_chan_en_sw`, `phy_freq_mem_change_5g_` are intra-object and **not**
  wrappable. `phy_freq_start_cal_5g_code`, `phy_pll_dac_mem_update`,
  `phy_rfpll_dreg_pvt_opt`, `phy_rfpll_cap_correct`, `phy_vco_code_cal` are
  **dead-stripped** on Board A ECO2 — earlier decode assumptions about an
  active 5 GHz loop-SNR cal path reading `0x63:12` were wrong.
- **Retry trace:** band 0 (2128/2130) executes 6 attempts
  (`0x63:15[7]=1`, `0x68:0[5..6]` + `0x68:7[3:2]=2` bias pulses each retry);
  band 1 (4800/5175) executes 2 attempts (`0x63:15[7]=0`, no `0x68:0[5]`
  pulse). `0x63:15[7]` is search polarity.
- **Exhausted:** 60-point `init_cap × degen_cap` grid and per-attempt adaptive
  init-cap ramp both leave `0x63:11=0xff` (or `0x7f` on a latched coarse bank),
  with no PLL convergence. No stock-callable hook narrows the blind spots.
- **Remaining option:** checksum/IDF-gated binary patch of flash `phy_rfpll.o`
  (e.g. `phy_wait_rfpll_cal_end_new` retry/polarity) or hardware/analog
  coarse-capacity work; expected limited by the LC_cap model (§9/§13).
- Board A restored to stock (`phy_init` erase + reflash, `verify_boot PASS`,
  `libphy.a` SHA unchanged).

## 22. Analog-only, forced-band, and memory-selector paths (negative)

These tests used the diagnostic harness, a 50 Ω terminator, and a fresh
`phy_init` erase + diagnostic flash before each sequence. They are not shipped
and are not evidence of RF sensitivity or PLL lock.

| Path | Result |
|---|---|
| `phy_chip_set_chan_ana()` directly (analog-only) | 2412 MHz control: fine `0x61`, CAP16 std 4.70. 2100 and 2038 MHz: fine `0xff`, std 55.94 and 55.23. 4800 MHz reached fine `0xfe`, but std remained 93.94; repeated `RCAL` left `0xfe` and did not improve the capture (std 106.41). |
| Good-base setup followed by analog-only tuning (`ANA2`) | 2400→2100/2038 still `0xff`; 5175→4800 reached `0xfe` with std 102.08; 5175→4150 still `0xff`. No recovery. |
| Forced band flag at the upper gap | 4800 MHz with band 0 or 1: fine `0xfe`, std about 102; 4150 MHz with either flag: fine `0xff`, std about 98. No recovery. |
| Calibration-memory selector preload | The active band-0 selector is `(freq - 2400) & 127` (default 83 outside that case). Preloading the target selector (2100 → 84), neighboring good selectors (2037 → 21, 2130 → 114), and 0/12/83 all left 2100 MHz at `0xff`. No memory contents were written; only channel-select pulses were used. |
| `wait` rejection patch + opt-in `phy_get_tm7` polarity inversion | The wrapper was confirmed in the ELF and exercised retries. 2100 MHz remained `0xff` (4 calls); 4800 MHz produced `0xdd` with inversion and `0xfd` without it, but CAP16 std stayed about 103 in both. The 2412 MHz control matched stock registers. Rejected. |

The apparently 9-bit value in `phy_pll_cap_mem_update()` is extracted as
`(word & 0xff) | ((word >> 4) & 0x100)`, but that routine is dead-stripped in
the normal Board-A link and has no archive caller. The generic memory-read
and channel-select interfaces are distinct; the read-only inspection did not
establish a usable extra capacitance bit. No memory-update/write experiment was
performed.

**Conclusion:** no safe stock-callable workaround was found for the blind
zones. The remaining options require a validated hardware coarse-bank/capacitance
solution or a tightly scoped, checksum/IDF-gated PHY patch. Do not repeat the
broad `0x6a:0[7:4]` band/regulator-code sweep. Board A was restored to stock
firmware and `verify_boot: PASS`; `libphy.a` remains pristine.
