# ESP32-C5 `libphy.a` RX tuning / VCO capacitor decode

Reconstructed (annotated pseudo-C, **not** original Espressif source) from the
pristine pinned ESP-IDF `libphy.a`:

- IDF commit `25fe69f946311abdaf9ad56591f25fedbc20ac98`
- `components/esp_phy/lib/esp32c5/libphy.a` SHA256
  `dbf33c418c8d408d4005c849d12a1432deea82e2e5e57de3c8ddf914d104fffb`
- Relocatable disassembly: `riscv32-esp-elf-objdump -dr` of each `.o`
  (`/tmp/c5_phy_dis_rel.txt`, `/tmp/c5_phy_objs/*.o`).

Every constant below is decoded from RISC-V immediates and `.rodata`; register
names use the diagnostic `LO? blk cmd reg` convention (`0x63:11` = block 0x63,
command 1, register 11). For measured behavior see [C5-PHY.md](C5-PHY.md).

### Hardware map and naming convention

| Address | Meaning |
|---|---|
| `0x63:0[3]` | hardware VCO cap-search start bit (cleared while writing SDM, set by `phy_restart_cal`) |
| `0x63:2..5` | 4-byte PLL SDM word, MSB-first across bytes (`0x63:2` = bits 31..24, `0x63:5` = bits 7..0) |
| `0x63:6[7:6]` | 2-bit VCO cap trim adjusted by `phy_vco_code_cal()` |
| `0x63:7` | `phy_get_xtal_code()` byte (0x80 at 2402 MHz, else 0) |
| `0x63:11` | **fine VCO capacitor code** (8-bit, binary-weighted parallel caps; 0xff = max C) |
| `0x63:12` | constant `0x60` on Board A (bits 5:0 = `0x20`); fixed calibration sanity flag, **not** a coarse-bank readout |
| `0x63:15[7]` | `phy_wait_rfpll_cal_end_new()` cap-search polarity toggle (`tm7`) |
| `0x63:21[4:0]` | `phy_get_dcap_degen()` degeneracy capacitor code |
| `0x63:23[7:4]` | fixed `0xf` (`0x63:23 = 0xf2`) |
| `0x63:27` | **8-bit VCO init cap** = `phy_get_vco_init_new(freq)` (wraps mod 256) |
| `0x65:0..4` | band-1 / 5 GHz analog bank; `0x65:2` = `ROM_CAL_TABLE[phy_freq_to_index(freq)]` |
| `0x66`, `0x67` | ADC / RF front-end bias and rate registers |
| `0x68:2/3` | **latched coarse VCO capacitor bank** (band 0); hard read-only from host |
| `0x6a:0[7:4]` | **VCO band/regulator code**: stock 9 (`0x9f`) below 4000 MHz, 12 (`0xcf`) at/above 4000; not a general reference divider |
| `0x6a:1` | `phy_band_i2c_set()` constant `0x7f` |
| `0x600a001c[6:0]` | calibration-memory selector; `phy_freq_chan_en_sw()` clamps band 0 to 83, while the active RFPLL path writes the low 7 bits directly |
| `0x600a0020`, `0x600a0024/28`, `0x600a0030`, `0x600a0040` | calibration-memory read/stride/mode/data window |
| `0x600a0434`, `0x600a0888`, `0x600a7848` | analog band-select MMIO bits (`phy_band_reg`) |
| `0x6080e10[0..6]` | ROM calibration byte table indexed by `phy_freq_to_index(freq)` |
| `0x40000014` | `_rom_eco_version` (= 2 on Board A rev v1.0) |
| `0x40810e60` | `phy_param` RAM struct (0x438 bytes) |
| `0x4085faac`, `0x4081eee8` | ROM PHY function table and `g_phyFuns` pointer |
| `0x4085fc6c` | `phy_rom_phyFuns_eco1` (pointer to ROM function table) |

Descriptive names are used below instead of raw RISC-V register aliases (`a0..a5`,
`s0..s10`, `t0..t6`): `freq_mhz`, `init_cap`, `fine_cap`, `coarse_bank_cap`,
`degen_cap`, `sdm_word`, `vco_band_code`, `cap_trim`, `cal_index`, `loop_gain`,
`loop_snr`, `search_polarity`, `coarse_cap_flag`, `phy_param`. Where the exact original identifier is
unknown, the name describes the decoded function. Earlier text that calls the
`0x6a` field a reference divider is superseded by the VCO band/regulator-code
identification; broad sweeps of that field are unsafe.

## 1. Analog I²C primitives

```c
/* phy_chip_i2c_writeReg(): ROM shim; remaps literal block 0x62 -> 0x65 on C5.
 * phy_get_i2c_read_mask_() supplies a 4-byte bitmask per block (0x62=0x0008,
 * 0x65=0x0400).  phy_param[0] holds the ROM PHY function table pointer;
 * On ECO3 only, libphy overrides live at phy_param + 4..60 (see §12). */
void phy_i2c_writeReg_Mask(uint8_t blk, uint8_t /*cmd*/, uint8_t reg,
                           uint8_t hi, uint8_t lo, uint8_t val) {
    uint8_t cur  = phy_chip_i2c_readReg(blk, 1, reg);
    uint8_t mask = (((1u << (hi - lo + 1)) - 1u) << lo) ^ 0xffu;
    phy_chip_i2c_writeReg(blk, reg, (cur & mask) | (val << lo));
}
uint8_t phy_i2c_readReg_Mask(uint8_t blk, uint8_t /*cmd*/, uint8_t reg,
                             uint8_t hi, uint8_t lo) {
    uint8_t v = phy_chip_i2c_readReg(blk, 1, reg);
    return (v >> lo) & ((1u << (hi - lo + 1)) - 1u);
}
```

`phy_get_data_sat(v, hi, lo)` in `phy_basic.o` implements
`out = (hi < v) ? v : (v < lo ? lo : hi)` — used to quantize degen caps.

## 2. Boot-time VCO cap calibration (`phy_vco_init_cal`, `phy_i2c.o`)

```c
void phy_vco_init_cal(void) {
    phy_chip_set_chan_ana(14);              /* 2412 MHz reference tune */
    uint16_t cap2412 = phy_chip_i2c_readReg(0x63, 11); /* fine cap 0x63:11 */
    phy_param[0x41f] = 1;                   /* enable calibrated VCO formula */
    phy_param[0x420] = cap2412;             /* uint16 stored init cap */
    phy_param[0x94] &= ~0x20u;              /* clear bit 5 */
    phy_chan_freq_hw_init(2, 4);            /* generate RF frequency memory */
}
```

This is why the real init-cap formula contains `cap2412 + 30`, not a literal
`107`: on Board A `cap2412 ≈ 0x61 = 97`, giving `97 + 30 = 127`.

## 3. VCO init cap (`phy_get_vco_init_new`, `phy_i2c.o`)

```c
uint8_t phy_get_vco_init_new(uint32_t freq) {
    int32_t v;
    if (freq <= 2999) {
        if (phy_param[0x41f])               /* calibrated branch */
            v = ((int32_t)2484 - (int32_t)freq) / 3 + (int)phy_param[0x420] + 30;
        else                                /* ROM fallback branch */
            v = ((int32_t)2400 - (int32_t)freq) / 3 + 127;
    } else if (freq <= 5499) {
        v = ((int32_t)5180 - (int32_t)freq) / 12 - 86;
    } else {
        v = ((int32_t)5500 - (int32_t)freq) / 12 + 110;
    }
    return (uint8_t)v;                      /* wraps mod 256 */
}
```

Wrap points: `500→525`, `1250→1275`, `2037→2038`, `6850→6850/6851` (byte wrap),
`9900→10000`. The 8-bit result is written directly to `0x63:27` (§5).

## 4. Analog setup per frequency (`phy_set_freq_i2c_new`, `phy_i2c.o`)

```c
uint8_t phy_get_dcap_degen(uint32_t freq_mhz) { /* 0x63:21[4:0] */
    int32_t degen_cap;
    if (freq_mhz <= 4000)
        degen_cap = (freq_mhz < 2439) ? 30 : 16;
    else
        degen_cap = (int16_t)((5880 - (int32_t)freq_mhz) / 36 + 10);
    return phy_get_data_sat(degen_cap, 31, 10); /* 10 | 31 | degen_cap > 31 */
}

uint8_t phy_get_xtal_code(uint32_t freq) { /* 0x63:7 */
    /* LANCHOR0 = {5180, 5280, 5560, 5640, 5610, 5620, 5765, 5855} */
    return (freq == 2402) ? 128 : 0;
}

void phy_set_freq_i2c_new(uint32_t freq) {
    phy_i2c_writeReg_Mask(0x63, 1, 21, 4, 0, phy_get_dcap_degen(freq));
    phy_i2c_writeReg_Mask(0x6a, 1,  0, 7, 4, freq >= 4000 ? 12 : 9); /* refdiv */
    phy_i2c_writeReg_Mask(0x63, 1,  7, 7, 0, phy_get_xtal_code(freq));
    phy_chip_i2c_writeReg(0x63, 27, phy_get_vco_init_new(freq));    /* init cap */
    phy_i2c_writeReg_Mask(0x63, 1, 23, 7, 4, 15);                   /* 0xf2 */
}
```

## 5. PLL SDM word (`phy_rfpll_set_freq`, `phy_write_rfpll_sdm`, `phy_rfpll.o`)

```c
/* pll_mode selects denominator from .rodata.CSWTCH.37 = {26, 32, 48};
 * modes outside 1..3 default to 40.  frac_khz is the fractional kHz offset. */
uint32_t freq_scaled_18 = (uint32_t)((freq_mhz << 18) + ((frac_khz << 18) / 1000));
uint32_t sdm_denominator = (pll_mode >= 1 && pll_mode <= 3)
                         ? pll_mode_denominator[pll_mode - 1] : 40; /* 26,32,48,40 */
uint32_t sdm_word = 0xff000000u;
if (freq_mhz > 4000) sdm_word += (freq_scaled_18 * 4u) / (3u * sdm_denominator);
else                 sdm_word += (freq_scaled_18 * 4u) / sdm_denominator;

/* phy_write_rfpll_sdm(sdm_word): bytes written MSB-first to 0x63:2..5 */
phy_i2c_writeReg_Mask(0x63, 1, 0, 3, 3, 0);     /* clear cap-search start bit */
phy_chip_i2c_writeReg(0x63, 2, (sdm_word >> 24) & 0xff);
phy_chip_i2c_writeReg(0x63, 3, (sdm_word >> 16) & 0xff);
phy_chip_i2c_writeReg(0x63, 4, (sdm_word >>  8) & 0xff);
phy_chip_i2c_writeReg(0x63, 5,  sdm_word        & 0xff);
```

`0x63:0` bit 3 is the **hardware VCO capacitor search start** trigger.
`0x63:6[7:6]` is an additional 2-bit cap trim adjusted by `phy_vco_code_cal`.

## 6. The cap-search convergence check (`phy_wait_rfpll_cal_end_new`, `phy_rfpll.o`)

This is the single most important function for the blind spots:

```c
void phy_wait_rfpll_cal_end_new(uint32_t freq_mhz) {
    uint8_t search_polarity = phy_get_tm7();
    for (int tries = 0; tries < 10; tries++) {
        phy_i2c_writeReg_Mask(0x63, 1, 15, 7, 7, search_polarity);
        phy_restart_cal();
        ets_delay_us(20);
        uint8_t fine_cap_margin = phy_chip_i2c_readReg(0x63, 11) - 125;
        if ((uint8_t)fine_cap_margin > 5)
            return;                         /* accept every code except 125..130 */
        search_polarity = !search_polarity; /* toggle hw search polarity */
    }
    phy_printf("error: pll_cal fail!!!\n");
}
```

**Key blind-spot mechanism:** the predicate accepts every code except
`125..130` (`0x7d..0x82`); in particular, it accepts `0xff` and low codes as
well as the usual mid/high codes. There is **no check that `0x63:11 < 0xff`**.
When the required capacitance exceeds what the 8-bit fine cap + coarse bank can
deliver, the search rails at `0xff` (max capacitance / lowest tunable
frequency) and the driver declares success. This is exactly the observed
behavior in 1250–1675, 2038–2129 and 4150–5174 MHz. The rejected `wait` patch
changed `-125 -> -255`, moving the rejected set to `0x00..0x04` plus `0xff`;
it cannot create missing capacitance.

## 7. `phy_vco_code_cal` (`phy_vco.o`) — 2-bit cap trim

```c
void phy_vco_code_cal(void) {
    uint8_t cap_trim = phy_i2c_readReg_Mask(0x63, 6, 7, 6); /* bits [7:6] */
    for (int tries = 0; tries < 3; tries++) {
        uint8_t fine_cap_delta = (uint8_t)(phy_chip_i2c_readReg(0x63, 11) - 127);
        if (fine_cap_delta > 4) break;      /* >4 LSB above center: stop */
        if (fine_cap_delta > 1) return;     /* 2..4 LSB: converged */
        cap_trim -= 3;                      /* shift cap trim down */
        phy_get_data_sat(phy_abs_temp(cap_trim), 3, 0);
        phy_i2c_writeReg_Mask(0x63, 6, 7, 6, phy_abs_temp(cap_trim));
        phy_restart_cal();
    }
}
```

## 8. Channel/PLL tune chain (`phy_hw_freq.o`)

```c
void phy_set_channel_rfpll_freq_new(uint8_t mode, uint32_t channel, uint32_t off) {
    uint32_t freq = phy_chan_to_freq(channel);       /* MHz */
    phy_param[42] = (freq >= 4001);                  /* band-0 / band-1 flag */
    phy_param[144] = (uint16_t)freq;
    phy_band_change(freq);                           /* §9 */
    phy_set_rf_freq_offset(mode, freq, off);         /* SDM + cal memory */
    phy_wait_rfpll_cal_end_new(freq);                /* §6 */
    /* 0x600a001c low 7 bits: band-0, freq <= 2482 -> (int16)(freq-2400)&0x7f,
     * otherwise fixed 83 (0x53). */
    uint8_t chan_idx = 83;
    if (!phy_param[42] && freq <= 2482)
        chan_idx = (uint16_t)(freq - 2400) & 0x7f;
    REG(0x600a001c) = (REG(0x600a001c) & ~0x80u) | (chan_idx & 0x7f);
    phy_freq_set_reg(freq);          /* phy_set_rx_pbus_freq + nrx + cfo + iq_swap */
    phy_get_pwdet_offset_new(freq);
    phy_reset_ckgen();
}

void phy_set_rf_freq_offset(uint8_t pll_mode, uint32_t freq_mhz, uint32_t offset_khz) {
    uint32_t sdm_word;
    phy_set_rfpll_freq(pll_mode, freq_mhz, offset_khz, &sdm_word);
    if (phy_param[42])                        /* freq_mhz >= 4001 */
        phy_ckgen_5g_cal(freq_mhz);           /* 0x65:2 = ROM[0x6080e10 + cal_index] */
    else if (freq_mhz > 2482)
        phy_freq_mem_change_5g_(&sdm_word);   /* writes calibration slot 83 */
}

void phy_set_rfpll_freq(uint8_t pll_mode, uint32_t freq_mhz, uint32_t offset_khz,
                        uint32_t *sdm_word_out) {
    phy_param[357] = (uint16_t)freq_mhz;
    phy_rfpll_set_freq(freq_mhz, pll_mode, offset_khz, sdm_word_out); /* §5 */
    phy_write_rfpll_sdm(sdm_word_out);        /* 0x63:0 bit3 cleared */
    phy_set_freq_i2c_new(freq_mhz);           /* §4, writes 0x63:27 */
    phy_restart_cal();                        /* sets 0x63:0 bit3 -> HW search */
    phy_i2c_sdm_en(phy_param[42]);
    ets_delay_us(300);
}
```

`phy_band_change()` calls `phy_band_i2c_set()` (`0x6a:1 = 0x7f`),
`phy_band_reg()` (MMIO `0x600a0434`, `0x600a0888`, `0x600a7848` band bits),
`phy_iq_swap_set()`, and `phy_tatget_pwr_band()` (20-byte TX-power table).

## 9. Frequency-to-index and calibration ROM table (`phy_init.o`, `phy_hw_freq.o`)

```c
/* phy_freq_to_index(freq): selects the ROM calibration byte at 0x6080e10+idx */
unsigned phy_freq_to_index(uint32_t freq_mhz) {
    if (freq_mhz < 5240) return 0;
    if (freq_mhz < 5320) return 1;
    if (freq_mhz < 5560) return 2;
    if (freq_mhz < 5640) return 3;
    if (freq_mhz < 5755) return 4;
    if (freq_mhz <= 5835) return 5;
    return 6;                        /* beyond table: clamped / extrapolated */
}

/* phy_ckgen_5g_cal(): only for band-1 (freq >= 4001) */
void phy_ckgen_5g_cal(uint32_t freq_mhz) {
    uint8_t cal_index = phy_freq_to_index(freq_mhz);
    uint8_t rom_cal_byte = *(const uint8_t *)(0x6080e10u + cal_index);
    phy_chip_i2c_writeReg(0x65, 2, rom_cal_byte); /* observed 0x65:2 steps */
    phy_chip_i2c_writeReg(0x65, 1, 8);
    phy_chip_i2c_writeReg(0x65, 4, 13);
    ets_delay_us(20);
}

/* phy_rfpll_cal_index(freq, &byte): coarse SDM/cal selector */
unsigned phy_rfpll_cal_index(uint32_t freq_mhz, uint8_t *cal_byte_out) {
    if (freq_mhz <= 3999) { *cal_byte_out = 80; return 0; }
    if (freq_mhz <= 5284) { *cal_byte_out = 80; return 2; }
    if (freq_mhz <= 5449) { *cal_byte_out = 80; return 1; }
    if (freq_mhz <= 5774) { *cal_byte_out = 64; return 0; }
    *cal_byte_out = 28; return 2;
}
```

## 10. Dead-stripped 5 GHz calibration helper (`phy_freq_start_cal_5g_code`, `phy_rfpll.o`) — NOT linked on Board A

**Correction (§15):** `phy_freq_start_cal_5g_code`, `phy_pll_dac_mem_update`,
`phy_rfpll_dreg_pvt_opt`, `phy_rfpll_cap_correct` and `phy_vco_code_cal` have no
callers and are **dead-stripped** from the final ECO2 `esp_sdr.elf`. They do
**not** execute on Board A; `0x63:12` (constant `0x60`) is not gated by an
active loop-SNR check. The active tuning path is `phy_set_channel_rfpll_freq_new`
→ `phy_set_rfpll_freq` → `phy_set_freq_i2c_new` + `phy_restart_cal` +
`phy_wait_rfpll_cal_end_new`, as traced in §15.

Called when tuning above 2482 MHz (five GHz / 6 GHz path); it sweeps the
`0x6a:0` reference-divider group (1, 2, 3) and requires **both** fine cap and
coarse bank to be alive:

```c
/* freq <= 5399: outer = 1..2, retries = 4; freq >= 5400: outer = 1..3, retries = 2 */
for (outer_refdiv = start_refdiv; outer_refdiv < max_refdiv; outer_refdiv++) {
    phy_i2c_writeReg_Mask(0x6a, 1, 0, 7, 4, outer_refdiv);
    ets_delay_us(10);
    for (retry = 0; retry < max_retry; retry++) {
        phy_restart_cal();
        ets_delay_us(200);
        uint8_t fine_cap = phy_chip_i2c_readReg(0x63, 11);
        uint8_t coarse_cap_flag = phy_i2c_readReg_Mask(0x63, 12, 5, 0);
        if (fine_cap <= 40 || coarse_cap_flag == 0) goto next_outer;
        int loop_gain = phy_param[42] ? 50 : 60;
        phy_get_loop_snr(loop_gain, 0, &phy_param[0x2bc], 0); /* writes phy_param[350] */
        int loop_snr = (int16_t)phy_param[353];
        if (loop_snr > 31) loop_gain -= 20;
        else if (loop_snr <= 21) loop_gain += 20;
        phy_get_loop_snr(loop_gain, 0, &phy_param[0x2bc], 0);
        /* success requires positive loop-SNR margin and fine_cap > 40, flag != 0 */
        int snr_margin = (int16_t)(phy_param[350] - loop_snr);
        if (snr_margin > 0) {
            uint8_t fine_cap_final = phy_chip_i2c_readReg(0x63, 11);
            uint8_t coarse_flag_final = phy_i2c_readReg_Mask(0x63, 12, 5, 0);
            if (fine_cap_final > 40 && coarse_flag_final != 0) {
                phy_param[352] = fine_cap_final;    /* +704 */
                phy_param[353] = coarse_flag_final; /* +706 */
                phy_param[354] = outer_refdiv;      /* +708 */
                return SUCCESS;
            }
        }
    }
}
return FAIL;
```

Measured on Board A (`coarse_probe.log`): `0x63:12` is constant **`0x60`**
(bits 5:0 = `0x20`) across every frequency and band, so `coarse_cap_flag != 0`
is a fixed calibration-engine sanity check rather than a live coarse-bank
readout. The variable coarse bank is `0x68:2/3` (band 0) plus `0x63:11` (fine
cap); `0x68:2/3` stays pinned at `0x06/0x65` for the lower overrun gaps and
`0x31/0x7f` for the 2750–2824 MHz upper overrun.

## 11. RF frequency calibration memory (`phy_init.o`, `phy_hw_freq.o`)

```c
/* phy_get_freq_init(count=516, mode): generates entries 0..515 for 2400..2915 MHz */
for (uint16_t entry_index = 0; entry_index < count; entry_index++) {
    uint16_t freq_mhz = 2400 + entry_index;
    uint8_t degen_cap = phy_get_dcap_degen(freq_mhz) | (phy_param[148] & ~0x20u);
    uint8_t init_cap = phy_get_vco_init_new(freq_mhz);
    uint32_t sdm_word;
    phy_rfpll_set_freq(freq_mhz, pll_mode, phy_param[49], &sdm_word);
    uint8_t xtal_code = phy_get_xtal_code(freq_mhz);
    uint8_t rom_cal_byte = *(const uint8_t *)(0x6080e10u + phy_freq_to_index(freq_mhz));
    phy_freq_mem_data(&cal_mem_entry, &sdm_word, init_cap, degen_cap,
                      xtal_code, rom_cal_byte, 0, 0);
    phy_wr_freq_mem(entry_index, &cal_mem_entry); /* 3 x 32-bit words per entry */
}

/* phy_freq_chan_en_sw(idx): hardware calibration-memory bank select */
void phy_freq_chan_en_sw(unsigned idx) {
    /* Band 0 caps index at 83 (2400+83=2483 MHz); band 1 passes idx unmodified.
     * Only the low 7 bits of REG(0x600a001c) survive, so band-1 idx wraps
     * modulo 128 (idx = (freq - 4000) & 0x7f for Wi-Fi channel indices). */
    if (!phy_param[42] && idx > 83) idx = 83;
    REG(0x600a001c) = (REG(0x600a001c) & ~0x80u) | (idx & 0x7f);
    REG(0x600a001c) |= 0x20000u; ets_delay_us(1);
    REG(0x600a001c) &= ~0x20000u;
}
void phy_write_chan_freq(uint8_t channel) {
    phy_freq_chan_en_sw((uint8_t)(phy_chan_to_freq(channel) - 4000));
}

/* phy_freq_mem_change_5g_(sdm): writes the 12-byte 5 GHz reference slot 83
 * using the current analog registers plus the new SDM word. */
void phy_freq_mem_change_5g_(uint32_t *sdm) {
    uint32_t a = phy_chip_i2c_readReg(0x63, 27);  /* init cap */
    uint32_t b = phy_chip_i2c_readReg(0x63, 21);  /* degen */
    uint32_t c = phy_chip_i2c_readReg(0x63,  7);  /* xtal code */
    uint32_t d = phy_chip_i2c_readReg(0x65,  2);  /* ROM cal byte */
    uint8_t mem[12];
    phy_freq_mem_data(mem, sdm, a, b, c, d, 0, 0);
    phy_wr_freq_mem(83, mem);
    REG(0x600a001c) = (REG(0x600a001c) & ~0x80u) | 83;
}

/* phy_pll_cap_mem_update(int8_t delta): applies a cap correction across 83
 * consecutive RF-memory words (stride/count decoded from HW registers). */
void phy_pll_cap_mem_update(int8_t delta) {
    unsigned param = phy_get_freq_mem_param(2);   /* (mode<<16)|(stride<<8)|base */
    unsigned addr = param & 0xff, stride = (param >> 8) & 0xff;
    for (int i = 83; i > 0; i--, addr += stride) {
        uint32_t w = phy_read_rf_freq_mem(addr, 2);
        uint32_t cap = ((w >> 4) & 0x100) | (w & 0xff);
        cap = (int16_t)(cap + delta);
        uint32_t upd = (w & 0xeff00u)
                     | ((cap >> 8) << 12) | (cap & 0xff);
        phy_freq_i2c_mem_write(addr, upd, 3);
    }
    REG(0x600a001c) = (REG(0x600a001c) & ~0x80u) |
                      ((phy_chan_to_freq(phy_param[144]) + 32) & 0x7f);
}

/* phy_read_rf_freq_mem(addr, mode): 0x600a001c=addr, 0x600a0030=mode,
 * pulse 0x600a0020 bit0, returns 0x600a0040. */
```

## 12. ROM dispatch and linker-wrap behavior on Board A (ECO2)

Board A reports `_rom_eco_version = 2` (read from ROM address `0x40000014`).
Decompiled `phy_get_romfunc_addr()` behavior on this chip:

```c
void phy_get_romfunc_addr(void) {
    if ((_rom_eco_version & 15) == 3) {
        /* ECO3-only path: installs libphy overrides at phy_param + 4..60.
         * NOT taken on Board A (ECO2). */
        void **override_slots = (void **)phy_param_addr((unsigned)&phy_param[0]);
        override_slots[ 5] = (void *)phy_set_freq_i2c_new;
        override_slots[ 8] = (void *)phy_set_channel_rfpll_freq_new;
        /* ... other libphy overrides ... */
        *(void **)0x4081eee8 = override_slots;
        return;
    }
    *(void **)0x4081eee8 = phy_get_romfuncs(); /* = &phy_rom_phyFuns_eco1 */
}
```

Measured memory on Board A:
- `phy_param = 0x40810e60` (0x438 bytes); `phy_param_addr(x)` returns `x`
  unchanged (identity on the address passed).
- `g_phyFuns = 0x4081eee8` holds `0x4085faac` (the ROM PHY function table,
  entries `0x4000xxxx`); `phy_rom_phyFuns_eco1 = 0x4085fc6c` holds the pointer
  to that table.
- **No ECO3 override slots are installed on ECO2**, so patching `phy_param`
  cannot redirect `phy_set_freq_i2c_new` here.

Linker `--wrap` results (measured, 50 Ω, `/tmp/c5_lo_probe/`):
- `--wrap=phy_get_vco_init_new` is **ineffective**: the call from
  `phy_set_freq_i2c_new()` to `phy_get_vco_init_new()` is intra-object inside
  `phy_i2c.o`, so intra-archive relocations still bind to the local symbol.
- `--wrap=phy_set_freq_i2c_new` **works**: the call from `phy_rfpll.o` to
  `phy_i2c.o` is a cross-object undefined reference that GNU ld redirects to
  `__wrap_phy_set_freq_i2c_new`. A wrapper can reproduce the 5 analog writes
  with a custom `init_cap` while leaving `libphy.a` byte-for-byte pristine and
  reverting cleanly on reflash. This is the safe hook used in §14.

## 13. What this tells us about the blind spots

| Region | Decoded cause |
|---|---|
| 2038–2129, 1250–1675, 4150–5174 | `phy_get_vco_init_new()` wraps mod 256 at band boundaries; required fine-cap code exceeds 255 (LC fits: +20.6 LSB at 2038; ~90+ at 1600; band-1 at 4734 needs ~254 but boot calibration settles only near 5175). `phy_wait_rfpll_cal_end_new()` accepts `0xff` (and low codes) as success; only `125..130` are rejected, so saturation is silent. **Confirmed experimentally for 2038–2129 and 4150–5174 in §14.** |
| 2750–2824 | `phy_freq_chan_en_sw()` caps band-0 calibration index at 83 (2483 MHz) and `phy_freq_mem_change_5g_` overwrites slot 83; `0x63:11` rails at `0x00` with coarse bank pinned at `0x32/0x7f`. |
| 2825–4000 / >4000 | Active path uses `phy_set_channel_rfpll_freq_new` → `phy_set_rfpll_freq` + `phy_wait_rfpll_cal_end_new` (see §15); the `phy_freq_start_cal_5g_code()` loop-SNR check from §10 is dead-stripped on Board A. `0x63:12` is constant `0x60` and is **not** a coarse-bank readout. |
| Above 6000 (6E, up to 7125) | Same cap-search path as 5 GHz, with `phy_ckgen_5g_cal()` ROM byte clamped to index 6 (`freq > 5835`); empirically converges cleanly to ~11500 MHz (§18 of C5-PHY.md). |

## 14. Confirmed init-cap wrap fix (diagnostic-only, not packaged)

Controlled A/B/A experiments with a toggleable `--wrap=phy_set_freq_i2c_new`
hook that **clamps `init_cap` to 0** instead of allowing the mod-256 wrap
(`/tmp/c5_lo_probe/clamp_aba.log`, `/tmp/c5_lo_probe/clamp_b1.log`, 50 Ω):

| Window | Stock (A) | Clamped `init_cap=0` (B) |
|---|---|---|
| 2038–2129 | `0x63:11=0xff`, `0x63:27` wraps `0xff→0xe1`, `0x68:2/3=06/65`, CAP std 2.9–4.3 | `0x63:11=0x7f`, `0x63:27=0x00`, `0x68:2/3=0x0d–0x11/0x70–0x71`, CAP std 2.4–7.7 |
| 4150–5174 | `0x63:11=0xff` (4150–4800) then `0xd2→0xaf`, CAP std 8–106 | `0x63:11=0x7f`, `0x63:27=0x00`, CAP std **2.9–4.0** across the full 1025 MHz |

**Corrected interpretation (rejected; C5-PHY.md §20):** a fine 5 MHz sweep
(`fine_clamp.log`) shows `0x63:11` stays **constant `0x7f` (127)** across both
clamped windows while the SDM word advances; 127 is inside the predicate's
**excluded `125..130` window**, so the cap search never actually converges
(10 retries, silent error print). The low CAP16 std
was only a quiet 50 Ω ADC noise floor, **not PLL lock** — matching user
observation that the spectrum stops moving with tuning. The hook was reverted.

**Boundary hazard:** transitioning from clamped (init=0, high coarse bank)
back to stock wrapped init (`0xe1` at 2130, `0xaa` at 5175) can also latch the
low coarse bank (`06/65`) and leave `0x63:11=0xff` even at 2412.

**Clean recovery protocol (no power cycle needed):**
```sh
esptool --chip esp32c5 -p PORT erase-region 0xf000 0x1000
./build.sh xiao flash PORT
```
Restores exact baseline (`2412: 0x63:11=0x61, 0x63:27=0x83, 0x68:2/3=0x0d/76`),
verified repeatedly on Board A. `VCAL 2412` can also restore RX liveness but
re-measures the boot cap constant into a different state, so the erase+reflash
above is preferred for returning to stock.

## 15. Flash/ROM hook boundary, per-write retry trace, and exhausted hook search

### Which hooks are actually reachable

`esp_sdr.elf` links flash `libphy.a` objects at `0x4204xxxx` but many low-level
PHY helpers at `0x4080xxxx` (ROM/ROM-aliased). `-Wl,--wrap=<sym>` intercepts
**flash→ROM** references, but **not ROM→ROM** or intra-object calls that were
already resolved when the archive member was linked. Diagnostic ELF call counts
for `--wrap=phy_i2c_writeReg_Mask`: 63 redirections (flash callers:
`phy_i2c_correct`, `phy_i2c_sdm_en`, `phy_write_rfpll_sdm`, `phy_restart_cal`,
`phy_wait_rfpll_cal_end_new`, `register_chipv7_phy`, ...) but **none** of the
three calls inside flash `phy_set_freq_i2c_new` (they bind directly to
`0x40805120 <phy_i2c_writeReg_Mask>` and `0x4080505c <phy_chip_i2c_writeReg>`).

Reachable via `--wrap` at the active tuning boundary:
- `phy_set_freq_i2c_new` (`phy_rfpll.o:phy_set_rfpll_freq` → `phy_i2c.o`) —
  called **once per cap-search attempt**.
- `phy_band_change` (`phy_rfpll.o:phy_set_channel_rfpll_freq_new` → `phy_init.o`)
  — also called **once per attempt**, so it cannot serve as a per-tune init
  marker.

**Not** reachable via `--wrap` at the relevant call sites (intra-object in
`phy_rfpll.o` or `phy_hw_freq.o`): `phy_restart_cal`, `phy_write_rfpll_sdm`,
`phy_i2c_sdm_en`, `phy_wait_rfpll_cal_end_new`, `phy_set_rf_freq_offset`,
`phy_set_pbus_mem_5g`, `phy_freq_chan_en_sw`, `phy_write_chan_freq`,
`phy_wr_freq_mem`, `phy_freq_i2c_mem_write`, `phy_read_rf_freq_mem`,
`phy_ckgen_5g_cal`, `phy_freq_mem_change_5g_`.

### Exact analog retry sequence (buffered `--wrap=phy_i2c_writeReg_Mask`, `/tmp/c5_lo_probe/trace_tune.log`)

| Tune | wrapped writes | distinct sequence (repeated per attempt) |
|---|---|---|
| 2128 (`0x63:11=0xff`) / 2130 (`0xe4`) | 69 = 6 attempts | `0x63:0[3]` 0→1 (SDM latch), `0x63:0[0]` 0→1 (`phy_restart_cal`), `0x63:19[1]=0`, `0x63:19[0]` 0→1, `0x68:0[5]=1`, `0x68:7[3:2]=2`, `0x68:0[6]` 1→0, `0x63:15[7]=1`, `0x61:0[7]=0` |
| 4800 (`0xff`) / 5175 (`0xaf`) | 27 = 2 attempts | same minus `0x68:0[5]=1`; **`0x63:15[7]=0`**, `0x63:19[1]=1` |

`0x63:15[7]` is the cap-search polarity (`tm7`); band 0 uses polarity 1 and
6 attempts, band 1 uses polarity 0 and 2 attempts. `0x68:0[5..6]` /
`0x68:7[3:2]` are band-0 bias/coarse pulses repeated on every retry.

### Exhausted flash-hook parameter space (all negative)

1. **Init-cap × degen grid** (`/tmp/c5_lo_probe/param_hunt.log`): 10 init caps
   (`0x00..0xff`) × 6 `degen_cap` values (stock/0/10/16/26/31) at 2100 and
   4800. Every combination gives `0x63:11=0xff`; 2100 CAP16 std 2.5–10.6
   (quiet 50 Ω noise), 4800 std ~104–108 (saturated).
2. **Per-attempt adaptive init_cap** (`TMODE 1/2`, dual `phy_band_change` +
   `phy_set_freq_i2c_new` hooks): `prev_fine` read on every attempt stays
   `0xff` (or `0x7f` on a latched coarse bank); stepping init_cap per attempt
   never brings `0x63:11` into `131..254`.

**Consequence:** neither static nor closed-loop init-cap control at the flash
hook boundary can repair the blind spots. A further attempt would have to patch
**flash `phy_rfpll.o` code itself** (checksum/IDF-gated `tools/c5_phy_patch.py`)
to alter `phy_wait_rfpll_cal_end_new()` retry/polarity handling, or supply
missing coarse capacitance at the analog/calibration-memory level — and even
that is bounded by the LC fits in C5-PHY.md §9/§13 showing the required
capacitance exceeds the 8-bit fine cap. Board A restored to stock
(`phy_init` erase + reflash, `verify_boot PASS`, `libphy.a` pristine).

## 16. Memory selector and cap-memory follow-up (negative)

The active `phy_set_channel_rfpll_freq_new()` selector logic reduces to:

```c
uint8_t sel = 83;
if (!phy_param[42] && freq_mhz <= 2482)
    sel = (freq_mhz - 2400) & 127;
/* write sel to 0x600a001c[6:0], pulse bit 21, then clear it */
```

`phy_set_rf_freq_offset()` does not perform that selector update on the
below-2482 MHz path. A diagnostic preload therefore tested the exact target
selector and neighboring selectors before the offset tune. At 2100 MHz,
selectors 21, 22, 84, 114, 0, 12, and 83 all produced `0x63:11=0xff`;
analog-only mode with selector 84 did the same. This rules out selector
preloading as a fix, not as a general statement about every possible memory
layout.

`phy_pll_cap_mem_update()` does contain this extraction:

```c
uint16_t cap9 = (word & 0xff) | ((word >> 4) & 0x100);
```

However, it is dead-stripped in the normal link and has no callers in the
archive. `phy_read_rf_freq_mem()` uses address bits 7–14 and a 2-bit read
selector, whereas `phy_freq_chan_en_sw()` uses the low index bits and bit 21;
the two interfaces must not be conflated. Read-only inspection did not prove
that bit 8 is usable capacitance. No cap-memory update or write was attempted.

A final combined diagnostic used the existing gated `wait` binary patch (to
reject `0xff`) plus an opt-in `--wrap=phy_get_tm7` polarity inversion. ELF
inspection confirmed the wait loop calls the wrapper. At 2100 MHz it made four
calls but remained `0xff`; at 4800 MHz inversion produced `0xdd`, while mode 0
produced `0xfd`, with CAP16 std about 103 in both. The 2412 MHz control matched
stock. The patch was reverted and the pristine library hash restored.

See [C5-PHY.md §22](C5-PHY.md#22-analog-only-forced-band-and-memory-selector-paths-negative)
for the measured results and restoration status.
