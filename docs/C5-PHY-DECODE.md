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

## 1. Analog I²C primitives

```c
/* phy_chip_i2c_writeReg(): ROM shim; remaps literal block 0x62 -> 0x65 on C5.
 * phy_get_i2c_read_mask_() supplies a 4-byte bitmask per block (0x62=0x0008,
 * 0x65=0x0400).  phy_param[0] holds the ROM PHY function table pointer;
 * ECO3 overrides live in phy_param[] at offsets 4..60 (see §10). */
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

## 4. Analog setup per frequency (`phy_set_freq_i2c_new`, `phy_i2c.o`, via ROM ECO3 table)

```c
uint8_t phy_get_dcap_degen(uint32_t freq) { /* 0x63:21[4:0] */
    int32_t v;
    if (freq <= 4000)
        v = (freq < 2439) ? 30 : 16;
    else
        v = (int16_t)((5880 - (int32_t)freq) / 36 + 10);
    return phy_get_data_sat(v, 31, 10);     /* 10 | 31 | v > 31 */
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
/* mode selects denominator from .rodata.CSWTCH.37 = {26, 32, 48};
 * modes outside 1..3 default to 40.  a2 is fractional kHz. */
uint32_t freq_fp = (uint32_t)((freq_mhz << 18) + ((frac_khz << 18) / 1000));
uint32_t den = (mode >= 1 && mode <= 3) ? tbl[mode - 1] : 40; /* 26,32,48,40 */
uint32_t sdm = 0xff000000u;
if (freq_mhz > 4000) sdm += (freq_fp * 4u) / (3u * den);
else                 sdm += (freq_fp * 4u) / den;

/* phy_write_rfpll_sdm(sdm): byte order is reversed across 0x63:2..5 */
phy_i2c_writeReg_Mask(0x63, 1, 0, 3, 3, 0);     /* clear start bit */
phy_chip_i2c_writeReg(0x63, 2, (sdm >> 24) & 0xff);
phy_chip_i2c_writeReg(0x63, 3, (sdm >> 16) & 0xff);
phy_chip_i2c_writeReg(0x63, 4, (sdm >>  8) & 0xff);
phy_chip_i2c_writeReg(0x63, 5,  sdm        & 0xff);
```

`0x63:0` bit 3 is the **hardware VCO capacitor search start** trigger.
`0x63:6[7:6]` is an additional 2-bit cap trim adjusted by `phy_vco_code_cal`.

## 6. The cap-search convergence check (`phy_wait_rfpll_cal_end_new`, `phy_rfpll.o`)

This is the single most important function for the blind spots:

```c
void phy_wait_rfpll_cal_end_new(uint32_t freq) {
    uint8_t tm7 = phy_get_tm7();
    for (int tries = 0; tries < 10; tries++) {
        phy_i2c_writeReg_Mask(0x63, 1, 15, 7, 7, tm7);
        phy_restart_cal();
        ets_delay_us(20);
        uint8_t fine_cap = phy_chip_i2c_readReg(0x63, 11) - 125;
        if ((uint8_t)fine_cap > 5)          /* i.e. 0x63:11 >= 131 (0x83) */
            return;                         /* "success" — NO upper bound! */
        tm7 ^= 1;                           /* toggle hw search polarity */
    }
    phy_printf("error: pll_cal fail!!!\n");
}
```

**Key blind-spot mechanism:** success is *only* `0x63:11 >= 131`; there is **no
check that `0x63:11 < 0xff`**. When the required capacitance exceeds what the
8-bit fine cap + coarse bank can deliver, the search rails at `0xff` (max
capacitance / lowest tunable frequency) and the driver declares success. This
is exactly the observed behavior in 1250–1675, 2038–2129 and 4150–5174 MHz.
Our earlier rejected `wait` patch only changed the lower threshold
(`-125 -> -255`), which cannot create missing capacitance.

## 7. `phy_vco_code_cal` (`phy_vco.o`) — 2-bit cap trim

```c
void phy_vco_code_cal(void) {
    uint8_t trim = phy_i2c_readReg_Mask(0x63, 6, 7, 6); /* bits [7:6] */
    for (int i = 0; i < 3; i++) {
        uint8_t delta = (uint8_t)(phy_i2c_readReg(0x63, 11) - 127);
        if (delta <= 4) break;              /* near center: done */
        if (delta > 1) break;               /* converged: done */
        trim -= 3;                          /* 2..4 LSB high -> reduce cap trim */
        phy_get_data_sat(phy_abs_temp(trim), 3, 0);
        phy_i2c_writeReg_Mask(0x63, 6, 7, 6, phy_abs_temp(trim));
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

void phy_set_rf_freq_offset(uint8_t mode, uint32_t freq, uint32_t off) {
    uint32_t sdm_word;
    phy_set_rfpll_freq(mode, freq, off, &sdm_word);
    if (phy_param[42])               /* freq >= 4001 */
        phy_ckgen_5g_cal(freq);      /* 0x65:2 = ROM[0x6080e10 + idx] */
    else if (freq > 2482)
        phy_freq_mem_change_5g_(&sdm_word);  /* writes calibration slot 83 */
}

void phy_set_rfpll_freq(uint8_t mode, uint32_t freq, uint32_t off, uint32_t *sdm) {
    phy_param[357] = (uint16_t)freq;
    phy_rfpll_set_freq(freq, mode, off, sdm); /* §5 */
    phy_write_rfpll_sdm(sdm);                 /* 0x63:0 bit3 cleared */
    phy_set_freq_i2c_new(freq);               /* §4, writes 0x63:27 */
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
unsigned phy_freq_to_index(uint32_t f) {
    if (f < 5240) return 0;
    if (f < 5320) return 1;
    if (f < 5560) return 2;
    if (f < 5640) return 3;
    if (f < 5755) return 4;
    if (f <= 5835) return 5;
    return 6;                        /* beyond table: clamped / extrapolated */
}

/* phy_ckgen_5g_cal(): only for band-1 (freq >= 4001) */
void phy_ckgen_5g_cal(uint32_t f) {
    uint8_t idx = phy_freq_to_index(f);
    uint8_t rom = *(const uint8_t *)(0x6080e10u + idx);
    phy_chip_i2c_writeReg(0x65, 2, rom);   /* observed 0x65:2 steps */
    phy_chip_i2c_writeReg(0x65, 1, 8);
    phy_chip_i2c_writeReg(0x65, 4, 13);
    ets_delay_us(20);
}

/* phy_rfpll_cal_index(freq, &byte): coarse SDM/cal selector */
unsigned phy_rfpll_cal_index(uint32_t f, uint8_t *byte) {
    if (f <= 3999) { *byte = 80; return 0; }
    if (f <= 5284) { *byte = 80; return 2; }
    if (f <= 5449) { *byte = 80; return 1; }
    if (f <= 5774) { *byte = 64; return 0; }
    *byte = 28; return 2;
}
```

## 10. 5 GHz loop-SNR calibration (`phy_freq_start_cal_5g_code`, `phy_rfpll.o`)

Called when tuning above 2482 MHz (five GHz / 6 GHz path); it sweeps the
`0x6a:0` reference-divider group (1, 2, 3) and requires **both** fine cap and
coarse bank to be alive:

```c
/* freq <= 5399: outer = 1..2, retries = 4; freq >= 5400: outer = 1..3, retries = 2 */
for (outer = start; outer < max_outer; outer++) {
    phy_i2c_writeReg_Mask(0x6a, 1, 0, 7, 4, outer);
    ets_delay_us(10);
    for (retry = 0; retry < max_retry; retry++) {
        phy_restart_cal();
        ets_delay_us(200);
        uint8_t cap    = phy_chip_i2c_readReg(0x63, 11);
        uint8_t coarse = phy_i2c_readReg_Mask(0x63, 12, 5, 0);
        if (cap <= 40 || coarse == 0) goto next_outer;
        int gain = phy_param[42] ? 50 : 60;
        phy_get_loop_snr(gain, 0, &phy_param[0x2bc], 0); /* writes phy_param[350] */
        int metric = (int16_t)phy_param[353];
        if (metric > 31) gain -= 20;
        else if (metric <= 21) gain += 20;
        phy_get_loop_snr(gain, 0, &phy_param[0x2bc], 0);
        /* success requires positive loop-SNR margin and cap > 40, coarse != 0 */
        int margin = (int16_t)(phy_param[350] - metric);
        if (margin > 0) {
            uint8_t cap2    = phy_chip_i2c_readReg(0x63, 11);
            uint8_t coarse2 = phy_i2c_readReg_Mask(0x63, 12, 5, 0);
            if (cap2 > 40 && coarse2 != 0) {
                phy_param[352] = cap2;     /* +704 */
                phy_param[353] = coarse2;  /* +706 */
                phy_param[354] = outer;    /* +708 */
                return SUCCESS;
            }
        }
    }
}
return FAIL;
```

Notice **`0x63:12[5:0]` (coarse bank status) must be nonzero** — our
`0x68:2/3` measurements were the *latched* coarse bank; `0x63:12` is the live
coarse-bank feedback register that `libphy.a` actually tests. This register
should be added to future blind-spot diagnostics.

## 11. RF frequency calibration memory (`phy_init.o`, `phy_hw_freq.o`)

```c
/* phy_get_freq_init(count=516, mode): generates entries 0..515 for 2400..2915 MHz */
for (uint16_t i = 0; i < count; i++) {
    uint16_t f = 2400 + i;
    uint8_t degen = phy_get_dcap_degen(f) | (phy_param[148] & ~0x20u);
    uint8_t vco_init = phy_get_vco_init_new(f);
    uint32_t sdm;
    phy_rfpll_set_freq(f, mode, phy_param[49], &sdm);
    uint8_t xtal = phy_get_xtal_code(f);
    uint8_t rom  = *(const uint8_t *)(0x6080e10u + phy_freq_to_index(f));
    phy_freq_mem_data(&mem, &sdm, vco_init, degen, xtal, rom, 0, 0);
    phy_wr_freq_mem(i, &mem);       /* 3 x 32-bit words per entry */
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

## 12. ECO3 function-pointer override vector (`phy_init.o`, `phy_get_romfunc_addr`)

```c
void phy_get_romfunc_addr(void) {
    if ((_rom_eco_version & 15) != 3) {
        phy_param[0] = (uint32_t)phy_get_romfuncs(); /* ROM fallback table */
        return;
    }
    void **tbl = (void **)phy_param_addr(0);        /* writable phy_param RAM */
    tbl[ 1] = phy_i2c_enter_critical;
    tbl[ 2] = phy_i2c_exit_critical;
    tbl[ 5] = phy_set_freq_i2c_new;                 /* offset 20 */
    tbl[ 6] = phy_txcal_debuge_mode_new;            /* offset 24 */
    tbl[ 7] = phy_set_rx_comp_new;                  /* offset 28 */
    tbl[ 8] = phy_set_channel_rfpll_freq_new;       /* offset 32 */
    tbl[ 9] = phy_set_tsens_power;                  /* offset 36 */
    tbl[10] = phy_get_tsens_value;                  /* offset 40 */
    tbl[11] = phy_temp_to_power_new;                /* offset 44 */
    tbl[12] = phy_get_pwdet_offset_new;             /* offset 48 */
    tbl[13] = phy_wifi_get_tx_tab_new;              /* offset 52 */
    tbl[15] = phy_bt_get_tx_tab_new;                /* offset 60 */
}
```

Because the ECO3 override slots live in `phy_param` (writable RAM), a future
**runtime hook** could replace a single function pointer (e.g. the
`phy_set_freq_i2c_new` slot) without patching `libphy.a`, leaving the archive
pristine and allowing clean revert. Verify the exact `phy_param_addr` runtime
address and call site before using this.

## 13. What this tells us about the blind spots

| Region | Decoded cause |
|---|---|
| 2038–2129, 1250–1675, 4150–5174 | `phy_get_vco_init_new()` wraps mod 256 at the band boundaries; required fine-cap code exceeds 255 (LC fits: +20.6 LSB at 2038; ~90+ at 1600; band-1 at 4734 needs ~254 but boot calibration settles only near 5175). `phy_wait_rfpll_cal_end_new()` accepts `0xff` as success (`>=131`, no upper limit), so saturation is silent. |
| 2750–2824 | `phy_freq_chan_en_sw()` caps band-0 calibration index at 83 (2483 MHz) and `phy_freq_mem_change_5g_` overwrites slot 83; `0x63:11` rails at `0x00` with coarse bank pinned at `0x32/0x7f`. |
| 2825–4000 / >4000 | `phy_freq_start_cal_5g_code()` requires `0x63:11 > 40` **and** `0x63:12[5:0] != 0` plus positive loop-SNR margin, sweeping `0x6a:0` refdiv groups 1–3. Coarse-bank calibration memory is reused across bands via 7-bit index wrap. |
| Above 6000 (6E, up to 7125) | Same ECO3 cap-search path as 5 GHz, with `phy_ckgen_5g_cal()` ROM byte clamped to index 6 (`freq > 5835`); empirically converges cleanly to ~11500 MHz (§18 of C5-PHY.md). |

**Next diagnostic targets:**
1. Log `0x63:12[5:0]` (live coarse bank) alongside `0x63:11`, `0x63:27`,
   `0x68:2/3` during blind-spot sweeps; this is the register
   `phy_freq_start_cal_5g_code()` actually tests.
2. Inspect `phy_param[0x41f/0x420]` (boot cap calibration) and
   `ROM[0x6080e10 + 0..6]` to see the per-band calibration constants.
3. For reversible cap-bank experiments, prefer `phy_pll_cap_mem_update(delta)`
   or the ECO3 `phy_param` function-pointer slot over direct `libphy.a`
   binary patches or raw analog register pokes. Any change must be
   checksum/IDF-gated, default OFF, and verified with 50 Ω cap convergence,
   boot/ACK and known-tone tests before claiming unlock.
