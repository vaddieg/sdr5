/* Experimental, compile-time gated C5 VCO init-cap clamp.
 *
 * Only built when SDR5_C5_VCO_HACK=1 and tools/c5_phy_gate.py has verified
 * the exact ESP-IDF commit and esp32c5/libphy.a SHA256. It wraps
 * phy_set_freq_i2c_new() (cross-object call from phy_rfpll.o -> phy_i2c.o,
 * which GNU ld --wrap does intercept) and reproduces the five stock analog
 * writes with init_cap clamped to 0x00 inside the wrap-induced blind spots:
 *
 *   mode 0 (default): clamp 2038..2129 AND 4150..5174 MHz
 *   mode 1: clamp 2038..2129 MHz only
 *   mode 2: clamp 4150..5174 MHz only
 *
 * All other frequencies (boot/2412 MHz, 5 GHz Wi-Fi, 6 GHz 6E) call the
 * stock implementation unchanged, and libphy.a stays pristine.
 *
 * WARNING: leaving a clamped region into stock wrapped init at 2130/5175 MHz
 * can latch the low VCO coarse bank (0x63:11=0xff, even at 2412 MHz).
 * Recovery without power cycle: erase phy_init (0xf000, 0x1000) and reflash.
 * See docs/C5-PHY.md §11/§19 and docs/C5-PHY-DECODE.md §14.
 */
#include <stdbool.h>
#include <stdint.h>

extern void __real_phy_set_freq_i2c_new(unsigned freq_mhz);
extern uint8_t phy_get_dcap_degen(unsigned freq_mhz);
extern uint8_t phy_get_xtal_code(unsigned freq_mhz);
extern void phy_i2c_writeReg_Mask(uint8_t blk, uint8_t cmd, uint8_t reg,
                                  uint8_t hi, uint8_t lo, uint8_t val);
extern void phy_chip_i2c_writeReg(uint8_t blk, uint8_t addr, uint8_t val);

#ifndef SDR5_C5_VCO_HACK_MODE
#define SDR5_C5_VCO_HACK_MODE 0
#endif

static bool clamp_window(unsigned freq_mhz) {
#if SDR5_C5_VCO_HACK_MODE == 1
    return freq_mhz >= 2038u && freq_mhz <= 2129u;
#elif SDR5_C5_VCO_HACK_MODE == 2
    return freq_mhz >= 4150u && freq_mhz <= 5174u;
#else
    return (freq_mhz >= 2038u && freq_mhz <= 2129u) ||
           (freq_mhz >= 4150u && freq_mhz <= 5174u);
#endif
}

void __wrap_phy_set_freq_i2c_new(unsigned freq_mhz) {
    if (!clamp_window(freq_mhz)) {
        __real_phy_set_freq_i2c_new(freq_mhz);
        return;
    }
    /* Stock phy_set_freq_i2c_new() with init_cap clamped to 0x00 instead of
     * wrapping past 0xff at the 2037/2038 and 4148/4150 band edges. */
    phy_i2c_writeReg_Mask(0x63, 1, 21, 4, 0, phy_get_dcap_degen(freq_mhz));
    phy_i2c_writeReg_Mask(0x6a, 1, 0, 7, 4, freq_mhz >= 4000u ? 12u : 9u);
    phy_i2c_writeReg_Mask(0x63, 1, 7, 7, 0, phy_get_xtal_code(freq_mhz));
    phy_chip_i2c_writeReg(0x63, 27, 0x00u);
    phy_i2c_writeReg_Mask(0x63, 1, 23, 7, 4, 15u);
}
