/* Experimental, compile-time gated C5 VCO init-cap workaround.
 *
 * Only built when SDR5_C5_VCO_HACK=ON and tools/c5_phy_gate.py has verified
 * the exact ESP-IDF commit and esp32c5/libphy.a SHA256. It wraps
 * phy_get_vco_init_new() and returns the stock value unchanged for every
 * frequency outside 2038..2124 MHz (boot/2412 MHz and 5 GHz are untouched).
 *
 * Inside 2038..2124 MHz the stock 8-bit init cap wraps past 0xff at 2037/2038
 * and the hardware VCO cap search never converges (0x63:11 stays 0xff).
 * Two selectable deltas (SDR5_C5_VCO_HACK_MODE):
 *   8: evaluate the stock formula at freq+108 MHz (moves the wrap to ~1929)
 *   3: subtract 0x80 from the wrapped cap
 * Neither is a validated sensitivity fix; see docs/C5-PHY.md §11.
 */
#include <stdint.h>

extern unsigned __real_phy_get_vco_init_new(unsigned freq);

#ifndef SDR5_C5_VCO_HACK_MODE
#define SDR5_C5_VCO_HACK_MODE 8
#endif

unsigned __wrap_phy_get_vco_init_new(unsigned freq) {
    if (freq < 2038u || freq > 2124u) return __real_phy_get_vco_init_new(freq);
#if SDR5_C5_VCO_HACK_MODE == 8
    return __real_phy_get_vco_init_new(freq + 108u); /* K=2484 -> 2376 */
#elif SDR5_C5_VCO_HACK_MODE == 3
    return (__real_phy_get_vco_init_new(freq) - 128u) & 255u;
#else
    return __real_phy_get_vco_init_new(freq);
#endif
}
