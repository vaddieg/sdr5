#pragma once
/* C5 RX windows used by the UI to distinguish the characterised front end from
 * experimental tuning. Band-0 supported windows cover 1842..2037,
 * 2130..2725 and 2825..4000 MHz (4000 MHz is the hard band-0/band-1 edge);
 * 2038..2129, 1275..1675 and 2750..2824 MHz are excluded because of VCO
 * fine-capacitance overrun (0x63:11 stuck at 0xff or 0x00), and sub-GHz
 * (<1250 MHz) is excluded because of receiver-generated PLL reference spurs
 * and a non-LC bank regime (docs/C5-PHY.md §8, §12, §14, §15). Note OTA
 * LTE B1 downlink can still desense 2130..2170 MHz. Tuning remains allowed
 * across 400..6000 MHz regardless of this UI colour hint.
 *
 * Band 1 (native 5 GHz) remains 4734..5900 MHz; TX remains a separate
 * development path (sdr5_tx.c/sdr5_tx.h).
 */
#include <stdbool.h>

static inline bool sdr5_band_supported(unsigned mhz) {
    /* Capacitance-overrun regions excluded: 1275..1675 and 2038..2129 MHz
     * (0x63:11=0xff, required cap > 8 bits), 2750..2824 MHz (0x63:11=0x00,
     * coarse bank pinned at max 0x32/0x7f). Band-0 continues to 4000 MHz
     * (0x6a:0=9, 0x63:11=0, coarse bank climbing to 0x39/0x7f; §15).
     * Sub-GHz uses a non-LC coarse regime with 3 MHz PLL spurs (§12). */
    return (mhz >= 1842u && mhz <= 2037u) ||
           (mhz >= 2130u && mhz <= 2725u) ||
           (mhz >= 2825u && mhz <= 4000u) ||
           (mhz >= 4734u && mhz <= 5900u);
}
