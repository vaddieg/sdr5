#pragma once
/* C5 RX windows used by the UI to distinguish the characterised front end from
 * experimental tuning. Supported windows cover 1842..2037, 2130..2725,
 * 2825..4148 (crossing the 4000/4001 band-0/band-1 edge) and 5175..7125 MHz
 * (covers 5 GHz Wi-Fi and the 6 GHz Wi-Fi 6E band up to 7125 MHz).
 * Excluded are 1275..1675, 2038..2129, 2750..2824 and 4150..5174 MHz where
 * the VCO fine cap saturates (0x63:11 stuck at 0xff or 0x00), plus sub-GHz
 * (<1250 MHz) with receiver-generated 3 MHz PLL spurs (docs/C5-PHY.md §8,
 * §12, §14-§18). Note OTA LTE B1 downlink can still desense 2130..2170 MHz.
 * Tuning remains allowed across 400..7125 MHz regardless of this UI hint.
 * Above 6000 MHz only 50 Ω register/noise response is verified (§18);
 * known-tone sensitivity is not validated. TX remains a separate development
 * path (sdr5_tx.c/sdr5_tx.h).
 */
#include <stdbool.h>

static inline bool sdr5_band_supported(unsigned mhz) {
    /* Capacitance-overrun regions excluded: 1275..1675, 2038..2129 and
     * 4150..5174 MHz (0x63:11=0xff; 4150..5174 also clips CAP16 at ~104),
     * 2750..2824 MHz (0x63:11=0x00, coarse bank maxed). Band-0/band-1 edge
     * at 4000/4001 MHz is clean; band-1 converges 4001..4148 and 5175..7125
     * (6 GHz 6E portion is 50 Ω-verified only, §18).
     * Sub-GHz uses a non-LC coarse regime with 3 MHz PLL spurs (§12). */
    return (mhz >= 1842u && mhz <= 2037u) ||
           (mhz >= 2130u && mhz <= 2725u) ||
           (mhz >= 2825u && mhz <= 4148u) ||
           (mhz >= 5175u && mhz <= 7125u);
}
