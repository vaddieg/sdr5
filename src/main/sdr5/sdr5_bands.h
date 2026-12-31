#pragma once
/* C5 RX windows used by the UI to distinguish the characterised front end from
 * experimental tuning. Stage-1 band-0 expansion covers 1842..2037 and
 * 2125..3000 MHz; 2038..2124 MHz, 1275..1675 MHz and sub-GHz (<1250 MHz) are
 * excluded because of VCO-init capacitor wrap regions and receiver-generated
 * PLL reference spurs around 433..950 MHz (see docs/C5-PHY.md, §8 and §12).
 * Board A measurements with 50 ohm and antenna show PLL/calibration/gain/capture
 * behaviour comparable to the former 2140..2716 MHz window in the supported
 * segments. Tuning remains allowed across 400..6000 MHz regardless of this UI
 * colour hint.
 *
 * Band 1 (native 5 GHz) remains 4734..5900 MHz; TX remains a separate
 * development path (sdr5_tx.c/sdr5_tx.h).
 */
#include <stdbool.h>

static inline bool sdr5_band_supported(unsigned mhz) {
    /* 2038..2124 MHz and 1275..1675 MHz are excluded: C5 VCO init cap wraps
     * past 0xff at 2037/2038 and near 1250/1275, producing elevated noise
     * floors (see docs/C5-PHY.md, §8 and §12). Below 1250 MHz the receiver
     * shows strong LO-relative +/-3 MHz PLL spurs and failed to receive a real
     * 869.618 MHz LoRa signal at 2 m distance, so sub-GHz is not qualified. */
    return (mhz >= 1842u && mhz <= 2037u) || (mhz >= 2125u && mhz <= 3000u) ||
           (mhz >= 4734u && mhz <= 5900u);
}
