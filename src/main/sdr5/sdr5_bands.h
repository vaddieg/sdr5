#pragma once
/* C5 RX windows used by the UI to distinguish the characterised front end from
 * experimental tuning. Stage-1 band-0 expansion covers 1842..2037 and
 * 2130..3000 MHz; 2038..2129 MHz and 1275..1675 MHz are excluded because of
 * VCO fine-capacitance overrun (0x63:11=0xff, unreliable spectrum), and
 * sub-GHz (<1250 MHz) plus 1250..1675 MHz are excluded because of receiver-
 * generated PLL reference spurs / non-LC bank regime (docs/C5-PHY.md §8,
 * §12, §14). Note OTA LTE B1 downlink can still desense 2130..2170 MHz.
 * Tuning remains allowed across 400..6000 MHz regardless of this UI colour
 * hint.
 *
 * Band 1 (native 5 GHz) remains 4734..5900 MHz; TX remains a separate
 * development path (sdr5_tx.c/sdr5_tx.h).
 */
#include <stdbool.h>

static inline bool sdr5_band_supported(unsigned mhz) {
    /* 2038..2129 MHz and 1275..1675 MHz are VCO fine-cap overrun regions:
     * 0x63:11 saturates at 0xff (required cap exceeds 8 bits), so spectrum is
     * unreliable (docs/C5-PHY.md §14.3-14.7). 0x63:11 escapes 0xff at 2130 MHz.
     * Below 1250 MHz the receiver uses a separate coarse-bank regime with
     * LO-relative +/-3 MHz PLL spurs and failed to receive a real 869.618 MHz
     * LoRa signal at 2 m distance, so sub-GHz is not qualified. */
    return (mhz >= 1842u && mhz <= 2037u) || (mhz >= 2130u && mhz <= 3000u) ||
           (mhz >= 4734u && mhz <= 5900u);
}
