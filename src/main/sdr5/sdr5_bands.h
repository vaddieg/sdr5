#pragma once
/* Characterised C5 RX windows used by the UI: 2140..2716 MHz and
 * 4734..5900 MHz. Tuning is allowed across 400..6000 MHz, but lock,
 * calibration, gain ladder and image rejection outside these windows are not
 * qualified. The grey frequency counter marks those readings as experimental
 * instead of blocking the tune or claiming a validated response.
 *
 * Optional TX is a separate development path; see sdr5_tx.c/sdr5_tx.h for its
 * measured behavior and safety constraints.
 */
#include <stdbool.h>

static inline bool sdr5_band_supported(unsigned mhz) {
    return (mhz >= 2140u && mhz <= 2716u) || (mhz >= 4734u && mhz <= 5900u);
}
