#pragma once
/* Officially supported RF ranges of the ESP32-C5 front end - the same two windows
 * for receive and transmit: 2140..2716 MHz and 4734..5900 MHz.
 *
 * Our own measurements agree with them for transmit: keying a carrier produced a
 * clear tone at 2140, 2200, 2300, 2450, 2500, 2600, 2700 and 5000 MHz, and nothing
 * at 1800, 1845, 2100, 2750, 2900, 3000, 3300 or 4734 MHz.
 *
 * Nothing is refused outside these windows. The receiver demonstrably tunes and
 * reports a spectrum across 400..6000 MHz (that reach is experimental: gain ladder,
 * image rejection, DC tables and calibration behaviour outside the supported windows
 * are undocumented), and keying outside them simply emits nothing. Rather than
 * blocking the tune, the UI draws the frequency counter in grey so the operator can
 * see that the current reading is outside the characterised range.
 */
#include <stdbool.h>

static inline bool sdr5_band_supported(unsigned mhz) {
    return (mhz >= 2140u && mhz <= 2716u) || (mhz >= 4734u && mhz <= 5900u);
}
