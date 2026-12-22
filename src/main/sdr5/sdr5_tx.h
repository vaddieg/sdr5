#pragma once
/* Raw transmit path on the ESP32-C5 (development test signal).
 *
 * This is a development-only vendor tone-generator CW path at the tuned
 * centre. It is excluded from default release builds; the optional TX build
 * retains the implementation for conducted testing.
 *
 * Safety: the default backoff is 88, but absolute conducted power is not
 * validated. Use short keying and conducted coupling through a 30-60 dB
 * attenuator. Do not key cellular uplink bands or 5.6-5.72 GHz DFS spectrum.
 * There is no software frequency clamp, but emission is not guaranteed across
 * the receiver's 400..6000 MHz tuning range; see the measurements in
 * sdr5_tx.c. A board that has run TX code should be regarded as tainted for
 * certified use.
 *
 * CW and RX on one board are mutually exclusive: TX and RX share the modem SRAM
 * bank and the LO chain, so the app freezes the spectrum capture while
 * transmitting - which is exactly why the test signal is observed on the *other*
 * board. No PSRAM is involved, so TX runs on either board (the mini has none);
 * the cellular decode lives on Board A, so the usual layout is Board B
 * transmitting and Board A receiving.
 *
 * Historical Board B-to-Board A observations (not performance guarantees):
 *   - The carrier was near the keyed frequency: keying 2450 MHz showed up at
 *     -2.03 MHz from a 2452 MHz receiver, keying 2456 MHz at +3.97 MHz. Whole MHz
 *     in the `chan` argument, not a Wi-Fi channel number.
 *   - Keying takes effect within about a second (in the clean run: carrier at the
 *     floor level until the second the command landed, -57 dBFS one second later,
 *     settled the second after that). The release profile still needs a clean
 *     re-measurement (the earlier "15 dB down after 1 s, gone by 4 s" came from
 *     request-order attribution, which this device's slow ACQUIRE replies make
 *     unreliable), so keep treating "off" as confirmed only after the second board
 *     has actually shown the floor again.
 *   - Levels are only meaningful when each key follows a full release; see the
 *     note in sdr5_tx.c about the non-monotonic sweep.
 */
#include <stdbool.h>
#include <stdint.h>

/* CW on/off at a whole-MHz frequency. Turning it off stops the tone and ends the
 * PHY test state (esp_phy_test_start_stop(0)), then re-runs the RX prepare +
 * calibration so the display keeps working. False only when the tune itself
 * failed; emission range is not guaranteed merely because tuning succeeds. */
bool sdr5_tx_cw(unsigned mhz, bool on);
bool sdr5_tx_cw_active(void);
unsigned sdr5_tx_cw_mhz(void); /* the frequency the tone was started on */

/* TX attenuation in the vendor's 0.25 dB units: higher = quieter. The default is
 * 88 (~-3 dBm conducted). Clamped to 40..200. Re-keys immediately if a carrier
 * is running, and like all keying it settles in about 2 s. */
void sdr5_tx_set_backoff(unsigned units);
unsigned sdr5_tx_backoff(void);
