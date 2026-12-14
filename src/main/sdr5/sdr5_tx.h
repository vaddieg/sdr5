#pragma once
/* Raw transmit path on the ESP32-C5 (development test signal).
 *
 * Step 1 is the vendor tone generator: a CW carrier at the tuned centre, at a
 * deliberately low level. The following steps will add a tone comb, CPU-paced
 * IQ bursts and modem-SRAM replay once the CW path has been confirmed on air
 * with the second board.
 *
 * Safety: the carrier runs at roughly -3 dBm conducted (about 0.5 mW), half of
 * the level step 1 originally used, well under the 2.4 GHz home-Wi-Fi allowance
 * (ETSI EN 300 328 caps non-adaptive 2.4 GHz equipment at 20 dBm / 100 mW). Prefer conducted measurements: join the two
 * boards with coax through a 30-60 dB attenuator. Raw IQ emission is not a
 * compliant Wi-Fi waveform, so keep keying short. There is no software clamp on
 * the frequency: what the TX path really emits is measured rather than inherited
 * from datasheet tables, so keying works anywhere the receiver tunes (400..6000
 * MHz). Stay clear of cellular UPLINK bands (emission there interferes with real
 * base stations) and of 5.6-5.72 GHz, which is radar/DFS. A board that has run TX
 * code should be regarded as tainted for any certified use.
 *
 * CW and RX on one board are mutually exclusive: TX and RX share the modem SRAM
 * bank and the LO chain, so the app freezes the spectrum capture while
 * transmitting - which is exactly why the test signal is observed on the *other*
 * board. No PSRAM is involved, so TX runs on either board (the mini has none);
 * the cellular decode lives on Board A, so the usual layout is Board B
 * transmitting and Board A receiving.
 *
 * Measured with Board B transmitting and Board A receiving (both ~0 dBm nominal,
 * short antenna-to-antenna path, fixed RX gain):
 *   - The carrier lands exactly where it was keyed: keying 2450 MHz showed up at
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
 * failed; the frequency is not limited by software. */
bool sdr5_tx_cw(unsigned mhz, bool on);
bool sdr5_tx_cw_active(void);
unsigned sdr5_tx_cw_mhz(void); /* the frequency the tone was started on */

/* TX attenuation in the vendor's 0.25 dB units: higher = quieter. The default is
 * 88, which the vendor convention puts at ~-3 dBm conducted and which measured 4.9
 * dB quieter than 76. Clamped to 40..200. Re-keys immediately if a carrier is
 * running, though a level change is only meaningful after a full release (see the
 * note in sdr5_tx.c). */
void sdr5_tx_set_backoff(unsigned units);
unsigned sdr5_tx_backoff(void);

/* TX chain power, shared with the paced I/Q path (sdr5_tx_iq). chain_on tunes and
 * brings the TX chain up with the tone generator running; chain_off stops the tone,
 * ends the PHY test state and restores the receive path. */
bool sdr5_tx_chain_on(unsigned mhz);
void sdr5_tx_chain_off(unsigned mhz);
