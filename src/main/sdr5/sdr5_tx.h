#pragma once
/* Raw transmit path on the ESP32-C5 (development test signal).
 *
 * Step 1 is the vendor tone generator: a CW carrier at the tuned centre, at a
 * deliberately low level. The following steps will add a tone comb, CPU-paced
 * IQ bursts and modem-SRAM replay once the CW path has been confirmed on air
 * with the second board.
 *
 * Safety: the carrier runs at roughly 0 dBm conducted, which is about 1/20 of
 * the 2.4 GHz home-Wi-Fi allowance (ETSI EN 300 328 caps non-adaptive 2.4 GHz
 * equipment at 20 dBm / 100 mW). Prefer conducted measurements: join the two
 * boards with coax through a 30-60 dB attenuator. Raw IQ emission is not a
 * compliant Wi-Fi waveform, so keep bursts short, stay inside the allowed
 * windows below, and avoid the 5.6-5.72 GHz radar band. A board that has run TX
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
 *   - Keying takes effect within ~2 s (nothing measurable at 0.3 s), and stopping
 *     takes effect within ~4 s (15 dB down after 1 s, gone by 4 s). Plan bursts
 *     and measurements around those latencies, and treat "off" as confirmed only
 *     after a few seconds.
 */
#include <stdbool.h>
#include <stdint.h>

/* CW on/off at a whole-MHz frequency. Turning it off stops the tone and ends the
 * PHY test state (esp_phy_test_start_stop(0)), then re-runs the RX prepare +
 * calibration so the display keeps working. False when the frequency is outside
 * the TX-capable windows. */
bool sdr5_tx_cw(unsigned mhz, bool on);
bool sdr5_tx_cw_active(void);
unsigned sdr5_tx_cw_mhz(void); /* the frequency the tone was started on */
