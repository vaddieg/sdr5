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
 * TX and RX share the modem SRAM bank and the LO chain, so the app freezes the
 * spectrum capture while transmitting - which is exactly why the test signal is
 * observed on the *other* board. No PSRAM is involved, so this works on both
 * boards (the mini has none).
 */
#include <stdbool.h>
#include <stdint.h>

/* CW on/off at a whole-MHz frequency. Turning it off re-runs the RX prepare +
 * calibration so the display keeps working. False when the frequency is outside
 * the TX-capable windows. */
bool sdr5_tx_cw(unsigned mhz, bool on);
bool sdr5_tx_cw_active(void);
unsigned sdr5_tx_cw_mhz(void); /* the frequency the tone was started on */
