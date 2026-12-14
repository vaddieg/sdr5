/* TX CW on the ESP32-C5, found in ESP-IDF's esp_phy blob for esp32c5.
 *
 *   esp_phy_wifi_tx_tone(start, chan, backoff)   librftest.a esp_phy_api.o
 *       tail-calls start_tx_tone(...)            librftest.a phy_test.o
 *
 * start_tx_tone reads 0x600a041c and tests bit 31 (shifted left by 2, signed
 * branch): with that bit set it converts its gain arguments as value*128/5
 * masked to 12 bits, otherwise as value*32/5 masked to 10 bits, then tail-jumps
 * into a writer taking six zero-extended byte arguments. So the emitted level is
 * set by the `backoff` argument, in 0.25 dB attenuation units:
 *
 *   backoff  76 -> 19 dB below the chip's ~19 dBm conducted maximum (datasheet
 *                 typ 19 dBm at 2.4 GHz, 1 Mbps DSSS) -> about 0 dBm conducted.
 *   That equals the cert-test convention "txpwr level 8" (power ~ (level-8)*3 dB,
 *   level 8 is around 0 dBm), which is the level this project deliberately uses.
 *   Do not lower the backoff without re-checking the emitted power.
 *
 * The `chan` argument is documented in IDF as a Wi-Fi channel 1..14, but on the
 * C5 it is the frequency in whole MHz - measured, not assumed: keying Board A at
 * 2450 MHz while Board B was tuned to 2452 MHz put the received carrier at
 * -1.96 MHz from Board B's centre (i.e. at 2450 MHz, within its 18 kHz bin grid),
 * and retuning Board A to 2456 MHz moved it to +4.04 MHz. Whole MHz it is, same
 * convention as the RX side's set_rx_pbus_freq(mhz).
 *
 * Keying is asynchronous inside the blob: the carrier is NOT present immediately
 * after esp_phy_wifi_tx_tone(1,...) returns (measured ~1.5 dBFS below the settled
 * value at 0.3 s, nothing at all in one run). Give it about 2 s before measuring
 * or relying on the emission.
 *
 * Stopping: the off path calls esp_phy_wifi_tx_tone(0,...) AND
 * esp_phy_test_start_stop(0), and the on path calls esp_phy_test_start_stop(3)
 * first, because IDF documents that call as the one "used to stop transmitting or
 * receiving state" ("set to 3 before TX/RX", "set to 0 to end TX/RX state").
 * An earlier claim that tone(0) alone leaves a ~16 dB residual is WITHDRAWN: that
 * measurement attributed frames by request order, and this device answers an
 * ACQUIRE seconds later, so a reply from the keyed phase could land in the
 * following quiet phase's window. Frames must be attributed by arrival time. The
 * documented stop calls stay - they are what IDF says ends the state, and with
 * them in place the receiver's carrier bin returns to its floor after release.
 *
 * Turning the tone off also leaves the RX DC tables stale (the TX sequence moves
 * the same gain/DC machinery), so the restore path retunes: sdr_tune() re-runs
 * prepare_rx() plus the RX calibration, which is what the display needs.
 */
#include "esp_phy_cert_test.h"

#include "sdr5_rx.h"
#include "sdr5_tx.h"

/* TX level, in the vendor's 0.25 dB attenuation units.
 *
 * esp_phy_wifi_tx_tone()'s third argument is "Transmit power attenuation, unit
 * is 0.25dB" (IDF header), and start_tx_tone converts it into the register value
 * as value*128/5 masked to 12 bits (or value*32/5 masked to 10 bits when
 * 0x600a041c bit 31 is clear) - more units means more attenuation.
 *
 * The chip's conducted maximum is about 19 dBm (datasheet typical at 2.4 GHz,
 * 1 Mbps DSSS), so the documented convention would put
 *   76 units -> 19 dB down -> ~0 dBm  (the cert-test convention "level 8")
 *   88 units -> 22 dB down -> ~-3 dBm (half that power, since 3 dB = factor 2)
 *
 * Measured instead of trusted (Board B keyed at 2450 MHz, Board A receiving at
 * 2452 MHz, RX gain 50, frames attributed by arrival time so TX state and frame
 * cannot be mixed):
 *   TX off   carrier bin -70.0 dBFS, floor -71.3 dB  -> nothing emitted
 *   76 units carrier bin -40.0 dBFS, floor -70.2 dB  -> 30.2 dB above the floor
 *   88 units carrier bin -44.9 dBFS, floor -70.3 dB  -> 25.4 dB above the floor
 * So raising the attenuation by 12 units ("3 dB") measurably lowered the received
 * carrier by 4.9 dB - more than half the power, which is the direction we want.
 * The dBm figures above stay unverified: only a conducted measurement through an
 * attenuator can anchor absolute power. The default is deliberately the higher
 * attenuation, and the level is adjustable at run time (sdr5_tx_set_backoff /
 * the TXCW command's second byte) so levels are settled by measurement without
 * reflashing.
 *
 * Caution measured while sweeping this argument: keying repeatedly WITHOUT a full
 * release in between (tone(0) + esp_phy_test_start_stop(0)) produced levels that
 * did not follow the argument at all - readings jumped between ~-15 and ~-40 dBFS
 * for values 76..200. Treat a level change as meaningful only after a full
 * release and a fresh key; do not assume monotonic attenuation.
 */
#define SDR5_TX_BACKOFF 88 /* measured ~5 dB quieter than 76; ~-3 dBm by the vendor convention */
#define SDR5_TX_BACKOFF_MIN 40 /* 10 dB down from ~19 dBm -> ~9 dBm; still high */
#define SDR5_TX_BACKOFF_MAX 200 /* 50 dB down -> ~-31 dBm, below useful levels */

/* TX-capable windows are NOT enforced here anymore.
 *
 * What used to gate this function was two claims, not measurements: the C5
 * datasheet's 5 GHz Wi-Fi characteristics (5180..5885 MHz) and the RX PLL lock we
 * had measured (2140..2716 MHz). The RX lock range says nothing about what the TX
 * path emits, and the datasheet table only documents certified channels. The gate
 * was removed so the emitted range can be measured board-to-board instead of
 * inherited.
 *
 * Measured (Board B transmitting, Board A receiving at keyed_freq + 2 MHz, 5 MHz
 * span, fixed gain; TX toggled during one long ACQUIRE so frames are attributed by
 * arrival time; backoff 88):
 *
 *   keyed MHz | change of the carrier bin when TX is keyed | verdict
 *   1800        -2.0 dB                                       no emission
 *   1845         0.1 dB                                       no emission
 *   2100        -0.2 dB                                       no emission
 *   2140       +18.0 dB                                       emits
 *   2200       +29.3 dB                                       emits
 *   2300       +20.1 dB                                       emits
 *   2450       +23.6 dB                                       emits
 *   2500       +30.9 dB                                       emits
 *   2600       +31.0 dB                                       emits
 *   2700       +16.1 dB                                       emits
 *   2750        +7.3 dB                                       no emission (edge is between 2700 and 2750)
 *   2900        -0.2 dB                                       no emission
 *   3000        +3.1 dB                                       no emission
 *   3300        +2.5 dB                                       no emission
 *   4734        -0.1 dB                                       no emission
 *   5000       +10.8 dB                                       emits
 *   5100..5800   0..+5 dB                                     unresolved: existing 5 GHz signals sit
 *                                                            right at the measurement position and the
 *                                                            returned level is weaker than at 2.4 GHz
 *
 * So the emitted range is NOT the receiver's range. The receiver tunes 400..6000 MHz,
 * the transmitter only works where its own chain is built for it: about 2140..2716 MHz
 * (matching the RX PLL lock we had measured there) and somewhere in the 5 GHz region.
 * Cellular bands (1.8 GHz especially) cannot be transmitted in, which is why the LTE
 * test signal lives at 2.4 GHz. Nothing is clamped in code - the caller decides, and
 * this table is what the caller should know. The shared windows are declared once in
 * sdr5_bands.h and surfaced by the UI: the frequency counter turns grey while tuned
 * outside them (that marks the reading as experimental instead of refusing the tune).
 */
static bool cw_active;
static unsigned cw_mhz;
static unsigned tx_backoff = SDR5_TX_BACKOFF;

unsigned sdr5_tx_backoff(void) { return tx_backoff; }

void sdr5_tx_set_backoff(unsigned units) {
    if (units < SDR5_TX_BACKOFF_MIN) units = SDR5_TX_BACKOFF_MIN;
    if (units > SDR5_TX_BACKOFF_MAX) units = SDR5_TX_BACKOFF_MAX;
    if (units == tx_backoff) return;
    tx_backoff = units;
    /* Re-key so the change takes effect immediately while a carrier is running.
     * Keying is asynchronous (~2 s to settle), so this is not instant. */
    if (cw_active) esp_phy_wifi_tx_tone(1, cw_mhz, tx_backoff);
}

bool sdr5_tx_chain_on(unsigned mhz) {
    /* Tune first: that brings the RF power domains, clocks and the LO up, and
     * puts the emission at the centre the display is showing. */
    if (!sdr_tune(mhz)) return false;
    esp_phy_test_start_stop(3); /* IDF: "set to 3 before TX/RX" */
    esp_phy_wifi_tx_tone(1, mhz, tx_backoff);
    cw_mhz = mhz;
    return true;
}

void sdr5_tx_chain_off(unsigned mhz) {
    unsigned f = mhz ? mhz : cw_mhz;
    esp_phy_wifi_tx_tone(0, f, tx_backoff);
    esp_phy_test_start_stop(0); /* ends the TX/RX state, per IDF */
    sdr_tune(sdr_frequency()); /* re-runs prepare_rx + RX DC calibration */
}

bool sdr5_tx_cw(unsigned mhz, bool on) {
    if (!on) {
        sdr5_tx_chain_off(cw_mhz);
        cw_active = false;
        return true;
    }
    if (!sdr5_tx_chain_on(mhz)) return false;
    cw_active = true;
    return true;
}

bool sdr5_tx_cw_active(void) { return cw_active; }

unsigned sdr5_tx_cw_mhz(void) { return cw_mhz; }
