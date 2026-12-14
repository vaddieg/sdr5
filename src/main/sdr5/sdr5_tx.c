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
 * Turning the tone off is not enough by itself. Measured with the second board:
 * after esp_phy_wifi_tx_tone(0,...) the carrier bin stayed 13 dB above the floor
 * for seconds (weaker emission, not noise), and cleared only after a while. IDF
 * documents the reason: esp_phy_test_start_stop() is "used to stop transmitting
 * or receiving state" - value 3 before TX/RX, value 0 "to end TX/RX state". So
 * the off path must call esp_phy_test_start_stop(0); the on path calls it with 3
 * first, as documented.
 *
 * Turning the tone off also leaves the RX DC tables stale (the TX sequence moves
 * the same gain/DC machinery), so the restore path retunes: sdr_tune() re-runs
 * prepare_rx() plus the RX calibration, which is what the display needs.
 */
#include "esp_phy_cert_test.h"

#include "sdr5_rx.h"
#include "sdr5_tx.h"

#define SDR5_TX_BACKOFF 76 /* 76 * 0.25 dB = 19 dB down from ~19 dBm -> ~0 dBm (cert level 8) */

/* TX-capable windows. The 5 GHz TX path is documented for 5180..5885 MHz (the
 * C5 datasheet's 5 GHz Wi-Fi characteristics), and the C5 PLL demonstrably locks
 * over 2140..2716 MHz (measured on the 2.4 GHz side). Outside these the TX path
 * is unverified, so we refuse - transmitting into an unlocked LO is wasted power
 * at best. */
static const unsigned tx_windows[][2] = { { 2140u, 2716u }, { 5180u, 5885u } };

static bool cw_active;
static unsigned cw_mhz;

static bool tx_allowed(unsigned mhz) {
    for (unsigned i = 0; i < sizeof(tx_windows) / sizeof(tx_windows[0]); i++)
        if (mhz >= tx_windows[i][0] && mhz <= tx_windows[i][1]) return true;
    return false;
}

bool sdr5_tx_cw(unsigned mhz, bool on) {
    if (!on) {
        esp_phy_wifi_tx_tone(0, cw_mhz, SDR5_TX_BACKOFF);
        esp_phy_test_start_stop(0); /* ends the TX/RX state - tone(0) alone leaks */
        cw_active = false;
        cw_mhz = 0;
        sdr_tune(sdr_frequency()); /* re-runs prepare_rx + RX DC calibration */
        return true;
    }
    if (!tx_allowed(mhz)) return false;
    /* Tune first: that brings the RF power domains, clocks and the LO up, and
     * puts the carrier at the centre the display is showing. */
    if (!sdr_tune(mhz)) return false;
    esp_phy_test_start_stop(3); /* IDF: "set to 3 before TX/RX" */
    esp_phy_wifi_tx_tone(1, mhz, SDR5_TX_BACKOFF);
    cw_active = true;
    cw_mhz = mhz;
    return true;
}

bool sdr5_tx_cw_active(void) { return cw_active; }

unsigned sdr5_tx_cw_mhz(void) { return cw_mhz; }
