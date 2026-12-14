#pragma once
/* CPU-paced I/Q transmit on the ESP32-C5 (step 2: a real modulated test signal).
 *
 * The CW tone of step 1 is a single spectral line, which cannot exercise the
 * receiver's passband, image response or any decoder. This path keys the TX chain
 * and then feeds baseband samples into the modem by hand, so the emitted spectrum
 * is whatever the caller put in the word table.
 *
 * How the injection works (found by reading the vendor blob and IDF's phy_reg.o,
 * and confirmed on air):
 *   - 0x600a0c08 (TXDC) carries one packed sample per write: I in bits 9..0 and
 *     Q in bits 19..10, both two's-complement 10-bit - the same layout the RX dump
 *     engine produces, so capture and emit use identical words.
 *   - Bits above 19 of that register are baseband control. Bit 26 selects manual
 *     injection instead of the Wi-Fi TX FSM; bit 25 is the band/IQ swap the PHY
 *     sets for the tuned band. A burst therefore preserves the upper bits and only
 *     sets bit 26, then restores the register exactly when it ends.
 *   - esp_phy_wifi_tx_tone(1,...) powers the TX chain and sets the LO;
 *     phy_stop_tx_tone() then switches the tone generator off while leaving the
 *     chain powered (it clears bit 18 of 0x600a041c and 0x600a0420, sets bits 1..0
 *     of 0x600a040c, and tail-calls phy_dac_scale_set(1)). phy_dac_scale_set writes
 *     0xFF into bits 23..16 (I) and 15..8 (Q) of 0x600a0c04 when its argument is
 *     non-zero, i.e. full DAC scaling. So after the tone stop the DAC is at full
 *     scale and the sample amplitude is set purely by the numbers in the words -
 *     digital, monotonic, and the clean way to control emitted power.
 *   - Timing comes from the CPU cycle counter: at 240 MHz a 3 MS/s stream needs
 *     exactly 80 cycles per sample, so the loop waits for the deadline instead of
 *     delaying, and interrupts are off inside the chunk to keep the spacing exact.
 *
 * The emitter runs as a task that emits short chunks (a few milliseconds) with
 * interrupts off, then yields, so the RTOS tick, flash and USB keep working. Chunk
 * boundaries are seamless because the word table is built with frequencies that are
 * whole multiples of the chunk repetition rate (rate/n).
 *
 * Measured on air (Board B emitting at 2500 MHz, Board A receiving at 2502 MHz,
 * gain 50, on/off attributed inside one capture):
 *   - The pacing holds: tones land on their exact offsets, not smeared.
 *   - The TX path inverts Q (see pack10), so the builders negate it and the caller
 *     can describe spectra in the normal "positive frequency = above carrier" sense.
 *   - Word amplitude really is the power control and behaves linearly: at 500 kHz a
 *     60 LSB tone read -45.4 dBFS (25 dB over floor), 15 LSB read -58.5 dBFS
 *     (13 dB over floor) - 4x amplitude = 12 dB as expected, measured 13 dB. Below
 *     about 4 LSB the tone disappears into the floor. A constant word at 250 LSB
 *     read -4.3 dBFS, essentially at the top of the receiver's scale, so large
 *     amplitudes must not be used.
 *
 * Same restrictions as the CW path: TX owns the modem SRAM bank and the LO, so the
 * app freezes its own capture while this runs (the signal is observed on the other
 * board), and it only emits inside the characterised windows (sdr5_bands.h).
 */
#include <stdbool.h>
#include <stdint.h>

/* Start a paced I/Q stream at a whole-MHz frequency. words are packed IQ10 samples
 * (I bits 9..0, Q bits 19..10); n is the table length, rate_hz the sample rate
 * (250k..6M, the rates the CPU can pace). Returns false if the setup failed. */
bool sdr5_tx_iq_start(unsigned mhz, const uint32_t *words, unsigned n, unsigned rate_hz);
void sdr5_tx_iq_stop(void);
bool sdr5_tx_iq_active(void);

/* Two-tone comb table, for the passband/image/level checks: two positive-frequency
 * tones at +tone1_khz and +tone2_khz (relative to the carrier) with the given
 * 10-bit amplitudes, built so the table repeats seamlessly at rate_hz/n. Returns
 * the number of samples written into out (capacity cap). */
unsigned sdr5_tx_iq_build_comb(uint32_t *out, unsigned cap, unsigned rate_hz,
                               unsigned tone1_khz, unsigned tone2_khz,
                               unsigned amp1, unsigned amp2);

/* Single analytic tone at +khz with the given amplitude: one spectral line, the
 * simplest thing that proves injection works and shows which side of centre the
 * TX path puts positive frequencies on (a negated Q mirrors them). */
unsigned sdr5_tx_iq_build_tone(uint32_t *out, unsigned cap, unsigned rate_hz,
                               unsigned khz, unsigned amp);

/* Constant word table (DC): a steady I/Q value. Emission then sits exactly on the
 * LO, so a line at the tuned centre proves the I mapping and the injection path. */
unsigned sdr5_tx_iq_build_dc(uint32_t *out, unsigned cap, int i, int q);
