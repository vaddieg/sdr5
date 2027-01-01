#pragma once
/* Raw transmit path on the ESP32-C5 (development test signal).
 *
 * This implementation is excluded from default release builds and is available
 * only with SDR5_ENABLE_TX. Use short keying and conducted coupling through a
 * 30–60 dB attenuator; absolute conducted power is not validated. Do not key
 * cellular uplink bands or 5.6–5.72 GHz DFS spectrum. TX and RX share the modem
 * SRAM/LO chain, so observe on the other board.
 *
 * There is no software frequency clamp, but successful tuning does not guarantee
 * emission. The measured development range is approximately 2140–2716 MHz and
 * parts of 5 GHz; see sdr5_tx.c. A board that has run TX code should be regarded
 * as tainted for certified use.
 */
#include <stdbool.h>
#include <stdint.h>

bool sdr5_tx_cw(unsigned mhz, bool on);
bool sdr5_tx_cw_active(void);
unsigned sdr5_tx_cw_mhz(void);

void sdr5_tx_set_backoff(unsigned units);
unsigned sdr5_tx_backoff(void);

/* Shared TX-chain controls used by the paced I/Q implementation. */
bool sdr5_tx_chain_on(unsigned mhz);
void sdr5_tx_chain_off(unsigned mhz);
