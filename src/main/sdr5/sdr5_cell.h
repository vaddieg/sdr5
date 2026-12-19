#pragma once
/* sdr5_cell — on-device LTE cell scan/decode (Board A only).
 *
 * The C5 front end can physically receive cellular downlink (e.g. LTE B1,
 * 1920-1980 MHz). This module captures a block of raw IQ, then decodes the
 * cell's broadcast (PSS/SSS sync -> MIB -> SIB1 -> PLMN) entirely on-device.
 * It is intentionally slow (integer DSP, no real-time requirement) and runs
 * with the normal UI frozen.
 *
 * Decode stages (each returns intermediate results for the on-screen readout):
 *   1. PSS  -> frame/symbol timing + PCI mod 3
 *   2. SSS  -> full PCI (0..503)
 *   3. MIB  -> system bandwidth, SFN
 *   4. SIB1 -> PLMN (MCC/MNC)   <- first milestone target
 *   5. SIB12-> operator name    <- final goal
 */
#include <stdbool.h>
#include <stdint.h>

/* One cell found at a given centre frequency. */
typedef struct {
    unsigned freq_mhz;      /* centre we tuned to */
    int      pci;           /* physical cell id 0..503; -1 if not found */
    int      nid1;          /* SSS group 0..167, -1 if not found */
    int      nid2;          /* PSS sub-id 0..2, -1 if not found */
    bool     sync_ok;       /* PSS detected */
    bool     sss_ok;        /* SSS decoded (full PCI) */
    bool     mib_ok;        /* MIB decoded */
    int      bw_rbs;        /* resource blocks from MIB (6/25/50/100/200), 0 = n/a */
    bool     plmn_ok;       /* PLMN decoded from SIB1 */
    int      mcc, mnc;      /* -1 if unknown */
} sdr5_cell_result_t;

/* Capture ~n_ms of IQ around freq_mhz at the given rate code into an internal
 * (PSRAM) buffer. Returns the number of samples captured (0 on failure). The
 * buffer is owned by the module; use sdr5_cell_iq()/nsamples() to read it. */
/* bw: sdr_bandwidth value (0=wide, 12/20/30/40/48 MHz, -1=auto). lpf: sdr_lpf
 * code (-1 auto, 0/4/8/12). gain: manual PHY code (0 = leave as-is). Applied
 * before tuning. */
int sdr5_cell_capture(unsigned freq_mhz, unsigned n_ms, unsigned rate_code, int bw, int lpf, int gain);

const int16_t *sdr5_cell_iq(void);   /* I,Q interleaved, 16-bit */
int      sdr5_cell_nsamples(void);
int      sdr5_cell_rate_mhz(void);   /* sample rate in Msps of the last capture */

/* Stage 1: PSS detection. Fills result->sync_ok, nid2 + timing.
 * Operates on the module's captured IQ buffer. */
bool sdr5_cell_find_pss(sdr5_cell_result_t *out);

/* Stage 2: SSS detection around the PSS hit. Fills nid1, sss_ok, pci. */
bool sdr5_cell_find_sss(sdr5_cell_result_t *out);

/* Stage 3: PBCH/MIB decode (bandwidth + SFN). Needs a confirmed PCI and a
 * clean, fully de-rotated capture; fills mib_ok + bw_rbs. */
bool sdr5_cell_decode_mib(sdr5_cell_result_t *out);

/* Stage 4: SIB1 PDSCH decode in subframe 5 (blind CFI x nprb x RV search,
 * CRC-24A selects the grant). Needs a successful MIB decode on the same
 * buffer; fills plmn_ok + mcc/mnc from the decoded SIB1. */
bool sdr5_cell_decode_sib1(sdr5_cell_result_t *out);

/* Run a full scan of one centre frequency (capture + decode). Slow. gain: PHY gain
 * code, 0 = the module default (40), 255 = AGC. */
bool sdr5_cell_scan(unsigned freq_mhz, unsigned gain, sdr5_cell_result_t *out);
