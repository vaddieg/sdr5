#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "sdr5_cell.h"

/* sdr5 spectrum stream: one binary record per frame on the console (the
 * native USB Serial/JTAG port):
 *
 *   offset  size  field
 *   ------  ----  ---------------------------------------------------------
 *   0       4     magic "S5D1"
 *   4       4     centre frequency, kHz, little-endian u32
 *   8       4     span, kHz, little-endian u32
 *   12      2     number of bins, little-endian u16
 *   14      2*n   bins, little-endian i16, dBFS (uncalibrated)
 *   ...     4     CRC32 (esp_rom_crc32_le, init 0) over all preceding bytes
 *
 * The desktop app should resync on the magic after any garbage (boot log,
 * reconnection). Host-to-device commands are defined in sdr5_control.h.
 */
void sdr_stream_enable(bool on);
bool sdr_stream_enabled(void);
void sdr_stream_frame(const float *col_db, unsigned n_bins, unsigned freq_mhz, unsigned span_mhz);

/* Wi-Fi SSID scan results ("S5S1"), one record carrying the scanned network
 * list. status 0 = ok, 1 = error. Reads the current scan results (from
 * sdr5_scan.c) and streams one record if a host is attached. */
void sdr5_scan_frame(uint8_t status);

/* Cellular decode result ("S5CE"), one record per candidate frequency searched.
 * status 0 = search ran, 1 = capture failed. */
void sdr5_cell_frame(const sdr5_cell_result_t *r, uint8_t status);

/* Diagnostic console output, bypassing the logging component. */
void sdr5_dbg(const char *fmt, ...);

/* Low-memory raw-word streaming for IQDUMP: begin a capture, stream receiver
 * words in bounded chunks, then end it.  words uses the C5 32-bit I/-Q packing
 * described in sdr5_rx.h.  The caller must not start another capture until end
 * returns. */
/* S5IQ header payload: centre frequency in MHz, sample rate in Hz, and the
 * number of int16 I/Q values, each as a little-endian u32. */
int sdr5_iq_stream_begin(unsigned freq_mhz, unsigned rate_hz, uint32_t n_values);
int sdr5_iq_stream_words(const uint32_t *words, unsigned n_samples);
int sdr5_iq_stream_end(void);
