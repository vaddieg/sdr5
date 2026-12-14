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
 *   4       4     centre frequency, Hz, little-endian u32
 *   8       4     span, Hz, little-endian u32
 *   12      2     number of bins, little-endian u16
 *   14      2*n   bins, little-endian i16, dBFS (uncalibrated)
 *   ...     4     CRC32 (esp_rom_crc32_le, init 0) over all preceding bytes
 *
 * The desktop app should resync on the magic after any garbage (boot log,
 * reconnection). No host->device traffic is defined in Phase 1.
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

/* Stream a raw IQ buffer to the host (development aid): a S5IQ header
 * (freq Hz, sample rate Hz, n_samples), then the interleaved int16 I/Q in
 * 'IQ' frames until all samples are sent. */
void sdr5_iq_stream(unsigned freq_hz, unsigned rate_hz, int n_samples,
                   const int16_t *iq);

/* Write a message straight to the USB console (the native Serial/JTAG port).
 * Reliable: bypasses the log component entirely. For diagnostics. */
void sdr5_dbg(const char *fmt, ...);
