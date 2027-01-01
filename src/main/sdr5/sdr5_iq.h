#pragma once
/* Generic raw-IQ capture and USB dump (development aid, RX only). */
#include <stdint.h>

/* Capture n_ms at rate_code, apply the requested RX settings, and stream the
 * interleaved int16 I/Q samples as S5IQ/S5ID/S5IE records.  bw/lpf/gain follow
 * sdr5_rx.h: bw < 0 leaves BW unchanged, lpf == -1 selects PHY default,
 * lpf < -1 leaves LPF unchanged, and gain 0 leaves gain unchanged (255=AGC).
 * Returns 0 on success, -1 on capture or USB streaming failure.  Samples are
 * streamed snapshot-by-snapshot, so no whole-capture RAM allocation is needed. */
int sdr5_iq_dump(unsigned freq_mhz, unsigned n_ms, unsigned rate_code,
                 int bw, int lpf, int gain);
