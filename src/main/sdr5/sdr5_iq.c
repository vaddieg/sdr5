/* Generic raw-IQ capture for the host development tool.
 *
 * This module deliberately has no cellular decoder dependencies.  The C5
 * returns one 32-bit word per complex sample: signed 10-bit I in bits 0..9 and
 * signed 10-bit -Q in bits 10..19.  The streaming layer performs the explicit
 * sign extension and restores the captured I/Q convention.
 */
#include "sdr5_iq.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdr5_rx.h"
#include "sdr5_stream.h"

/* Bound the request and wire count.  Capture is streamed one receiver snapshot
 * at a time, so this is not a whole-capture RAM allocation. */
#define SDR5_IQ_MAX_COMPLEX 1500000u

static int rate_to_mhz(unsigned rate_code) {
    switch (rate_code) {
    case SDR_RATE_80M: return 80;
    case SDR_RATE_40M: return 40;
    case SDR_RATE_20M: return 20;
    case SDR_RATE_10M: return 10;
    default: return 0;
    }
}

int sdr5_iq_dump(unsigned freq_mhz, unsigned n_ms, unsigned rate_code,
                 int bw, int lpf, int gain) {
    int rate_mhz = rate_to_mhz(rate_code);
    /* S5IQ has a u32 frequency field in Hz.  Do not silently overflow it. */
    if (rate_mhz <= 0 || freq_mhz < 400u || freq_mhz > 7125u || n_ms == 0 ||
        freq_mhz > UINT32_MAX / 1000000u)
        return -1;

    uint64_t target64 = (uint64_t)n_ms * (unsigned)rate_mhz * 1000u;
    /* The receiver API accepts snapshots of at least 256 complex samples. */
    if (target64 < 256u) return -1;
    unsigned target = target64 > SDR5_IQ_MAX_COMPLEX
                    ? SDR5_IQ_MAX_COMPLEX : (unsigned)target64;

    if (bw >= 0) sdr_bandwidth(bw);
    if (lpf >= 0) sdr_lpf(lpf);
    if (gain == 255) sdr_gain_set(false, 0);
    else if (gain > 0) sdr_gain_set(true, (unsigned)gain);
    if (!sdr_tune(freq_mhz)) return -1;
    vTaskDelay(pdMS_TO_TICKS(60));

    /* Send the header first, then stream each snapshot directly from the RF
     * buffer.  No PSRAM or large internal-RAM capture allocation is needed. */
    if (sdr5_iq_stream_begin(freq_mhz * 1000000u,
                             (unsigned)rate_mhz * 1000000u,
                             (uint32_t)target * 2u) != 0)
        return -1;

    unsigned captured = 0;
    while (captured < target) {
        unsigned remaining = target - captured;
        unsigned chunk = remaining < SDR_MAX_SAMPLES ? remaining : SDR_MAX_SAMPLES;
        /* A short final request can be smaller than the receiver's 256-word
         * minimum.  Capture a full minimum snapshot and discard the excess. */
        unsigned capture_n = chunk < 256u ? 256u : chunk;
        const uint32_t *samples = NULL;
        uint32_t elapsed_us = 0;
        sdr_status_t st = sdr_capture(capture_n, rate_code, &samples, &elapsed_us);
        if (st != SDR_OK || !samples) {
            (void)sdr5_iq_stream_end();
            return -1;
        }
        if (sdr5_iq_stream_words(samples, chunk) != 0) {
            (void)sdr5_iq_stream_end();
            return -1;
        }
        captured += chunk;
    }

    return sdr5_iq_stream_end() == 0 ? 0 : -1;
}
