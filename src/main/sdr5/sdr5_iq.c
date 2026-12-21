/* Generic raw-IQ capture for the host development tool.
 *
 * This module deliberately has no cellular decoder dependencies.  The C5
 * returns one 32-bit word per complex sample: signed 10-bit I in bits 0..9 and
 * signed 10-bit -Q in bits 10..19.  Convert both fields explicitly; a shift
 * alone does not sign-extend bit 9 on the C5.
 */
#include "sdr5_iq.h"

#include <stdlib.h>
#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdr5_rx.h"
#include "sdr5_stream.h"

/* Keep the allocation within the Board A PSRAM budget.  The capture is split
 * into the receiver's bounded snapshots; this is a dump, not a claim of a
 * gapless RF stream. */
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

static int16_t s10(int v) {
    v &= 0x3ff;
    return (int16_t)((v ^ 0x200) - 0x200);
}

int sdr5_iq_dump(unsigned freq_mhz, unsigned n_ms, unsigned rate_code,
                 int bw, int lpf, int gain) {
    int rate_mhz = rate_to_mhz(rate_code);
    /* S5IQ has a u32 frequency field in Hz.  Do not silently overflow it. */
    if (rate_mhz <= 0 || freq_mhz < 400u || freq_mhz > 6000u || n_ms == 0 ||
        freq_mhz > UINT32_MAX / 1000000u)
        return -1;

    uint64_t target64 = (uint64_t)n_ms * (unsigned)rate_mhz * 1000u;
    if (target64 == 0) return -1;
    unsigned target = target64 > SDR5_IQ_MAX_COMPLEX
                    ? SDR5_IQ_MAX_COMPLEX : (unsigned)target64;
    size_t bytes = (size_t)target * 2 * sizeof(int16_t);
    int16_t *buf = heap_caps_malloc(bytes, MALLOC_CAP_SPIRAM);
    if (!buf) buf = heap_caps_malloc(bytes, MALLOC_CAP_8BIT);
    if (!buf) return -1;

    if (bw >= 0) sdr_bandwidth(bw);
    if (lpf >= 0) sdr_lpf(lpf);
    if (gain == 255) sdr_gain_set(false, 0);
    else if (gain > 0) sdr_gain_set(true, (unsigned)gain);
    if (!sdr_tune(freq_mhz)) {
        heap_caps_free(buf);
        return -1;
    }
    vTaskDelay(pdMS_TO_TICKS(60));

    int captured = 0;
    while (captured < (int)target) {
        unsigned chunk = (unsigned)(target - captured);
        if (chunk > SDR_MAX_SAMPLES) chunk = SDR_MAX_SAMPLES;
        const uint32_t *samples = NULL;
        uint32_t elapsed_us = 0;
        sdr_status_t st = sdr_capture(chunk, rate_code, &samples, &elapsed_us);
        if (st != SDR_OK || !samples) {
            heap_caps_free(buf);
            return -1;
        }
        for (unsigned i = 0; i < chunk; i++) {
            uint32_t w = samples[i];
            size_t pos = 2 * ((size_t)captured + i);
            buf[pos] = s10((int)(w & 0x3ff));
            /* The receiver field is -Q; restore the captured I/Q convention. */
            buf[pos + 1] = (int16_t)(-s10((int)((w >> 10) & 0x3ff)));
        }
        captured += (int)chunk;
    }

    /* The wire count is int16 I/Q values, not complex samples. */
    int rc = sdr5_iq_stream(freq_mhz * 1000000u, (unsigned)rate_mhz * 1000000u,
                            (uint32_t)captured * 2u, buf);
    heap_caps_free(buf);
    return rc == 0 ? 0 : -1;
}
