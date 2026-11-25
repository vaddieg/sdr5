#include "sdr5_stream.h"

#include <unistd.h>
#include "driver/usb_serial_jtag.h"
#include "esp_rom_crc.h"

static bool enabled;

void sdr_stream_enable(bool on) {
    enabled = on;
}

bool sdr_stream_enabled(void) {
    return enabled;
}

void sdr_stream_frame(const float *col_db, unsigned n_bins, unsigned freq_mhz, unsigned span_mhz) {
    if (!enabled || n_bins == 0 || n_bins > 1024) return;
    /* Only write while a host is actually attached: with no USB device the
     * writes would wait on timeouts and stall the UI. */
    if (!usb_serial_jtag_is_connected()) return;

    size_t len = 14 + (size_t)n_bins * 2 + 4;
    uint8_t buf[14 + 1024 * 2 + 4];
    buf[0] = 'S';
    buf[1] = '5';
    buf[2] = 'D';
    buf[3] = '1';
    uint32_t f = freq_mhz * 1000u;
    uint32_t s = span_mhz * 1000u;
    buf[4] = f & 255;
    buf[5] = (f >> 8) & 255;
    buf[6] = (f >> 16) & 255;
    buf[7] = (f >> 24) & 255;
    buf[8] = s & 255;
    buf[9] = (s >> 8) & 255;
    buf[10] = (s >> 16) & 255;
    buf[11] = (s >> 24) & 255;
    buf[12] = n_bins & 255;
    buf[13] = (n_bins >> 8) & 255;
    for (unsigned i = 0; i < n_bins; i++) {
        int v = (int)col_db[i];
        if (v > 32767) v = 32767;
        if (v < -32768) v = -32768;
        buf[14 + 2 * i] = (uint8_t)(v & 255);
        buf[15 + 2 * i] = (uint8_t)((v >> 8) & 255);
    }
    uint32_t crc = esp_rom_crc32_le(0, buf, len - 4);
    buf[len - 4] = crc & 255;
    buf[len - 3] = (crc >> 8) & 255;
    buf[len - 2] = (crc >> 16) & 255;
    buf[len - 1] = (crc >> 24) & 255;
    ssize_t w = write(STDOUT_FILENO, buf, len);
    (void)w; /* backpressure/timeout is handled by the console driver */
}
