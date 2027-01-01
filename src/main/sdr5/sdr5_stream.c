#include "sdr5_stream.h"

#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include "driver/usb_serial_jtag.h"
#include "esp_err.h"
#include "esp_rom_crc.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "sdr5_scan.h"
#include "sdr5_cell.h"

/* Reliable diagnostic print directly to the USB console. */
void sdr5_dbg(const char *fmt, ...) {
    char buf[160];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (n > 0) {
        if (n >= (int)sizeof(buf)) n = (int)sizeof(buf) - 1;
        buf[n] = 0;
        ssize_t w = write(STDOUT_FILENO, buf, (size_t)n);
        (void)w;
    }
}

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
    /* Use the USB Serial/JTAG driver directly (the same reliable path as the
     * S5A1 ACK and S5S1 scan frames); write(STDOUT_FILENO) drops frames. */
    for (int attempt = 0; attempt < 3; attempt++) {
        usb_serial_jtag_write_bytes(buf, len, 50);
        if (attempt < 2) esp_rom_delay_us(15000);
    }
}

/* Wi-Fi SSID scan results: "S5S1" | status u8 | count u8 |
 *   [ ssid_len u8 | ssid[ssid_len] | channel u8 | rssi i8 | auth u8 ]* | crc32.
 * Only written while a host is attached (same guard as the spectrum frames). */
void sdr5_scan_frame(uint8_t status) {
    bool connected = usb_serial_jtag_is_connected();
    if (!connected) return;
    int n = (status == 0) ? sdr5_scan_count() : 0;
    if (n < 0) n = 0;
    if (n > 255) n = 255;

    uint8_t *buf = NULL;
    size_t cap = 4 + 2 + (size_t)n * (1 + 32 + 1 + 1 + 1) + 4;
    buf = malloc(cap);
    if (!buf) return;
    size_t o = 0;
    buf[o++] = 'S'; buf[o++] = '5'; buf[o++] = 'S'; buf[o++] = '1';
    buf[o++] = status;
    buf[o++] = (uint8_t)n;
    for (int i = 0; i < n; i++) {
        sdr5_ap_t ap;
        if (!sdr5_scan_ap(i, &ap)) break;
        int sl = (int)strlen(ap.ssid);
        if (sl > 32) sl = 32;
        buf[o++] = (uint8_t)sl;
        memcpy(buf + o, ap.ssid, (size_t)sl);
        o += (size_t)sl;
        buf[o++] = (uint8_t)ap.channel;
        buf[o++] = (uint8_t)ap.rssi;
        buf[o++] = (uint8_t)ap.auth;
    }
    uint32_t crc = esp_rom_crc32_le(0, buf, o);
    buf[o++] = crc & 255;
    buf[o++] = (crc >> 8) & 255;
    buf[o++] = (crc >> 16) & 255;
    buf[o++] = (crc >> 24) & 255;
    /* Use the USB Serial/JTAG driver directly (the same path the S5A1 ack uses,
     * which is reliable); a one-shot write() to the console was intermittently
     * dropped. Send a few times with a short gap so a lost transmission is made
     * up; the host takes the first valid frame and ignores repeats. */
    for (int attempt = 0; attempt < 3; attempt++) {
        usb_serial_jtag_write_bytes(buf, o, 50);
        if (attempt < 2) esp_rom_delay_us(15000);
    }
    free(buf);
}

/* Cellular decode result: "S5CE" | status u8 | freq u32 LE | pci/nid1/nid2
 * i16 LE | flags u8 | bw_rbs u8 | mcc/mnc i16 LE | crc32 LE. */
void sdr5_cell_frame(const sdr5_cell_result_t *r, uint8_t status) {
    if (!usb_serial_jtag_is_connected() || !r) return;
    uint8_t buf[28];
    size_t o = 0;
    buf[o++] = 'S'; buf[o++] = '5'; buf[o++] = 'C'; buf[o++] = 'E';
    buf[o++] = status;
    uint32_t f = r->freq_mhz;
    buf[o++] = f & 255; buf[o++] = (f >> 8) & 255;
    buf[o++] = (f >> 16) & 255; buf[o++] = (f >> 24) & 255;
    int16_t v;
    v = (int16_t)r->pci;   buf[o++] = v & 255; buf[o++] = (v >> 8) & 255;
    v = (int16_t)r->nid1;  buf[o++] = v & 255; buf[o++] = (v >> 8) & 255;
    v = (int16_t)r->nid2;  buf[o++] = v & 255; buf[o++] = (v >> 8) & 255;
    buf[o++] = (uint8_t)((r->sync_ok ? 1 : 0) | (r->sss_ok ? 2 : 0) |
                         (r->mib_ok ? 4 : 0) | (r->plmn_ok ? 8 : 0));
    buf[o++] = (uint8_t)r->bw_rbs;
    v = (int16_t)r->mcc;   buf[o++] = v & 255; buf[o++] = (v >> 8) & 255;
    v = (int16_t)r->mnc;   buf[o++] = v & 255; buf[o++] = (v >> 8) & 255;
    uint32_t crc = esp_rom_crc32_le(0, buf, o);
    buf[o++] = crc & 255; buf[o++] = (crc >> 8) & 255;
    buf[o++] = (crc >> 16) & 255; buf[o++] = (crc >> 24) & 255;
    for (int attempt = 0; attempt < 3; attempt++) {
        usb_serial_jtag_write_bytes(buf, o, 50);
        if (attempt < 2) esp_rom_delay_us(15000);
    }
}

/* ---- Raw IQ stream (development aid) ------------------------------------- */
static bool iq_write_frame(const uint8_t *buf, size_t len) {
    /* Keep each driver write small.  A large S5ID write can time out even
     * while the host is reading; short writes also work on the mini board.
     * The write/wait below provides backpressure, so callers must not add a
     * fixed delay per chunk: that would dominate IQDUMP time without helping
     * USB flow control. */
    size_t off = 0;
    while (off < len) {
        size_t n = len - off;
        if (n > 512) n = 512;
        int w = usb_serial_jtag_write_bytes(buf + off, n, 500);
        if (w <= 0 || (size_t)w > n) return false;
        off += (size_t)w;
    }
    return usb_serial_jtag_wait_tx_done(1000) == ESP_OK;
}

static bool iq_send(uint8_t *buf, const char magic[4],
                    const uint8_t *payload, uint32_t len) {
    if (len && !payload) return false;
    memcpy(buf, magic, 4);
    if (len) memcpy(buf + 4, payload, len);
    uint32_t crc = esp_rom_crc32_le(0, buf + 4, len);
    for (int i = 0; i < 4; i++) buf[4 + len + i] = (uint8_t)(crc >> (8 * i));
    return iq_write_frame(buf, 8 + (size_t)len);
}

/* Low-memory raw-word streaming.  The caller captures one RF snapshot at a
 * time; these functions convert and send small frames without allocating a
 * whole-capture buffer.  This is important on the mini board without PSRAM. */
#define SDR5_IQ_CHUNK_SAMPLES 256u
#define SDR5_IQ_CHUNK_VALUES  (SDR5_IQ_CHUNK_SAMPLES * 2u)
static uint8_t iq_raw_buf[6 + SDR5_IQ_CHUNK_VALUES * 2 + 4];
static bool iq_raw_active;
static uint32_t iq_raw_remaining;

static int16_t iq_s10(int v) {
    v &= 0x3ff;
    return (int16_t)((v ^ 0x200) - 0x200);
}

static void iq_put16(uint8_t *p, int16_t v) {
    uint16_t u = (uint16_t)v;
    p[0] = (uint8_t)u;
    p[1] = (uint8_t)(u >> 8);
}

int sdr5_iq_stream_begin(unsigned freq_mhz, unsigned rate_hz, uint32_t n_values) {
    if (iq_raw_active || n_values == 0 || (n_values & 1) ||
        !usb_serial_jtag_is_connected())
        return -1;

    /* S5IQ: frequency MHz, rate Hz, int16-value count (all u32 LE). */
    uint8_t h[12];
    for (int i = 0; i < 4; i++) {
        h[i] = (uint8_t)(freq_mhz >> (8 * i));
        h[4 + i] = (uint8_t)(rate_hz >> (8 * i));
        h[8 + i] = (uint8_t)(n_values >> (8 * i));
    }
    iq_raw_active = true;
    iq_raw_remaining = n_values;
    if (!iq_send(iq_raw_buf, "S5IQ", h, sizeof(h))) {
        iq_raw_active = false;
        iq_raw_remaining = 0;
        return -1;
    }
    return 0;
}

int sdr5_iq_stream_words(const uint32_t *words, unsigned n_samples) {
    if (!iq_raw_active || !words || n_samples == 0 ||
        n_samples > iq_raw_remaining / 2)
        return -1;

    while (n_samples) {
        unsigned chunk = n_samples > SDR5_IQ_CHUNK_SAMPLES
                       ? SDR5_IQ_CHUNK_SAMPLES : n_samples;
        uint32_t len = chunk * 2; /* int16 values */
        uint32_t payload = len * 2;
        memcpy(iq_raw_buf, "S5ID", 4);
        iq_raw_buf[4] = (uint8_t)len;
        iq_raw_buf[5] = (uint8_t)(len >> 8);
        for (unsigned j = 0; j < chunk; j++) {
            uint32_t w = words[j];
            iq_put16(iq_raw_buf + 6 + 4 * j,
                     iq_s10((int)(w & 0x3ff)));
            /* The receiver field is -Q; restore captured I/Q convention. */
            iq_put16(iq_raw_buf + 6 + 4 * j + 2,
                     (int16_t)(-iq_s10((int)((w >> 10) & 0x3ff))));
        }
        uint32_t crc = esp_rom_crc32_le(0, iq_raw_buf + 4, 2 + payload);
        for (int i = 0; i < 4; i++)
            iq_raw_buf[6 + payload + i] = (uint8_t)(crc >> (8 * i));
        if (!iq_write_frame(iq_raw_buf, 10 + payload)) return -1;
        words += chunk;
        n_samples -= chunk;
        iq_raw_remaining -= len;
    }
    return 0;
}

int sdr5_iq_stream_end(void) {
    if (!iq_raw_active) return -1;
    bool ok = iq_send(iq_raw_buf, "S5IE", NULL, 0);
    iq_raw_active = false;
    iq_raw_remaining = 0;
    return ok ? 0 : -1;
}
