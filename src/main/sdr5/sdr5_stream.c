#include "sdr5_stream.h"

#include <stdarg.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include "driver/usb_serial_jtag.h"
#include "esp_rom_crc.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdr5_scan.h"
#include "sdr5_cell.h"

/* Reliable diagnostic print: goes straight to the USB console, no log component.
 * (esp_log level handling is flaky here, so diagnostics use this instead.) */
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
    ssize_t w = write(STDOUT_FILENO, buf, len);
    (void)w; /* backpressure/timeout handled by the console driver */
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
    // sdr5_dbg("scan_frame wrote %u bytes\n", (unsigned)o);
    free(buf);
}

/* Cellular decode result: "S5CE" | status u8 | freq u32 LE | pci i16 LE | nid1 i16 |
 * nid2 i16 | flags u8 (bit0 pss, bit1 sss, bit2 mib, bit3 plmn) | bw_rbs u8 |
 * mcc i16 | mnc i16 | crc32 LE over everything before the crc (same convention as
 * S5S1). status: 0 = capture + search ran, 1 = capture failed. Sent on the USB driver
 * directly with the 3-attempt repeat, because one-shot console writes were
 * intermittently dropped. */
void sdr5_cell_frame(const sdr5_cell_result_t *r, uint8_t status) {
    if (!usb_serial_jtag_is_connected() || !r) return;
    uint8_t buf[28]; /* tag 4 + status 1 + freq 4 + pci/nid1/nid2 6 + flags 1 + bw 1
                      * + mcc/mnc 4 + crc 4 = 25, rounded up */
    size_t o = 0;
    buf[o++] = 'S'; buf[o++] = '5'; buf[o++] = 'C'; buf[o++] = 'E';
    buf[o++] = status;
    uint32_t f = r->freq_mhz;
    buf[o++] = f & 255; buf[o++] = (f >> 8) & 255; buf[o++] = (f >> 16) & 255; buf[o++] = (f >> 24) & 255;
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
static void iq_send(uint8_t *buf, const char *magic, const uint8_t *payload, uint32_t len) {
    memcpy(buf, magic, 4);
    if (len && payload) memcpy(buf + 4, payload, len);
    uint32_t crc = esp_rom_crc32_le(0, buf + 4, len);
    memcpy(buf + 4 + len, &crc, 4);
    usb_serial_jtag_write_bytes(buf, 8 + len, 40);
}

void sdr5_iq_stream(unsigned freq_hz, unsigned rate_hz, int n_samples, const int16_t *iq) {
    if (!iq || n_samples <= 0) return;
    /* One heap buffer (the main task stack is only 8 KB -- no large stack
     * arrays). Small chunks keep the frame size modest. */
    const int chunk = 4096; /* samples per frame (8 KB) */
    uint8_t *buf = malloc(4 + 2 + chunk * 2 + 4);
    if (!buf) return;

    /* Header. */
    uint8_t h[12];
    sdr5_dbg("iq_stream start n=%d buf=%p\n", n_samples, (void *)buf);
    memcpy(&h[0], &freq_hz, 4);
    memcpy(&h[4], &rate_hz, 4);
    memcpy(&h[8], &n_samples, 4);
    iq_send(buf, "S5IQ", h, 12);
    sdr5_dbg("iq_stream header sent\n");

    int frames = 0;
    for (int off = 0; off < n_samples; off += chunk) {
        int len = (n_samples - off < chunk) ? (n_samples - off) : chunk;
        if (len & 1) len--;
        if (len <= 0) { sdr5_dbg("iq loop break len=%d off=%d\n", len, off); break; }
        memcpy(buf, "S5ID", 4); /* per-frame magic */
        buf[4] = (uint8_t)(len & 0xff); buf[5] = (uint8_t)(len >> 8);
        memcpy(buf + 6, iq + off, (size_t)len * 2);
        uint32_t crc = esp_rom_crc32_le(0, buf + 4, 2 + (uint32_t)len * 2);
        memcpy(buf + 6 + len * 2, &crc, 4);
        uint32_t total = 8 + 2 + (uint32_t)len * 2;
        int w = usb_serial_jtag_write_bytes(buf, total, 500);
        if (off == 0) sdr5_dbg("iq f0 write returned %d of %d\n", w, (int)total);
        usb_serial_jtag_wait_tx_done(1000);
        frames++;
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    sdr5_dbg("iq_stream done frames=%d\n", frames);
    /* End marker. */
    iq_send(buf, "S5IE", NULL, 0);
    free(buf);
}
