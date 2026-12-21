/* Host -> device control (Phase 2). The desktop app sends small "S5C1"
 * command frames; the firmware replies with "S5A1" acks.
 *
 * Polling model: the main loop calls sdr5_control_poll() each iteration, which
 * does a short USB read and parses any "S5C1" frames into a small ring. The
 * main loop drains it with sdr5_control_take() and applies on the main task.
 *
 * The device is host-driven: it is idle (streaming off) while listening, so
 * there is no continuous TX to contend with — the RX reads land in clean
 * windows. The host sends commands with retries, so a command reliably lands. */

#include "sdr5_control.h"

#include <string.h>
#include "driver/usb_serial_jtag.h"
#include "esp_log.h"
#include "esp_rom_crc.h"

static const char *CTL_TAG = "sdr5ctl";

#define RING_CAP 8
static sdr5_cmd_t ring[RING_CAP];
static volatile int head = 0, tail = 0, count = 0;
static bool started;

void sdr5_control_ack(uint8_t cmd, uint8_t status) {
    uint8_t b[10];
    b[0] = 'S'; b[1] = '5'; b[2] = 'A'; b[3] = '1';
    b[4] = cmd; b[5] = status;
    uint32_t crc = esp_rom_crc32_le(0, b + 4, 2); /* cmd + status */
    b[6] = crc & 255; b[7] = (crc >> 8) & 255; b[8] = (crc >> 16) & 255; b[9] = (crc >> 24) & 255;
    usb_serial_jtag_write_bytes(b, 10, 50);
}

bool sdr5_control_take(sdr5_cmd_t *out) {
    if (count == 0) return false;
    *out = ring[tail];
    tail = (tail + 1) % RING_CAP;
    count--;
    return true;
}

static void push(const sdr5_cmd_t *c) {
    if (count < RING_CAP) { ring[head] = *c; head = (head + 1) % RING_CAP; count++; }
}

static bool parse_frame(const uint8_t *buf) {
    uint8_t alen = buf[5];
    sdr5_cmd_t c = {0};
    if (alen > sizeof(c.arg)) {
        ESP_LOGW(CTL_TAG, "cmd 0x%02x too many args: %u", buf[4], alen);
        sdr5_control_ack(buf[4], SDR5_ACK_ERR_PARAM);
        return false;
    }
    c.id = buf[4]; c.len = alen;
    for (int i = 0; i < alen; i++) c.arg[i] = buf[6 + i];
    push(&c);
    ESP_LOGI(CTL_TAG, "cmd 0x%02x len=%u", buf[4], alen);
    return true;
}

int sdr5_control_poll(void) {
    uint8_t buf[6 + 255 + 4]; /* maximum S5C1 frame size */
    int len = 0;
    int r = usb_serial_jtag_read_bytes(buf, sizeof(buf), 5);
    if (r <= 0) return 0;
    len += r;
    int parsed = 0;
    while (len >= 6) {
        int off = 0;
        while (off + 4 <= len && memcmp(buf + off, "S5C1", 4) != 0) off++;
        if (off > 0) { memmove(buf, buf + off, (size_t)(len - off)); len -= off; continue; }
        uint8_t alen = buf[5];
        int total = 6 + (int)alen + 4;
        if (len < total) break;
        uint32_t crc = (uint32_t)buf[6 + alen] | ((uint32_t)buf[7 + alen] << 8) |
                       ((uint32_t)buf[8 + alen] << 16) | ((uint32_t)buf[9 + alen] << 24);
        /* CRC covers the bytes after the magic: cmd + arglen + args */
        if (esp_rom_crc32_le(0, buf + 4, (size_t)(2 + alen)) != crc) {
            memmove(buf, buf + 1, (size_t)(len - 1)); len--; continue;   /* resync */
        }
        if (parse_frame(buf)) parsed++;
        len -= total;
        if (len > 0) memmove(buf, buf + total, (size_t)len);
    }
    return parsed;
}

void sdr5_control_start(void) {
    if (!started) { started = true; ESP_LOGI(CTL_TAG, "control reader ready (poll)"); }
}
