/* Host -> device control (Phase 2). The desktop app sends small "S5C1" command
 * frames; the firmware replies with "S5A1" acks.
 *
 * A small reader task continuously polls the USB RX (driver API) and parses
 * "S5C1" frames into a ring buffer. The main loop drains it with
 * sdr5_control_take() and applies the commands on the main task (all radio
 * access stays on one task).
 *
 * A dedicated task is required because the USB-Serial-JTAG RX only reliably
 * delivers data to *frequent* reads; a single read per main-loop iteration
 * misses the delivery windows. The task's tight poll loop matches the cadence
 * that works.
 *
 * The ring uses a spinlock (no heap mutex) to keep the task's heap footprint
 * small (the app leaves little internal heap). */

#include "sdr5_control.h"

#include <string.h>
#include "driver/usb_serial_jtag.h"
#include "esp_log.h"
#include "esp_rom_crc.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/portmacro.h"

static const char *CTL_TAG = "sdr5ctl";

#define RING_CAP 16
static sdr5_cmd_t ring[RING_CAP];
static volatile int head = 0, tail = 0, count = 0;
static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;

static volatile bool started;
static volatile bool g_read_seen;

void sdr5_control_ack(uint8_t cmd, uint8_t status) {
    uint8_t b[10];
    b[0] = 'S'; b[1] = '5'; b[2] = 'A'; b[3] = '1';
    b[4] = cmd; b[5] = status;
    uint32_t crc = esp_rom_crc32_le(0, b, 6);
    b[6] = crc & 255; b[7] = (crc >> 8) & 255; b[8] = (crc >> 16) & 255; b[9] = (crc >> 24) & 255;
    usb_serial_jtag_write_bytes(b, 10, 50);
}

bool sdr5_control_take(sdr5_cmd_t *out) {
    taskENTER_CRITICAL(&lock);
    if (count == 0) { taskEXIT_CRITICAL(&lock); return false; }
    *out = ring[tail];
    tail = (tail + 1) % RING_CAP;
    count--;
    taskEXIT_CRITICAL(&lock);
    return true;
}

static void push(const sdr5_cmd_t *c) {
    taskENTER_CRITICAL(&lock);
    if (count < RING_CAP) { ring[head] = *c; head = (head + 1) % RING_CAP; count++; }
    taskEXIT_CRITICAL(&lock);
}

static void parse_frame(const uint8_t *buf) {
    uint8_t id = buf[4], alen = buf[5];
    sdr5_cmd_t c; c.id = id; c.a = 0; c.b = 0; c.c = 0;
    if (alen >= 1) c.a = buf[6];
    if (alen >= 2) c.b = (uint16_t)(buf[6] | (buf[7] << 8));
    if (alen >= 4) c.c = (uint32_t)((uint32_t)buf[6] | ((uint32_t)buf[7] << 8) |
                      ((uint32_t)buf[8] << 16) | ((uint32_t)buf[9] << 24));
    push(&c);
    ESP_LOGI(CTL_TAG, "cmd 0x%02x a=%u", id, c.a);
}

static void reader(void *arg) {
    uint8_t buf[160];
    int len = 0;
    for (;;) {
        int r = usb_serial_jtag_read_bytes(buf + len, sizeof(buf) - (size_t)len, 5);
        if (r > 0) {
            g_read_seen = true;
            len += r;
            while (len >= 1) {
                int off = 0;
                while (off + 4 <= len && memcmp(buf + off, "S5C1", 4) != 0) off++;
                if (off > 0) { memmove(buf, buf + off, (size_t)(len - off)); len -= off; continue; }
                if (len < 6) break;
                uint8_t id = buf[4], alen = buf[5];
                int total = 6 + (int)alen + 4;
                if (len < total) break;
                uint32_t crc = (uint32_t)buf[6 + alen] | ((uint32_t)buf[7 + alen] << 8) |
                               ((uint32_t)buf[8 + alen] << 16) | ((uint32_t)buf[9 + alen] << 24);
                if (esp_rom_crc32_le(0, buf, (size_t)(6 + alen)) != crc) {
                    memmove(buf, buf + 1, (size_t)(len - 1)); len--; continue;
                }
                parse_frame(buf);
                len -= total;
                if (len > 0) memmove(buf, buf + total, (size_t)len);
            }
        } else {
            vTaskDelay(pdMS_TO_TICKS(2));
        }
    }
}

bool sdr5_control_read_seen(void) { return g_read_seen; }

bool sdr5_control_start(void) {
    if (started) return true;
    if (xTaskCreate(reader, "sdr5ctl", 2048, NULL, 5, NULL) != pdPASS) {
        ESP_LOGE(CTL_TAG, "failed to start reader task (out of memory?)");
        return false;
    }
    started = true;
    ESP_LOGI(CTL_TAG, "reader task started");
    return true;
}
