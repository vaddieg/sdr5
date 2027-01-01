/*
 * sdr5_scan.c — Wi-Fi SSID scan (2.4 + 5 GHz).
 *
 * Runs a single active scan with a long per-channel dwell, then exposes the
 * found networks (SSID, channel, frequency, RSSI, auth) to the app for the
 * on-screen overlay and the host for the S5S1 frame.
 */

#include "sdr5_scan.h"

#include <string.h>
#include "esp_event.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "sdr5_display.h" /* lcd_rgb() */
#include "sdr5_rx.h"      /* sdr_tune() */
#include "esp_heap_caps.h" /* heap_caps_malloc(): PSRAM-backed AP list */

static SemaphoreHandle_t s_lock;
static sdr5_scan_state_t s_state = SDR5_SCAN_IDLE;
static sdr5_ap_t *s_aps = NULL; /* PSRAM-backed; allocated in sdr5_scan_start() */
static int s_count = 0;
static bool s_init = false;

int sdr5_channel_freq(int ch) {
    if (ch >= 1 && ch <= 13) return 2407 + 5 * ch; /* 2412 .. 2472 */
    if (ch == 14) return 2484;                      /* Japan-only */
    if (ch >= 36 && ch <= 165) return 5000 + 5 * ch; /* 5 GHz: 5180 .. 5825 */
    return 0;
}

int sdr5_channel6e_freq(int ch) {
    /* IEEE 802.11be 6 GHz channels 1..233: 5955 .. 7115 MHz. */
    if (ch >= 1 && ch <= 233) return 5950 + 5 * ch;
    return 0;
}

const char *sdr5_scan_auth_str(int auth) {
    switch ((wifi_auth_mode_t)auth) {
    case WIFI_AUTH_OPEN:              return "OPEN";
    case WIFI_AUTH_WEP:               return "WEP";
    case WIFI_AUTH_WPA_PSK:           return "WPA";
    case WIFI_AUTH_WPA2_PSK:          return "WPA2";
    case WIFI_AUTH_WPA_WPA2_PSK:      return "WPA/WPA2";
    case WIFI_AUTH_WPA2_ENTERPRISE:   return "WPA2-ENT";
    case WIFI_AUTH_WPA3_PSK:          return "WPA3";
    case WIFI_AUTH_WPA2_WPA3_PSK:     return "WPA2/3";
    case WIFI_AUTH_OWE:               return "OWE";
    case WIFI_AUTH_WPA3_ENT_192:      return "WPA3-192";
    case WIFI_AUTH_DPP:               return "DPP";
    case WIFI_AUTH_WPA3_ENTERPRISE:   return "WPA3-ENT";
    case WIFI_AUTH_WPA2_WPA3_ENTERPRISE: return "WPA2/3-ENT";
    case WIFI_AUTH_WPA_ENTERPRISE:    return "WPA-ENT";
    default:                          return "-";
    }
}

/* Color of an SSID label by security (via lcd_rgb so the RGB565 byte order
 * and 6-bit green field match the rest of the UI):
 *   red    = open (non-secured)
 *   yellow = WPA3 (most secure)
 *   orange = WPA2 and other less-secure
 */
uint16_t sdr5_scan_auth_color(int auth) {
    switch ((wifi_auth_mode_t)auth) {
    case WIFI_AUTH_OPEN:
        return lcd_rgb(255, 40, 40); /* red */
    case WIFI_AUTH_WPA3_PSK:
    case WIFI_AUTH_WPA2_WPA3_PSK:
    case WIFI_AUTH_WPA3_ENT_192:
    case WIFI_AUTH_WPA3_ENTERPRISE:
    case WIFI_AUTH_WPA2_WPA3_ENTERPRISE:
        return lcd_rgb(255, 255, 60); /* yellow */
    default:
        return lcd_rgb(255, 160, 30); /* orange */
    }
}

sdr5_scan_state_t sdr5_scan_state(void) { return s_state; }

int sdr5_scan_count(void) {
    if (s_state != SDR5_SCAN_DONE) return 0;
    return s_count;
}

bool sdr5_scan_ap(int i, sdr5_ap_t *out) {
    if (s_state != SDR5_SCAN_DONE || i < 0 || i >= s_count) return false;
    *out = s_aps[i];
    return true;
}

/* Wi-Fi event handler (runs in the Wi-Fi task): copy the results into the
 * locked buffer and mark the scan done. No radio work here. */
static void on_wifi_event(void *arg, esp_event_base_t base, int32_t id, void *data) {
    (void)arg;
    (void)base;
    if (id != WIFI_EVENT_SCAN_DONE) return;

    const wifi_event_sta_scan_done_t *ev = (const wifi_event_sta_scan_done_t *)data;
    if (ev->status != 0) { /* 0 = success, 1 = failure */
        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_state = SDR5_SCAN_ERROR;
        xSemaphoreGive(s_lock);
        return;
    }

    uint16_t n = 0;
    esp_err_t en = esp_wifi_scan_get_ap_num(&n);
    if (en != ESP_OK) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_count = 0;
        s_state = SDR5_SCAN_ERROR;
        xSemaphoreGive(s_lock);
        return;
    }
    /* No APs is a successful scan, not a failed result retrieval.  In
     * particular, do not call malloc(0) or treat a null result as an error. */
    if (n == 0) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_count = 0;
        s_state = SDR5_SCAN_DONE;
        xSemaphoreGive(s_lock);
        return;
    }
    uint16_t want = (uint16_t)n < SDR5_SCAN_MAX ? (uint16_t)n : SDR5_SCAN_MAX;

    /* Heap buffer: wifi_ap_record_t is large, do not put it on a task stack.
     * get_ap_records() takes the max count in and returns the actual count,
     * and frees the driver's AP list, so it is called exactly once.
     *
     * Allocate from PSRAM first to preserve internal heap headroom for the
     * driver's result-copy burst; fall back to internal memory without PSRAM. */
    wifi_ap_record_t *recs = heap_caps_malloc((size_t)want * sizeof(wifi_ap_record_t), MALLOC_CAP_SPIRAM);
    if (!recs)
        recs = heap_caps_malloc((size_t)want * sizeof(wifi_ap_record_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!recs) {
        /* The driver still owns its scan list when no destination was given. */
        (void)esp_wifi_clear_ap_list();
        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_count = 0;
        s_state = SDR5_SCAN_ERROR;
        xSemaphoreGive(s_lock);
        return;
    }
    uint16_t got = want; /* in-out: input = max APs the array holds, output = actual */
    esp_err_t er = esp_wifi_scan_get_ap_records(&got, recs);
    if (er == ESP_OK) {
        if (got > want) got = want; /* defensive: never read past the allocation */
        xSemaphoreTake(s_lock, portMAX_DELAY);
        uint16_t store = s_aps ? got : 0; /* never write through a NULL array */
        for (uint16_t i = 0; i < store && i < SDR5_SCAN_MAX; i++) {
            sdr5_ap_t *a = &s_aps[i];
            /* wifi_ap_record_t.ssid is a fixed 32-byte field and need not be
             * NUL-terminated.  Never strlen() beyond that field. */
            int sl = (int)strnlen((const char *)recs[i].ssid, sizeof(recs[i].ssid));
            memcpy(a->ssid, (const char *)recs[i].ssid, (size_t)sl);
            a->ssid[sl] = 0;
            a->channel = recs[i].primary;
            a->freq_mhz = sdr5_channel_freq(recs[i].primary);
            a->rssi = recs[i].rssi;
            a->auth = (int)recs[i].authmode;
            a->hidden = (sl == 0);
        }
        s_count = store;
        s_state = SDR5_SCAN_DONE;
        xSemaphoreGive(s_lock);
    } else {
        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_count = 0;
        s_state = SDR5_SCAN_ERROR;
        xSemaphoreGive(s_lock);
    }
    free(recs);
}

void sdr5_scan_init(void) {
    if (s_init) return;
    s_lock = xSemaphoreCreateMutex();
    if (!s_lock) return;
    esp_event_handler_instance_t inst = NULL;
    esp_event_handler_instance_register(WIFI_EVENT, WIFI_EVENT_SCAN_DONE, on_wifi_event, NULL, &inst);
    s_init = true;
}

bool sdr5_scan_start(void) {
    if (s_state == SDR5_SCAN_RUNNING) return false;

    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_state = SDR5_SCAN_RUNNING;
    s_count = 0;
    xSemaphoreGive(s_lock);

    /* Allocate the AP array lazily, at scan time rather than at boot, and keep
     * it in PSRAM (not internal BSS) so it does not eat the internal heap. This
     * build's internal heap is critically low (~1.4 KB free at scan start, ~167 B
     * once the scan has run) because the Wi-Fi driver/PHY plus the SDR app
     * consume most internal SRAM, and esp_wifi_scan_get_ap_records() needs an
     * internal-RAM burst to hand results back -- with the heap exhausted it
     * returns ESP_FAIL even though the scan already found the networks. Keeping
     * sdr5_ap_t s_aps[SDR5_SCAN_MAX] (~3.5 KB) out of BSS returns that much heap
     * for the scan. Allocating here (app fully up, PSRAM already proven working
     * by the cellular s_iq buffer) rather than in sdr5_scan_init() avoids
     * touching PSRAM during early boot. Fall back to internal with no PSRAM. */
    if (!s_aps) {
        s_aps = heap_caps_malloc(SDR5_SCAN_MAX * sizeof(sdr5_ap_t), MALLOC_CAP_SPIRAM);
        if (!s_aps)
            s_aps = heap_caps_malloc(SDR5_SCAN_MAX * sizeof(sdr5_ap_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    }

    /* The SDR front end leaves the PHY locked to the last tune frequency
     * (prepare_rx() -> phy_chip_set_chan(frequency_mhz, ...)). If the user was
     * tuned into 5 GHz, the Wi-Fi scan cannot reach the 2.4 GHz channels
     * (channel 1 is missed entirely). Reset the band to the 2.4 GHz range so
     * the scan covers the whole 2.4 + 5 GHz spectrum, independent of the
     * current SDR tuning. */
    sdr_tune(2412);

    /* The SDR front end runs the radio in NULL mode + promiscuous RX. A Wi-Fi
     * scan needs the ordinary station RX path, so hand the radio to the Wi-Fi
     * driver: drop promiscuous, switch to STA mode, then scan. The app restores
     * the SDR path (NULL + promiscuous + sdr_tune) when the scan lands. */
    esp_wifi_set_promiscuous(false);
    esp_wifi_set_mode(WIFI_MODE_STA);

    /* Set the regulatory domain from the build-time country code
     * (CONFIG_SDR5_WIFI_COUNTRY). esp_wifi_set_country_code() derives the
     * allowed 2.4/5 GHz channel ranges from the ISO code, so it controls which
     * channels the scan can see. ieee80211d is off so the configured country is
     * always used (we never connect to an AP, so 802.11d tracking is moot). An
     * unsupported code is rejected and the driver keeps its default. */
    esp_wifi_set_country_code(CONFIG_SDR5_WIFI_COUNTRY, false);

    wifi_scan_config_t cfg = {
        .show_hidden = true,
        .scan_type = WIFI_SCAN_TYPE_ACTIVE,
        .channel = 0, /* all channels allowed by the configured country */
        .scan_time = {.active = {.min = 200, .max = 1000}},
    };
    esp_err_t e = esp_wifi_scan_start(&cfg, false);
    if (e != ESP_OK) {
        esp_wifi_set_mode(WIFI_MODE_NULL);
        esp_wifi_set_promiscuous(true);
        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_state = SDR5_SCAN_ERROR;
        xSemaphoreGive(s_lock);
        return false;
    }
    return true;
}

/* Called by the app once after the scan lands and the burst RX path is
 * restored: re-enables promiscuous RX (disabled for a clean scan). The results
 * stay readable via count()/ap() until the next scan starts. */
void sdr5_scan_finish(void) {
    esp_wifi_set_mode(WIFI_MODE_NULL);
    esp_wifi_set_promiscuous(true);
}
