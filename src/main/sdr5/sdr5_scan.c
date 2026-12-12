#include "sdr5_scan.h"

#include <string.h>
#include "esp_event.h"
#include "esp_log.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

static const char *TAG = "sdr5scan";

static SemaphoreHandle_t s_lock;
static sdr5_scan_state_t s_state = SDR5_SCAN_IDLE;
static sdr5_ap_t s_aps[SDR5_SCAN_MAX];
static int s_count = 0;
static bool s_init = false;
static bool s_host_reply = false; /* set by the app when a host asked for the scan */

int sdr5_channel_freq(int ch) {
    if (ch >= 1 && ch <= 13) return 2407 + 5 * ch; /* 2412 .. 2472 */
    if (ch == 14) return 2484;                      /* Japan-only */
    if (ch >= 36 && ch <= 165) return 5000 + 5 * ch; /* 5 GHz: 5180 .. 5825 */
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
    case WIFI_AUTH_WPA2_WPA3_PSK:     return "WPA2/WPA3";
    case WIFI_AUTH_OWE:               return "OWE";
    case WIFI_AUTH_WPA3_ENT_192:      return "WPA3-192";
    case WIFI_AUTH_DPP:               return "DPP";
    case WIFI_AUTH_WPA3_ENTERPRISE:   return "WPA3-ENT";
    case WIFI_AUTH_WPA2_WPA3_ENTERPRISE: return "WPA2/3-ENT";
    case WIFI_AUTH_WPA_ENTERPRISE:    return "WPA-ENT";
    default:                          return "-";
    }
}

bool sdr5_scan_busy(void) { return s_state == SDR5_SCAN_RUNNING; }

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

/* The app sets this before a host-driven scan so it can know whether to send
 * an S5S1 reply over USB when the scan lands. */
void sdr5_scan_set_host(bool host) { s_host_reply = host; }
bool sdr5_scan_host(void) { return s_host_reply; }

/* Wi-Fi event handler (runs in the Wi-Fi task): copy the results into the
 * locked buffer and flip the state. No radio work here. */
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
    if (esp_wifi_scan_get_ap_num(&n) != ESP_OK) n = 0;
    uint16_t want = (uint16_t)n < SDR5_SCAN_MAX ? (uint16_t)n : SDR5_SCAN_MAX;
    if (want == 0) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_count = 0;
        s_state = SDR5_SCAN_DONE; /* success, just no networks in range */
        xSemaphoreGive(s_lock);
        return;
    }

    /* Heap buffer: wifi_ap_record_t is large, do not put it on a task stack.
     * get_ap_records() takes the max count in and returns the actual count,
     * and frees the driver's AP list, so it is called exactly once. */
    wifi_ap_record_t *recs = malloc((size_t)want * sizeof(wifi_ap_record_t));
    uint16_t got = want;
    if (recs && esp_wifi_scan_get_ap_records(&got, recs) == ESP_OK) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
        for (int i = 0; i < got && i < SDR5_SCAN_MAX; i++) {
            sdr5_ap_t *a = &s_aps[i];
            int sl = (int)strlen((const char *)recs[i].ssid);
            if (sl > 32) sl = 32;
            memcpy(a->ssid, (const char *)recs[i].ssid, (size_t)sl);
            a->ssid[sl] = 0;
            a->channel = recs[i].primary;
            a->freq_mhz = sdr5_channel_freq(recs[i].primary);
            a->rssi = recs[i].rssi;
            a->auth = (int)recs[i].authmode;
            a->hidden = (sl == 0);
        }
        s_count = got;
        s_state = SDR5_SCAN_DONE;
        xSemaphoreGive(s_lock);
        ESP_LOGI(TAG, "scan done: %d networks", s_count);
    } else {
        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_state = SDR5_SCAN_ERROR;
        xSemaphoreGive(s_lock);
    }
    free(recs);
}

void sdr5_scan_init(void) {
    if (s_init) return;
    s_lock = xSemaphoreCreateMutex();
    if (!s_lock) {
        ESP_LOGE(TAG, "no mutex for scan");
        return;
    }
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

    /* The SDR front end runs the radio in NULL mode + promiscuous RX. A Wi-Fi
     * scan needs the ordinary station RX path, so hand the radio to the Wi-Fi
     * driver: drop promiscuous, switch to STA mode, then scan. The app restores
     * the SDR path (NULL + promiscuous + sdr_tune) when the scan lands. */
    esp_wifi_set_promiscuous(false);
    esp_wifi_set_mode(WIFI_MODE_STA);

    wifi_scan_config_t cfg = {
        .show_hidden = true,
        .scan_type = WIFI_SCAN_TYPE_ACTIVE,
        .channel = 0, /* all channels (2.4 + 5 GHz) */
        /* Dwell long enough per channel to catch weak/distant APs (the default
         * 120 ms max misses many; a full-band pass is ~15 s, which is fine for
         * a deliberate "list nearby networks" action). */
        .scan_time = {.active = {.min = 120, .max = 500}},
    };
    esp_err_t e = esp_wifi_scan_start(&cfg, false);
    if (e != ESP_OK) {
        esp_wifi_set_mode(WIFI_MODE_NULL);
        esp_wifi_set_promiscuous(true);
        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_state = SDR5_SCAN_ERROR;
        xSemaphoreGive(s_lock);
        ESP_LOGW(TAG, "scan start failed: %s", esp_err_to_name(e));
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
