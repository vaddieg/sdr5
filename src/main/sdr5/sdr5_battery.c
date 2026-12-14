/* Battery level: the cell is divided 2:1 on a fixed board divider.
 *
 * Board A (XIAO): divider on GPIO6 (ADC1 ch5), gated by a TPS22916 load
 * switch (EN on GPIO26) — drive EN HIGH, then read GPIO6 = Vbatt / 2.
 * Board B (mini): divider on GPIO2 (ADC1 ch1), no load switch — always live.
 * Pin/switch come from sdr5_board.h (SDR5_BATT_SENSE_EN < 0 = no switch). */
#include "sdr5_battery.h"

#include "sdr5_board.h"
#include "driver/gpio.h"
#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"

static const char *TAG = "sdr5_batt";

#define BAT_UNIT   ADC_UNIT_1
#define BAT_CHAN   SDR5_BATT_ADC_CHAN         /* board divider -> ADC1 channel */
#define BAT_ATTEN  ADC_ATTEN_DB_12
#define BAT_BITS   ADC_BITWIDTH_12
#define BAT_DIVIDER 2                         /* board's fixed divider */

static adc_oneshot_unit_handle_t s_unit;
static adc_cali_handle_t s_cali;

bool sdr5_battery_init(void) {
    if (s_unit) return true;
    esp_log_level_set(TAG, ESP_LOG_INFO);

    /* Enable the battery sense path (TPS22916 EN; absent on the mini board). */
    if (SDR5_BATT_SENSE_EN >= 0) {
        gpio_config_t gc = {
            .pin_bit_mask = 1ULL << SDR5_BATT_SENSE_EN,
            .mode = GPIO_MODE_OUTPUT,
            .pull_up_en = GPIO_PULLUP_DISABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type = GPIO_INTR_DISABLE,
        };
        gpio_hold_dis(SDR5_BATT_SENSE_EN); /* released from a POWER OFF latch */
        if (gpio_config(&gc) != ESP_OK) return false;
        gpio_set_level(SDR5_BATT_SENSE_EN, 1);
    }

    adc_oneshot_unit_init_cfg_t ic = {
        .unit_id  = BAT_UNIT,
        .clk_src  = ADC_DIGI_CLK_SRC_DEFAULT,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    esp_err_t e = adc_oneshot_new_unit(&ic, &s_unit);
    if (e != ESP_OK) { ESP_LOGE(TAG, "new_unit=%d", e); return false; }

    adc_oneshot_chan_cfg_t cc = { .atten = BAT_ATTEN, .bitwidth = BAT_BITS };
    e = adc_oneshot_config_channel(s_unit, BAT_CHAN, &cc);
    if (e != ESP_OK) { ESP_LOGE(TAG, "config_channel=%d", e); return false; }

    adc_cali_curve_fitting_config_t lc = {
        .unit_id  = BAT_UNIT,
        .chan     = BAT_CHAN,
        .atten    = BAT_ATTEN,
        .bitwidth = BAT_BITS,
    };
    if (adc_cali_create_scheme_curve_fitting(&lc, &s_cali) != ESP_OK) {
        ESP_LOGE(TAG, "curve_fitting=%d", e);
        return false;
    }
    /* One sanity read (EN on, then off) to confirm the path works at boot. */
    gpio_set_level(SDR5_BATT_SENSE_EN, 1);
    vTaskDelay(pdMS_TO_TICKS(10)); /* let the sense path settle */
    int raw = 0, mv = 0;
    adc_oneshot_read(s_unit, BAT_CHAN, &raw);
    adc_oneshot_get_calibrated_result(s_unit, s_cali, BAT_CHAN, &mv);
    gpio_set_level(SDR5_BATT_SENSE_EN, 0);
    ESP_LOGI(TAG, "init ok; sense raw=%d sense=%dmV batt=%dmV", raw, mv, mv * BAT_DIVIDER);
    return true;
}

/* Power-off path: latch the sense switch OFF across deep sleep. A floating
 * EN pad keeps the TPS22916 half-on and the 2x100k divider leaky; on the C5
 * a pad hold survives deep sleep by itself, so this costs microamps. */
void sdr5_battery_off(void) {
    if (SDR5_BATT_SENSE_EN < 0) return; /* Board B: divider is hardwired */
    gpio_set_level(SDR5_BATT_SENSE_EN, 0);
    gpio_pulldown_en(SDR5_BATT_SENSE_EN);
    gpio_hold_en(SDR5_BATT_SENSE_EN);
}

int sdr5_battery_mv(void) {
    if (!s_unit || !s_cali) return 0;
    /* The sense divider is gated by the TPS22916 (EN=GPIO26). Enable it just
     * long enough to sample, then turn it off again so it draws no standby
     * current when we're not measuring. */
    gpio_set_level(SDR5_BATT_SENSE_EN, 1);
    vTaskDelay(pdMS_TO_TICKS(5)); /* let the load switch connect */
    int mv = 0;
    esp_err_t e = adc_oneshot_get_calibrated_result(s_unit, s_cali, BAT_CHAN, &mv);
    gpio_set_level(SDR5_BATT_SENSE_EN, 0);
    if (e != ESP_OK) { ESP_LOGE(TAG, "read=%d", e); return 0; }
    return mv * BAT_DIVIDER;
}

/* Single-cell LiPo resting (no-load) voltage -> state of charge, from
 * published discharge curves (rogue-eagles.org / flybefore.com: full 4.20 V,
 * half ~3.80-3.84 V). 0 % floor is 3.0 V (practical empty); the last segment
 * is steep, as the real curve is near empty. Linear between points. */
static const struct {
    int mv;  /* cell voltage, mV */
    int pct; /* state of charge, % */
} lipo_curve[] = {
    { 3000, 0 },
    { 3600, 10 },
    { 3720, 20 },
    { 3780, 30 },
    { 3810, 40 },
    { 3840, 50 },
    { 3880, 60 },
    { 3940, 70 },
    { 4000, 80 },
    { 4090, 90 },
    { 4200, 100 },
};
#define LIPO_CURVE_N (int)(sizeof(lipo_curve) / sizeof(lipo_curve[0]))

int sdr5_battery_percent_from_mv(int mv) {
    if (mv <= 0) return -1;
    if (mv >= lipo_curve[LIPO_CURVE_N - 1].mv) return 100;
    if (mv <= lipo_curve[0].mv) return 0;
    for (int i = 1; i < LIPO_CURVE_N; i++) {
        if (mv <= lipo_curve[i].mv) {
            int mv0 = lipo_curve[i - 1].mv, p0 = lipo_curve[i - 1].pct;
            int mv1 = lipo_curve[i].mv, p1 = lipo_curve[i].pct;
            return p0 + (mv - mv0) * (p1 - p0) / (mv1 - mv0);
        }
    }
    return 100;
}

int sdr5_battery_percent(void) {
    return sdr5_battery_percent_from_mv(sdr5_battery_mv());
}
