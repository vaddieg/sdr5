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

int sdr5_battery_percent_from_mv(int mv) {
    if (mv <= 0) return -1;
    /* Rough LiPo mapping: 3.3 V = 0 %, 4.2 V = 100 %. */
    if (mv <= 3300) return 0;
    if (mv >= 4200) return 100;
    return (mv - 3300) * 100 / (4200 - 3300);
}

int sdr5_battery_percent(void) {
    return sdr5_battery_percent_from_mv(sdr5_battery_mv());
}
