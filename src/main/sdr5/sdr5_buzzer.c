#include "sdr5_buzzer.h"
#include "sdr5_board.h"

#include <driver/ledc.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

/* The backlight owns LEDC TIMER_0 / CHANNEL_0; use a second timer+channel so
 * the buzzer never disturbs the backlight. */
#define BUZ_MODE    LEDC_LOW_SPEED_MODE
#define BUZ_TIMER   LEDC_TIMER_1
#define BUZ_CH      LEDC_CHANNEL_1
#define BUZ_RES     LEDC_TIMER_13_BIT
#define BUZ_DUTY    (1u << 12) /* 50% of 2^13 */

static bool s_inited;
static bool s_enabled = true; /* SOUND on/off (menu) */

void sdr5_buzzer_set_enabled(bool on) { s_enabled = on; }

void sdr5_buzzer_init(void) {
    if (s_inited) return;
    ledc_timer_config_t t = {
        .speed_mode      = BUZ_MODE,
        .duty_resolution = BUZ_RES,
        .timer_num       = BUZ_TIMER,
        .freq_hz         = 1000,
        .clk_cfg         = LEDC_AUTO_CLK,
    };
    ledc_channel_config_t c = {
        .speed_mode = BUZ_MODE,
        .channel    = BUZ_CH,
        .timer_sel  = BUZ_TIMER,
        .gpio_num   = SDR5_BUZZER,
        .duty       = 0,
        .hpoint     = 0,
        .sleep_mode = LEDC_SLEEP_MODE_KEEP_ALIVE,
    };
    if (ledc_timer_config(&t) == ESP_OK && ledc_channel_config(&c) == ESP_OK)
        s_inited = true;
}

void sdr5_buzzer_off(void) {
    if (!s_inited) return;
    ledc_set_duty(BUZ_MODE, BUZ_CH, 0);
    ledc_update_duty(BUZ_MODE, BUZ_CH);
}

static void beep_duty(uint32_t freq_hz, uint32_t ms, uint32_t duty) {
    if (!s_enabled) return;
    if (!s_inited) sdr5_buzzer_init();
    if (!s_inited) return;
    if (freq_hz < 120) freq_hz = 120;
    if (freq_hz > 20000) freq_hz = 20000;
    if (ms == 0) ms = 50;
    ledc_set_freq(BUZ_MODE, BUZ_TIMER, freq_hz);
    ledc_set_duty(BUZ_MODE, BUZ_CH, duty);
    ledc_update_duty(BUZ_MODE, BUZ_CH);
    vTaskDelay(pdMS_TO_TICKS(ms));
    sdr5_buzzer_off();
}

void sdr5_buzzer_beep(uint32_t freq_hz, uint32_t ms) {
    beep_duty(freq_hz, ms, BUZ_DUTY); /* 50% duty (full volume) */
}

void sdr5_buzzer_click(void) {
    /* A light, very short tick for tactile feedback on each encoder detent.
     * Low duty (less drive) + short duration keeps it quiet. */
    beep_duty(3000, 5, (1u << 13) * 20 / 100); /* 20% duty, 5 ms */
}

void sdr5_buzzer_alert(void) {
    sdr5_buzzer_beep(1800, 90);
    sdr5_buzzer_beep(2400, 140);
}
