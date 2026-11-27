/* EC11 rotary encoder (20 detents/turn) with push button.
 *
 * A/B are sampled by a fast background task (~1 kHz) rather than in the UI
 * loop: the UI only runs once per frame (~16 Hz), so polling there would miss
 * several detents between samples and could even decode the wrong direction.
 * The task counts exactly one step per detent (on A's rising edge, direction
 * from B) and accumulates it; the UI reads the delta via encoder_poll().
 *
 * GPIOs: A/B read with internal pull-ups (typical EC11 outputs are
 * open-drain); SW is pulled up and reads low while pressed. No interrupts.
 */
#include "sdr5_encoder.h"

#include "driver/gpio.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdr5_board.h"

#define BUTTON_DEBOUNCE_MS 20
#define ENC_SAMPLE_MS      1 /* ~1 kHz; 20x faster than the fastest reliable turn */

static uint8_t read_ab(void) {
    return (uint8_t)((gpio_get_level(SDR5_ENC_A) << 1) | gpio_get_level(SDR5_ENC_B));
}

static int64_t now_ms(void) {
    return esp_timer_get_time() / 1000;
}

/* Shared state: written by the sampling task, read by the UI. */
static portMUX_TYPE enc_lock = portMUX_INITIALIZER_UNLOCKED;
static volatile int net_acc;       /* detents since last encoder_poll() */
static volatile bool ev_pressed;
static volatile bool ev_released;
static volatile bool btn_down;
static volatile uint32_t btn_held_ms;

static void encoder_task(void *arg) {
    bool prev_a = (read_ab() & 2) != 0;
    bool sw_state = (gpio_get_level(SDR5_ENC_SW) == 0);
    bool sw_locked = sw_state; /* held at boot: ignore until released once */
    int64_t sw_since_ms = now_ms();

    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(ENC_SAMPLE_MS));

        /* --- Quadrature: one count per detent on A's rising edge --- */
        bool a = (read_ab() & 2) != 0;
        if (a && !prev_a) {
            bool b = (read_ab() & 1) != 0;
            int step = b ? -1 : +1; /* inverted: B high at A rising = -1 */
            taskENTER_CRITICAL(&enc_lock);
            net_acc += step;
            taskEXIT_CRITICAL(&enc_lock);
        }
        prev_a = a;

        /* --- Push button --- */
        int64_t now = now_ms();
        bool raw = (gpio_get_level(SDR5_ENC_SW) == 0);
        if (raw != sw_state && now - sw_since_ms >= BUTTON_DEBOUNCE_MS) {
            uint32_t held = (uint32_t)(now - sw_since_ms);
            sw_state = raw;
            sw_since_ms = now;
            taskENTER_CRITICAL(&enc_lock);
            if (raw) {
                ev_pressed = true;
                btn_held_ms = 0;
            } else {
                ev_released = true;
                btn_held_ms = held; /* full duration, valid at key_up */
            }
            btn_down = raw;
            taskEXIT_CRITICAL(&enc_lock);
            if (!raw) sw_locked = false;
        }
        if (sw_state) {
            taskENTER_CRITICAL(&enc_lock);
            btn_held_ms = (uint32_t)(now - sw_since_ms);
            taskEXIT_CRITICAL(&enc_lock);
        }
        (void)arg;
    }
}

void encoder_init(void) {
    uint64_t mask = (1ull << SDR5_ENC_A) | (1ull << SDR5_ENC_B) | (1ull << SDR5_ENC_SW);
    gpio_config_t in = {
        .pin_bit_mask = mask,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&in));
    esp_rom_delay_us(50); /* let the pull-ups settle */
    xTaskCreate(encoder_task, "enc", 2048, NULL, 5, NULL);
}

void encoder_poll(encoder_t *e) {
    e->net = 0;
    e->pressed = false;
    e->released = false;
    taskENTER_CRITICAL(&enc_lock);
    e->net = net_acc;
    net_acc = 0;
    e->pressed = ev_pressed;
    ev_pressed = false;
    e->released = ev_released;
    ev_released = false;
    e->down = btn_down;
    e->held_ms = btn_held_ms;
    taskEXIT_CRITICAL(&enc_lock);
}
