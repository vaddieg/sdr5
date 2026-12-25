/* Minimal synchronous ST7789 driver for the 2.4" 240x320 panel on the
 * XIAO-ESP32-C5. Every transfer is a polling SPI transaction, so drawing
 * never depends on SPI interrupts. The panel is write-only (no MISO). */
#include "sdr5_display.h"

#include <string.h>
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/spi_master.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "sdr5";
static spi_device_handle_t lcd;
static uint16_t *strip;

static void lcd_send(bool data, const void *buf, size_t len) {
    if (!len) return;
    gpio_set_level(SDR5_DISPLAY_DC, data);
    spi_transaction_t t = {.length = len * 8, .tx_buffer = buf};
    ESP_ERROR_CHECK(spi_device_polling_transmit(lcd, &t));
}

static void lcd_cmd(uint8_t cmd, const uint8_t *data, size_t len) {
    lcd_send(false, &cmd, 1);
    lcd_send(true, data, len);
}

static int off_x, off_y;
static int scr_w = LCD_WIDTH, scr_h = LCD_HEIGHT;

static void lcd_window(int x0, int y0, int x1, int y1) {
    x0 += off_x;
    x1 += off_x;
    y0 += off_y;
    y1 += off_y;
    uint8_t col[4] = {x0 >> 8, x0 & 255, x1 >> 8, x1 & 255};
    uint8_t row[4] = {y0 >> 8, y0 & 255, y1 >> 8, y1 & 255};
    lcd_cmd(0x2a, col, 4); /* CASET */
    lcd_cmd(0x2b, row, 4); /* RASET */
    lcd_cmd(0x2c, NULL, 0); /* RAMWR */
}

static bool hw_ready;

/* One-time SPI/GPIO bring-up. Must not be repeated per reconfiguration. */
static void lcd_hardware_init(void) {
    if (hw_ready) return;
    gpio_config_t out = {
        .pin_bit_mask = (1ull << SDR5_DISPLAY_DC) | (1ull << SDR5_DISPLAY_CS) |
                        (1ull << SDR5_DISPLAY_RST),
        .mode = GPIO_MODE_OUTPUT,
    };
    ESP_ERROR_CHECK(gpio_config(&out));
    gpio_set_level(SDR5_DISPLAY_RST, 0);
    gpio_set_level(SDR5_DISPLAY_CS, 1);
    vTaskDelay(pdMS_TO_TICKS(20));
    gpio_set_level(SDR5_DISPLAY_RST, 1);
    vTaskDelay(pdMS_TO_TICKS(120)); /* let the panel leave reset before SWRESET */

    spi_bus_config_t bus = {
        .mosi_io_num = SDR5_SPI_MOSI,
        .miso_io_num = -1, /* the display is write-only */
        .sclk_io_num = SDR5_SPI_SCK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = LCD_WIDTH * LCD_STRIP_ROWS * 2,
    };
    ESP_ERROR_CHECK(spi_bus_initialize(SPI2_HOST, &bus, SPI_DMA_CH_AUTO));
    spi_device_interface_config_t dev = {
        .clock_speed_hz = 62500 * 1000,  /* ST7789V rated max is 62.5 MHz */
        .mode = 3,
        .spics_io_num = SDR5_DISPLAY_CS,
        .queue_size = 1,
        .flags = SPI_DEVICE_NO_DUMMY,
    };
    ESP_ERROR_CHECK(spi_bus_add_device(SPI2_HOST, &dev, &lcd));

    strip = heap_caps_malloc(LCD_WIDTH * LCD_STRIP_ROWS * 2, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    assert(strip);
    hw_ready = true;
}

void lcd_init_params(uint8_t madctl, int ox, int oy) {
    off_x = ox;
    off_y = oy;
    lcd_hardware_init();
    /* Reset is a hardware line on this board (unlike the reference panel,
     * which was held in reset by firmware). Pulse it low once. */
    gpio_set_level(SDR5_DISPLAY_RST, 0);
    gpio_set_level(SDR5_DISPLAY_CS, 1);
    vTaskDelay(pdMS_TO_TICKS(20));
    gpio_set_level(SDR5_DISPLAY_RST, 1);
    vTaskDelay(pdMS_TO_TICKS(120)); /* let the panel leave reset before SWRESET */

    lcd_cmd(0x01, NULL, 0); /* SWRESET */
    vTaskDelay(pdMS_TO_TICKS(150));
    lcd_cmd(0x11, NULL, 0); /* SLPOUT */
    vTaskDelay(pdMS_TO_TICKS(120));
    lcd_cmd(0x3a, (const uint8_t[]){0x55}, 1); /* COLMOD: 16 bpp */
    lcd_cmd(0xb2, (const uint8_t[]){0x0c, 0x0c, 0x00, 0x33, 0x33}, 5);
    lcd_cmd(0xb7, (const uint8_t[]){0x35}, 1);
    lcd_cmd(0xbb, (const uint8_t[]){0x19}, 1);
    lcd_cmd(0xc0, (const uint8_t[]){0x2c}, 1);
    lcd_cmd(0xc2, (const uint8_t[]){0x01}, 1);
    lcd_cmd(0xc3, (const uint8_t[]){0x12}, 1);
    lcd_cmd(0xc4, (const uint8_t[]){0x20}, 1);
    lcd_cmd(0xc6, (const uint8_t[]){0x0f}, 1);
    lcd_cmd(0xd0, (const uint8_t[]){0xa4, 0xa1}, 2);
    lcd_cmd(0xe0, (const uint8_t[]){0xf0, 0x09, 0x13, 0x12, 0x12, 0x2b, 0x3c, 0x44, 0x4b, 0x1b, 0x18, 0x17, 0x1d, 0x21},
            14);
    lcd_cmd(0xe1, (const uint8_t[]){0xf0, 0x09, 0x13, 0x0c, 0x0d, 0x27, 0x3b, 0x44, 0x4d, 0x0b, 0x17, 0x17, 0x1d, 0x21},
            14);
    lcd_cmd(0x36, (const uint8_t[]){madctl}, 1);
    lcd_cmd(0x21, NULL, 0); /* INVON: IPS panel */
    lcd_cmd(0x13, NULL, 0); /* NORON */
    vTaskDelay(pdMS_TO_TICKS(10));
    lcd_fill(0);
    lcd_cmd(0x29, NULL, 0); /* DISPON */
    ESP_LOGI(TAG, "LCD madctl 0x%02x offset %d,%d", madctl, ox, oy);
}

void lcd_init(void) {
    lcd_init_params(LCD_MADCTL, LCD_X_OFFSET, LCD_Y_OFFSET);
}

void lcd_set_geometry(int width, int height) {
    scr_w = width;
    scr_h = height;
}

void lcd_draw_rows(int y0, int rows, lcd_row_renderer_t render, void *ctx) {
    while (rows > 0) {
        int n = rows < LCD_STRIP_ROWS ? rows : LCD_STRIP_ROWS;
        for (int r = 0; r < n; r++) render(y0 + r, strip + r * scr_w, ctx);
        lcd_window(0, y0, scr_w - 1, y0 + n - 1);
        lcd_send(true, strip, (size_t)n * scr_w * 2);
        y0 += n;
        rows -= n;
    }
}

static void fill_row(int y, uint16_t *row, void *ctx) {
    (void)y;
    uint16_t c = *(const uint16_t *)ctx;
    for (int x = 0; x < scr_w; x++) row[x] = c;
}

void lcd_fill(uint16_t color) {
    lcd_draw_rows(0, scr_h, fill_row, &color);
}

void lcd_backlight_init(void) {
    /* Release the deep-sleep hold before restoring the LEDC output. */
    ESP_ERROR_CHECK(gpio_hold_dis(SDR5_BL));
    ledc_timer_config_t t = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LEDC_TIMER_8_BIT,
        .timer_num = LEDC_TIMER_0,
        .freq_hz = 1000,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&t));
    ledc_channel_config_t c = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = LEDC_CHANNEL_0,
        .timer_sel = LEDC_TIMER_0,
        .duty = 0,
        .gpio_num = SDR5_BL,
    };
    ESP_ERROR_CHECK(ledc_channel_config(&c));
}

void lcd_backlight_set(uint8_t duty) {
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
}

/* Power the display down for deep sleep: backlight off, then put the ST7789
 * into Sleep-In so its standby current drops to microamps (GRAM is retained,
 * but we re-init on the next boot anyway). */
void lcd_sleep(void) {
    lcd_backlight_set(0);
    /* Duty zero alone leaves the LEDC signal output enabled. Stop it at an
     * idle-low level, then explicitly drive and hold the pad low so deep
     * sleep cannot leave the backlight powered through the GPIO matrix. */
    ESP_ERROR_CHECK(ledc_stop(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, 0));
    ESP_ERROR_CHECK(gpio_set_direction(SDR5_BL, GPIO_MODE_OUTPUT));
    ESP_ERROR_CHECK(gpio_set_level(SDR5_BL, 0));
    ESP_ERROR_CHECK(gpio_set_pull_mode(SDR5_BL, GPIO_FLOATING));
    ESP_ERROR_CHECK(gpio_hold_en(SDR5_BL));
    lcd_cmd(0x28, NULL, 0); /* DISPOFF */
    lcd_cmd(0x10, NULL, 0); /* SLEEPIN */
}
