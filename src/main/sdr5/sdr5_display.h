#pragma once
#include <stdint.h>
#include <stdbool.h>
#include "sdr5_board.h"

/* Rows per strip handed to the renderer; the screen is pushed strip by strip. */
#define LCD_STRIP_ROWS 24

/* Pixels are RGB565 already byte-swapped for the wire (see lcd_rgb). */
static inline uint16_t lcd_rgb(uint8_t r, uint8_t g, uint8_t b) {
    uint16_t c = (uint16_t)(((r & 0xf8) << 8) | ((g & 0xfc) << 3) | (b >> 3));
    return (uint16_t)((c >> 8) | (c << 8));
}

/* Init with explicit panel parameters (used by the geometry self-test). */
void lcd_init_params(uint8_t madctl, int offset_x, int offset_y);
void lcd_init(void);

/* Active render area (the self-test tries different panel sizes). */
void lcd_set_geometry(int width, int height);
typedef void (*lcd_row_renderer_t)(int y, uint16_t *row, void *ctx);
void lcd_draw_rows(int y0, int rows, lcd_row_renderer_t render, void *ctx);
void lcd_fill(uint16_t color);

/* Backlight PWM (0 = off, 255 = full). */
void lcd_backlight_init(void);
void lcd_backlight_set(uint8_t duty);

/* Turn the panel + backlight off (before deep sleep). */
void lcd_sleep(void);
