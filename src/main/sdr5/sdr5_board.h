#pragma once
/* sdr5 hardware map: Seeed Studio XIAO ESP32-C5 + ST7789V 2.4" 240x320
 * (8-pin) + EC11 rotary encoder with push button.
 *
 * XIAO-C5 edge pins (see the wiring table in README.md):
 *   D0=GPIO1  D1=GPIO0  D2=GPIO25  D3=GPIO7  D4=GPIO23
 *   D5=GPIO24 D6=GPIO11 D7=GPIO12  D8=GPIO8  D9=GPIO9  D10=GPIO10
 *
 * D1 (GPIO0) is a boot-strap pin and is left unused. D6/D7 are the UART0
 * pins; the app streams over native USB instead, so they are free for the
 * encoder.
 */

/* Backlight: anode to this GPIO, cathode to GND (through 1k if needed). */
#define SDR5_BL          10 /* D10 */
/* Battery sense: the cell is divided 2:1 (100k/100k) to GPIO6 (ADC1 ch5).
 * That sense node is gated by a TPS22916 load switch whose EN is GPIO26:
 * drive EN HIGH to connect the divider, then read GPIO6 = Vbatt / 2. */
#define SDR5_BATT_SENSE    6  /* ADC1 ch5, sense voltage = Vbatt / 2 */
#define SDR5_BATT_SENSE_EN 26 /* TPS22916 EN - drive HIGH to enable the sense path */
/* EC11: A/B quadrature + SW push button. VCC to 3V3, GND to GND. */
#define SDR5_ENC_A       11 /* D6  */
#define SDR5_ENC_B       12 /* D7  */
#define SDR5_ENC_SW      0  /* D1  - RTC GPIO: can wake from deep sleep */
/* Passive buzzer: one lead to GND, other through a 100 R current-limit to this
 * GPIO (LEDC PWM tone). D0. */
#define SDR5_BUZZER      1  /* D0  - free pin; drive with LEDC PWM (TIMER_1) */
/* Display SPI (write-only). */
#define SDR5_SPI_SCK     23 /* D4  */
#define SDR5_SPI_MOSI    7  /* D3  */
#define SDR5_DISPLAY_DC  8  /* D8  */
#define SDR5_DISPLAY_CS  24 /* D5  */
#define SDR5_DISPLAY_RST 9  /* D9  */

/* ST7789 2.4", landscape 320x240. Verified on the actual panel: MADCTL
 * 0xA0, no frame-buffer offsets (2026-11-24). */
#define LCD_WIDTH    320
#define LCD_HEIGHT   240
#define LCD_MADCTL   0xA0
#define LCD_X_OFFSET 0
#define LCD_Y_OFFSET 0
