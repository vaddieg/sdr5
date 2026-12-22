#pragma once
/* sdr5 hardware map. Two boards, one codebase (Kconfig: SDR5_BOARD_XIAO /
 * SDR5_BOARD_MINI, default XIAO):
 *
 *   Board A - Seeed Studio XIAO ESP32-C5 + ST7789V 2.4" 240x320 (8-pin),
 *             8 MB flash + 8 MB PSRAM, battery divider behind a TPS22916.
 *   Board B - Mini ESP32-C5 devboard + ST7789V 1.69" 280x240, 4 MB flash,
 *             no PSRAM, bare 2:1 battery divider (no load switch).
 *
 * XIAO-C5 edge pins (see the wiring table in README.md):
 *   D0=GPIO1  D1=GPIO0  D2=GPIO25  D3=GPIO7  D4=GPIO23
 *   D5=GPIO24 D6=GPIO11 D7=GPIO12  D8=GPIO8  D9=GPIO9  D10=GPIO10
 *
 * D1 (GPIO0) is encoder SW/RTC wake; D6/D7 are encoder A/B. Native USB
 * carries the stream, so UART0 is not needed for that purpose.
 *
 * Mini-ESP32-C5 header pins (see docs/c5mini.png): IO0-IO10 and IO15;
 * IO11/IO12 are not broken out. IO7 and IO25-28 are strapping pins: IO7 is
 * used only for the validated encoder-B input; the others stay unused by
 * firmware. IO13/IO14 are USB; IO23 is the user LED.
 */

#ifdef CONFIG_SDR5_BOARD_MINI
/* ---------- Board B: Mini ESP32-C5 ---------- */

/* Backlight: anode to this GPIO, cathode to GND (through 1k if needed). */
#define SDR5_BL          15 /* IO15 */
/* Battery sense: the cell is divided 2:1 (2x100k) to GPIO6 (ADC1 ch5) -
 * same pin/channel as Board A. (IO2/ADC1 ch1 read unstable, radio-dependent
 * garbage, so it was abandoned.) No load switch: always connected. */
#define SDR5_BATT_SENSE    6  /* ADC1 ch5, sense voltage = Vbatt / 2 */
#define SDR5_BATT_SENSE_EN (-1) /* no TPS22916 - sense path is hardwired */
#define SDR5_BATT_ADC_CHAN 5
/* EC11: A/B quadrature + SW push button. VCC to 3V3, GND to GND. */
#define SDR5_ENC_A       5  /* IO5 */
#define SDR5_ENC_B       7  /* IO7 - validated input; IO6 measured stuck low */
#define SDR5_ENC_SW      0  /* IO0 - RTC GPIO: can wake from deep sleep */
/* Passive buzzer: one lead to GND, other through a 100 R current-limit to
 * this GPIO (LEDC PWM tone). IO1. */
#define SDR5_BUZZER      1  /* IO1 - free pin; drive with LEDC PWM (TIMER_1) */
/* Display SPI (write-only). */
#define SDR5_SPI_SCK     4  /* IO4 */
#define SDR5_SPI_MOSI    3  /* IO3 */
#define SDR5_DISPLAY_DC  8  /* IO8 */
#define SDR5_DISPLAY_CS  10 /* IO10 */
#define SDR5_DISPLAY_RST 9  /* IO9 */

/* ST7789V 1.69", landscape 280x240. The controller RAM is 240x320 but only
 * 280x240 of it is bonded (portrait rows 20..299). With MADCTL 0xA0 the
 * portrait row axis becomes the landscape x axis, so the 20-row offset is a
 * CASET (x) offset, not a RASET (y) offset. Verified on the panel 2026-12-10: */
#define LCD_WIDTH    280
#define LCD_HEIGHT   240
#define LCD_MADCTL   0xA0
#define LCD_X_OFFSET 20
#define LCD_Y_OFFSET 0

#else
/* ---------- Board A: XIAO ESP32-C5 (default) ---------- */

/* Backlight: anode to this GPIO, cathode to GND (through 1k if needed). */
#define SDR5_BL          10 /* D10 */
/* Battery sense: the cell is divided 2:1 (100k/100k) to GPIO6 (ADC1 ch5).
 * That sense node is gated by a TPS22916 load switch whose EN is GPIO26:
 * drive EN HIGH to connect the divider, then read GPIO6 = Vbatt / 2. */
#define SDR5_BATT_SENSE    6  /* ADC1 ch5, sense voltage = Vbatt / 2 */
#define SDR5_BATT_SENSE_EN 26 /* TPS22916 EN - drive HIGH to enable the sense path */
#define SDR5_BATT_ADC_CHAN 5
/* EC11: A/B quadrature + SW push button. VCC to 3V3, GND to GND. */
#define SDR5_ENC_A       11 /* D6  */
#define SDR5_ENC_B       12 /* D7  */
#define SDR5_ENC_SW      0  /* D1  - RTC GPIO: can wake from deep sleep */
/* Passive buzzer: one lead to GND, other through a 100 R current-limit to
 * this GPIO (LEDC PWM tone). D0. */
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

#endif
