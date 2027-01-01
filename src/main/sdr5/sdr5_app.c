/* sdr5: pocket spectrum analyzer and waterfall for the XIAO-ESP32-C5.
 *
 * Each frame takes one ESP-SDR snapshot (16380 samples), averages
 * Hann-windowed FFTs over it (Welch), draws the spectrum line, pushes one
 * new row onto the waterfall and (when enabled) streams the frame to a
 * desktop app over USB. Controls: one rotary encoder + push button.
 *
 *   turn        tune +-1 MHz per detent
 *   press       open / activate menu
 *   press hold  close menu / pause (hold >= 0.8 s)
 *
 * Levels are uncalibrated dBFS: compare signals, don't measure them. The
 * spike at the centre of the span (DC offset / LO leakage) is notched out. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "dsps_fft2r.h"
#include "driver/usb_serial_jtag.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_sleep.h"
#include "esp_psram.h"
#include "driver/rtc_io.h"
#include "esp_private/esp_clk.h"
#include "esp_timer.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_heap_caps.h"

#include "sdr5_battery.h"
#include "sdr5_board.h"
#include "sdr5_buzzer.h"
#include "sdr5_control.h"
#include "sdr5_display.h"
#include "sdr5_encoder.h"
#include "sdr5_font.h"
#include "sdr5_rx.h"
#include "sdr5_scan.h"
#include "sdr5_cell.h"
#include "sdr5_stream.h"
#include "sdr5_iq.h"
#ifdef SDR5_ENABLE_TX
#include "sdr5_tx.h"
#include "sdr5_tx_iq.h"
#include "sdr5_tx_lte.h"
#endif
#include "sdr5_bands.h"

static const char *TAG = "sdr5";

/* FFT size. The mini board (no PSRAM, ~24 KB free internal RAM) cannot fit
 * the 1024-point DSP buffers next to the waterfall, so it uses 512. The bin
 * count is still far above the 280-column display, so resolution is unaffected
 * at the screen's native width; the 1024 board keeps the finer bins. */
#ifdef CONFIG_SDR5_BOARD_MINI
#define NFFT 512
#define NFFT_SWEEP 256 /* smaller FFT for sweep spans: faster, coarser bins */
#else
#define NFFT 1024
#define NFFT_SWEEP 512
#endif
#define W    LCD_WIDTH
#define H    LCD_HEIGHT

#define STATUS_H 20
#define SPEC_Y   20
#define SPEC_H   90
#define AXIS_Y   (SPEC_Y + SPEC_H)
#define AXIS_H   10
#define WF_Y     (AXIS_Y + AXIS_H)
#define WF_H     (H - WF_Y)
#define WF_STORED WF_H         /* stored history rows = full 120-row waterfall */

#define RANGE_DB      65.0f /* vertical span of the spectrum and the colour map */
#define WF_AVG        3     /* frames averaged into one waterfall row */
#define FLOOR_BELOW   10.0f /* noise floor sits this far above the bottom */
#define ABS_BOTTOM_DB -65.0f /* fixed-gain: absolute window bottom (top = 0 dBFS) */
#define SAMPLES       SDR_MAX_SAMPLES
/* Sweep-span tuning knobs (used by spectrum_from_samples and sweep_pass). */
#define SWEEP_STEP       40 /* MHz between step centers (= capture width) */
#define SWEEP_SETTLE_MS   2 /* LO/gain settle per step (the UI's 150 ms is too slow) */
#define SWEEP_SEGS       2  /* averaged FFT segments per capture: speed over noise */
#define TUNE_SETTLE_MS 150  /* retune after the frequency stops changing */
#define TUNE_EVERY_MS  400  /* ...or this often while turning */
#define HOLD_LONG_MS   500  /* press this long = "long press" */
#define GUARD_BASE_FRAMES 8   /* frames averaged into the per-bin baseline */
#define DET_MAX_WIN     32    /* max rolling window for the K-in-window count */

/* Spans are ordered ascending so the SPAN menu increases logically.
 * code = dump-engine sample rate, sr = that rate in MHz, span = the bandwidth
 * we actually display (<= sr). The 5 MHz option samples at 10 MS/s and shows
 * the central 5 MHz, since the C5 dump engine has no 5 MS/s rate. */
static const struct {
    unsigned code, sr, span;
} rates[] = {
    {SDR_RATE_10M, 10, 5},
    {SDR_RATE_10M, 10, 10},
    {SDR_RATE_20M, 20, 20},
    {SDR_RATE_40M, 40, 40},
    {SDR_RATE_80M, 80, 80},
    /* Sweep spans: wider than one instantaneous capture. Each frame stitches a
     * short step-tune pass of 40 MHz captures tiled with NO overlap (the 40 MHz
     * rate is flat edge-to-edge; the 80 MHz rate's band edges roll off and would
     * seam the stitch). `span > sr` marks them; spans are multiples of the step. */
    {SDR_RATE_40M, 40, 240},
    {SDR_RATE_40M, 40, 480},
    {SDR_RATE_40M, 40, 960},
    {SDR_RATE_40M, 40, 1920},
}; /* 1 MHz span removed: 1024-point FFT gives only 102 bins for 320 columns
    * (blocky duplication); a bigger FFT needed RAM the radio stack leaves free. */
#define RATE_COUNT (sizeof(rates) / sizeof(rates[0]))

static const unsigned gain_steps[] = {10, 20, 30, 40, 50, 60, 70, 80};

/* Cellular (LTE) downlink band centres to try, for the CELLULAR scan (Board A
 * only). A real cell sits at a specific EARFCN, so for the concept we probe a
 * representative centre per common band; the sync search finds the cell if the
 * broadcast falls within the captured window. MHz + short label. */
#ifndef CONFIG_SDR5_BOARD_MINI
/* Downlink centre frequencies (base-station transmit) per LTE band.
 * Only the windows at or above 2 GHz are probed. Everything below 2 GHz was
 * measured and is dead for us: with the antenna terminated the RX front end is
 * clean, and in the live sweeps the sub-2 GHz energy is one broadband external
 * emitter (1.45-2.18 GHz), not a cell - no PSS anywhere, and the one band we
 * could cross-check with a phone (B3, EARFCN 1600 -> 1845 MHz, PCI 210) showed
 * no downlink reaching the antenna either. Each candidate costs minutes of
 * on-device correlation, so dropping them makes the whole scan much faster. */
static const struct { unsigned mhz; const char *band; } cell_bands[] = {
    {2140, "B1 2100 DL"},
    {2655, "B7 2600 DL"},
    /* Removed after measurement (no downlink observed, and the TX test path
     * cannot key these bands either): {1960, "B2 1900 DL"},
     * {1842, "B3 1800 DL"}, {942, "B8 900 DL"}, {847, "B20 800 DL"},
     * {718, "B28 700 DL"}. */
};
#define CELL_BAND_COUNT (int)(sizeof(cell_bands) / sizeof(cell_bands[0]))
#endif
#define GAIN_STEPS (sizeof(gain_steps) / sizeof(gain_steps[0]))
#define DEFAULT_GAIN_IDX 5 /* 60: clear of the floor without clipping nearby Wi-Fi */

static const int ref_steps[] = {-30, -20, -10, -5, 0, 5, 10, 20, 30};
#define REF_STEPS (sizeof(ref_steps) / sizeof(ref_steps[0]))
#define DEFAULT_REF_IDX 4

static const int bright_steps[] = {0, 32, 64, 96, 128, 160, 192, 224, 255};
#define BRIGHT_STEPS (sizeof(bright_steps) / sizeof(bright_steps[0]))
#define DEFAULT_BRIGHT_IDX 5

/* Guard-mode detection patterns. A signal is a run of consecutive bins that
 * rise above the per-bin baseline (real signals are wide; a single-bin spur
 * is not). Each preset picks a pattern; the DETECT menu overrides it live. */
typedef struct {
    float margin_db;  /* dB a bin must sit above its own baseline */
    int   min_bins;   /* min consecutive bins above margin (width) */
    int   need;       /* signal-frames required ... */
    int   window;     /* ...counted over this many recent frames */
} det_profile_t;

enum { DET_WIDE, DET_NARROW, DET_INTERMITTENT, DET_HUNT, DET_RADAR, DET_COUNT };
static const det_profile_t det_profiles[DET_COUNT] = {
    [DET_WIDE]         = { 4.0f, 4, 8,  8  }, /* Wi-Fi, LTE/5G, DAB */
    [DET_NARROW]       = { 6.0f, 1, 8,  8  }, /* CW, narrow carrier, beacon */
    [DET_INTERMITTENT] = { 4.0f, 4, 5, 20  }, /* pulsed, duty-cycled, bursts */
    [DET_HUNT]         = { 4.0f, 3, 3, 15  }, /* sensitive: any >=1 MHz signal, no FP on noise */
    [DET_RADAR]        = { 20.0f, 4, 3, 15  }, /* DFS radar: tall narrow burst, high margin */
};
static const char *const det_names[DET_COUNT] = {
    "WIDE", "NARROW", "INTERMITTENT", "HUNT", "RADAR"
};

typedef struct {
    unsigned mhz;
    int rate_idx;     /* span index into rates[] */
    const char *name; /* <= 11 characters */
    const char *note; /* <= 15 characters */
    int det;          /* detection pattern (0 = WIDE; omitted -> WIDE) */
} preset_t;
/* The first entry is where the app starts. The C5 PLL locks best near
 * 2.4 GHz and 5 GHz; cellular bands work where the radio allows. */
static const preset_t presets[] = {
    /* 2.4 GHz: the whole-band HUNT preset already spans ch 1-13; ch 6 (2437)
     * is the most common single channel. */
    {2442, 4, "ISM 2.4 GHZ", "WHOLE BAND", DET_HUNT},
    {2437, 3, "WIFI CH 6", "2.4 MID", DET_WIDE},
    /* 5 GHz: one representative per distinct sub-band, incl. the DFS bands
     * (ch 52 UNII-2e, ch 100 UNII-2) and UNII-3. 40 MHz span covers the
     * channel and its neighbours. */
    {5180, 3, "WIFI 36", "UNII-1", DET_WIDE},
    {5260, 3, "WIFI 52", "UNII-2E DFS", DET_RADAR},
    {5500, 3, "WIFI 100", "UNII-2 DFS", DET_RADAR},
    {5745, 3, "WIFI 149", "UNII-3", DET_WIDE},
    {5805, 3, "WIFI 161", "UNII-3 HI", DET_WIDE},
    {6455, 4, "WIFI 6E 101", "6 GHZ PSC", DET_WIDE},
    {2402, 1, "BLE ADV 37", "ADVERTISING", DET_INTERMITTENT},
    {2426, 1, "BLE ADV 38", "ADVERTISING", DET_INTERMITTENT},
    {2480, 1, "BLE ADV 39", "ADVERTISING", DET_INTERMITTENT},
    {2425, 1, "ZIGBEE 15", "SMART HOME", DET_NARROW},
    {2450, 1, "ZIGBEE 20", "SMART HOME", DET_NARROW},
    {2475, 1, "ZIGBEE 25", "SMART HOME", DET_NARROW},
    {2332, 3, "SIRIUSXM", "SAT RADIO, US", DET_NARROW},
    {2492, 1, "GLOBALSTAR", "SAT PHONE DL", DET_NARROW},
    {2405, 1, "QO-100 UP", "HAM SAT", DET_NARROW},
    /* Sub-GHz presets are experimental; the grey indicator marks frequencies
     * outside the characterised RX windows instead of claiming they work. */
    {434, 2, "LORA 433", "EU 433 MHZ", DET_INTERMITTENT},
    {868, 2, "LORA 868", "EU 868 MHZ", DET_INTERMITTENT},
    {915, 3, "LORA 915", "US 902-928", DET_INTERMITTENT},
    /* Analog FPV video — the old low band (1285-1315 MHz), wide carrier. */
    {1300, 3, "FPV 1.3G", "ANALOG VIDEO", DET_WIDE},
    {1890, 3, "DECT", "CORDLESS, EU", DET_INTERMITTENT},
    {1960, 4, "PCS 1900", "US TOWERS", DET_WIDE},
    {2140, 4, "LTE B1", "2100 DL", DET_WIDE},
    {2655, 4, "LTE B7", "2600 DL", DET_WIDE},
    {5787, 4, "ISM 5.8 GHZ", "UNII-3", DET_WIDE},
    {3700, 4, "5G N77", "3.5-3.8 GHZ", DET_WIDE},
    {3550, 4, "5G N78", "3.4-3.8 GHZ", DET_WIDE},
    {4640, 4, "LTE B42", "4.5-4.7 GHZ", DET_WIDE},
};
#define PRESET_COUNT (int)(sizeof(presets) / sizeof(presets[0]))

/* User presets: save the current signal-chain settings into a slot. Two
 * reserved fields keep the on-flash (NVS) layout stable for future fields. */
#define USER_SLOTS 8
typedef struct {
    unsigned mhz;      /* tuned frequency */
    int rate_idx;      /* span */
    int bw_idx;        /* bandwidth */
    int lpf_idx;       /* LPF */
    bool dc_notch;     /* DC/LO-leak notch */
    bool agc;          /* gain mode */
    unsigned gain_idx; /* gain step (or MAX sentinel) */
    bool used;         /* slot populated */
    uint32_t reserved[2]; /* reserved for future fields (NVS layout) */
} user_preset_t;

/* sdr_bandwidth() choices: 0 = widest, then narrower MHz, -1 = PHY auto. */
static const int bw_values[] = {0, 48, 40, 30, 20, 12, -1};
#define BW_COUNT (int)(sizeof(bw_values) / sizeof(bw_values[0]))
/* sdr_lpf() choices: -1 = auto, then the discrete C5 PHY filter codes. */
static const int lpf_values[] = {-1, 0, 4, 8, 12};
#define LPF_COUNT (int)(sizeof(lpf_values) / sizeof(lpf_values[0]))

typedef enum {
    ITEM_PRESETS,
    ITEM_SPAN,
    ITEM_GAIN, /* keep gain next to span in the menu */
    ITEM_WF,     /* waterfall: FINE (16 seg/3) FAST (8/2) TURBO (8 seg/1-frame rows) */
    ITEM_BW,
    ITEM_LPF,
    ITEM_DC,
    ITEM_PEAK,
    ITEM_REF,
    ITEM_GUARD, /* guard the current freq+span for a steady signal */
    ITEM_DETECT, /* which detection pattern guard mode uses */
    ITEM_SCAN, /* Wi-Fi SSID scan: list nearby networks on the spectrum */
    ITEM_CELL, /* cellular (LTE) cell scan + decode (Board A only) */
#ifdef SDR5_ENABLE_TX
    ITEM_TX,   /* CW test carrier (TX path, both boards) */
    ITEM_TXIQ, /* paced I/Q comb and LTE sync burst */
    ITEM_TXLTE,
#endif
    ITEM_BRIGHT,
    ITEM_SOUND,  /* buzzer on/off (encoder tick + detection chirp) */
    ITEM_USER, /* user preset slots (recall) - less frequent, at the bottom */
    ITEM_SAVE, /* save current settings to a slot */
    ITEM_SLEEP, /* deep-sleep power off; wake on button press (fresh boot) */
    ITEM_COUNT
} menu_item_t;

typedef struct {
    int16_t x, y;
    uint8_t scale;
    uint16_t color;
    char s[40];
} text_t;

typedef struct {
    /* radio */
    unsigned tuned_mhz, target_mhz;
    int rate_idx;
    int bw_idx, lpf_idx; /* into bw_values[] / lpf_values[] */
    bool dc_notch;       /* notch the DC/LO-leakage spike in the app DSP */
    bool agc;
    unsigned gain_idx;
    int64_t last_freq_change_ms, last_tune_ms;
    /* pending host-driven capture (ACQUIRE): set by apply_host_cmd, run by the main loop */
    bool pending_capture;
    unsigned pending_n;         /* number of spectrum frames to capture + stream */
    unsigned pending_freq;      /* centre MHz */
    unsigned pending_span_idx;  /* index into rates[] */
    unsigned pending_gain;      /* 0..80 or 255=AGC */
    /* Wi-Fi SSID scan (menu WI-FI SCAN / host SCAN): radio handed to the
     * Wi-Fi driver, then restored to the burst RX path when the scan lands. */
    bool scan_active;          /* a scan was started; waiting for it to land */
    bool scan_have;            /* a completed scan's results should be drawn */
    bool scan_host;            /* the scan was host-driven -> reply over USB */
    /* Cellular (LTE) scan + decode (Board A only). Slow, UI frozen while running. */
    bool cell_active;
    int  cell_step;
    unsigned cell_freq;
    unsigned cell_gain;
    int  cell_done;
    sdr5_cell_result_t cell_found[16];
    int  cell_nfound;
    /* TX fields are inert in non-TX builds; tx_active() is false there. */
    bool tx_cw;
    bool tx_iq;
    uint32_t *iq_tab;
    unsigned iq_n;
    /* view */
    int ref_idx;
    int bright_idx;
    bool peak_hold, paused;
    bool usb_mode;               /* USB mode: DSP stopped, listening for host commands */
    /* Guard mode: watch the current freq+span for a steady signal. */
    bool guard_mode;
    bool guard_detected;         /* latched: a signal was found */
    int detect;                  /* effective detection pattern (DET_*) */
    bool sound_on;               /* buzzer enabled (menu SOUND on/off) */
    int wf_mode;                 /* 0=FINE (16 seg, avg 3) 1=FAST (8, avg 2) 2=TURBO (8, avg 1) */
    bool guard_ring[DET_MAX_WIN]; /* ring of recent signal-frame results */
    int guard_ring_pos;          /* next write index in guard_ring */
    int guard_ring_n;            /* how many results are in the ring */
    float guard_base[W];         /* per-bin baseline spectrum (dB), averaged at start */
    int guard_base_n;            /* how many frames folded into guard_base so far */
    /* Tune acceleration: 10x while scrolling continuously (>=8 s, gaps < 4 s). */
    uint32_t rot_last_ms;        /* now_ms() of the last encoder detent */
    int      rot_fast;           /* recent fast (close) detents in a row */
    int      tune_speed;         /* 1 or 10 (MHz per detent multiplier) */
    uint32_t buz_last_ms;        /* now_ms() of the last detection chirp */
    bool redraw_full;             /* force a full-screen redraw next frame */
    int preset_idx;
    bool menu_open, menu_presets; /* presets = preset list overlay */
    int64_t menu_last_activity;  /* now_ms() of the last menu interaction */
    bool menu_user;              /* user-preset slot overlay (recall or save) */
    bool user_save;              /* user overlay in save mode (else recall) */
    user_preset_t up[USER_SLOTS];
    int menu_sel, menu_top;
    float floor_db, bottom_db, top_db;
    float col_db[W], cap_db[W], peak_db[W]; /* cap_db = one capture's columns */
    int16_t fill_h[W], line_lo[W], line_hi[W], peak_px[W];
    /* Waterfall: up to WF_H rows of W absolute levels, ring buffer. A level
     * code c is c/2 - 128 dBFS, so colours follow REF for the whole history.
     * wf_rows = rows actually allocated (halved if internal RAM is tight). */
    uint8_t *wf;
    unsigned wf_rows;
    int wf_head;
    float wf_acc[W];
    int wf_nacc;
    uint16_t wf_lut[256];
    float snap_gain;
    bool grid_row[SPEC_H];
    uint8_t marker[W]; /* 1 minor (Wi-Fi channel), 2 major (1/6/11), 3 centre */
    uint8_t tick[W];   /* axis ticks: 1 minor, 2 labelled */
    uint16_t palette[256];
    /* stats */
    float fps;
    uint32_t capture_us;
    unsigned capture_errors;
    uint32_t t_capture_us, t_dsp_us, t_draw_us; /* frame-phase timings (profiling) */
    /* battery: sampled ~once a minute (sense path only enabled while reading) */
    int batt_mv;          /* last cell voltage in mV (0 = unknown) */
    int batt_pct;         /* 0..100, or -1 unknown */
    int64_t batt_last_ms; /* now_ms() of last sample */
    char msg[40];
    int64_t msg_until_ms;
    text_t text[56];
    int ntext;
} app_t;

static app_t *app;
#ifdef SDR5_ENABLE_TX
static bool tx_active(void) { return app->tx_cw || app->tx_iq; }
#else
#define tx_active() false
#endif
static int32_t *iq16;    /* FFT work buffer, 2*NFFT int32 */
static int16_t *win16;   /* Q15 Hann window */
static int16_t *win16_s; /* NFFT_SWEEP Hann window (sweep) */
static int64_t *power64; /* Welch power accumulator */

static int64_t now_ms(void) {
    return esp_timer_get_time() / 1000;
}

/* ---------- text ---------- */

static void text_add(int x, int y, int scale, uint16_t color, const char *s) {
    if (app->ntext >= (int)(sizeof(app->text) / sizeof(app->text[0]))) return;
    text_t *t = &app->text[app->ntext++];
    t->x = x;
    t->y = y;
    t->scale = scale;
    t->color = color;
    snprintf(t->s, sizeof(t->s), "%.*s", (int)sizeof(t->s) - 1, s);
}

static int text_width(const char *s, int scale) {
    return (int)strlen(s) * FONT_ADVANCE * scale - scale;
}

/* Logical left margin for status text. The Mini's rounded corner needs an
 * extra inset; the panel's CASET offset is applied separately by lcd_window(). */
#ifdef CONFIG_SDR5_BOARD_MINI
#define TEXT_X0 19
#else
#define TEXT_X0 4
#endif

/* Status-bar battery icon (defined after the colour table). */
static void draw_batt_icon_row(int y, uint16_t *row);

static void text_render_row(int y, uint16_t *row) {
    for (int i = 0; i < app->ntext; i++) {
        const text_t *t = &app->text[i];
        int gy = (y - t->y);
        if (gy < 0 || gy >= FONT_H * t->scale) continue;
        gy /= t->scale;
        int x = t->x;
        for (const char *p = t->s; *p; p++, x += FONT_ADVANCE * t->scale) {
            const char *g = font_glyph(*p);
            if (!g) continue;
            for (int c = 0; c < FONT_W; c++) {
                if (g[gy * FONT_W + c] != '#') continue;
                for (int s = 0; s < t->scale; s++) {
                    int px = x + c * t->scale + s;
                    if (px >= 0 && px < W) row[px] = t->color;
                }
            }
        }
    }
    draw_batt_icon_row(y, row);
}

/* ---------- colours ---------- */

static uint16_t c_bg, c_status, c_grid, c_marker, c_major, c_centre, c_fill, c_line, c_peak, c_text, c_dim,
    c_warn, c_accent, c_chan, c_cellular, c_menu, c_menu_sel, c_batt_hi, c_batt_mid, c_batt_lo;

static void colours_init(void) {
    c_bg = lcd_rgb(0, 0, 0);
    c_status = lcd_rgb(16, 20, 32);
    c_grid = lcd_rgb(28, 36, 44);
    c_marker = lcd_rgb(40, 40, 70);
    c_major = lcd_rgb(70, 70, 130);
    c_centre = lcd_rgb(90, 50, 50);
    c_fill = lcd_rgb(0, 70, 50);
    c_line = lcd_rgb(90, 255, 140);
    c_peak = lcd_rgb(255, 190, 0);
    c_text = lcd_rgb(230, 230, 230);
    c_dim = lcd_rgb(130, 140, 150);
    c_warn = lcd_rgb(255, 90, 60);
    c_accent = lcd_rgb(120, 200, 255);
    c_chan = lcd_rgb(140, 140, 220);
    c_cellular = lcd_rgb(80, 160, 255);
    c_menu = lcd_rgb(12, 16, 26);
    c_menu_sel = lcd_rgb(30, 60, 110);
    c_batt_hi = lcd_rgb(70, 205, 95);   /* >50 %  */
    c_batt_mid = lcd_rgb(235, 205, 45); /* 20-50 % */
    c_batt_lo = lcd_rgb(228, 72, 62);   /* <20 %   */
}

/* Battery icon in the status bar: a small cell with a fill proportional to
 * state of charge, colour-coded by level. Drawn per row like the text. */
/* Battery icon in the top-right corner of the status bar; FPS sits under it.
 * The mini's rounded corner eats the right edge, so sit 20 px in there. */
#ifdef CONFIG_SDR5_BOARD_MINI
#define BAT_X0 (W - BAT_W - BAT_NUB - 8 - 20)
#else
#define BAT_X0 (W - BAT_W - BAT_NUB - 8)
#endif
#define BAT_Y0 2
#define BAT_W  16
#define BAT_H  6
#define BAT_NUB 2
static void draw_batt_icon_row(int y, uint16_t *row) {
    int y0 = BAT_Y0, h = BAT_H, w = BAT_W, x0 = BAT_X0;
    if (y < y0 || y >= y0 + h) return;
    int ry = y - y0;
    bool unknown = app->batt_pct < 0 && app->batt_mv <= 0;
    uint16_t fill;
    if (unknown) fill = c_dim;
    else if (app->batt_pct < 20) fill = c_batt_lo;
    else if (app->batt_pct < 50) fill = c_batt_mid;
    else fill = c_batt_hi;
    /* body outline */
    if (ry == 0 || ry == h - 1) {
        for (int x = x0; x < x0 + w && x < W; x++) row[x] = c_text;
    } else {
        if (x0 >= 0 && x0 < W) row[x0] = c_text;
        if (x0 + w - 1 >= 0 && x0 + w - 1 < W) row[x0 + w - 1] = c_text;
        /* terminal nub on the right */
        for (int nx = x0 + w; nx < x0 + w + BAT_NUB && nx < W; nx++) row[nx] = c_text;
        /* proportional fill inside */
        int inner = w - 2;
        int fw = (inner * (unknown ? 0 : app->batt_pct)) / 100;
        for (int x = x0 + 1; x < x0 + 1 + fw; x++)
            if (x >= 0 && x < W) row[x] = fill;
    }
}

static void build_palette(void) {
    /* black -> blue -> cyan -> green -> yellow -> red -> white */
    static const uint8_t stops[][3] = {{0, 0, 0},     {0, 0, 140},   {0, 150, 220}, {0, 220, 80},
                                       {250, 230, 0}, {255, 60, 0},  {255, 255, 255}};
    const int nstops = sizeof(stops) / sizeof(stops[0]);
    for (int i = 0; i < 256; i++) {
        float f = i / 255.0f * (nstops - 1);
        int k = (int)f;
        if (k >= nstops - 1) k = nstops - 2;
        float t = f - k;
        uint8_t r = stops[k][0] + (stops[k + 1][0] - stops[k][0]) * t;
        uint8_t g = stops[k][1] + (stops[k + 1][1] - stops[k][1]) * t;
        uint8_t b = stops[k][2] + (stops[k + 1][2] - stops[k][2]) * t;
        app->palette[i] = lcd_rgb(r, g, b);
    }
}

/* ---------- frequency layout ---------- */

static unsigned span_mhz(void) {
    return rates[app->rate_idx].span;
}

/* A sweep span is wider than the radio captures at once (span > sr). */
static bool rate_is_sweep(void) {
    return rates[app->rate_idx].span > rates[app->rate_idx].sr;
}

/* FFT size for the current rate: sweep spans use the smaller/faster FFT. */
static int cur_nfft(void) {
    return rate_is_sweep() ? NFFT_SWEEP : (int)NFFT;
}

/* "240M" / "1G" / "1.9G" */
static const char *span_str(unsigned span, char *b, size_t n) {
    if (span >= 1000 && span % 1000 == 0) snprintf(b, n, "%uG", span / 1000);
    else if (span >= 1000) snprintf(b, n, "%u.%uG", span / 1000, (span % 1000) / 100);
    else snprintf(b, n, "%uM", span);
    return b;
}

static int freq_to_x(float mhz) {
    float x = (mhz - (float)app->tuned_mhz) / span_mhz() * W + W / 2.0f;
    return x < 0 || x >= W ? -1 : (int)x;
}

/* First integer tick strictly above lo, using mathematical floor division even
 * when a wide sweep extends below 0 MHz. */
static int first_tick_after(float lo, unsigned step) {
    if (step == 0) return (int)floorf(lo) + 1;
    int s = (int)step;
    int v = (int)floorf(lo);
    int q = v / s;
    if (v < 0 && v % s != 0) q--;
    return (q + 1) * s;
}

/* 5 GHz Wi-Fi channel numbers; sdr5_channel_freq() supplies their centres. */
static const uint8_t WIFI5_CHANNELS[] = {
    36, 40, 44, 48, 52, 56, 60, 64,
    100, 104, 108, 112, 116, 120, 124, 128,
    132, 136, 140,
    149, 153, 157, 161, 165
};
#define WIFI5_COUNT (int)(sizeof(WIFI5_CHANNELS) / sizeof(WIFI5_CHANNELS[0]))

/* 6 GHz (Wi-Fi 6E) channel marks: primary channel centers (PSC, 80 MHz
 * apart) and intermediate channels. sdr5_channel6e_freq() gives the centers. */
static const uint8_t WIFI6E_PSC[] = {
    37, 53, 69, 85, 101, 117, 133, 149, 165, 181, 197, 213, 229
};
static const uint8_t WIFI6E_MID[] = {
    1, 45, 61, 77, 93, 109, 125, 141, 157, 173, 189, 205, 221, 233
};
#define WIFI6E_PSC_COUNT (int)(sizeof(WIFI6E_PSC) / sizeof(WIFI6E_PSC[0]))
#define WIFI6E_MID_COUNT (int)(sizeof(WIFI6E_MID) / sizeof(WIFI6E_MID[0]))

static void build_markers(void) {
    memset(app->marker, 0, sizeof(app->marker));
    memset(app->tick, 0, sizeof(app->tick));
    if (app->tuned_mhz < 3000) {
        /* Wi-Fi channel marks only make sense in the 2.4 GHz band. */
        for (int ch = 1; ch <= 13; ch++) {
            int x = freq_to_x(2407.0f + 5.0f * ch);
            if (x >= 0) app->marker[x] = (ch == 1 || ch == 6 || ch == 11 || ch == 13) ? 2 : 1;
        }
    } else if (app->tuned_mhz >= 5000 && app->tuned_mhz < 6000) {
        /* Preserve the existing major/minor marker policy. */
        for (int i = 0; i < WIFI5_COUNT; i++) {
            int ch = WIFI5_CHANNELS[i];
            int f = sdr5_channel_freq(ch);
            int x = freq_to_x((float)f);
            int major = (ch == 36 || ch == 40 || ch == 44 || ch == 48 ||
                         ch == 52 || ch == 100 || ch == 132 || ch == 149 ||
                         ch == 153 || ch == 157 || ch == 161);
            if (x >= 0) app->marker[x] = major ? 2 : 1;
        }
    } else if (app->tuned_mhz >= 5900) {
        /* 6 GHz PSC channels (major) plus intermediate channel marks. */
        for (int i = 0; i < WIFI6E_PSC_COUNT; i++) {
            int x = freq_to_x((float)sdr5_channel6e_freq(WIFI6E_PSC[i]));
            if (x >= 0) app->marker[x] = 2;
        }
        for (int i = 0; i < WIFI6E_MID_COUNT; i++) {
            int x = freq_to_x((float)sdr5_channel6e_freq(WIFI6E_MID[i]));
            if (x >= 0) app->marker[x] = 1;
        }
    }
    app->marker[W / 2] = 3;
    unsigned span = span_mhz();
    unsigned step = span / 4; /* 20, 10, 5 or 2.5 MHz between labels */
    if (step < 1) step = 1; /* keep step >= 1 (sub-4 MHz spans: no %0 / no spin) */
    unsigned minor = step / 2 ? step / 2 : 1;
    float lo = app->tuned_mhz - span / 2.0f;
    for (int f = first_tick_after(lo, minor); f < lo + span; f += (int)minor) {
        int x = freq_to_x((float)f);
        if (x >= 0) app->tick[x] = f % (int)step == 0 ? 2 : 1;
    }
}

/* ---------- DSP ----------
 *
 * The ESP32-C5 has no floating point unit: every float op is a soft-float
 * library call, so the reference float FFT ran ~7 ms each (16 = 280 ms/frame).
 * We therefore do the pipeline in int32 fixed point. Twiddles are Q15 and are
 * looked up directly (no recurrence, so no drift). The FFT is NOT normalized
 * per stage (a per-stage /2 costs ~1 bit of precision each = ~30 dB SFDR loss
 * and a spurious DC pedestal); instead values are bounded because 10-bit
 * input * N stays in int32, and only the twiddle products use int64. Power is
 * accumulated in int64. Only the final per-column dB conversion touches float.
 */

static int32_t *tw_re, *tw_im;   /* Q15 twiddle table, N/2+1 entries */
static int32_t *tw_re_s, *tw_im_s; /* NFFT_SWEEP twiddle table */

static bool dsp_init(void) {
    iq16 = heap_caps_aligned_alloc(16, NFFT * 2 * sizeof(int32_t), MALLOC_CAP_INTERNAL);
    win16 = heap_caps_malloc(NFFT * sizeof(int16_t), MALLOC_CAP_INTERNAL);
    power64 = heap_caps_malloc(NFFT * sizeof(int64_t), MALLOC_CAP_INTERNAL);
    tw_re = heap_caps_malloc((NFFT / 2 + 1) * sizeof(int32_t), MALLOC_CAP_INTERNAL);
    tw_im = heap_caps_malloc((NFFT / 2 + 1) * sizeof(int32_t), MALLOC_CAP_INTERNAL);
    win16_s = heap_caps_malloc(NFFT_SWEEP * sizeof(int16_t), MALLOC_CAP_INTERNAL);
    tw_re_s = heap_caps_malloc((NFFT_SWEEP / 2 + 1) * sizeof(int32_t), MALLOC_CAP_INTERNAL);
    tw_im_s = heap_caps_malloc((NFFT_SWEEP / 2 + 1) * sizeof(int32_t), MALLOC_CAP_INTERNAL);
    if (!iq16 || !win16 || !power64 || !tw_re || !tw_im || !win16_s || !tw_re_s || !tw_im_s)
        return false;
    for (int i = 0; i <= NFFT / 2; i++) {
        double a = -2.0 * M_PI * i / NFFT;
        tw_re[i] = (int32_t)llrint(cos(a) * 32767.0);
        tw_im[i] = (int32_t)llrint(sin(a) * 32767.0);
    }
    for (int i = 0; i < NFFT; i++)
        win16[i] = (int16_t)llrint((0.5 - 0.5 * cos(2.0 * M_PI * i / NFFT)) * 32767.0);
    for (int i = 0; i <= NFFT_SWEEP / 2; i++) {
        double a = -2.0 * M_PI * i / NFFT_SWEEP;
        tw_re_s[i] = (int32_t)llrint(cos(a) * 32767.0);
        tw_im_s[i] = (int32_t)llrint(sin(a) * 32767.0);
    }
    for (int i = 0; i < NFFT_SWEEP; i++)
        win16_s[i] = (int16_t)llrint((0.5 - 0.5 * cos(2.0 * M_PI * i / NFFT_SWEEP)) * 32767.0);
    return true;
}

/* Iterative radix-2 complex FFT, in-place. d = 2*N int32 (re,im interleaved).
 * Q15 twiddles looked up directly (tw[j*step]); result is the raw DFT (no 1/N).
 * int64 used only for the twiddle products to avoid overflow. */
static void fft32(int32_t *d, int N, const int32_t *re, const int32_t *im) {
    /* bit-reversal permutation */
    int bits = 0;
    for (int t = N; t > 1; t >>= 1) bits++;
    for (int i = 1, j = 0; i < N; i++) {
        int m = N;
        while (j & (m >>= 1)) j ^= m;
        j |= m;
        if (i < j) {
            int32_t tr = d[2 * i], ti = d[2 * i + 1];
            d[2 * i] = d[2 * j]; d[2 * i + 1] = d[2 * j + 1];
            d[2 * j] = tr; d[2 * j + 1] = ti;
        }
    }
    int step = N;
    for (int len = 2; len <= N; len <<= 1) {
        int half = len >> 1;
        /* N and len are powers of two: shifting avoids a hardware divide. */
        step >>= 1;
        for (int i = 0; i < N; i += len) {
            int a = i, b = i + half;
            int32_t ar = d[2 * a], ai = d[2 * a + 1];
            int32_t br = d[2 * b], bi = d[2 * b + 1];
            /* j=0 has twiddle 32767+0i.  Preserve the original multiply and
             * arithmetic-shift rounding without doing the multiplies.  The
             * windowed 10-bit input keeps these intermediate values bounded. */
            int32_t tr = br - ((br + 32767) >> 15);
            int32_t ti = bi - ((bi + 32767) >> 15);
            d[2 * a] = ar + tr;
            d[2 * a + 1] = ai + ti;
            d[2 * b] = ar - tr;
            d[2 * b + 1] = ai - ti;
            for (int j = 1; j < half; j++) {
                a = i + j;
                b = a + half;
                ar = d[2 * a]; ai = d[2 * a + 1];
                br = d[2 * b]; bi = d[2 * b + 1];
                int32_t wre = re[j * step], wim = im[j * step];
                /* Q15 twiddle; int64 product so full-scale 10-bit input can't
                 * overflow (max bin ~ N*512, product ~ 32767*that). */
                tr = (int32_t)(((int64_t)wre * br - (int64_t)wim * bi) >> 15);
                ti = (int32_t)(((int64_t)wre * bi + (int64_t)wim * br) >> 15);
                d[2 * a] = ar + tr;
                d[2 * a + 1] = ai + ti;
                d[2 * b] = ar - tr;
                d[2 * b + 1] = ai - ti;
            }
        }
    }
}

static inline int sext10(uint32_t v) {
    return (int)((v & 0x3ffu) ^ 0x200u) - 0x200;
}

static int cmp_float(const void *a, const void *b) {
    float x = *(const float *)a, y = *(const float *)b;
    return (x > y) - (x < y);
}

/* Welch-average the snapshot into power[] (natural FFT order, DC at 0). */
static void spectrum_from_samples(const uint32_t *s, unsigned n) {
    int nfft = cur_nfft();
    const int16_t *win = (nfft == NFFT) ? win16 : win16_s;
    const int32_t *tre = (nfft == NFFT) ? tw_re : tw_re_s;
    const int32_t *tim = (nfft == NFFT) ? tw_im : tw_im_s;
    int64_t si = 0, sq = 0;
    unsigned gsum = 0;
    for (unsigned j = 0; j < n; j++) {
        si += sext10(s[j]);
        sq += sext10(s[j] >> 10);
        gsum += (s[j] >> 20) & 0x7f;
    }
    app->snap_gain = gsum / (float)n;
    int32_t mi = (int32_t)(si / n);
    int32_t mq = (int32_t)(sq / n);
    memset(power64, 0, nfft * sizeof(int64_t));
    /* Waterfall speed modes: FINE 16 segments; FAST/TURBO 8 (half the capture).
     * TURBO differs from FAST only in row averaging (1 frame instead of 2). */
    unsigned segs = (n / nfft) >> (app->wf_mode == 0 ? 0 : 1);
    /* Sweep: a fixed small number of averaged segments (the capture is sized
     * to match), trading noise for speed. */
    if (rate_is_sweep()) {
        unsigned avail = n / nfft; /* segments this capture can supply */
        segs = SWEEP_SEGS < avail ? SWEEP_SEGS : avail;
    }
    for (unsigned g = 0; g < segs; g++) {
        const uint32_t *p = s + g * nfft;
        for (int k = 0; k < nfft; k++) {
            int32_t re = (sext10(p[k]) - mi) * win[k];
            int32_t im = (mq - (int32_t)sext10(p[k] >> 10)) * win[k];
            iq16[2 * k] = re >> 15;
            iq16[2 * k + 1] = im >> 15;
        }
        fft32(iq16, nfft, tre, tim);
        for (int k = 0; k < nfft; k++) {
            int64_t r = iq16[2 * k], ii = iq16[2 * k + 1];
            power64[k] += r * r + ii * ii;
        }
    }
    /* The residual DC/LO-leakage spike would dominate the scale: notch it (off
     * lets you see the raw DC spike at the centre). */
    if (app->dc_notch) {
        int64_t edge = (power64[3] + power64[nfft - 3]) / 2;
        power64[0] = power64[1] = power64[2] = power64[nfft - 1] = power64[nfft - 2] = edge;
    }

    /* dBFS: raw DFT, 10-bit full scale is 512, Hann coherent gain is N/2, so a
     * full-scale tone at a bin has power 512^2 * (N/2)^2 per segment. */
    double norm = (double)segs * 512.0 * 512.0 * (nfft / 2.0) * (nfft / 2.0);
    /* The FFT spans the sample rate (rates[].sr); show the central `span` MHz
     * of it. When span == sr this is the whole FFT, as before. */
    unsigned sr = rates[app->rate_idx].sr;
    unsigned span = rates[app->rate_idx].span;
    if (span > sr) span = sr;
    unsigned vis = (unsigned)((long)nfft * span / sr); /* visible FFT bins */
    int base = nfft / 2 - vis / 2;
    for (int c = 0; c < W; c++) {
        int b0 = base + c * vis / W, b1 = base + (c + 1) * vis / W;
        if (b1 <= b0) b1 = b0 + 1; /* at least one bin even when vis < W */
        int64_t m = 0;
        for (int b = b0; b < b1; b++) {
            int64_t v = power64[(b + nfft / 2) % nfft]; /* fftshift */
            if (v > m) m = v;
        }
        app->cap_db[c] = 10.0f * log10f((float)((double)m / norm + 1e-9));
    }
}

/* ---- Sweep spans (span > sample rate): stitch several captures ----------
 * Each display frame is a short step-tune pass: n = span/SWEEP_STEP captures
 * of 40 MHz, step centers SWEEP_STEP apart and tiled with NO overlap (the
 * 40 MHz rate is flat edge-to-edge; the 80 MHz rate's band edges roll off and
 * would seam the stitch). Max-hold into col_db by frequency. Runs at fixed
 * gain: per-step AGC would normalise the levels apart and show seams. */
static void stitch_capture(int cc, int center, unsigned span) {
    unsigned sr = rates[app->rate_idx].sr;
    float d0 = (float)center - span / 2.0f; /* display left edge, MHz */
    float cw = (float)span / W;             /* MHz per display column */
    float kw = (float)sr / W;               /* MHz per capture column */
    float c0 = (float)cc - sr / 2.0f;       /* capture left edge, MHz */
    for (int k = 0; k < W; k++) {
        int c = (int)(((c0 + (k + 0.5f) * kw) - d0) / cw);
        if (c >= 0 && c < W && app->cap_db[k] > app->col_db[c])
            app->col_db[c] = app->cap_db[k];
    }
}

static bool sweep_pass(void) {
    unsigned span = rates[app->rate_idx].span;
    unsigned sr = rates[app->rate_idx].sr;
    int half = (int)sr / 2;
    unsigned n = span / SWEEP_STEP;
    int lo = (int)app->tuned_mhz - (int)span / 2;
    for (int x = 0; x < W; x++) app->col_db[x] = -200.0f; /* fresh max-hold */
    uint32_t cap_sum = 0;
    bool ok = true;
    int64_t t0 = esp_timer_get_time();
    /* No calibration hold: every step tunes to a new center, and prepare_rx()
     * recalibrates the DC tables on each frequency change, so the floor stays
     * flat across the span. Affordable now that the band-1 calibration is a
     * single ~3 ms round (see sdr5_rx_dc_cal_band1 in rx_recalibration.c). */
    for (unsigned k = 0; k < n; k++) {
        int c = lo + half + (int)k * SWEEP_STEP;
        if (c < 400 + half) c = 400 + half;   /* keep whole captures in 400-7125 */
        if (c > 7125 - half) c = 7125 - half;
        if (!sdr_tune(c)) {
            ok = false;
            continue;
        }
        vTaskDelay(pdMS_TO_TICKS(SWEEP_SETTLE_MS));
        const uint32_t *s = NULL;
        uint32_t us = 0;
        /* Capture only what the FFT will use (SWEEP_SEGS segments), not the
         * full SAMPLES: shrinks the radio capture and the DC/gain sum loop. */
        unsigned ncap = SWEEP_SEGS * cur_nfft();
        int64_t tc0 = esp_timer_get_time();
        sdr_status_t st = sdr_capture(ncap, rates[app->rate_idx].code, &s, &us);
        if (st == SDR_OK && s) {
            cap_sum += (uint32_t)(esp_timer_get_time() - tc0);
            app->capture_us = us;
            spectrum_from_samples(s, ncap); /* -> cap_db */
            stitch_capture(c, (int)app->tuned_mhz, span);
        } else {
            ok = false;
        }
    }
    /* Profiling: cap = sdr_capture total; dsp = the rest (tune+settle+FFT+stitch). */
    app->t_capture_us = cap_sum;
    app->t_dsp_us = (uint32_t)((esp_timer_get_time() - t0) - cap_sum);
    return ok;
}

/* One display frame at the current rate: narrow spans capture once; sweep
 * spans stitch a whole pass. False if any required capture fails. */
static bool capture_frame(void) {
    if (rate_is_sweep()) {
        return sweep_pass();
    }
    const uint32_t *s = NULL;
    uint32_t us = 0;
    if (sdr_capture(SAMPLES, rates[app->rate_idx].code, &s, &us) != SDR_OK || !s)
        return false;
    app->capture_us = us;
    spectrum_from_samples(s, SAMPLES);
    memcpy(app->col_db, app->cap_db, sizeof(app->col_db));
    return true;
}


static void update_scale(void) {
    float sorted[W];
    /* Sweep spans leave uncovered edge columns at -200 (no capture reached
     * them); keep those out of the floor estimate. */
    int nv = 0;
    for (int x = 0; x < W; x++)
        if (app->col_db[x] > -150.0f) sorted[nv++] = app->col_db[x];
    if (nv == 0) { /* no real data at all: fall back to everything */
        memcpy(sorted, app->col_db, sizeof(sorted));
        nv = W;
    }
    qsort(sorted, nv, sizeof(float), cmp_float);
    float floor_now = sorted[nv / 4];
    if (app->floor_db < -500.0f) {
        app->floor_db = floor_now;      /* seed from the first frame */
    } else if (app->agc && fabsf(floor_now - app->floor_db) > 0.5f) {
        /* AGC: the level moves, so track the floor (deadband keeps it smooth).
         * Fixed gain: the noise floor is stable, so HOLD the scale. Chasing it
         * makes the dB labels and the waterfall colours drift on pure noise. */
        app->floor_db += 0.10f * (floor_now - app->floor_db);
    }
    if (app->agc)
        app->bottom_db = app->floor_db - FLOOR_BELOW + ref_steps[app->ref_idx];
    else
        app->bottom_db = ABS_BOTTOM_DB + ref_steps[app->ref_idx]; /* absolute dBFS */
    app->top_db = app->bottom_db + RANGE_DB;
    memset(app->grid_row, 0, sizeof(app->grid_row));
    for (float db = ceilf(app->bottom_db / 10.0f) * 10.0f; db < app->top_db; db += 10.0f) {
        int r = SPEC_H - 1 - (int)((db - app->bottom_db) / RANGE_DB * SPEC_H);
        if (r >= 0 && r < SPEC_H) app->grid_row[r] = true;
    }
}

static int db_to_px(float db) {
    int h = (int)((db - app->bottom_db) / RANGE_DB * SPEC_H);
    return h < 0 ? 0 : h > SPEC_H ? SPEC_H : h;
}

static bool update_traces(void) {
    for (int x = 0; x < W; x++) {
        if (app->peak_hold && app->col_db[x] > app->peak_db[x]) app->peak_db[x] = app->col_db[x];
        app->fill_h[x] = db_to_px(app->col_db[x]);
        app->peak_px[x] = app->peak_hold ? db_to_px(app->peak_db[x]) : -1;
    }
    for (int x = 0; x < W; x++) {
        int a = app->fill_h[x], b = x ? app->fill_h[x - 1] : a;
        app->line_lo[x] = (a < b ? a : b) - 1;
        app->line_hi[x] = a > b ? a : b;
    }
    /* One snapshot is only a fraction of a millisecond of air time, so a
     * single frame per row flickers with every packet. Average a few. */
    for (int x = 0; x < W; x++) app->wf_acc[x] += powf(10.0f, app->col_db[x] * 0.1f);
    static const int wf_avgs[3] = {WF_AVG, 2, 1}; /* rows per waterfall row */
    if (++app->wf_nacc < wf_avgs[app->wf_mode]) return false;
    app->wf_head = (app->wf_head + 1) % app->wf_rows;
    uint8_t *row = app->wf + app->wf_head * W;
    for (int x = 0; x < W; x++) {
        float db = 10.0f * log10f(app->wf_acc[x] / app->wf_nacc + 1e-13f);
        float c = (db + 128.0f) * 2.0f;
        row[x] = c < 1 ? 1 : c > 255 ? 255 : (uint8_t)c; /* 0 is reserved */
        app->wf_acc[x] = 0;
    }
    app->wf_nacc = 0;
    return true;
}

static void wf_clear(void) {
    memset(app->wf, 0, (size_t)app->wf_rows * W);
    memset(app->wf_acc, 0, sizeof(app->wf_acc));
    app->wf_nacc = 0;
    app->redraw_full = true;
}

/* ---------- menu geometry ---------- */

#define MENU_X0    16
#define MENU_X1    (W - 16)
#define MENU_Y0    (STATUS_H + 2)
#define MENU_LIST_Y (MENU_Y0 + 16)
#define MENU_LINE  11
#define MENU_LINES ((H - 4 - MENU_LIST_Y) / MENU_LINE)
#define MENU_Y1    (MENU_LIST_Y + MENU_LINES * MENU_LINE + 4)

static void build_wf_lut(void) {
    app->wf_lut[0] = c_bg;
    for (int c = 1; c < 256; c++) {
        float db = c * 0.5f - 128.0f;
        float f = (db - app->bottom_db) / RANGE_DB * 255.0f;
        app->wf_lut[c] = app->palette[f < 0 ? 0 : f > 255 ? 255 : (int)f];
    }
}

static void render_row(int y, uint16_t *row, void *ctx) {
    (void)ctx;
    if (y < STATUS_H) {
        uint16_t bg = y == STATUS_H - 1 ? c_grid : c_status;
        for (int x = 0; x < W; x++) row[x] = bg;
    } else if (y < AXIS_Y) {
        int r = y - SPEC_Y;
        int h = SPEC_H - r; /* pixel height above the bottom, 1..SPEC_H */
        bool grid = app->grid_row[r];
        for (int x = 0; x < W; x++) {
            uint16_t c = c_bg;
            uint8_t m = app->marker[x];
            if (m == 3 && (r & 2))
                c = c_centre;
            else if (m == 2)
                c = c_major;
            else if (m == 1 && (r & 1))
                c = c_marker;
            else if (grid)
                c = c_grid;
            if (h <= app->fill_h[x]) c = c_fill;
            if (h > app->line_lo[x] && h <= app->line_hi[x]) c = c_line;
            if (h == app->peak_px[x] || h == app->peak_px[x] + 1) c = c_peak;
            row[x] = c;
        }
    } else if (y < WF_Y) {
        int r = y - AXIS_Y;
        for (int x = 0; x < W; x++) {
            uint8_t t = app->tick[x];
            row[x] = (t == 2 && r < 3) || (t == 1 && r < 2) ? c_dim : c_bg;
        }
    } else {
        int r = y - WF_Y; /* 0 = newest */
        const uint8_t *src = app->wf + ((app->wf_head - r + app->wf_rows) % app->wf_rows) * W;
        for (int x = 0; x < W; x++) row[x] = app->wf_lut[src[x]];
    }
    if (app->menu_open && y >= MENU_Y0 && y < MENU_Y1) {
        uint16_t bg = c_menu;
        int line = (y - MENU_LIST_Y + 2) / MENU_LINE;
        if (y >= MENU_LIST_Y - 2 && line >= 0 && line < MENU_LINES && app->menu_top + line == app->menu_sel)
            bg = c_menu_sel;
        else if (y == MENU_Y0 || y == MENU_Y1 - 1)
            bg = c_grid;
        for (int x = MENU_X0; x < MENU_X1; x++) row[x] = bg;
        row[MENU_X0] = row[MENU_X1 - 1] = c_grid;
    }
    text_render_row(y, row);
}

static void menu_text(void) {
    char b[48];
    if (app->menu_user) {
        snprintf(b, sizeof(b), app->user_save ? "SAVE TO SLOT" : "USER SLOTS %d/%d", app->menu_sel + 1, USER_SLOTS);
        text_add(MENU_X0 + 6, MENU_Y0 + 4, 1, c_accent, b);
        text_add(MENU_X1 - 6 - text_width("TURN PICK  HOLD BACK", 1), MENU_Y0 + 4, 1, c_dim, "TURN PICK  HOLD BACK");
        for (int i = 0; i < MENU_LINES && app->menu_top + i < USER_SLOTS; i++) {
            int slot = app->menu_top + i;
            const user_preset_t *p = &app->up[slot];
            if (app->user_save)
                snprintf(b, sizeof(b), "SAVE %d%s", slot + 1, p->used ? " (OVERWRITE)" : "");
            else if (p->used)
                snprintf(b, sizeof(b), "%d: %4u %2uM %s%s", slot + 1, p->mhz, rates[p->rate_idx].span, p->agc ? "AGC" : "FIX", p->dc_notch ? "" : " noDC");
            else
                snprintf(b, sizeof(b), "%d: EMPTY", slot + 1);
            bool sel = slot == app->menu_sel;
            text_add(MENU_X0 + 6, MENU_LIST_Y + i * MENU_LINE, 1, sel ? c_text : c_dim, b);
        }
        if (app->menu_top > 0) text_add(MENU_X1 - 12, MENU_LIST_Y, 1, c_accent, "+");
        if (app->menu_top + MENU_LINES < USER_SLOTS)
            text_add(MENU_X1 - 12, MENU_LIST_Y + (MENU_LINES - 1) * MENU_LINE, 1, c_accent, "+");
    } else if (app->menu_presets) {
        snprintf(b, sizeof(b), "PRESETS %d/%d", app->menu_sel + 1, PRESET_COUNT);
        text_add(MENU_X0 + 6, MENU_Y0 + 4, 1, c_accent, b);
        text_add(MENU_X1 - 6 - text_width("TURN BROWSE  PRESS GO", 1), MENU_Y0 + 4, 1, c_dim, "TURN BROWSE  PRESS GO");
        for (int i = 0; i < MENU_LINES && app->menu_top + i < PRESET_COUNT; i++) {
            const preset_t *p = &presets[app->menu_top + i];
            snprintf(b, sizeof(b), "%-11s %4u %2uM %s", p->name, p->mhz, rates[p->rate_idx].span, p->note);
            bool sel = app->menu_top + i == app->menu_sel;
            text_add(MENU_X0 + 6, MENU_LIST_Y + i * MENU_LINE, 1, sel ? c_text : c_dim, b);
        }
        if (app->menu_top > 0) text_add(MENU_X1 - 12, MENU_LIST_Y, 1, c_accent, "+");
        if (app->menu_top + MENU_LINES < PRESET_COUNT)
            text_add(MENU_X1 - 12, MENU_LIST_Y + (MENU_LINES - 1) * MENU_LINE, 1, c_accent, "+");
    } else {
        text_add(MENU_X0 + 6, MENU_Y0 + 4, 1, c_accent, "MENU");
        text_add(MENU_X1 - 6 - text_width("TURN  PRESS  HOLD BACK", 1), MENU_Y0 + 4, 1, c_dim, "TURN  PRESS  HOLD BACK");
        char item[48];
        /* The item list scrolls with menu_top like the preset and user-slot
         * lists. Unsupported board features remain visible as N/A. */
        for (int i = 0; i < MENU_LINES && app->menu_top + i < ITEM_COUNT; i++) {
            int it = app->menu_top + i;
            switch (it) {
            case ITEM_PRESETS:
                snprintf(item, sizeof(item), "PRESETS");
                break;
            case ITEM_USER: {
                int n = 0;
                for (int i = 0; i < USER_SLOTS; i++) n += app->up[i].used;
                snprintf(item, sizeof(item), "USER PRESETS: %d/8", n);
                break;
            }
            case ITEM_SAVE:
                snprintf(item, sizeof(item), "SAVE PRESET");
                break;
            case ITEM_SPAN: {
                char sb[8];
                snprintf(item, sizeof(item), "SPAN: %s",
                         span_str(rates[app->rate_idx].span, sb, sizeof(sb)));
                break;
            }
            case ITEM_BW: {
                int v = bw_values[app->bw_idx];
                snprintf(item, sizeof(item), v < 0 ? "BANDWIDTH: AUTO"
                                                 : v == 0 ? "BANDWIDTH: WIDE"
                                                          : "BANDWIDTH: %d MHZ", v);
                break;
            }
            case ITEM_LPF: {
                int v = lpf_values[app->lpf_idx];
                snprintf(item, sizeof(item), v < 0 ? "LPF: AUTO" : "LPF: %d", v);
                break;
            }
            case ITEM_DC:
                snprintf(item, sizeof(item), "DC NOTCH: %s", app->dc_notch ? "ON" : "OFF");
                break;
            case ITEM_GAIN:
                if (app->agc)
                    snprintf(item, sizeof(item), "GAIN: AGC");
                else if (app->gain_idx >= GAIN_STEPS)
                    snprintf(item, sizeof(item), "GAIN: %u MAX", sdr_gain_max());
                else
                    snprintf(item, sizeof(item), "GAIN: %u", gain_steps[app->gain_idx]);
                break;
            case ITEM_PEAK:
                snprintf(item, sizeof(item), "PEAK HOLD: %s", app->peak_hold ? "ON" : "OFF");
                break;
            case ITEM_REF:
                snprintf(item, sizeof(item), "REF LEVEL: %+d DB", ref_steps[app->ref_idx]);
                break;
            case ITEM_BRIGHT:
                snprintf(item, sizeof(item), "BRIGHTNESS: %u", bright_steps[app->bright_idx]);
                break;
            case ITEM_GUARD:
                snprintf(item, sizeof(item), "GUARD MODE: %s", app->guard_mode ? "ON" : "OFF");
                break;
            case ITEM_DETECT:
                snprintf(item, sizeof(item), "DETECT: %s", det_names[app->detect]);
                break;
            case ITEM_SCAN:
                snprintf(item, sizeof(item), "WI-FI SCAN");
                break;
            case ITEM_CELL:
#ifdef CONFIG_SDR5_BOARD_MINI
                snprintf(item, sizeof(item), "CELL: N/A BOARD B");
#else
                snprintf(item, sizeof(item), "CELLULAR SCAN");
#endif
                break;
#ifdef SDR5_ENABLE_TX
            case ITEM_TX:
                snprintf(item, sizeof(item), "TX CW TEST: %s", app->tx_cw ? "ON" : "OFF");
                break;
            case ITEM_TXIQ:
                snprintf(item, sizeof(item), "TX IQ COMB: %s", app->tx_iq ? "ON" : "OFF");
                break;
            case ITEM_TXLTE:
                snprintf(item, sizeof(item), "TX LTE SYNC: %s", app->tx_iq ? "ON" : "OFF");
                break;
#endif
            case ITEM_SOUND:
                snprintf(item, sizeof(item), "SOUND: %s", app->sound_on ? "ON" : "OFF");
                break;
            case ITEM_WF: {
                static const char *wf_names[] = {"FINE", "FAST", "TURBO"};
                snprintf(item, sizeof(item), "WATERFALL: %s", wf_names[app->wf_mode]);
                break;
            }
            case ITEM_SLEEP:
                snprintf(item, sizeof(item), "POWER OFF");
                break;
            }
            bool sel = it == app->menu_sel;
            text_add(MENU_X0 + 6, MENU_LIST_Y + i * MENU_LINE, 1, sel ? c_text : c_dim, item);
        }
        if (app->menu_top > 0) text_add(MENU_X1 - 12, MENU_LIST_Y, 1, c_accent, "+");
        if (app->menu_top + MENU_LINES < ITEM_COUNT)
            text_add(MENU_X1 - 12, MENU_LIST_Y + (MENU_LINES - 1) * MENU_LINE, 1, c_accent, "+");
    }
}

static void build_text(void) {
    char b[24];
    const int fx = TEXT_X0;
    app->ntext = 0;
    bool tuning = app->target_mhz != app->tuned_mhz;
    /* Tuning is allowed across 400..7125 MHz, but only these windows are
     * characterised for useful RX. Outside them, mark the reading experimental
     * instead of claiming a validated response or refusing the tune. */
    uint16_t fcol = tuning ? c_peak : (sdr5_band_supported(app->target_mhz) ? c_text : c_dim);
    snprintf(b, sizeof(b), "%u", app->target_mhz);
    text_add(fx, 3, 2, fcol, b);
    text_add(fx + text_width(b, 2) + 4, 10, 1, c_dim, "MHZ");
    if (app->tune_speed >= 10)
        text_add(fx + text_width(b, 2) + 4, 3, 1, c_warn, "x10");

    char spb[8];
    snprintf(b, sizeof(b), "%s %s", rate_is_sweep() ? "SWEEP" : "SPAN",
             span_str(span_mhz(), spb, sizeof(spb)));
    text_add(94, 2, 1, c_text, b);

    if (app->agc)
        snprintf(b, sizeof(b), "GAIN AGC");
    else if (app->gain_idx >= GAIN_STEPS)
        snprintf(b, sizeof(b), "GAIN %u", sdr_gain_max());
    else
        snprintf(b, sizeof(b), "GAIN %u", gain_steps[app->gain_idx]);
    text_add(156, 2, 1, c_accent, b);

#ifndef CONFIG_SDR5_BOARD_MINI
    snprintf(b, sizeof(b), "REF %+d", ref_steps[app->ref_idx]);
    text_add(208, 2, 1, c_text, b);
#endif

    /* RF filter chain on the second row. */
    int bw = bw_values[app->bw_idx];
    if (bw < 0) snprintf(b, sizeof(b), "BW AUTO");
    else if (bw == 0) snprintf(b, sizeof(b), "BW WIDE");
    else snprintf(b, sizeof(b), "BW %dM", bw);
    text_add(94, 11, 1, c_text, b);

    int lpf = lpf_values[app->lpf_idx];
    if (lpf < 0) snprintf(b, sizeof(b), "LPF AUTO");
    else snprintf(b, sizeof(b), "LPF %d", lpf);
    text_add(156, 11, 1, c_text, b);

    if (sdr_stream_enabled() && !tx_active())
        text_add(208, 11, 1, c_chan, "STREAM");
    else if (tx_active())
        text_add(208, 11, 1, c_warn, "TX");
    else if (app->paused)
        text_add(208, 11, 1, c_warn, "PAUSED");
    else if (app->peak_hold)
        text_add(208, 11, 1, c_peak, "PEAK");

    if (app->msg_until_ms > now_ms())
        text_add(W - 10 - text_width(app->msg, 1), 11, 1, c_peak, app->msg);
    /* FPS under the battery icon (top-right); stays at the right edge even
     * on the mini, where the icon itself sits inboard of the corner. */
    snprintf(b, sizeof(b), "%dFPS", (int)lroundf(app->fps));
    int fps_x = W - 8 - text_width(b, 1);
#ifdef CONFIG_SDR5_BOARD_MINI
    fps_x -= 6; /* board B: nudge inboard of the rounded corner */
#endif
    text_add(fps_x, BAT_Y0 + BAT_H + 1, 1, c_dim, b);

    if (app->menu_open) {
        menu_text();
        return;
    }
    /* Wi-Fi channel numbers along the top of the spectrum */
    if (app->tuned_mhz < 3000) {
        static const int major[] = {1, 6, 11, 13};
        for (int i = 0; i < 4; i++) {
            int x = freq_to_x(2407.0f + 5.0f * major[i]);
            if (x < 0) continue;
            snprintf(b, sizeof(b), "%d", major[i]);
            text_add(x + 2, SPEC_Y + 2, 1, c_chan, b);
        }
    } else if (app->tuned_mhz >= 5000 && app->tuned_mhz < 6000) {
        /* Common 5 GHz channels (correct centers; matches the major marks). */
        static const int f[] = {5180, 5200, 5220, 5240, 5260, 5500, 5660, 5745, 5765, 5785, 5805};
        static const char *n[] = {"36", "40", "44", "48", "52", "100", "132", "149", "153", "157", "161"};
        for (int i = 0; i < 11; i++) {
            int x = freq_to_x((float)f[i]);
            if (x < 0) continue;
            text_add(x + 2, SPEC_Y + 2, 1, c_chan, n[i]);
        }
    } else if (app->tuned_mhz >= 5900) {
        /* 6 GHz PSC channel numbers (80 MHz apart) above the spectrum. */
        for (int i = 0; i < WIFI6E_PSC_COUNT; i++) {
            int x = freq_to_x((float)sdr5_channel6e_freq(WIFI6E_PSC[i]));
            if (x < 0 || x + 2 + 8 >= W) continue;
            snprintf(b, sizeof(b), "%u", WIFI6E_PSC[i]);
            text_add(x + 2, SPEC_Y + 2, 1, c_chan, b);
        }
    }
    /* Annotate every LTE/5G preset along the same top-of-spectrum row as the
     * Wi-Fi channel numbers.  They are annotations only: tuning and detection
     * are unchanged.  Use compact names on the widest sweep, where N77/N78 are
     * only about 25 pixels apart. */
    for (int i = 0; i < PRESET_COUNT; i++) {
        const char *name = presets[i].name;
        const char *short_label;
        if (strncmp(name, "LTE ", 4) == 0) short_label = name + 4;
        else if (strncmp(name, "5G ", 3) == 0) short_label = name + 3;
        else continue;
        int x = freq_to_x((float)presets[i].mhz);
        if (x < 0) continue;
        const char *label = span_mhz() > 960 ? short_label : name;
        if (x + 2 + text_width(label, 1) >= W) continue;
        text_add(x + 2, SPEC_Y + 2, 1, c_cellular, label);
    }
    /* Detected Wi-Fi networks (from a SCAN): SSID at the exact X of each
     * network's channel frequency, within the current span. Labels are placed
     * on staggered rows (below the channel-number row) so they never overlap
     * each other. A network's label starts at its frequency's X position. */
    if (app->scan_have) {
        struct ap_item {
            int x; int w; uint16_t color;
            char ssid[24]; char info[16];
        };
        struct ap_item it[SDR5_SCAN_MAX];
        int nitem = 0;
        for (int i = 0; i < sdr5_scan_count(); i++) {
            sdr5_ap_t ap;
            if (!sdr5_scan_ap(i, &ap)) continue;
            if (ap.freq_mhz <= 0) continue;
            int x = freq_to_x((float)ap.freq_mhz);
            if (x < 0 || x >= W) continue;
            if (nitem < SDR5_SCAN_MAX) {
                const char *sid = ap.hidden ? "(hidden)" : ap.ssid;
                int sl = (int)strlen(sid);
                if (sl > 20) sl = 20;
                memcpy(it[nitem].ssid, sid, (size_t)sl);
                it[nitem].ssid[sl] = 0;
                snprintf(it[nitem].info, sizeof it[nitem].info, "%d %s",
                         ap.rssi, sdr5_scan_auth_str(ap.auth));
                it[nitem].color = sdr5_scan_auth_color(ap.auth);
                it[nitem].x = x;
                it[nitem].w = text_width(it[nitem].ssid, 1) + 2 + text_width(it[nitem].info, 1);
                nitem++;
            }
        }
        /* Sort by X so row assignment is left-to-right. */
        for (int a = 1; a < nitem; a++) {
            for (int b = a; b > 0 && it[b].x < it[b - 1].x; b--) {
                struct ap_item t = it[b];
                it[b] = it[b - 1];
                it[b - 1] = t;
            }
        }
        /* Greedy row packing: each label goes on the lowest row where it does
         * not horizontally overlap the previous label on that row. */
        int row_right[8];
        for (int r = 0; r < 8; r++) row_right[r] = -100;
        const int y0 = SPEC_Y + 12; /* just under the channel-number row */
        const int rh = 10;
        for (int i = 0; i < nitem; i++) {
            int row = 7;
            for (int r = 0; r < 8; r++) {
                if (it[i].x > row_right[r] + 2) { row = r; break; }
            }
            int y = y0 + row * rh;
            /* SSID coloured by security; signal level + type in grey. */
            text_add(it[i].x, y, 1, it[i].color, it[i].ssid);
            text_add(it[i].x + text_width(it[i].ssid, 1) + 2, y, 1, c_dim, it[i].info);
            row_right[row] = it[i].x + it[i].w;
        }
    }
    /* Frequency labels */
    unsigned span = span_mhz(), step = span / 4;
    if (step < 1) step = 1; /* sub-4 MHz spans: step==0 would never advance (hang) */
    float lo = app->tuned_mhz - span / 2.0f;
    for (int f = first_tick_after(lo, step); f < lo + span; f += (int)step) {
        if (f < 0) continue;
        int x = freq_to_x((float)f);
        snprintf(b, sizeof(b), "%d", f);
        int w = text_width(b, 1);
        if (x - w / 2 < 0 || x + w / 2 >= W) continue;
        text_add(x - w / 2, AXIS_Y + 3, 1, c_dim, b);
    }
    /* dB level markers on the left edge, at each 10 dB gridline */
    for (float db = ceilf(app->bottom_db / 10.0f) * 10.0f; db < app->top_db; db += 10.0f) {
        int r = SPEC_H - 1 - (int)((db - app->bottom_db) / RANGE_DB * SPEC_H);
        if (r < 4 || r >= SPEC_H - 1) continue;
        snprintf(b, sizeof(b), "%d", (int)lroundf(db));
        text_add(1, SPEC_Y + r - 4, 1, c_dim, b);
    }
    if (app->capture_errors) {
        snprintf(b, sizeof(b), "CAPTURE ERR %u", app->capture_errors);
        text_add(4, SPEC_Y + 12, 1, c_warn, b);
    }
}

static void draw_frame(bool wf_new) {
    build_text();
    build_wf_lut();
    /* The waterfall is half the screen but only gains a row every WF_AVG
     * frames, so redraw it only when a row is committed (or on a forced full
     * redraw / while the menu is open). Everything above the waterfall
     * (status, spectrum, axis) changes every frame and is always redrawn. */
    if (app->redraw_full || app->menu_open) {
        lcd_draw_rows(0, H, render_row, NULL);
        app->redraw_full = false;
    } else {
        lcd_draw_rows(0, WF_Y, render_row, NULL);
        if (wf_new) lcd_draw_rows(WF_Y, WF_H, render_row, NULL);
    }
}

static void show_message(const char *m) {
    snprintf(app->msg, sizeof(app->msg), "%s", m);
    app->msg_until_ms = now_ms() + 1500;
}

/* ---------- splash ---------- */

static int64_t splash_ms;

static void splash_row(int y, uint16_t *row, void *ctx) {
    (void)ctx;
    for (int x = 0; x < W; x++) row[x] = c_status;
    text_render_row(y, row);
}

void sdr5_early_init(void) {
    app = heap_caps_calloc(1, sizeof(app_t), MALLOC_CAP_INTERNAL);
    assert(app);
    /* Waterfall history is large and not in the hot DSP path, so put it in
     * PSRAM to keep internal RAM free for the DSP buffers. Boards without
     * PSRAM (mini) fall back to internal RAM; if even that is tight, store
     * fewer history rows rather than crash. */
    unsigned wf_rows = WF_STORED;
    app->wf = heap_caps_calloc(wf_rows, W, MALLOC_CAP_SPIRAM);
    if (!app->wf) app->wf = heap_caps_calloc(wf_rows, W, MALLOC_CAP_INTERNAL);
    while (!app->wf && wf_rows > 16) {
        wf_rows /= 2;
        app->wf = heap_caps_calloc(wf_rows, W, MALLOC_CAP_INTERNAL);
    }
    assert(app->wf);
    app->wf_rows = wf_rows;
    colours_init();
    encoder_init();
    lcd_backlight_init();
    lcd_backlight_set(bright_steps[DEFAULT_BRIGHT_IDX]);
    lcd_init();
    sdr5_battery_init(); /* bring up the ADC for the battery sense line */
    sdr5_buzzer_init();  /* passive buzzer on GPIO1 (LEDC TIMER_1) */
    static const char *help[] = {
        "TURN    TUNE 1 MHZ PER DETENT",
        "PRESS   MENU (SPAN, GAIN, 5 GHZ...)",
        "HOLD    PAUSE / CLOSE MENU",
        "PRESETS 2.4 + 5 GHZ + SUB-GHZ",
        "STREAM  SPECTRUM TO USB SERIAL",
    };
    app->ntext = 0;
    text_add(20, 14, 3, c_accent, "SDR5");
#ifdef CONFIG_SDR5_BOARD_MINI
    text_add(20, 42, 1, c_dim, "SPECTRUM ANALYZER ON THE C5 WI-FI RADIO");
#else
    text_add(20, 42, 1, c_dim, "SPECTRUM ANALYZER ON THE ESP32-C5 WI-FI RADIO");
#endif
    const int nhelp = (int)(sizeof(help) / sizeof(help[0]));
    for (int i = 0; i < nhelp; i++) text_add(20, 66 + i * 13, 1, c_text, help[i]);
    text_add(20, 66 + nhelp * 13 + 8, 1, c_dim, "STARTING RADIO...");
    lcd_draw_rows(0, H, splash_row, NULL);
    splash_ms = now_ms();
}

/* ---------- control ---------- */

/* gain_idx == GAIN_STEPS is a sentinel meaning "board's max fixed gain" (it
 * resolves to sdr_gain_max(), which is the calibrated max the PHY accepts and
 * clamps anyway). */
static void apply_gain(void) {
    unsigned code = (app->gain_idx >= GAIN_STEPS) ? sdr_gain_max() : gain_steps[app->gain_idx];
    if (!app->agc && code > sdr_gain_max()) code = sdr_gain_max();
    if (!sdr_gain_set(!app->agc, code)) show_message("GAIN ERR");
    app->floor_db = -1000.0f; /* re-seed the scale for the new level (fixed gain) */
}

/* ---------- user presets (8 slots, persisted in NVS) ---------- */

static bool user_preset_valid(const user_preset_t *p) {
    return p->mhz >= 400 && p->mhz <= 7125 &&
           p->rate_idx >= 0 && p->rate_idx < (int)RATE_COUNT &&
           p->bw_idx >= 0 && p->bw_idx < BW_COUNT &&
           p->lpf_idx >= 0 && p->lpf_idx < LPF_COUNT &&
           p->gain_idx <= GAIN_STEPS;
}

static void upres_load(void) {
    if (nvs_flash_init() != ESP_OK) return;
    nvs_handle_t h;
    if (nvs_open("sdr5", NVS_READONLY, &h) != ESP_OK) return;
    size_t len = sizeof(app->up);
    esp_err_t e = nvs_get_blob(h, "upresets", app->up, &len);
    if (e != ESP_OK || len != sizeof(app->up)) {
        memset(app->up, 0, sizeof(app->up));
    } else {
        for (int i = 0; i < USER_SLOTS; i++) {
            if (!user_preset_valid(&app->up[i])) memset(&app->up[i], 0, sizeof(app->up[i]));
        }
    }
    nvs_close(h);
}

static bool upres_save(void) {
    nvs_handle_t h;
    if (nvs_open("sdr5", NVS_READWRITE, &h) != ESP_OK) {
        show_message("NVS ERR");
        return false;
    }
    esp_err_t e = nvs_set_blob(h, "upresets", app->up, sizeof(app->up));
    if (e == ESP_OK) e = nvs_commit(h);
    nvs_close(h);
    if (e != ESP_OK) {
        show_message("NVS ERR");
        return false;
    }
    return true;
}

/* ---------- persisted settings (brightness + sound), NVS namespace "sdr5" ---------- */
typedef struct {
    uint8_t magic;      /* = 1 when valid */
    uint8_t bright_idx; /* index into bright_steps[] */
    uint8_t sound_on;   /* buzzer enabled */
    uint8_t reserved;
} sdr5_settings_t;

static void settings_load(void) {
    nvs_handle_t h;
    if (nvs_open("sdr5", NVS_READONLY, &h) != ESP_OK) return;
    size_t len = sizeof(sdr5_settings_t);
    sdr5_settings_t s = {0};
    esp_err_t e = nvs_get_blob(h, "settings", &s, &len);
    if (e == ESP_OK && len == sizeof(s) && s.magic == 1) {
        if (s.bright_idx < BRIGHT_STEPS) app->bright_idx = s.bright_idx;
        app->sound_on = s.sound_on != 0;
    }
    nvs_close(h);
}

static bool settings_save(void) {
    nvs_handle_t h;
    if (nvs_open("sdr5", NVS_READWRITE, &h) != ESP_OK) {
        show_message("NVS ERR");
        return false;
    }
    sdr5_settings_t s = { 1, (uint8_t)app->bright_idx, app->sound_on ? 1 : 0, 0 };
    esp_err_t e = nvs_set_blob(h, "settings", &s, sizeof(s));
    if (e == ESP_OK) e = nvs_commit(h);
    nvs_close(h);
    if (e != ESP_OK) {
        show_message("NVS ERR");
        return false;
    }
    return true;
}

static void capture_current(user_preset_t *p) {
    p->mhz = app->tuned_mhz;
    p->rate_idx = app->rate_idx;
    p->bw_idx = app->bw_idx;
    p->lpf_idx = app->lpf_idx;
    p->dc_notch = app->dc_notch;
    p->agc = app->agc;
    p->gain_idx = app->gain_idx;
    p->used = true;
    p->reserved[0] = p->reserved[1] = 0;
}

static void apply_user_preset(const user_preset_t *p) {
    if (!user_preset_valid(p)) {
        show_message("PRESET ERR");
        return;
    }
    app->rate_idx = p->rate_idx;
    app->bw_idx = p->bw_idx;
    app->lpf_idx = p->lpf_idx;
    app->dc_notch = p->dc_notch;
    app->agc = p->agc;
    app->gain_idx = p->gain_idx;
    sdr_bandwidth(bw_values[app->bw_idx]);
    sdr_lpf(lpf_values[app->lpf_idx]);
    apply_gain();
    if (!sdr_tune(p->mhz)) {
        show_message("OUT OF RANGE");
        return;
    }
    app->tuned_mhz = app->target_mhz = p->mhz;
    for (int x = 0; x < W; x++) app->peak_db[x] = -200.0f;
    build_markers();
    wf_clear();
    app->redraw_full = true;
}

/* Number of fixed gain steps this board actually supports (up to the
 * calibrated max), so the menu never offers a step the PHY will clamp. */
static unsigned gain_step_count(void) {
    unsigned max = sdr_gain_max();
    unsigned n = 1;
    for (unsigned i = 0; i < GAIN_STEPS; i++)
        if (gain_steps[i] <= max) n = i + 1;
    return n;
}

/* True when the board's max is above the top fixed step, so a MAX option adds
 * a real value (e.g. 88 when the fixed steps top out at 80). */
static bool gain_has_max(void) {
    unsigned count = gain_step_count();
    return sdr_gain_max() > gain_steps[count - 1];
}

static void set_target(int mhz) {
    if (mhz < 400) mhz = 400;
    if (mhz > 7125) mhz = 7125;
    if ((unsigned)mhz != app->target_mhz) {
        app->target_mhz = (unsigned)mhz;
        app->last_freq_change_ms = now_ms();
    }
}

static void retune_if_due(bool turning) {
    if (app->target_mhz == app->tuned_mhz) return;
    int64_t t = now_ms();
    if (t - app->last_freq_change_ms < TUNE_SETTLE_MS && !(turning && t - app->last_tune_ms >= TUNE_EVERY_MS))
        return;
    int64_t t0 = esp_timer_get_time();
    if (!sdr_tune(app->target_mhz)) {
        show_message("OUT OF RANGE");
        app->target_mhz = app->tuned_mhz;
        return;
    }
    ESP_LOGI(TAG, "tuned %u MHz in %lld us", app->target_mhz, (long long)(esp_timer_get_time() - t0));
    app->tuned_mhz = app->target_mhz;
    app->last_tune_ms = now_ms();
    for (int x = 0; x < W; x++) app->peak_db[x] = -200.0f;
    build_markers();
    wf_clear();
}

static void apply_preset(int idx) {
    const preset_t *p = &presets[idx];
    app->preset_idx = idx;
    app->detect = p->det; /* seed the detection pattern from the preset */
    if (p->rate_idx != app->rate_idx) {
        app->rate_idx = p->rate_idx;
        for (int x = 0; x < W; x++) app->peak_db[x] = -200.0f;
        build_markers();
        wf_clear();
    }
    set_target((int)p->mhz);
    app->last_freq_change_ms = 0; /* tune now */
    show_message(p->name);
}

/* Apply a host->device control command (Phase 2). Runs in the main loop so all
 * radio access stays on one task. Returns an S5A1 status: 0 ok, 1 unknown,
 * 2 out of range. */
static void show_usb_screen(void); /* fwd-decl (defined below) */

/* Enter/exit USB mode (stop the live DSP, show the static listening screen,
 * and poll the RX on a light loop). Shared by the menu and the host command. */
static void set_usb_mode(bool on) {
    if (app->usb_mode == on) return;
    app->usb_mode = on;
    app->redraw_full = true;
    if (on) show_usb_screen();
}

static unsigned hcmd_u8(const sdr5_cmd_t *c, int i) { return (i < c->len) ? c->arg[i] : 0; }
static unsigned hcmd_u16(const sdr5_cmd_t *c, int i) {
    return (unsigned)hcmd_u8(c, i) | ((unsigned)hcmd_u8(c, i + 1) << 8);
}
static unsigned hcmd_u32(const sdr5_cmd_t *c, int i) {
    return (unsigned)hcmd_u8(c, i) | ((unsigned)hcmd_u8(c, i + 1) << 8) |
           ((unsigned)hcmd_u8(c, i + 2) << 16) | ((unsigned)hcmd_u8(c, i + 3) << 24);
}

static void set_gain_val(unsigned v) {
    if (v == 255u) { app->agc = true; }
    else {
        app->agc = false;
        if (v >= gain_steps[GAIN_STEPS - 1] && gain_has_max())
            app->gain_idx = GAIN_STEPS; /* MAX sentinel */
        else {
            int best = 0; unsigned bestd = ~0u;
            for (unsigned i = 0; i < GAIN_STEPS; i++) {
                unsigned d = (gain_steps[i] > v) ? gain_steps[i] - v : v - gain_steps[i];
                if (d < bestd) { bestd = d; best = (int)i; }
            }
            app->gain_idx = best;
        }
    }
    apply_gain();
}

/* Static screen shown while in USB mode (no DSP running). */
static void show_usb_screen(void) {
    app->ntext = 0;
    text_add(16, 12, 3, c_accent, "USB MODE");
    text_add(16, 50, 1, c_text, "DSP STOPPED - LISTENING FOR COMMANDS");
    text_add(16, 66, 1, c_dim, "HOST SENDS: ACQUIRE n FREQ SPAN GAIN");
    text_add(16, 80, 1, c_dim, "DEVICE CAPTURES N FRAMES + STREAMS");
    text_add(16, 100, 1, c_dim, "PRESS BUTTON TO EXIT USB MODE");
    lcd_draw_rows(0, H, splash_row, NULL);
}

static void guard_screen_text(void);

/* Guard mode: watch the current freq+span for a steady signal that rises
 * above the local spectrum. The spectrum + waterfall are hidden; a big status
 * message is shown instead. Builds the text; the caller draws it. */
static void set_guard_mode(bool on) {
    if (app->guard_mode == on) return;
    app->guard_mode = on;
    app->guard_detected = false;
    app->guard_ring_pos = app->guard_ring_n = 0;
    app->guard_base_n = 0; /* baseline is accumulated over the first frames */
    memset(app->guard_base, 0, sizeof(app->guard_base));
    app->menu_open = false;  /* guard mode has no menu */
    app->redraw_full = true;
}

static void guard_screen_text(void) {
    char b[40];
    const int fx = TEXT_X0;
    app->ntext = 0;
    /* status line: the guarded settings */
    snprintf(b, sizeof(b), "%u", app->target_mhz);
    text_add(fx, 3, 2, c_text, b);
    text_add(fx + text_width(b, 2) + 4, 10, 1, c_dim, "MHZ");
    char spb[8];
    snprintf(b, sizeof(b), "SPAN %s", span_str(span_mhz(), spb, sizeof(spb)));
    text_add(104, 2, 1, c_text, b);
    int bw = bw_values[app->bw_idx];
    if (bw < 0) snprintf(b, sizeof(b), "BW AUTO");
    else if (bw == 0) snprintf(b, sizeof(b), "BW WIDE");
    else snprintf(b, sizeof(b), "BW %dM", bw);
    text_add(156, 2, 1, c_text, b);
    int lpf = lpf_values[app->lpf_idx];
    if (lpf < 0) snprintf(b, sizeof(b), "LPF AUTO");
    else snprintf(b, sizeof(b), "LPF %d", lpf);
    text_add(202, 2, 1, c_text, b);

    if (app->guard_detected) {
        const char *msg = "SIGNAL DETECTED!";
        int scale = 3;
        while (scale > 1 && text_width(msg, scale) > W - 2*TEXT_X0) scale--;
        int msg_w = text_width(msg, scale);
        text_add((W - msg_w) / 2, 82 + (3 - scale)*3, scale, c_peak, msg);
        text_add(16, 128, 1, c_text, "PRESS BUTTON TO EXIT GUARD");
    } else {
        text_add(16, 78, 3, c_accent, "GUARDING...");
        const det_profile_t *p = &det_profiles[app->detect];
        snprintf(b, sizeof(b), "PATTERN: %s", det_names[app->detect]);
        text_add(16, 120, 1, c_text, b);
        snprintf(b, sizeof(b), ">%.0f DB OVER %d+ BINS, %d/%d FRAMES",
                 p->margin_db, p->min_bins, p->need, p->window);
        text_add(16, 136, 1, c_dim, b);
        if (app->guard_base_n < GUARD_BASE_FRAMES)
            text_add(16, 160, 1, c_dim, "MEASURING LOCAL SPECTRUM");
        else
            text_add(16, 160, 1, c_dim, "WATCHING FOR A NEW SIGNAL");
        text_add(16, 178, 1, c_dim, "PRESS BUTTON TO EXIT");
    }
}

/* Show a static "sleeping" screen, then drop into deep sleep. */
static void sdr5_power_off(void) {
    app->ntext = 0;
    text_add(16, 12, 3, c_accent, "POWER OFF");
    text_add(16, 50, 1, c_text, "ENTERING DEEP SLEEP");
    text_add(16, 66, 1, c_dim, "PRESS BUTTON TO WAKE UP");
    lcd_draw_rows(0, H, splash_row, NULL);
    /* Brief window to show the message + let the button bounce settle (so we
     * never sleep with the pin still low and immediately re-trigger the wake). */
    vTaskDelay(pdMS_TO_TICKS(300));
    lcd_sleep(); /* backlight off + ST7789 sleep-in + pad latches for the sleep */
    sdr5_battery_off(); /* keep the sense load switch off across the sleep */
    rtc_gpio_pullup_en((gpio_num_t)SDR5_ENC_SW);
    /* io_mask is a *bitmask of GPIO numbers* (bit N = pin N), so a pin must be
     * shifted. For GPIO0 the bare pin number (0) would select no pins. */
    esp_sleep_enable_ext1_wakeup(1ULL << SDR5_ENC_SW, ESP_EXT1_WAKEUP_ANY_LOW);
    esp_deep_sleep_start(); /* does not return */
}

/* Host-driven capture: retune to the requested params, show a static screen,
 * then capture exactly n spectrum frames and stream each as an S5D1 record.
 * No live DSP/render during the loop (static picture, minimal CPU). */
static void do_capture(void) {
    unsigned n = app->pending_n;
    unsigned freq = app->pending_freq;
    unsigned span_idx = app->pending_span_idx;
    unsigned gain_val = app->pending_gain;

    if (n < 1) n = 1;
    if (n > 1024) n = 1024;
    if (freq < 400) freq = 400;
    if (freq > 7125) freq = 7125;
    if (span_idx >= (unsigned)RATE_COUNT) span_idx = 0;

    app->rate_idx = (int)span_idx;
    set_gain_val(gain_val);
    set_target((int)freq);
    app->last_freq_change_ms = 0; /* tune now */
    retune_if_due(false);
    vTaskDelay(pdMS_TO_TICKS(20)); /* let the LO settle */

    /* static screen (rendered once; not touched again during capture) */
    app->ntext = 0;
    char b[40];
    text_add(20, 12, 3, c_accent, "STREAMING");
    snprintf(b, sizeof(b), "%u FRAMES", n);
    text_add(20, 52, 2, c_text, b);
    snprintf(b, sizeof(b), "FREQ %u MHZ   SPAN %u MHZ", freq, rates[app->rate_idx].span);
    text_add(20, 74, 1, c_dim, b);
    text_add(20, 88, 1, c_dim, "SENDING TO USB...");
    lcd_draw_rows(0, H, splash_row, NULL);

    sdr_stream_enable(true);
    for (unsigned i = 0; i < n; i++) {
        if (capture_frame()) {
            sdr_stream_frame(app->col_db, W, app->tuned_mhz, rates[app->rate_idx].span);
        }
        vTaskDelay(pdMS_TO_TICKS(3)); /* let the USB TX ring drain between frames */
    }
    sdr_stream_enable(false); /* ACQUIRE is a bounded, one-shot burst */
    app->redraw_full = true; /* back to live display */
}

/* Step-2 test signal: a CPU-paced two-tone comb. Both tones are at positive
 * frequencies relative to the carrier with different amplitudes, so the receiving
 * board tells us two things at once: whether the TX Q path mirrors the spectrum
 * (a negated Q would put them below centre) and whether the word amplitudes reach
 * the DAC in the ratio we wrote. Rate 3 MS/s is the rate the LTE waveform will use
 * (an exact 15 kHz subcarrier spacing and 80 CPU cycles per sample at 240 MHz). */
#ifdef SDR5_ENABLE_TX
#define TXIQ_RATE      3000000u
#define TXIQ_TONE1_KHZ 500  /* +0.5 MHz, the louder tone */
#define TXIQ_TONE2_KHZ 1200 /* +1.2 MHz, the quieter tone */
/* Amplitude in 10-bit LSB. The DAC runs at full scale on this path, so the word
 * value is the power control (measured at 500 kHz, gain 50, on the receiving board):
 * 250 LSB read -4.3 dBFS - essentially the top of the receiver's scale, so never
 * use anything near full scale; 60 LSB read -45.4 dBFS, about the same level as the
 * CW tone at attenuation 88 (-44.9 dBFS); 15 LSB read -58.5 dBFS; below ~4 LSB the
 * tone vanishes into the floor. 12/8 LSB therefore sits roughly 14 dB under the
 * already-low CW tone while staying comfortably measurable. */
#define TXIQ_AMP1      12
#define TXIQ_AMP2      8
#define TXIQ_CAP       3000 /* one millisecond at 3 MS/s, seamless when repeated */

static void txiq_off(void) {
    sdr5_tx_iq_stop();
    app->tx_iq = false;
    if (app->iq_tab) { free(app->iq_tab); app->iq_tab = NULL; app->iq_n = 0; }
}

/* kind: 0 comb, 1 single analytic tone at khz/amp, 2 constant word (I=amp, Q=q),
 * 3 LTE sync burst (PSS+SSS, PCI 210) taken straight from flash - that table is
 * const rodata, so it costs no RAM at all on either board. */
static bool txiq_on(unsigned kind, unsigned khz, unsigned amp, int qval) {
    /* TX owns the modem SRAM bank and the LO: only one emitter runs at a time. */
    if (app->tx_iq) txiq_off();
    if (app->tx_cw) { sdr5_tx_cw(app->tuned_mhz, false); app->tx_cw = false; }
    const uint32_t *tab;
    unsigned n, rate;
    if (kind == 3) {
        tab = sdr5_tx_lte_3ms;
        n = SDR5_TX_LTE_N; /* full 40 ms period (4 PBCH segments) */
        rate = SDR5_TX_LTE_RATE;
    } else {
        if (!app->iq_tab)
            app->iq_tab = heap_caps_malloc(TXIQ_CAP * sizeof(uint32_t),
                                           MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        if (!app->iq_tab) return false;
        switch (kind) {
        case 1:
            app->iq_n = sdr5_tx_iq_build_tone(app->iq_tab, TXIQ_CAP, TXIQ_RATE,
                                              khz ? khz : TXIQ_TONE1_KHZ,
                                              amp ? amp : TXIQ_AMP1);
            break;
        case 2:
            app->iq_n = sdr5_tx_iq_build_dc(app->iq_tab, TXIQ_CAP, (int)(amp ? amp : TXIQ_AMP1), qval);
            break;
        default:
            app->iq_n = sdr5_tx_iq_build_comb(app->iq_tab, TXIQ_CAP, TXIQ_RATE,
                                              TXIQ_TONE1_KHZ, TXIQ_TONE2_KHZ, TXIQ_AMP1, TXIQ_AMP2);
            break;
        }
        if (app->iq_n == 0) {
            free(app->iq_tab); app->iq_tab = NULL; app->iq_n = 0;
            return false;
        }
        tab = app->iq_tab;
        n = app->iq_n;
        rate = TXIQ_RATE;
    }
    if (!sdr5_tx_iq_start(app->tuned_mhz, tab, n, rate)) {
        if (app->iq_tab) { free(app->iq_tab); app->iq_tab = NULL; app->iq_n = 0; }
        return false;
    }
    app->tx_iq = true;
    return true;
}

#endif /* SDR5_ENABLE_TX */

static int apply_host_cmd(const sdr5_cmd_t *c) {
    ESP_LOGI(TAG, "D: host cmd id=0x%02x len=%u", c->id, c->len);
    switch (c->id) {
    case SDR5_CMD_SET_FREQ: {
        unsigned mhz = hcmd_u32(c, 0);
        if (mhz < 400u || mhz > 7125u) return SDR5_ACK_ERR_RANGE;
        set_target((int)mhz);
        return SDR5_ACK_OK;
    }
    case SDR5_CMD_SET_SPAN: {
        unsigned idx = hcmd_u8(c, 0);
        if (idx >= (unsigned)RATE_COUNT) return SDR5_ACK_ERR_RANGE;
        if (app->rate_idx != (int)idx) {
            app->rate_idx = (int)idx;
            for (int x = 0; x < W; x++) app->peak_db[x] = -200.0f;
            if (rate_is_sweep() && app->agc) {
                app->agc = false;
                app->gain_idx = DEFAULT_GAIN_IDX;
                apply_gain();
            }
            build_markers();
            wf_clear();
        }
        return SDR5_ACK_OK;
    }
    case SDR5_CMD_SET_GAIN:
        set_gain_val(hcmd_u8(c, 0));
        return SDR5_ACK_OK;
    case SDR5_CMD_SET_RUN:
        app->paused = (hcmd_u8(c, 0) == 0);
        app->redraw_full = true;
        return SDR5_ACK_OK;
    case SDR5_CMD_SET_USB:
        set_usb_mode(hcmd_u8(c, 0) != 0);
        return SDR5_ACK_OK;
    case SDR5_CMD_ACQUIRE: {
        if (c->len < 8) return SDR5_ACK_ERR_PARAM;
        app->pending_n = hcmd_u16(c, 0);
        app->pending_freq = hcmd_u32(c, 2);
        app->pending_span_idx = hcmd_u8(c, 6);
        app->pending_gain = hcmd_u8(c, 7);
        app->pending_capture = true;
        return SDR5_ACK_OK;
    }
    case SDR5_CMD_SCAN: {
        /* Start a Wi-Fi SSID scan; the result is streamed back as an S5S1 frame
         * when it lands (the live display is held meanwhile). */
        if (app->scan_active) return SDR5_ACK_ERR_PARAM; /* already scanning */
        if (!sdr5_scan_start()) return SDR5_ACK_ERR_PARAM;
        app->scan_active = true;
        app->scan_have = false;
        app->scan_host = true;
        app->menu_open = false;
        app->redraw_full = true;
        return SDR5_ACK_OK;
    }
#ifdef SDR5_ENABLE_TX
    case SDR5_CMD_TXIQ:
        if (hcmd_u8(c, 0) == 0) {
            if (app->tx_iq) txiq_off();
            app->redraw_full = true;
            return SDR5_ACK_OK;
        }
        if (!txiq_on(hcmd_u8(c, 1), hcmd_u16(c, 2), hcmd_u8(c, 4),
                     (int)(int8_t)hcmd_u8(c, 5)))
            return SDR5_ACK_ERR_RANGE;
        app->menu_open = false;
        app->redraw_full = true;
        return SDR5_ACK_OK;
    case SDR5_CMD_TXCW: {
        if (c->len >= 2 && hcmd_u8(c, 1) != 0)
            sdr5_tx_set_backoff(hcmd_u8(c, 1));
        if (hcmd_u8(c, 0) != 0 && app->tx_iq) {
            sdr5_tx_iq_stop(); app->tx_iq = false;
            if (app->iq_tab) { free(app->iq_tab); app->iq_tab = NULL; app->iq_n = 0; }
        }
        if (!sdr5_tx_cw(app->tuned_mhz, hcmd_u8(c, 0) != 0))
            return SDR5_ACK_ERR_RANGE;
        app->tx_cw = sdr5_tx_cw_active();
        app->menu_open = false;
        app->redraw_full = true;
        return SDR5_ACK_OK;
    }
#endif
    case SDR5_CMD_IQDUMP: {
        /* Raw RX-only IQ dump. Frequency is MHz on both command and S5IQ header. */
        if (c->len < 6) return SDR5_ACK_ERR_PARAM;
        unsigned mhz = hcmd_u32(c, 0);
        unsigned n_ms = hcmd_u16(c, 4);
        int lpf = c->len >= 7 ? (int)hcmd_u8(c, 6) - 1 : -2;
        int gain = c->len >= 8 ? (int)hcmd_u8(c, 7) : 0;
        int bw = c->len >= 9 ? (int)(int8_t)hcmd_u8(c, 8) : 0;
        unsigned rate_code = c->len >= 10 ? hcmd_u8(c, 9) : SDR_RATE_10M;
        if (mhz < 400u || mhz > 7125u || rate_code > SDR_RATE_10M)
            return SDR5_ACK_ERR_RANGE;
        if (n_ms == 0) return SDR5_ACK_ERR_PARAM;
        if (n_ms > 400u) n_ms = 400u;
        if (sdr5_iq_dump(mhz, n_ms, rate_code, bw, lpf, gain) != 0)
            return SDR5_ACK_ERR_PARAM;
        app->redraw_full = true;
        return SDR5_ACK_OK;
    }
#ifndef CONFIG_SDR5_BOARD_MINI
    case SDR5_CMD_CELLULAR: {
        /* LTE sync/cell search; each candidate produces an S5CE result. */
        if (hcmd_u8(c, 0) == 0) {
            app->cell_active = false;
            app->cell_freq = 0;
            app->cell_gain = 0;
            app->redraw_full = true;
            return SDR5_ACK_OK;
        }
        if (app->cell_active) return SDR5_ACK_ERR_PARAM;
        app->cell_active = true;
        app->cell_step = 0;
        app->cell_done = 0;
        app->cell_nfound = 0;
        app->cell_freq = hcmd_u16(c, 1);
        app->cell_gain = hcmd_u8(c, 3);
        app->menu_open = false;
        app->redraw_full = true;
        return SDR5_ACK_OK;
    }
#endif
    default:
        return SDR5_ACK_ERR_PARAM;
    }
}

static void menu_move(int delta) {
    int count = app->menu_presets ? PRESET_COUNT : app->menu_user ? USER_SLOTS : ITEM_COUNT;
    int s = app->menu_sel + delta;
    if (s < 0) s = delta < -1 ? 0 : count - 1;
    if (s >= count) s = delta > 1 ? count - 1 : 0;
    app->menu_sel = s;
    if (s < app->menu_top) app->menu_top = s;
    if (s >= app->menu_top + MENU_LINES) app->menu_top = s - MENU_LINES + 1;
}

static void menu_stamp(void) { app->menu_last_activity = now_ms(); }

static void menu_open_as(bool presets) {
    app->menu_open = true;
    app->redraw_full = true;
    app->menu_presets = presets;
    app->menu_user = false;
    app->user_save = false;
    app->menu_sel = presets ? app->preset_idx : ITEM_PRESETS;
    app->menu_top = 0;
    menu_move(0);
    menu_stamp();
}

static void user_open(bool save) {
    app->menu_open = true;
    app->redraw_full = true;
    app->menu_presets = false;
    app->menu_user = true;
    app->user_save = save;
    app->menu_sel = 0;
    app->menu_top = 0;
    menu_move(0);
    menu_stamp();
}

static void handle_menu(encoder_t *e) {
    if (e->net || e->released) menu_stamp(); /* any interaction resets the idle timer */
    if (e->net > 0) menu_move(e->net > 2 ? 1 : e->net);
    if (e->net < 0) menu_move(e->net < -2 ? -1 : e->net);
    /* Act only on key-up. Long press = close/go back; short press = click. */
    if (!e->released) return;
    if (e->held_ms >= HOLD_LONG_MS) {
        app->menu_open = false;
        app->redraw_full = true;
        return;
    }
    if (app->menu_user) {
        int slot = app->menu_sel;
        if (app->user_save) {
            capture_current(&app->up[slot]);
            if (upres_save()) show_message("SAVED");
        } else if (app->up[slot].used) {
            apply_user_preset(&app->up[slot]);
            show_message("RECALLED");
        } else {
            show_message("EMPTY SLOT");
        }
        app->menu_open = false;
        app->menu_user = false;
        app->menu_presets = false;
        app->redraw_full = true;
        return;
    }
    {
        if (app->menu_presets) {
            app->menu_open = false;
            apply_preset(app->menu_sel);
        } else {
            switch (app->menu_sel) {
            case ITEM_PRESETS:
                menu_open_as(true);
                break;
            case ITEM_USER:
                user_open(false);
                break;
            case ITEM_SAVE:
                user_open(true);
                break;
            case ITEM_SPAN:
                app->rate_idx = (app->rate_idx + 1) % RATE_COUNT;
                for (int x = 0; x < W; x++) app->peak_db[x] = -200.0f;
                if (rate_is_sweep() && app->agc) {
                    /* Stitched spans need consistent levels across steps: run
                     * them at fixed gain (the GAIN menu still works here). */
                    app->agc = false;
                    app->gain_idx = DEFAULT_GAIN_IDX;
                    apply_gain();
                }
                build_markers();
                wf_clear();
                break;
            /* Filter-parameter changes keep the waterfall: the old rows stay so
             * you can see the effect as a transition instead of a blank reset. */
            case ITEM_BW:
                app->bw_idx = (app->bw_idx + 1) % BW_COUNT;
                sdr_bandwidth(bw_values[app->bw_idx]);
                break;
            case ITEM_LPF:
                app->lpf_idx = (app->lpf_idx + 1) % LPF_COUNT;
                sdr_lpf(lpf_values[app->lpf_idx]);
                break;
            case ITEM_DC:
                app->dc_notch = !app->dc_notch;
                break;
            case ITEM_GAIN: {
                /* Cycle: fixed steps (up to the board's max), then a MAX option
                 * (= sdr_gain_max(), only when it's above the top step), then
                 * AGC, then wrap to the lowest step. */
                unsigned count = gain_step_count();
                bool was_agc = app->agc;
                if (app->agc) {
                    app->agc = false;
                    app->gain_idx = 0;
                } else if (app->gain_idx >= GAIN_STEPS) {
                    app->agc = true; /* was at MAX */
                } else if (app->gain_idx < count - 1) {
                    app->gain_idx++; /* next fixed step */
                } else if (gain_has_max()) {
                    app->gain_idx = GAIN_STEPS; /* top step -> board MAX */
                } else {
                    app->agc = true; /* top step, no separate max */
                }
                apply_gain();
                if (app->agc != was_agc) wf_clear(); /* only on AGC<->fixed switch: the
                 * scale basis changes. A fixed-gain level change keeps the absolute
                 * scale, so the waterfall history stays valid. */
                break;
            }
            case ITEM_PEAK:
                app->peak_hold = !app->peak_hold;
                for (int x = 0; x < W; x++) app->peak_db[x] = -200.0f;
                app->redraw_full = true;
                break;
            case ITEM_REF:
                app->ref_idx = (app->ref_idx + 1) % REF_STEPS;
                app->redraw_full = true;
                break;
            case ITEM_BRIGHT:
                app->bright_idx = (app->bright_idx + 1) % BRIGHT_STEPS;
                lcd_backlight_set(bright_steps[app->bright_idx]);
                settings_save();
                break;
            case ITEM_GUARD:
                app->menu_open = false;
                set_guard_mode(!app->guard_mode);
                break;
            case ITEM_DETECT:
                app->detect = (app->detect + 1) % DET_COUNT;
                app->redraw_full = true;
                break;
            case ITEM_SCAN:
                /* Kick off an SSID scan; the main loop shows "SCANNING..." and
                 * then draws the networks on the spectrum. */
                app->menu_open = false;
                app->scan_host = false; /* a button press, not a host command */
                if (!sdr5_scan_start())
                    show_message("SCAN BUSY");
                else {
                    app->scan_active = true;
                    app->scan_have = false;
                    app->redraw_full = true;
                }
                break;
            case ITEM_CELL:
#ifdef CONFIG_SDR5_BOARD_MINI
                show_message("CELL N/A HERE"); /* the cellular decode needs the XIAO */
#else
                app->menu_open = false;
                app->cell_active = true;
                app->cell_step = 0;
                app->cell_done = 0;
                app->cell_nfound = 0;
                app->redraw_full = true;
#endif
                break;
#ifdef SDR5_ENABLE_TX
            case ITEM_TX:
                /* Only one emitter may run at a time. */
                if (!app->tx_cw && app->tx_iq) {
                    sdr5_tx_iq_stop(); app->tx_iq = false;
                    if (app->iq_tab) { free(app->iq_tab); app->iq_tab = NULL; app->iq_n = 0; }
                }
                if (!sdr5_tx_cw(app->tuned_mhz, !app->tx_cw)) {
                    show_message("TX TUNE FAILED");
                    break;
                }
                app->tx_cw = sdr5_tx_cw_active();
                app->menu_open = false;
                app->redraw_full = true;
                show_message(app->tx_cw ? "TX CW ON" : "TX CW OFF");
                sdr5_buzzer_beep(app->tx_cw ? 1800 : 900, 40);
                break;
            case ITEM_TXIQ:
                if (app->tx_iq) txiq_off();
                else if (!txiq_on(0, 0, 0, 0)) {
                    show_message("TX IQ FAILED");
                    break;
                }
                app->menu_open = false;
                app->redraw_full = true;
                show_message(app->tx_iq ? "TX IQ ON" : "TX IQ OFF");
                sdr5_buzzer_beep(app->tx_iq ? 2200 : 900, 40);
                break;
            case ITEM_TXLTE:
                if (app->tx_iq) txiq_off();
                else if (!txiq_on(3, 0, 0, 0)) {
                    show_message("TX LTE FAILED");
                    break;
                }
                app->menu_open = false;
                app->redraw_full = true;
                show_message(app->tx_iq ? "TX LTE ON" : "TX LTE OFF");
                sdr5_buzzer_beep(app->tx_iq ? 2600 : 900, 40);
                break;
#endif
            case ITEM_SOUND:
                app->sound_on = !app->sound_on;
                sdr5_buzzer_set_enabled(app->sound_on);
                settings_save();
                if (app->sound_on) sdr5_buzzer_beep(1200, 40); /* confirm it works */
                app->redraw_full = true;
                break;
            case ITEM_WF:
                /* The scale basis is unchanged, so keep the waterfall history;
                 * just reset the partial row accumulator. */
                app->wf_mode = (app->wf_mode + 1) % 3;
                app->wf_nacc = 0;
                app->redraw_full = true;
                break;
            case ITEM_SLEEP:
                sdr5_power_off();
                break;
            default:
                break;
            }
        }
    }
}

static void handle_encoder(encoder_t *e) {
    if (e->net) {
        /* 1 detent = 1 MHz. A deliberate fast turn (6+ quick detents at >= 12/s,
         * i.e. < 83 ms apart) engages 10 MHz/detent. Once engaged it stays (so
         * the next burst is already fast); it reverts to 1x after ~2 s idle. */
        uint32_t now = now_ms();
        uint32_t gap = (app->rot_last_ms == 0) ? 10000 : now - app->rot_last_ms;
        app->rot_last_ms = now;
        if (gap < 83) {
            if (app->rot_fast < 500) app->rot_fast++;
            if (app->tune_speed < 10 && app->rot_fast >= 6)
                app->tune_speed = 10;
        } else {
            app->rot_fast = 0;   /* a fresh burst needs 6 quick detents again */
        }
        set_target((int)app->target_mhz + e->net * app->tune_speed);
    }
    /* Act only on key-up. Long press = pause/resume; short press = open menu. */
    if (!e->released) return;
    if (e->held_ms >= HOLD_LONG_MS) {
        app->paused = !app->paused;
        show_message(app->paused ? "PAUSED" : "RUNNING");
        return;
    }
    if (!app->menu_open) {
        menu_open_as(false);
    }
}

void sdr5_app_run(void) {
    if (!dsp_init()) {
        ESP_LOGE(TAG, "out of memory for DSP buffers");
        abort();
    }
    sdr5_scan_init(); /* Wi-Fi SSID scan (menu + host SCAN command) */
    build_palette();
    upres_load(); /* restore the 8 user preset slots from flash */
    app->rate_idx = 4;  /* 80 MHz span (default) */
    app->bw_idx = 0;    /* WIDE (sdr_bandwidth(0) below) */
    app->lpf_idx = 1;   /* LPF 0 (not AUTO): a defined filter from the start */
    app->wf_mode = 1;   /* FAST waterfall by default (8 segments, 2-frame rows) */
    app->dc_notch = true;
    /* AGC by default: it keeps the level in view regardless of the band, and
     * the floor-tracking scale stays sensible. Users who want a stable
     * absolute scale pick a fixed gain (which uses the absolute dBFS view). */
    app->agc = true;
    app->gain_idx = DEFAULT_GAIN_IDX;
    app->ref_idx = DEFAULT_REF_IDX;
    app->bright_idx = DEFAULT_BRIGHT_IDX;
    app->floor_db = -1000.0f;
    app->redraw_full = true;
    app->tuned_mhz = app->target_mhz = presets[0].mhz;
    app->preset_idx = 0;
    app->detect = presets[0].det; /* seed the detection pattern */
    app->sound_on = true;         /* buzzer on by default */
    settings_load();              /* restore persisted brightness + sound */
    lcd_backlight_set(bright_steps[app->bright_idx]);
    sdr5_buzzer_set_enabled(app->sound_on);
    sdr_bandwidth(bw_values[app->bw_idx]); /* widest analog filter by default */
    sdr_lpf(lpf_values[app->lpf_idx]);     /* LPF 0 by default */
    sdr_tune(app->tuned_mhz);
    apply_gain();
    build_markers();
    sdr_stream_enable(false); /* streaming is off by default; only ACQUIRE starts it */
    sdr5_control_start();    /* host->device control reader (poll) */
    /* Initial battery sample so the status bar shows a value right away. */
    app->batt_mv = sdr5_battery_mv();
    app->batt_pct = sdr5_battery_percent_from_mv(app->batt_mv);
    app->batt_last_ms = now_ms();
    for (int x = 0; x < W; x++) app->peak_db[x] = -200.0f;
    ESP_LOGI(TAG, "heap free %u, largest %u", (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
             (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
    while (now_ms() - splash_ms < 2500) vTaskDelay(pdMS_TO_TICKS(20));

    encoder_t e;
    int64_t last = esp_timer_get_time();
    for (;;) {
        encoder_poll(&e);

        /* Speed-up: revert to 1x only after ~2 s of not turning the encoder. */
        if (app->tune_speed != 1 && now_ms() - app->rot_last_ms > 2000)
            app->tune_speed = 1;

        /* Tactile tick on each encoder detent (skipped during a USB session). */
        if (e.net != 0 && !app->usb_mode)
            sdr5_buzzer_click();

        /* Battery: sample every 10 s (the sense path is only enabled while
         * reading). Refresh the status bar when the value changes. */
        if (now_ms() - app->batt_last_ms >= 10000) {
            app->batt_last_ms = now_ms();
            int mv = sdr5_battery_mv();
            app->batt_mv = mv;
            app->batt_pct = sdr5_battery_percent_from_mv(mv);
            app->redraw_full = true;
        }

        /* Auto-close the menu after 10 s without any interaction. */
        if (app->menu_open && app->menu_last_activity
                && now_ms() - app->menu_last_activity > 10000) {
            app->menu_open = false;
            app->redraw_full = true;
        }

        if (app->scan_active) {
            /* A scan owns the radio; hold the last picture up and show status.
             * Handled fully below (no encoder retune, no capture). */
        } else if (app->menu_open) {
            handle_menu(&e);
        } else if (app->guard_mode) {
            if (e.released)
                set_guard_mode(false);    /* short press: exit guard */
        } else if (!app->usb_mode)
            handle_encoder(&e);
        else if (e.released) {
            if (e.held_ms >= HOLD_LONG_MS)
                menu_open_as(false); /* long press: open the menu */
            else
                set_usb_mode(false);  /* short press: exit USB mode */
        }

        sdr5_control_poll(); /* read the USB RX into the ring (no-op if nothing pending) */
        sdr5_cmd_t hcmd;
        while (sdr5_control_take(&hcmd)) sdr5_control_ack(hcmd.id, (uint8_t)apply_host_cmd(&hcmd));

        /* Wi-Fi SSID scan: it owns the radio, so no live capture meanwhile. When
         * it lands, restore the burst RX path, show the networks, and (if a host
         * asked) stream the results back as an S5S1 frame. */
        if (app->scan_active) {
            sdr5_scan_state_t st = sdr5_scan_state();
            if (st == SDR5_SCAN_DONE || st == SDR5_SCAN_ERROR) {
                app->scan_active = false;
                sdr5_scan_finish();          /* back to NULL mode + promiscuous RX */
                sdr_tune(app->tuned_mhz); /* re-establish the burst RX path */
                vTaskDelay(pdMS_TO_TICKS(20)); /* let the LO settle */
                if (st == SDR5_SCAN_DONE) {
                    app->scan_have = true;
                    char m[24];
                    snprintf(m, sizeof(m), "%d NETWORKS", sdr5_scan_count());
                    show_message(m);
                } else {
                    app->scan_have = false;
                    show_message("SCAN FAILED");
                }
                if (app->scan_host) sdr5_scan_frame(st == SDR5_SCAN_DONE ? 0 : 1);
                app->redraw_full = true;
            } else {
                app->ntext = 0;
                text_add(16, 88, 3, c_accent, "SCANNING...");
                text_add(16, 120, 1, c_dim, "LOOKING FOR WI-FI NETWORKS");
                text_add(16, 136, 1, c_dim, "2.4 GHZ + 5 GHZ");
                lcd_draw_rows(0, H, splash_row, NULL);
            }
            vTaskDelay(pdMS_TO_TICKS(5));
            continue;
        }

#ifndef CONFIG_SDR5_BOARD_MINI
        /* Cellular (LTE) scan: walk the band list, decode each on-device (slow).
         * The normal UI is frozen while it runs; a long press aborts. */
        if (app->cell_active) {
            if (e.released && e.held_ms >= HOLD_LONG_MS) {
                app->cell_active = false;
                app->redraw_full = true;
                vTaskDelay(pdMS_TO_TICKS(5));
                continue;
            }
            const int cell_steps = app->cell_freq ? 1 : CELL_BAND_COUNT;
            if (app->cell_step < cell_steps) {
                char bandlab[24];
                const char *band;
                unsigned probe_mhz;
                if (app->cell_freq) {
                    snprintf(bandlab, sizeof(bandlab), "%u MHz SINGLE", app->cell_freq);
                    band = bandlab;
                    probe_mhz = app->cell_freq;
                } else {
                    band = cell_bands[app->cell_step].band;
                    probe_mhz = cell_bands[app->cell_step].mhz;
                }
                app->ntext = 0;
                text_add(16, 40, 3, c_accent, "CELLULAR SCAN");
                text_add(16, 78, 1, c_text, band);
                text_add(16, 98, 1, c_dim, "DECODE ON DEVICE (SLOW)");
                char st[32];
                snprintf(st, sizeof(st), "STEP %d/%d  FOUND %d",
                         app->cell_step + 1, cell_steps, app->cell_nfound);
                text_add(16, 118, 1, c_dim, st);
                if (app->cell_nfound > 0) {
                    sdr5_cell_result_t *r = &app->cell_found[app->cell_nfound - 1];
                    char bb[32];
                    snprintf(bb, sizeof(bb), "PCI %d @ %u MHz", r->pci, r->freq_mhz);
                    text_add(16, 138, 1, c_peak, bb);
                    char bg[32];
                    snprintf(bg, sizeof(bg), "NID1=%d NID2=%d", r->nid1, r->nid2);
                    text_add(16, 154, 1, c_dim, bg);
                }
                lcd_draw_rows(0, H, splash_row, NULL);
                vTaskDelay(pdMS_TO_TICKS(40)); /* let the screen paint before the slow scan */

                sdr5_cell_result_t res;
                bool ran = sdr5_cell_scan(probe_mhz, app->cell_gain, &res);
                sdr5_cell_frame(&res, ran ? 0 : 1);   /* host sees every candidate */
                if (res.sss_ok && app->cell_nfound < 16)
                    app->cell_found[app->cell_nfound++] = res;
                app->cell_step++;
                app->cell_done++;
            } else {
                app->cell_active = false;
                app->cell_freq = 0;
                app->cell_gain = 0;
                app->ntext = 0;
                text_add(16, 36, 3, c_accent, "CELLULAR SCAN");
                text_add(16, 74, 2, c_text, "DONE");
                char st[24];
                snprintf(st, sizeof(st), "CELLS FOUND: %d", app->cell_nfound);
                text_add(16, 98, 1, c_dim, st);
                if (app->cell_nfound > 0) {
                    for (int i = 0; i < app->cell_nfound && i < 7; i++) {
                        sdr5_cell_result_t *r = &app->cell_found[i];
                        char bb[32];
                        snprintf(bb, sizeof(bb), "PCI %d @ %u", r->pci, r->freq_mhz);
                        text_add(16, 118 + i * 13, 1, c_peak, bb);
                    }
                } else {
                    text_add(16, 120, 1, c_dim, "NO CELLS DECODED");
                    text_add(16, 136, 1, c_dim, "TRY AGAIN OR ADJUST FREQ");
                }
                show_message("CELLULAR DONE");
                app->redraw_full = true;
            }
            vTaskDelay(pdMS_TO_TICKS(5));
            continue;
        }
#endif
        /* Host-driven capture: run the pending ACQUIRE now (blocking), then
         * return to the listening screen (or the live display if USB mode was off). */
        if (app->pending_capture) {
            app->pending_capture = false;
            do_capture();
            if (app->usb_mode) show_usb_screen();
            continue;
        }

        /* USB mode: DSP is stopped; poll the RX on a light loop so the reads
         * land in clean windows (no continuous TX or DSP to contend with). */
        if (app->usb_mode) {
            vTaskDelay(pdMS_TO_TICKS(2));
            continue;
        }

        /* Guard mode: keep capturing to detect a steady signal, but show only
         * the status (spectrum + waterfall are off). */
        if (app->guard_mode) {
            if (app->guard_detected) {
                /* Keep chirping until the user dismisses (short press exits). */
                if (now_ms() - app->buz_last_ms >= 900) {
                    app->buz_last_ms = now_ms();
                    sdr5_buzzer_alert();
                }
            } else {
                if (capture_frame()) {
                    update_scale();
                    if (app->guard_base_n < GUARD_BASE_FRAMES) {
                        /* Building the per-bin baseline (averaged spectrum line).
                         * Static spurs/peaks are folded in here, so they don't
                         * count as a signal later. */
                        for (int x = 0; x < W; x++) app->guard_base[x] += app->col_db[x];
                        if (++app->guard_base_n == GUARD_BASE_FRAMES)
                            for (int x = 0; x < W; x++) app->guard_base[x] /= GUARD_BASE_FRAMES;
                    } else {
                        /* Detect using the selected pattern. A signal frame =
                         * a run of min_bins consecutive bins rising above
                         * their baseline by margin. Then count signal-frames
                         * over a rolling window (K-in-window): window==need is
                         * "consecutive"; a wider window allows gaps (pulsed). */
                        const det_profile_t *p = &det_profiles[app->detect];
                        int run = 0, best = 0;
                        for (int x = 0; x < W; x++) {
                            if (app->col_db[x] - app->guard_base[x] > p->margin_db) {
                                if (++run > best) best = run;
                            } else {
                                run = 0;
                            }
                        }
                        bool sig = (best >= p->min_bins);
                        app->guard_ring[app->guard_ring_pos] = sig;
                        app->guard_ring_pos = (app->guard_ring_pos + 1) % DET_MAX_WIN;
                        if (app->guard_ring_n < DET_MAX_WIN) app->guard_ring_n++;
                        int win = p->window > DET_MAX_WIN ? DET_MAX_WIN : p->window;
                        int cnt = app->guard_ring_n < win ? app->guard_ring_n : win;
                        int hits = 0;
                        for (int i = 0; i < cnt; i++)
                            if (app->guard_ring[(app->guard_ring_pos - 1 - i + DET_MAX_WIN) % DET_MAX_WIN])
                                hits++;
                        if (hits >= p->need) {
                            app->guard_detected = true;
                            app->buz_last_ms = now_ms();
                            sdr5_buzzer_alert(); /* chirp: a signal is present */
                        }
                    }
                }
            }
            guard_screen_text();
            lcd_draw_rows(0, H, splash_row, NULL);
            vTaskDelay(pdMS_TO_TICKS(2));
            continue;
        }

        /* Retuning is held while an emitter runs: moving the LO mid-burst would drag
         * the emission away from the frequency the other board is watching. Stop the
         * emitter first, retune, then key again. */
        if (!rate_is_sweep() && !tx_active()) retune_if_due(e.net != 0);
        bool wf_new = false;
        int64_t tp0 = esp_timer_get_time(), tp1 = tp0, tp2 = tp0;
        /* Hold sweep sampling while the menu is open: a pass takes 100-800 ms
         * and would make menu navigation clanky. The last frame stays up (the
         * else branch keeps fill_h/peak_px consistent with it). */
        if (!app->paused && !tx_active() && !(rate_is_sweep() && app->menu_open)) {
            if (rate_is_sweep()) {
                /* Retune to the user's target if it moved, then stitch a pass. */
                bool retune_ok = true;
                if (app->target_mhz != app->tuned_mhz) {
                    if (!sdr_tune(app->target_mhz)) {
                        app->target_mhz = app->tuned_mhz;
                        show_message("OUT OF RANGE");
                        retune_ok = false;
                    } else {
                        app->tuned_mhz = app->target_mhz;
                        for (int x = 0; x < W; x++) app->peak_db[x] = -200.0f;
                        build_markers();
                        vTaskDelay(pdMS_TO_TICKS(TUNE_SETTLE_MS));
                    }
                }
                if (retune_ok) {
                    if (capture_frame()) {
                        update_scale();
                        wf_new = update_traces();
                    } else {
                        app->capture_errors++;
                        ESP_LOGW(TAG, "sweep capture failed");
                    }
                }
                tp2 = esp_timer_get_time(); /* so t_draw_us measures draw only */
            } else {
                const uint32_t *s = NULL;
                uint32_t us = 0;
                sdr_status_t st = sdr_capture(SAMPLES, rates[app->rate_idx].code, &s, &us);
                tp1 = esp_timer_get_time();
                if (st == SDR_OK) {
                    app->capture_us = us;
                    spectrum_from_samples(s, SAMPLES);
                    memcpy(app->col_db, app->cap_db, sizeof(app->col_db));
                    update_scale();
                    wf_new = update_traces();
                    tp2 = esp_timer_get_time();
                    app->t_capture_us = (uint32_t)(tp1 - tp0);
                    app->t_dsp_us = (uint32_t)(tp2 - tp1);
                } else {
                    app->capture_errors++;
                    ESP_LOGW(TAG, "capture failed: %d", (int)st);
                }
            }
        } else {
            update_scale();
            for (int x = 0; x < W; x++) {
                app->fill_h[x] = db_to_px(app->col_db[x]);
                app->peak_px[x] = app->peak_hold ? db_to_px(app->peak_db[x]) : -1;
            }
        }
        draw_frame(wf_new);
        int64_t t = esp_timer_get_time();
        app->t_draw_us = (uint32_t)(t - tp2);
        float inst = 1e6f / (float)(t - last);
        app->fps = app->fps ? app->fps + 0.1f * (inst - app->fps) : inst;
        last = t;
        static int64_t last_stats;
        if (t - last_stats >= 5000000) {
            last_stats = t;
            float top = -1000.0f;
            for (int x = 0; x < W; x++) top = app->col_db[x] > top ? app->col_db[x] : top;
            ESP_LOGI(TAG, "%u MHz span %u, gain %s %.0f, %.1f fps, capture %u us, floor %.1f dB, peak %.1f dB, errors %u"
                     " | phase: cap %u us, dsp %u us, draw %u us",
                     app->tuned_mhz, rates[app->rate_idx].span, app->agc ? "agc" : "fixed", app->snap_gain, app->fps,
                     (unsigned)app->capture_us, app->floor_db, top, (unsigned)app->capture_errors,
                     (unsigned)app->t_capture_us, (unsigned)app->t_dsp_us, (unsigned)app->t_draw_us);
        }
        vTaskDelay(1);
    }
}
