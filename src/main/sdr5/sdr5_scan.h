#pragma once
/* Wi-Fi SSID scan (2.4 GHz + 5 GHz).
 *
 * The handheld's radio is normally driven in esp-sdr's low-level "burst" RX
 * mode (raw ADC dumps). A Wi-Fi scan needs the radio in the ordinary Wi-Fi
 * RX path, so a scan temporarily hands the radio to the Wi-Fi driver. The
 * results are stored here and polled by the main loop, which then restores
 * the burst RX path (sdr5_app.c) before resuming the spectrum.
 *
 * Threading: the Wi-Fi stack fires the scan-done event in its own task; that
 * handler only copies results into a locked buffer. All radio state changes
 * (start + restore) happen on the main task. */
#include <stdbool.h>
#include <stdint.h>

/* Most APs kept from one scan. Board A has PSRAM and headroom; Board B is
 * no-PSRAM, so it keeps a smaller buffer. The S5S1 wire count is a u8 (255
 * maximum), while these board buffers deliberately use smaller limits. */
#ifdef CONFIG_SDR5_BOARD_MINI
#define SDR5_SCAN_MAX 32
#else
#define SDR5_SCAN_MAX 64
#endif

typedef struct {
    char ssid[33]; /* NUL-terminated, up to 32 chars (WIFI_SSID_MAX_LENGTH) */
    int channel;   /* Wi-Fi channel number (1-14, 36-165) */
    int freq_mhz;  /* centre frequency in MHz (0 if the channel is unknown) */
    int rssi;      /* signal level, dBm (negative) */
    int auth;      /* wifi_auth_mode_t value (encryption type) */
    bool hidden;   /* SSID was empty (hidden network) */
} sdr5_ap_t;

typedef enum {
    SDR5_SCAN_IDLE = 0,
    SDR5_SCAN_RUNNING,
    SDR5_SCAN_DONE,
    SDR5_SCAN_ERROR,
} sdr5_scan_state_t;

/* Register the Wi-Fi scan-done handler. Call once, after esp_wifi_start(). */
void sdr5_scan_init(void);

/* Start an asynchronous active scan of all channels allowed by the configured
 * regulatory domain. Returns false if a scan is already running (or the Wi-Fi
 * stack rejected the start). */
bool sdr5_scan_start(void);

/* Current state. */
sdr5_scan_state_t sdr5_scan_state(void);

/* Valid once the state is SDR5_SCAN_DONE: how many APs were found, and per-AP
 * accessors (ap() returns false for an out-of-range index). */
int sdr5_scan_count(void);
bool sdr5_scan_ap(int i, sdr5_ap_t *out);

/* Wi-Fi channel number -> centre frequency in MHz. 0 = not a supported band.
 * sdr5_channel6e_freq() uses the 6 GHz numbering (1..233, 5955..7115 MHz). */
int sdr5_channel_freq(int ch);
int sdr5_channel6e_freq(int ch);

/* Short human label for a wifi_auth_mode_t value (the encryption type). */
const char *sdr5_scan_auth_str(int auth);

/* 565 color for an SSID label by security: red = open, yellow = WPA3,
 * orange = WPA2 / other. */
uint16_t sdr5_scan_auth_color(int auth);

/* Call once after the scan lands and the burst RX path is restored: re-enables
 * promiscuous RX (disabled during the scan). Results stay readable until the
 * next scan starts. */
void sdr5_scan_finish(void);
