#pragma once
/* On-device receiver API for the sdr5 front end. Implemented in
 * main/families/c5_c6_c61/receiver.c when ESP_SDR_SDR5 is defined. */
#include <stdbool.h>
#include <stdint.h>

#define SDR_MAX_SAMPLES 16380u

/* Rate codes understood by the C5 dump engine (80/40/20/10 MS/s). */
#define SDR_RATE_80M 0u
#define SDR_RATE_40M 1u
#define SDR_RATE_20M 2u
#define SDR_RATE_10M 3u

typedef enum { SDR_OK, SDR_ERR_ARGS, SDR_ERR_TIMEOUT } sdr_status_t;

/* Retune to a whole-MHz receive frequency (recalibrates the RX DC tables). */
bool sdr_tune(unsigned mhz);
unsigned sdr_frequency(void);
/* Hold or release RX recalibration. While held, sdr_tune() still retunes the
 * PLL but prepare_rx() skips the DC/gain calibration, so a stitched sweep
 * pass never pays the per-step cost. Calibration still runs once per center
 * frequency change (tunes issued outside the held region). */
void sdr_rx_cal_hold(bool hold);
/* manual=false selects the hardware AGC; code is a PHY gain index, not dB. */
bool sdr_gain_set(bool manual, unsigned code);
unsigned sdr_gain_min(void);
unsigned sdr_gain_max(void);
/* Analog filter (low-pass noise width): <0 automatic (PHY default), 0 widest,
 * else approx. MHz. On the C5 the usable range is ~11-48 MHz. */
void sdr_bandwidth(int mhz);
/* PHY/digital receive filter (C5): -1 automatic, else one of 0/4/8/12. */
bool sdr_lpf(int code);
/* One snapshot of n raw 32-bit words: bits 0-9 I, bits 10-19 -Q (both signed
 * 10-bit), bits 20-27 gain index. The buffer is reused by the next capture. */
sdr_status_t sdr_capture(unsigned n, unsigned rate_code, const uint32_t **samples, uint32_t *elapsed_us);

/* Provided by main/sdr5/sdr5_app.c */
void sdr5_early_init(void);
void sdr5_app_run(void);
