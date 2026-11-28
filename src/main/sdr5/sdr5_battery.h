#pragma once
#include <stdbool.h>

/* Battery level via the board's fixed 2:1 divider on GPIO6 (ADC1 channel 5).
 * No extra hardware needed — the divider is already on the XIAO-C5.
 *
 * Call sdr5_battery_init() once at startup. Returns false if the ADC can't be
 * brought up (in which case the battery APIs report "unknown"). */
bool sdr5_battery_init(void);

/* Battery voltage in mV (already scaled back up from the 2:1 divider).
 * Returns 0 if the read failed / not initialised. */
int sdr5_battery_mv(void);

/* Approximate state of charge, 0-100, from the LiPo voltage (in mV). Returns
 * -1 if mv is non-positive. */
int sdr5_battery_percent_from_mv(int mv);

/* Convenience: read the cell now and return the percentage (or -1). */
int sdr5_battery_percent(void);
