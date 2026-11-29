#pragma once
/* sdr5 passive buzzer: driven with LEDC PWM on SDR5_BUZZER (see sdr5_board.h).
 * One buzzer lead to 3V3, the other to the GPIO. The tone is the PWM
 * frequency; 50% duty. Uses LEDC TIMER_1/CHANNEL_1 (the backlight owns
 * TIMER_0/CHANNEL_0). */

#include <stdbool.h>
#include <stdint.h>

void sdr5_buzzer_init(void);            /* configure the PWM channel (idempotent) */
void sdr5_buzzer_set_enabled(bool on);  /* gate all sounds (menu SOUND on/off) */
void sdr5_buzzer_off(void);             /* silence */
void sdr5_buzzer_beep(uint32_t freq_hz, uint32_t ms); /* play a tone, then silence */
void sdr5_buzzer_click(void);           /* a very short tick (encoder detent) */
void sdr5_buzzer_alert(void);           /* a short two-tone "detected" chirp */
