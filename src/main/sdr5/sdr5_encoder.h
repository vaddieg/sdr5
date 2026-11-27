#pragma once
#include <stdbool.h>
#include <stdint.h>

/* One poll of the EC11: quadrature steps since the last poll, plus the push
 * button state. `net` is signed detents (single detents normally); the sign is
 * inverted from the raw hardware convention so clockwise turns increase the
 * selection / tune upward. */
typedef struct {
    int net;          /* signed detents since last poll (0 if none) */
    bool pressed;     /* button went down since last poll */
    bool released;    /* button went up since last poll */
    bool down;        /* button currently held */
    uint32_t held_ms; /* press duration: live while down, full duration at key_up */
} encoder_t;

void encoder_init(void);
void encoder_poll(encoder_t *e);
