/* CPU-paced I/Q transmit on the ESP32-C5. See sdr5_tx_iq.h for how the injection
 * was found and what each register does.
 */
#include "sdr5_tx_iq.h"

#include <math.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_cpu.h"
#include "riscv/rv_utils.h"
#include "sdr5_rx.h"
#include "sdr5_tx.h"

#if CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ != 240 || CONFIG_PM_ENABLE
#error "paced I/Q transmit needs a fixed 240 MHz CPU clock with power management off"
#endif

/* The vendor blob exports this; IDF keeps it private. It clears bit 18 of
 * 0x600a041c and 0x600a0420 (tone generator off), sets bits 1..0 of 0x600a040c, and
 * tail-calls phy_dac_scale_set(1), which writes 0xFF into the I (bits 23..16) and Q
 * (bits 15..8) scale fields of 0x600a0c04 - full DAC scaling. So the TX chain stays
 * powered and the sample amplitude is whatever the injected words say. */
extern void phy_stop_tx_tone(uint32_t arg);

#define TXDC_REG      0x600a0c08u /* one packed IQ10 sample per write, plus control bits */
#define TXDC_INJECT   (1u << 26)   /* manual injection instead of the Wi-Fi TX FSM */
#define TXDC_WORD_MASK 0x000fffffu

#define TXIQ_CHUNK_MS 4  /* interrupt-free emit per chunk; then yield for TXIQ_GAP_MS */
#define TXIQ_CHUNK_MAX_MS 6 /* upper bound for one interrupt-free chunk */
#define TXIQ_GAP_MS   2

static volatile bool running;
static bool active;
static uint32_t reg_original, reg_control, step_cycles;
static const uint32_t *words;
static unsigned word_count, chunk_samples;
static portMUX_TYPE txiq_mux = portMUX_INITIALIZER_UNLOCKED;

static inline uint32_t reg_rd(unsigned a) { return *(volatile uint32_t *)a; }
static inline void reg_wr(unsigned a, uint32_t v) { *(volatile uint32_t *)a = v; }

/* Emitting runs with interrupts off, so everything called here stays in IRAM. The
 * word table may live in rodata (flash): reading flash while interrupts are masked
 * is safe here, because the flash driver masks interrupts itself during writes, so
 * no write can be in flight while our critical section runs. */
static void IRAM_ATTR txiq_task(void *arg) {
    const uint32_t control = reg_control, step = step_cycles;
    const uint32_t *w = words;
    const unsigned n = word_count, chunk = chunk_samples;
    unsigned j = 0;
    while (running) {
        taskENTER_CRITICAL(&txiq_mux);
        uint32_t target = esp_cpu_get_cycle_count() + step; /* full interval for setup */
        for (unsigned c = 0; c < chunk && running; c++) {
            uint32_t now;
            do { now = esp_cpu_get_cycle_count(); } while ((int32_t)(now - target) < 0);
            reg_wr(TXDC_REG, control | (w[j] & TXDC_WORD_MASK));
            target += step;
            if (++j == n) j = 0;    /* the table is cyclic, so wrapping is seamless */
        }
        taskEXIT_CRITICAL(&txiq_mux);
        /* Yield so the tick, flash and USB drivers run; the baseband register keeps
         * the last sample during the gap (a short, low-level gap, not a reversion). */
        vTaskDelay(pdMS_TO_TICKS(TXIQ_GAP_MS));
    }
    reg_wr(TXDC_REG, reg_original); /* hand the baseband back to the PHY */
    running = false;
    vTaskDelete(NULL);
}

bool sdr5_tx_iq_start(unsigned mhz, const uint32_t *tab, unsigned n, unsigned rate_hz) {
    if (running || !tab || n == 0) return false;
    /* Rates the CPU can pace at 240 MHz: 250k..6M leaves at least 40 cycles/sample. */
    if (rate_hz < 250000u || rate_hz > 6000000u) return false;
    /* Power the chain with the tone generator, then let the tone generator go while
     * the chain stays powered and the DAC is at full scale. */
    if (!sdr5_tx_chain_on(mhz)) return false;
    phy_stop_tx_tone(1);

    reg_original = reg_rd(TXDC_REG);
    /* Keep the upper control bits (bit 25 is the band/IQ swap the PHY picked for this
     * band) and enable injection. */
    reg_control = (reg_original & ~TXDC_WORD_MASK) | TXDC_INJECT;
    step_cycles = 240000000u / rate_hz;
    words = tab;
    word_count = n;
    /* Chunk boundaries must fall on WHOLE periods of the word table. The emitted
     * waveform has to stay periodic in real time: with a 4 ms chunk running against a
     * 5 ms / 15000-sample LTE table, the burst arrived chopped at a boundary that is
     * not a multiple of its period, and the sync repetition vanished entirely (the
     * PSS peak was ~2300x the mean but periodicity was ~0). Round the chunk to whole
     * periods, preferring at least TXIQ_CHUNK_MS but never exceeding
     * TXIQ_CHUNK_MAX_MS; a table longer than the cap emits one whole period per
     * chunk, since breaking periodicity is worse than a longer masked section. */
    unsigned want = TXIQ_CHUNK_MS * rate_hz / 1000u;
    unsigned periods = want / n;
    if (periods == 0) periods = 1;
    chunk_samples = periods * n;
    unsigned cap = TXIQ_CHUNK_MAX_MS * rate_hz / 1000u;
    while (chunk_samples > cap && periods > 1) {
        periods--;
        chunk_samples = periods * n;
    }
    running = true;
    active = true;
    if (xTaskCreate(txiq_task, "sdr5txiq", 2048, NULL, 6, NULL) != pdPASS) {
        running = false; active = false;
        reg_wr(TXDC_REG, reg_original);
        sdr5_tx_chain_off(mhz);
        return false;
    }
    return true;
}

void sdr5_tx_iq_stop(void) {
    if (!active) return;
    running = false;
    /* Wait for the chunk to finish (a few ms) so the register restore has happened
     * before the chain is powered down. */
    for (int i = 0; i < 40 && running; i++) vTaskDelay(pdMS_TO_TICKS(50));
    sdr5_tx_chain_off(0);
    active = false;
    words = NULL;
    /* Keep the SRAM staging buffer for the next burst (re-allocating 120 KB each
     * time would fragment the heap). It is freed only when the app shuts down. */
}

bool sdr5_tx_iq_active(void) { return active; }

static uint32_t pack10(long i, long q) {
    /* Measured on air (Board B emitting at 2500 MHz, Board A receiving at
     * 2502 MHz): a tone built as an analytic signal - I = sin, Q = cos, so it sits
     * at +500 kHz - arrived at 2499.47 MHz, i.e. below the carrier, and the
     * +1.2 MHz tone arrived at 2498.75 MHz. The TX path therefore inverts Q, exactly
     * as the RX dump stores Q negated: one convention on both sides. Negating Q
     * here makes the emitted spectrum match what the caller describes. */
    q = -q;
    if (i > 511) i = 511;
    if (i < -512) i = -512;
    if (q > 511) q = 511;
    if (q < -512) q = -512;
    return ((uint32_t)i & 0x3FFu) | (((uint32_t)q & 0x3FFu) << 10);
}

unsigned sdr5_tx_iq_build_comb(uint32_t *out, unsigned cap, unsigned rate_hz,
                               unsigned tone1_khz, unsigned tone2_khz,
                               unsigned amp1, unsigned amp2) {
    /* One millisecond of samples: the table then repeats at 1 kHz, and whole
     * multiples of 1 kHz fit an integer number of cycles inside it, so chunk
     * boundaries are seamless (no click, no sidebands). */
    unsigned n = rate_hz / 1000u;
    if (n > cap) n = cap;
    if (n == 0) return 0;
    const double f1 = tone1_khz * 1000.0, f2 = tone2_khz * 1000.0;
    for (unsigned j = 0; j < n; j++) {
        double t = (double)j / (double)rate_hz;
        /* Analytic signal (positive frequencies only, I = sin, Q = cos): whatever the
         * receiver reports on the other side of centre tells us how the TX path maps
         * Q, because a negated Q mirrors the spectrum to negative frequencies. */
        double i = amp1 * sin(2.0 * M_PI * f1 * t) + amp2 * sin(2.0 * M_PI * f2 * t);
        double q = amp1 * cos(2.0 * M_PI * f1 * t) + amp2 * cos(2.0 * M_PI * f2 * t);
        out[j] = pack10(lround(i), lround(q));
    }
    return n;
}

unsigned sdr5_tx_iq_build_tone(uint32_t *out, unsigned cap, unsigned rate_hz,
                               unsigned khz, unsigned amp) {
    unsigned n = rate_hz / 1000u; /* 1 ms, seamless when repeated (1 kHz grid) */
    if (n > cap) n = cap;
    if (n == 0) return 0;
    const double f = khz * 1000.0;
    for (unsigned j = 0; j < n; j++) {
        double t = (double)j / (double)rate_hz;
        out[j] = pack10(lround(amp * sin(2.0 * M_PI * f * t)),
                        lround(amp * cos(2.0 * M_PI * f * t)));
    }
    return n;
}

unsigned sdr5_tx_iq_build_dc(uint32_t *out, unsigned cap, int i, int q) {
    /* A shorter table is fine: the value never changes, so repeats are trivially
     * seamless. 1 ms keeps the table small on the board without PSRAM. */
    unsigned n = cap; if (n > 3000) n = 3000;
    uint32_t w = pack10(i, q);
    for (unsigned j = 0; j < n; j++) out[j] = w;
    return n;
}
