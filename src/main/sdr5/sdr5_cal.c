/* Receiver calibration from a 50-ohm terminator (see sdr5_cal.h).
 *
 * Everything here is arithmetic on levels the app DSP already produces: median
 * floor, DC magnitude, rail-pinned sample count, strongest non-DC peak. The
 * interesting part is turning those point measurements into tables: gain dB
 * steps from floor differences, flatness per RX band, a safe-gain limit from
 * clipping, and an internal-spur list from tones that survive every gain state
 * at the same absolute frequency. */
#include <math.h>
#include <string.h>
#include <stdlib.h>

#include "nvs.h"
#include "nvs_flash.h"
#include "sdr5_cal.h"

const unsigned sdr5_cal_freqs[SDR5_CAL_NF] = {
    /* band 0 (PHY RX band below ~4 GHz) */
    420, 700, 900, 1200, 1500, 1800, 2100, 2400, 2600, 3000, 3500,
    /* band 1 (above ~4 GHz, the band whose DC calibration we rewrote) */
    4200, 4500, 5000, 5300, 5600, 5980,
};

/* Quantized peak list, kept static and small: the C5 link guard limits BSS
 * (sram_guard.ld asserts _bss_end below the RF dump region), so no big float
 * arrays here. */
typedef struct { uint16_t mhz; int8_t db; } pk_t;
static pk_t pk[SDR5_CAL_NF][SDR5_CAL_NG];
static bool pk_have[SDR5_CAL_NF][SDR5_CAL_NG];

static sdr5_cal_t work;   /* the pass being measured */
static sdr5_cal_t table;  /* the stored/loaded result
                           * (420 B static: the app_t heap block stays untouched) */
static bool have_table;

static int clamp_i(int v, int lo, int hi) { return v < lo ? lo : v > hi ? hi : v; }

static int cmp_float_p(const void *a, const void *b) {
    float x = *(const float *)a, y = *(const float *)b;
    return (x > y) - (x < y);
}

static int cmp_pk_p(const void *a, const void *b) {
    int x = ((const pk_t *)a)->mhz, y = ((const pk_t *)b)->mhz;
    return (x > y) - (x < y);
}

static int cmp_spur_p(const void *a, const void *b) {
    int x = ((const sdr5_spur_t *)a)->db, y = ((const sdr5_spur_t *)b)->db;
    return (y > x) - (y < x); /* descending by level */
}

static bool band_of(unsigned mhz) { return mhz >= SDR5_CAL_BAND1_MHZ; }

sdr5_cal_t *sdr5_cal_begin(int nfft, int rate_idx, int bw_idx, int lpf_idx, int gain_ref) {
    memset(&work, 0, sizeof(work));
    memset(pk_have, 0, sizeof(pk_have));
    for (int f = 0; f < SDR5_CAL_NF; f++)
        for (int g = 0; g < SDR5_CAL_NG; g++)
            work.floor_db[f][g] = INT16_MIN; /* INT16_MIN = this point was not measured */
    work.magic = SDR5_CAL_MAGIC;
    work.ver = SDR5_CAL_VER;
#ifdef CONFIG_SDR5_BOARD_MINI
    work.board = 1;
#else
    work.board = 0;
#endif
    work.nfft = (uint8_t)nfft;
    work.rate_idx = (uint8_t)rate_idx;
    work.bw_idx = (uint8_t)bw_idx;
    work.lpf_idx = (uint8_t)lpf_idx;
    work.gain_ref = (uint8_t)gain_ref;
    work.safe_gain = 0;
    return &work;
}

void sdr5_cal_point(int gi, int fi, float floor_db, float lo_db, float clip_pct,
                    float peak_db, unsigned peak_mhz) {
    if (gi < 0 || gi >= SDR5_CAL_NG || fi < 0 || fi >= SDR5_CAL_NF) return;
    work.floor_db[fi][gi] = (int16_t)clamp_i(lroundf(floor_db * 10.0f), -3000, 3000);
    work.lo_db[gi] = (int8_t)clamp_i(lroundf(lo_db), -128, 127);
    work.clip_pct[gi] = (uint8_t)clamp_i(lroundf(clip_pct), 0, 100);
    pk[fi][gi].mhz = (uint16_t)clamp_i((int)peak_mhz, 0, 65535);
    pk[fi][gi].db = (int8_t)clamp_i(lroundf(peak_db), -128, 127);
    pk_have[fi][gi] = true;
}

/* Median of the measured floor differences against the reference gain state:
 * floor(power) at a fixed terminated input moves exactly with gain, so this
 * difference is the gain step in dB. */
static void derive_gain_db(void) {
    int g = work.gain_ref;
    for (int gi = 0; gi < SDR5_CAL_NG; gi++) {
        float d[SDR5_CAL_NF];
        int n = 0;
        for (int f = 0; f < SDR5_CAL_NF; f++) {
            if (work.floor_db[f][gi] == INT16_MIN || work.floor_db[f][g] == INT16_MIN) continue;
            d[n++] = (float)(work.floor_db[f][gi] - work.floor_db[f][g]) * 0.1f;
        }
        if (!n) { work.gain_db[gi] = 0; continue; }
        qsort(d, n, sizeof(float), cmp_float_p);
        work.gain_db[gi] = (int8_t)clamp_i(lroundf(d[n / 2]), -128, 127);
    }
}

/* Floor spread inside each RX band at the reference gain: 0 dB means the chain
 * is flat across the band, 8 dB means the band edges sit 8 dB higher than the
 * middle (the sweep seam/floor-rise the wide spans show). */
static void derive_flat(void) {
    int g = work.gain_ref;
    for (int b = 0; b < 2; b++) {
        int lo = 10000, hi = -10000;
        for (int f = 0; f < SDR5_CAL_NF; f++) {
            if (band_of(sdr5_cal_freqs[f]) != (b == 1) || work.floor_db[f][g] == INT16_MIN) continue;
            int v = work.floor_db[f][g] / 10;
            if (v < lo) lo = v;
            if (v > hi) hi = v;
        }
        work.flat_db[b] = (int8_t)(hi > lo ? clamp_i(hi - lo, 0, 127) : 0);
    }
    float med[SDR5_CAL_NF];
    int n = 0;
    for (int f = 0; f < SDR5_CAL_NF; f++)
        if (work.floor_db[f][g] != INT16_MIN) med[n++] = (float)work.floor_db[f][g] * 0.1f;
    if (n) {
        qsort(med, n, sizeof(float), cmp_float_p);
        work.ref_floor = (int8_t)clamp_i(lroundf(med[n / 2]), -128, 127);
    }
}

/* Highest gain index whose noise stays off the ADC rails. The PHY ladder is not
 * monotonic (band 0 runs {64,100,93,94,107,119,124,125,127}), so clipping can
 * appear at a middle step and vanish at the next: take the highest clean index
 * rather than the first dirty one. */
static void derive_safe_gain(void) {
    int best = -1;
    for (int gi = 0; gi < SDR5_CAL_NG; gi++)
        if (work.clip_pct[gi] <= SDR5_CAL_CLIP_SAFE) best = gi;
    work.safe_gain = (uint8_t)(best < 0 ? 0 : best);
}

/* Internal spurs: for every frequency point, group the strongest peaks across
 * gain states. A tone the board itself generates stays at the same absolute MHz
 * whatever the gain is, so it lands in one group of many entries; noise peaks
 * move and never reach the required sighting count. A real external signal does
 * not repeat across gain states either (with a terminator connected there is
 * nothing external left at all). */
static void derive_spurs(void) {
    work.spur_n = 0;
    for (int f = 0; f < SDR5_CAL_NF; f++) {
        pk_t list[SDR5_CAL_NG];
        int n = 0;
        for (int g = 0; g < SDR5_CAL_NG; g++) {
            if (!pk_have[f][g] || pk[f][g].db < SDR5_CAL_SPUR_DB) continue;
            list[n++] = pk[f][g];
        }
        if (n < SDR5_CAL_SPUR_SEES) continue;
        qsort(list, n, sizeof(pk_t), cmp_pk_p);
        int i = 0;
        while (i < n) {
            int j = i, sum = list[i].mhz, top = list[i].db;
            while (j + 1 < n && list[j + 1].mhz - list[i].mhz <= 2) {
                j++;
                sum += list[j].mhz;
                if (list[j].db > top) top = list[j].db;
            }
            int seen = j - i + 1;
            if (seen >= SDR5_CAL_SPUR_SEES) {
                unsigned mhz = (unsigned)(sum / seen);
                int at = -1;
                for (int k = 0; k < (int)work.spur_n; k++)
                    if ((int)work.spur[k].mhz - (int)mhz <= 2 && (int)mhz - (int)work.spur[k].mhz <= 2) {
                        at = k;
                        break;
                    }
                if (at >= 0) { /* same tone seen from neighbouring centers: merge */
                    if (top > work.spur[at].db) work.spur[at].db = (int8_t)top;
                    work.spur[at].sees = (uint8_t)(work.spur[at].sees + seen);
                } else if (work.spur_n < SDR5_CAL_SPUR_MAX) {
                    work.spur[work.spur_n].mhz = (uint16_t)mhz;
                    work.spur[work.spur_n].db = (int8_t)top;
                    work.spur[work.spur_n].sees = (uint8_t)seen;
                    work.spur_n++;
                }
            }
            i = j + 1;
        }
    }
    if (work.spur_n > 1)
        qsort(work.spur, work.spur_n, sizeof(sdr5_spur_t), cmp_spur_p);
}

void sdr5_cal_finish(void) {
    derive_gain_db();
    derive_flat();
    derive_safe_gain();
    derive_spurs();
}

bool sdr5_cal_store(void) {
    nvs_handle_t h;
    if (nvs_open("sdr5", NVS_READWRITE, &h) != ESP_OK) return false;
    esp_err_t e = nvs_set_blob(h, "cal", &work, sizeof(work));
    if (e == ESP_OK) e = nvs_commit(h);
    nvs_close(h);
    if (e != ESP_OK) return false;
    table = work;
    have_table = true;
    return true;
}

void sdr5_cal_load(void) {
    nvs_handle_t h;
    if (nvs_open("sdr5", NVS_READONLY, &h) != ESP_OK) return;
    size_t len = sizeof(table);
    sdr5_cal_t t;
    bool ok = nvs_get_blob(h, "cal", &t, &len) == ESP_OK && len == sizeof(t)
              && t.magic == SDR5_CAL_MAGIC && t.ver == SDR5_CAL_VER;
    nvs_close(h);
    /* The numbers belong to the board that measured them: Board B has no
     * terminator option, so a table stored elsewhere must never be applied. */
    if (!ok) return;
#ifdef CONFIG_SDR5_BOARD_MINI
    if (t.board != 1) return;
#else
    if (t.board != 0) return;
#endif
    table = t;
    have_table = true;
}

const sdr5_cal_t *sdr5_cal_table(void) { return have_table ? &table : NULL; }

int sdr5_cal_safe_gain(void) { return have_table ? (int)table.safe_gain : -1; }

/* Floor at any whole MHz: linear between the two nearest calibration points.
 * False when either side is missing (a pass interrupted halfway). */
bool sdr5_cal_floor_db(unsigned mhz, int gi, float *out) {
    if (!have_table || gi < 0 || gi >= SDR5_CAL_NG) return false;
    int a = -1, b = -1;
    for (int f = 0; f < SDR5_CAL_NF; f++) {
        if (sdr5_cal_freqs[f] <= mhz) a = f;
        if (sdr5_cal_freqs[f] >= mhz && b < 0) b = f;
    }
    if (a < 0 || b < 0) return false;
    float fa = table.floor_db[a][gi], fb = table.floor_db[b][gi];
    if (fa == INT16_MIN || fb == INT16_MIN) return false;
    int span = (int)sdr5_cal_freqs[b] - (int)sdr5_cal_freqs[a];
    float t = span > 0 ? (float)((int)mhz - (int)sdr5_cal_freqs[a]) / (float)span : 0.0f;
    *out = (fa + t * (fb - fa)) * 0.1f;
    return true;
}

bool sdr5_cal_is_spur(unsigned mhz, int tol_mhz) {
    if (!have_table) return false;
    for (int i = 0; i < (int)table.spur_n; i++) {
        int d = (int)table.spur[i].mhz - (int)mhz;
        if (d < 0) d = -d;
        if (d <= tol_mhz) return true;
    }
    return false;
}
