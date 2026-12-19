// sib1_phy_c_test.c — host validation of the on-device SIB1 PDSCH decoder
// (sdr5_cell_decode_sib1) against a capture rendered by tools/sib1_phy_sim.py.
//
// Includes sdr5_cell.c directly so the static test hook can load s_iq/s_n and
// the MIB anchor without pulling in the ESP-IDF receiver.
//
// Build: cc -std=c11 -O2 -Wall -Wextra -I tools/host_stubs -I src/main/sdr5 \
//            tools/sib1_phy_c_test.c src/main/sdr5/sdr5_fec.c src/main/sdr5/sdr5_sib1.c \
//            -o /tmp/sib1_phy_c_test -lm
// Run:   /tmp/sib1_phy_c_test /tmp/sib1_phy_vectors.bin
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_heap_caps.h"

// Stubs for the receiver API referenced by sdr5_cell.c.
#include "sdr5_rx.h"
bool sdr_tune(unsigned mhz) { (void)mhz; return false; }
unsigned sdr_frequency(void) { return 0; }
void sdr_rx_cal_hold(bool hold) { (void)hold; }
bool sdr_gain_set(bool manual, unsigned code) { (void)manual; (void)code; return true; }
unsigned sdr_gain_min(void) { return 0; }
unsigned sdr_gain_max(void) { return 0; }
void sdr_bandwidth(int mhz) { (void)mhz; }
bool sdr_lpf(int code) { (void)code; return true; }
sdr_status_t sdr_capture(unsigned n, unsigned rate_code, const uint32_t **samples, uint32_t *elapsed_us) {
    (void)n; (void)rate_code; (void)samples; (void)elapsed_us; return SDR_ERR_TIMEOUT;
}
void sdr5_early_init(void) {}
void sdr5_app_run(void) {}
void sdr5_dbg(const char *fmt, ...) {
    va_list ap; va_start(ap, fmt); vprintf(fmt, ap); va_end(ap);
}

#include "sdr5_cell.c"

static int read_exact(FILE *f, void *p, size_t n) { return fread(p, 1, n, f) == n; }

int main(int argc, char **argv)
{
    const char *path = argc > 1 ? argv[1] : "/tmp/sib1_phy_vectors.bin";
    FILE *f = fopen(path, "rb");
    if (!f) { perror(path); return 1; }
    int n_samples, anchor, nb_prb, pci, sfn;
    if (!read_exact(f, &n_samples, 4) || !read_exact(f, &anchor, 4) ||
        !read_exact(f, &nb_prb, 4) || !read_exact(f, &pci, 4) ||
        !read_exact(f, &sfn, 4)) { fprintf(stderr, "bad header\n"); return 1; }
    s_iq = malloc((size_t)n_samples * 2 * sizeof(int16_t));
    if (!s_iq) { fprintf(stderr, "oom\n"); return 1; }
    if (!read_exact(f, s_iq, (size_t)n_samples * 2 * sizeof(int16_t))) {
        fprintf(stderr, "truncated samples\n"); return 1;
    }
    fclose(f);
    s_n = n_samples;
    s_rate_mhz = 10;
    s_mib_anchor5 = anchor;
    s_mib_ports = 1;

    sdr5_cell_result_t out;
    memset(&out, 0, sizeof(out));
    out.pci = pci;
    out.mib_ok = true;
    out.bw_rbs = nb_prb;
    out.sync_ok = true;
    out.sss_ok = true;
    out.nid1 = pci / 3;
    out.nid2 = pci % 3;

    int ok = sdr5_cell_decode_sib1(&out) ? 1 : 0;
    printf("decode=%d plmn_ok=%d mcc=%03d mnc=%d (want 310/260)\n",
           ok, (int)out.plmn_ok, out.mcc, out.mnc);
    free(s_iq);
    return (out.plmn_ok && out.mcc == 310 && out.mnc == 260) ? 0 : 1;
}
