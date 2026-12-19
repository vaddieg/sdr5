// sdr5_fec.h — LTE PDSCH FEC chain (36.212): CRC-24A, QPP interleaver,
// turbo rate dematching and a Max-Log-MAP iterative turbo decoder.
//
// Pure integer, no FPU, no dynamic allocation (caller supplies PSRAM scratch).
// Mirrors tools/lte_fec_ref.py / NoModem's srsRAN integer pipeline.
#ifndef SDR5_FEC_H
#define SDR5_FEC_H

#include <stdbool.h>
#include <stdint.h>

// ---- CRC-24A (36.212 5.1.1): poly 0x1864CFB, MSB first, init 0 -----------
uint32_t sdr5_crc24a_bits(const uint8_t *bits, int nbits);
bool sdr5_crc24a_check_bits(const uint8_t *bits, int nbits);

// ---- QPP interleaver ------------------------------------------------------
// fwd[i] = pi(i), rev[pi(i)] = i. K must be a valid LTE code-block size.
int sdr5_cb_index(int K);            // index into TC_CB_SIZES, -1 if invalid
void sdr5_tc_interleave(int K, uint16_t *fwd, uint16_t *rev);

// ---- Rate dematching ------------------------------------------------------
// Circular soft buffer of 3*Kp int16 LLRs, filled by the PDSCH demapper.
typedef struct {
    int K;        // code-block info bits (incl. CRC)
    int Kp;       // padded size (nrows*32)
    int nrows;
    int ndummy;
    int Ncb;      // 3*Kp
    int jp;       // current position in the circular buffer
    int E;        // LLRs pushed so far
    int16_t *wb;  // caller-provided, 3*Kp entries, zeroed by sdr5_rm_init
} sdr5_rm_t;

void sdr5_rm_init(sdr5_rm_t *rm, int K, int rv, int16_t *wb);
// Push one received LLR (in transmission order, i.e. after rate matching).
void sdr5_rm_push(sdr5_rm_t *rm, int16_t llr);
// Unpack the accumulated soft buffer into the turbo decoder input layout
// [syst,p0,p1]*K + tail (3*(K+4) int16).
void sdr5_rm_finish(const sdr5_rm_t *rm, int16_t *llr_out);

// ---- Max-Log-MAP turbo decoder --------------------------------------------
// All internal buffers live in caller-provided scratch (PSRAM).
// Scratch size: sdr5_tdec_scratch_bytes(K).
typedef struct {
    int K;
    uint16_t *fwd, *rev;            // K each
    int32_t *beta;                  // (K+4)*8
    int32_t *syst, *app2, *p0, *p1; // K+3 each
    int32_t *app1, *ext1, *ext2;    // K+3 each
    int32_t *out;                   // K+3
    int n_iter;
} sdr5_tdec_t;

int sdr5_tdec_scratch_bytes(int K);
void sdr5_tdec_init(sdr5_tdec_t *d, int K, void *scratch);
// Load a new code block (llr = 3*(K+4) int16 in decoder input layout).
void sdr5_tdec_new_cb(sdr5_tdec_t *d, const int16_t *llr);
// Run one iteration; bits[0..K-1] = current hard decisions.
void sdr5_tdec_iteration(sdr5_tdec_t *d, uint8_t *bits);
// Run up to max_iter iterations, stopping early when CRC-24A passes.
// Returns the number of iterations used (0 if no valid CRC within max_iter),
// bits receives the hard decisions of the last iteration.
int sdr5_tdec_decode(sdr5_tdec_t *d, const int16_t *llr, int max_iter, uint8_t *bits);

#endif
