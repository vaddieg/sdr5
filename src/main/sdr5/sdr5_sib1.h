// sdr5_sib1.h — SIB1 UPER parser (pure integer, no deps).
//
// Layout reference: 36.331 SIB1, UPER (X.691), validated byte-for-byte
// against asn1tools (Wireshark's engine) via tools/gen_sib1_vectors.py.
//
// Key UPER rules used:
//  - SEQUENCE: presence bits for all OPTIONAL members come FIRST, in
//    declaration order, then the present members in order.
//  - SEQUENCE OF SIZE(min..max): length field = (count - min) in
//    bit_length(max - min) bits.
//  - ENUMERATED with extension marker: 1 marker bit + bit_length(n-1).
//  - MCC/MNC digits: 4-bit BCD.
#ifndef SDR5_SIB1_H
#define SDR5_SIB1_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define SDR5_SIB1_MAX_PLMNS 6

typedef struct {
    bool ok;             // decode succeeded (valid SIB1, sane fields)
    uint8_t n_plmn;
    uint16_t mcc[SDR5_SIB1_MAX_PLMNS]; // expanded (inherited) MCC
    uint16_t mnc[SDR5_SIB1_MAX_PLMNS];
    uint8_t  mnc_digits[SDR5_SIB1_MAX_PLMNS]; // 2 or 3
    uint16_t tac;
    uint32_t cell_id;    // 28-bit E-UTRA cell identity
    bool     barred;     // true = barred
    bool     intra_freq_resel; // true = allowed
    bool     csg_indication;
    uint32_t csg_id;     // valid if csg_indication
    int8_t   q_rx_lev_min; // dBm
    int8_t   q_rx_lev_min_offset; // dB, 0 = absent
    int8_t   p_max;      // dBm, -128 = absent
    uint8_t  band;       // 1..64
    uint8_t  si_window_ms; // 1/2/5/10/15/20/40
    uint8_t  si_period_frames; // 8..512
    uint8_t  value_tag;  // 0..31
    uint8_t  n_sib;      // SIBs in schedulingInfoList[0]
    uint8_t  sibs[16];   // SIB numbers (3..16)
} sdr5_sib1_info_t;

// Decode a SIB1 transport block (RBs already descrambled/turbo-decoded).
// The first two bits must be message=0, c1=1 (systemInformationBlockType1).
bool sdr5_sib1_decode(const uint8_t *data, size_t len, sdr5_sib1_info_t *out);

#endif
