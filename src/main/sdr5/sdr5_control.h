/* Host -> device control channel (Phase 2). The desktop app sends small
 * command frames and receives one-ack replies.
 *
 * Host -> device ("S5C1"):
 *   magic 'S5C1' | cmd u8 | arglen u8 | args[arglen] | crc32 u32  (LE)
 *   crc32 over magic..args.
 *
 * Commands:
 *   0x01 SET_FREQ   arg: u32 LE center frequency in MHz
 *   0x02 SET_SPAN   arg: u8  index into the fixed span set (0=80 .. 5=1 MHz)
 *   0x03 SET_GAIN   arg: u8  fixed gain 0..80, or 255 for AGC
 *   0x04 SET_RUN    arg: u8  0 = pause, 1 = run
 *   0x05 SET_STREAM arg: u8  0 = off, 1 = on
 *
 * Device -> host ack ("S5A1"):
 *   magic 'S5A1' | cmd u8 | status u8 | crc32 u32  (LE)   status: 0 ok, 1 unknown, 2 bad range
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint8_t id;   /* command id (0x01..0x05) */
    uint32_t a;   /* primary argument */
    uint16_t b;   /* secondary argument (if any) */
    uint32_t c;   /* tertiary argument (if any) */
} sdr5_cmd_t;

#define SDR5_CMD_SET_FREQ   0x01
#define SDR5_CMD_SET_SPAN   0x02
#define SDR5_CMD_SET_GAIN   0x03
#define SDR5_CMD_SET_RUN    0x04
#define SDR5_CMD_SET_STREAM 0x05

bool sdr5_control_start(void);        /* start the reader task (call once at boot); true on success */
bool sdr5_control_take(sdr5_cmd_t *out); /* non-blocking pop; false if empty */
void sdr5_control_ack(uint8_t cmd, uint8_t status);
bool sdr5_control_read_seen(void); /* diagnostics: has the reader task read any bytes? */
