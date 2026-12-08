#ifndef SDR5_CONTROL_H
#define SDR5_CONTROL_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

/*
 * Host -> device control protocol ("S5C1"), device -> host acks ("S5A1").
 *
 * Request:  "S5C1" | cmd u8 | arglen u8 | args[arglen] | crc32 u32 LE
 *           crc over the bytes after the magic.
 * Ack:      "S5A1" | cmd u8 | status u8 | crc32 u32 LE
 *           crc over the 6 bytes before it. status 0 = OK, else error.
 *
 * Commands:
 *   SET_FREQ   0x01  arg = u32 LE centre MHz
 *   SET_SPAN   0x02  arg = u8 span index (0..8; see rates[], ascending)
 *   SET_GAIN   0x03  arg = u8 0..80 fixed, 255 = AGC
 *   SET_RUN    0x04  arg = u8 0/1
 *   SET_USB    0x07  arg = u8 0/1  enter/exit USB mode (stop DSP, listen)
 *   ACQUIRE    0x06  arg = u16 LE n_frames, u32 LE centre MHz,
 *                    u8 span index, u8 gain (0..80 or 255=AGC)
 *           The device retunes to the given parameters, then captures exactly
 *           n_frames spectrum frames and streams them as S5D1 records, then
 *           stops. Streaming is otherwise off and never runs continuously.
 */

#define SDR5_CMD_SET_FREQ   0x01
#define SDR5_CMD_SET_SPAN   0x02
#define SDR5_CMD_SET_GAIN   0x03
#define SDR5_CMD_SET_RUN    0x04
#define SDR5_CMD_SET_USB    0x07
#define SDR5_CMD_ACQUIRE    0x06

#define SDR5_ACK_OK         0
#define SDR5_ACK_ERR_PARAM  1
#define SDR5_ACK_ERR_RANGE  2

typedef struct {
    uint8_t id;
    uint8_t len;      /* number of bytes in arg[] */
    uint8_t arg[8];   /* argument bytes (little-endian) */
} sdr5_cmd_t;

void sdr5_control_start(void);        /* init the reader (call once at boot) */
int sdr5_control_poll(void);          /* one read + parse; call each main-loop iteration */
bool sdr5_control_take(sdr5_cmd_t *out); /* non-blocking pop; false if empty */
void sdr5_control_ack(uint8_t cmd, uint8_t status);

#endif
