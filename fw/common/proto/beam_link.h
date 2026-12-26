/* COBS + CRC-16 framing for the Beam UART links (see beam_proto.h). Portable C, no allocation. */
#ifndef BEAM_LINK_H
#define BEAM_LINK_H

#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>
#include "beam_proto.h"

#ifdef __cplusplus
extern "C" {
#endif

/* max encoded frame incl. delimiter: COBS overhead 1 + ceil(n/254), plus the 0x00 */
#define BEAM_RAW_MAX (2 + BEAM_MAX_BODY + 2)
#define BEAM_WIRE_MAX (BEAM_RAW_MAX + BEAM_RAW_MAX / 254 + 2)

uint16_t beam_crc16(const uint8_t *p, size_t n);   /* CRC-16/CCITT-FALSE */
size_t beam_cobs_encode(const uint8_t *in, size_t n, uint8_t *out);   /* no delimiter */
/* returns decoded length or -1 on malformed input */
int beam_cobs_decode(const uint8_t *in, size_t n, uint8_t *out, size_t out_max);

/* Build a complete wire frame (COBS + trailing 0x00). Returns bytes written to out. */
size_t beam_frame_build(uint8_t type, uint8_t seq, const void *body, size_t body_len, uint8_t *out);

typedef struct {
    uint8_t type, seq;
    uint8_t len;
    uint8_t body[BEAM_MAX_BODY];
} beam_msg_t;

typedef struct {
    uint8_t buf[BEAM_WIRE_MAX];
    size_t n;
    bool overflow;
    uint32_t ok, crc_err, cobs_err, ovf;
    uint8_t last_seq;
    uint32_t seq_gaps;
} beam_rx_t;

void beam_rx_init(beam_rx_t *rx);
/* Feed one byte; returns true when *msg holds a valid frame. */
bool beam_rx_byte(beam_rx_t *rx, uint8_t b, beam_msg_t *msg);

#ifdef __cplusplus
}
#endif
#endif
