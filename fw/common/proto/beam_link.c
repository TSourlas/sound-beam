#include "beam_link.h"

#include <string.h>

uint16_t beam_crc16(const uint8_t *p, size_t n)
{
    uint16_t crc = 0xFFFF;
    while (n--) {
        crc ^= (uint16_t)(*p++) << 8;
        for (int i = 0; i < 8; i++) crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
    }
    return crc;
}

size_t beam_cobs_encode(const uint8_t *in, size_t n, uint8_t *out)
{
    size_t code_i = 0, o = 1;
    uint8_t code = 1;
    for (size_t i = 0; i < n; i++) {
        if (in[i] == 0) {
            out[code_i] = code;
            code_i = o++;
            code = 1;
        } else {
            out[o++] = in[i];
            if (++code == 0xFF) {
                out[code_i] = code;
                code_i = o++;
                code = 1;
            }
        }
    }
    out[code_i] = code;
    return o;
}

int beam_cobs_decode(const uint8_t *in, size_t n, uint8_t *out, size_t out_max)
{
    size_t i = 0, o = 0;
    while (i < n) {
        uint8_t code = in[i++];
        if (code == 0) return -1;
        for (uint8_t k = 1; k < code; k++) {
            if (i >= n || o >= out_max || in[i] == 0) return -1;
            out[o++] = in[i++];
        }
        if (code != 0xFF && i < n) {
            if (o >= out_max) return -1;
            out[o++] = 0;
        }
    }
    return (int)o;
}

size_t beam_frame_build(uint8_t type, uint8_t seq, const void *body, size_t body_len, uint8_t *out)
{
    uint8_t raw[BEAM_RAW_MAX];
    if (body_len > BEAM_MAX_BODY) body_len = BEAM_MAX_BODY;
    raw[0] = type;
    raw[1] = seq;
    if (body_len) memcpy(raw + 2, body, body_len);
    uint16_t crc = beam_crc16(raw, 2 + body_len);
    raw[2 + body_len] = (uint8_t)crc;
    raw[3 + body_len] = (uint8_t)(crc >> 8);
    size_t n = beam_cobs_encode(raw, 4 + body_len, out);
    out[n++] = 0x00;
    return n;
}

void beam_rx_init(beam_rx_t *rx) { memset(rx, 0, sizeof(*rx)); }

bool beam_rx_byte(beam_rx_t *rx, uint8_t b, beam_msg_t *msg)
{
    if (b != 0x00) {
        if (rx->n < sizeof rx->buf) rx->buf[rx->n++] = b;
        else rx->overflow = true;
        return false;
    }
    /* delimiter: decode what we have */
    bool good = false;
    if (rx->overflow) {
        rx->ovf++;
    } else if (rx->n > 0) {
        uint8_t raw[BEAM_RAW_MAX];
        int len = beam_cobs_decode(rx->buf, rx->n, raw, sizeof raw);
        if (len < 4) {
            rx->cobs_err++;
        } else {
            uint16_t crc = (uint16_t)(raw[len - 2] | (raw[len - 1] << 8));
            if (crc != beam_crc16(raw, (size_t)len - 2)) {
                rx->crc_err++;
            } else {
                msg->type = raw[0];
                msg->seq = raw[1];
                msg->len = (uint8_t)(len - 4);
                memcpy(msg->body, raw + 2, msg->len);
                if (rx->ok && (uint8_t)(rx->last_seq + 1) != msg->seq) rx->seq_gaps++;
                rx->last_seq = msg->seq;
                rx->ok++;
                good = true;
            }
        }
    }
    rx->n = 0;
    rx->overflow = false;
    return good;
}
