/* Host test: COBS/CRC framing round trips, corruption detection and resynchronisation. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "beam_link.h"

static int fails;
#define CHECK(c, msg) do { if (!(c)) { printf("  FAIL: %s\n", msg); fails++; } else printf("  ok: %s\n", msg); } while (0)

int main(void)
{
    printf("beam link protocol test\n");
    /* CRC-16/CCITT-FALSE check value */
    CHECK(beam_crc16((const uint8_t *)"123456789", 9) == 0x29B1, "CRC-16/CCITT-FALSE check value 0x29B1");

    /* round trip of a VIS_TRACK message */
    beam_vis_track_t t = { .frame = 1234, .age_us_div8 = 4000, .state = VIS_ST_OWNER_FACE, .flags = VIS_F_FACING,
                           .az_cdeg = -1520, .el_cdeg = 230, .dist_mm = 1840, .dist_q = 200, .id_q = 250,
                           .face_h_cdeg = 650, .yaw_deg = -5, .pitch_deg = 3, .n_people = 2 };
    uint8_t wire[BEAM_WIRE_MAX];
    size_t n = beam_frame_build(MSG_VIS_TRACK, 7, &t, sizeof t, wire);
    int zeros = 0;
    for (size_t i = 0; i + 1 < n; i++) zeros += wire[i] == 0;
    CHECK(zeros == 0 && wire[n - 1] == 0, "encoded frame has a single trailing delimiter");

    beam_rx_t rx;
    beam_rx_init(&rx);
    beam_msg_t m;
    int got = 0;
    for (size_t i = 0; i < n; i++) got += beam_rx_byte(&rx, wire[i], &m);
    CHECK(got == 1 && m.type == MSG_VIS_TRACK && m.seq == 7 && m.len == sizeof t && memcmp(m.body, &t, sizeof t) == 0,
          "VIS_TRACK round trip");

    /* random bodies of every length incl. runs of zeros and 0xFF, 1000 frames back to back */
    srand(1);
    int ok = 1;
    for (int k = 0; k < 1000; k++) {
        uint8_t body[BEAM_MAX_BODY];
        int len = rand() % (BEAM_MAX_BODY + 1);
        for (int i = 0; i < len; i++) body[i] = (rand() % 4 == 0) ? 0 : (rand() % 4 == 0 ? 0xFF : (uint8_t)rand());
        n = beam_frame_build(0x55, (uint8_t)k, body, (size_t)len, wire);
        got = 0;
        for (size_t i = 0; i < n; i++) got += beam_rx_byte(&rx, wire[i], &m);
        if (got != 1 || m.len != len || memcmp(m.body, body, (size_t)len) != 0) { ok = 0; break; }
    }
    CHECK(ok, "1000 random frames (0..248 bytes) round trip");

    /* single-bit corruption is rejected; the next frame is received (resync on 0x00) */
    int rejected = 0, resynced = 0;
    for (int k = 0; k < 500; k++) {
        n = beam_frame_build(MSG_VIS_TRACK, (uint8_t)k, &t, sizeof t, wire);
        uint8_t bad[BEAM_WIRE_MAX];
        memcpy(bad, wire, n);
        size_t pos = (size_t)(rand() % (int)(n - 1));
        bad[pos] ^= (uint8_t)(1u << (rand() % 8));
        got = 0;
        for (size_t i = 0; i < n; i++) got += beam_rx_byte(&rx, bad[i], &m);
        if (!got || memcmp(m.body, &t, sizeof t) != 0) rejected++;
        got = 0;
        for (size_t i = 0; i < n; i++) got += beam_rx_byte(&rx, wire[i], &m);
        resynced += got == 1;
    }
    CHECK(rejected == 500, "500/500 single-bit errors rejected or never delivered as a wrong message");
    CHECK(resynced == 500, "receiver resynchronises on the next delimiter");

    /* line noise / truncated frames do not crash or deliver */
    for (int k = 0; k < 20000; k++) beam_rx_byte(&rx, (uint8_t)rand(), &m);
    n = beam_frame_build(MSG_HELLO, 1, NULL, 0, wire);
    got = 0;
    beam_rx_byte(&rx, 0, &m);
    for (size_t i = 0; i < n; i++) got += beam_rx_byte(&rx, wire[i], &m);
    CHECK(got == 1 && m.type == MSG_HELLO && m.len == 0, "empty-body frame after 20000 noise bytes");

    printf("wire sizes: VIS_TRACK %zu B body -> %zu B on the wire; at 30 Hz = %.1f%% of 921600 Bd\n",
           sizeof t, beam_frame_build(MSG_VIS_TRACK, 0, &t, sizeof t, wire),
           100.0 * 30 * 10 * beam_frame_build(MSG_VIS_TRACK, 0, &t, sizeof t, wire) / 921600.0);
    printf(fails ? "FAILED (%d)\n" : "all protocol checks passed\n", fails);
    return fails != 0;
}
