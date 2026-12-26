/* UART links to the ESP32 and the Luckfox: COBS + CRC16 frames (beam_link). Which RP2350 UART and pins each
 * link uses is set in pin_config.h (ESP_LINK_UART, VIS_LINK_UART). */
#ifndef LINKS_H
#define LINKS_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "beam_link.h"

typedef enum { LINK_ESP = 0, LINK_VIS = 1 } link_id_t;

typedef struct {
    beam_rx_t rx;
    uint8_t tx_seq;
    uint32_t last_rx_ms;       /* for link-loss faults */
    uint32_t dropped_types;    /* vision frames rejected by the whitelist */
} link_t;

extern link_t g_link[2];

void links_init(void);
void links_set_baud(link_id_t id, uint32_t baud);
/* Poll the RX ring; returns true and fills *msg for each complete, whitelisted frame. */
bool links_poll(link_id_t id, beam_msg_t *msg);
void links_send(link_id_t id, uint8_t type, const void *body, size_t len);
#endif
