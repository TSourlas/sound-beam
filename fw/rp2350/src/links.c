#include "links.h"

#include "hardware/irq.h"
#include "hardware/uart.h"
#include "hardware/gpio.h"
#include "pico/stdlib.h"
#include "pin_config.h"

#define LINK_BAUD 921600u
#define RXQ 2048u                 /* per link; 22 ms at 921600 Bd */

link_t g_link[2];

/* index = link id (0 ESP32, 1 Luckfox); the UART instance of each link comes from pin_config.h */
static uart_inst_t *const s_uart[2] = {UART_INSTANCE(ESP_LINK_UART), UART_INSTANCE(VIS_LINK_UART)};
static uint8_t s_rxq[2][RXQ];
static volatile uint32_t s_rx_head[2];
static uint32_t s_rx_tail[2];

static void rx_isr(int id)
{
    uart_inst_t *u = s_uart[id];
    while (uart_is_readable(u)) {
        const uint32_t h = s_rx_head[id];
        s_rxq[id][h & (RXQ - 1)] = (uint8_t)uart_get_hw(u)->dr;
        s_rx_head[id] = h + 1;     /* overrun just overwrites the oldest; CRC catches it */
    }
}
static void uart0_isr(void) { rx_isr(ESP_LINK_UART == 0 ? 0 : 1); }
static void uart1_isr(void) { rx_isr(ESP_LINK_UART == 1 ? 0 : 1); }

void links_init(void)
{
    const uint tx[2] = {PIN_ESP_UART_TX, PIN_VIS_UART_TX}, rx[2] = {PIN_ESP_UART_RX, PIN_VIS_UART_RX};
    for (int i = 0; i < 2; i++) {
        uart_init(s_uart[i], LINK_BAUD);
        uart_set_fifo_enabled(s_uart[i], true);
        gpio_set_function(tx[i], UART_FUNCSEL_NUM(s_uart[i], tx[i]));
        gpio_set_function(rx[i], UART_FUNCSEL_NUM(s_uart[i], rx[i]));
        gpio_pull_up(rx[i]);
        beam_rx_init(&g_link[i].rx);
    }
    irq_set_exclusive_handler(UART0_IRQ, uart0_isr);
    irq_set_exclusive_handler(UART1_IRQ, uart1_isr);
    irq_set_enabled(UART0_IRQ, true);
    irq_set_enabled(UART1_IRQ, true);
    uart_set_irq_enables(uart0, true, false);
    uart_set_irq_enables(uart1, true, false);
}

void links_set_baud(link_id_t id, uint32_t baud)
{
    uart_tx_wait_blocking(s_uart[id]);
    uart_set_baudrate(s_uart[id], baud);
}

/* Privacy by construction: only numeric tracking/status types are accepted from the camera. */
static bool vis_allowed(uint8_t t)
{
    switch (t) {
    case MSG_HELLO: case MSG_ACK: case MSG_LOG: case MSG_FW_STATUS:
    case MSG_VIS_TRACK: case MSG_VIS_STATUS: case MSG_VIS_ENROL:
        return true;
    default:
        return false;
    }
}

static size_t expected_len(uint8_t t)
{
    switch (t) {
    case MSG_VIS_TRACK: return sizeof(beam_vis_track_t);
    case MSG_VIS_STATUS: return sizeof(beam_vis_status_t);
    case MSG_VIS_ENROL: return sizeof(beam_vis_enrol_t);
    default: return 0;          /* variable / not checked */
    }
}

bool links_poll(link_id_t id, beam_msg_t *msg)
{
    link_t *l = &g_link[id];
    const uint32_t h = s_rx_head[id];
    if (h - s_rx_tail[id] > RXQ) s_rx_tail[id] = h - RXQ;   /* overrun: skip ahead */
    while (s_rx_tail[id] != h) {
        const uint8_t b = s_rxq[id][s_rx_tail[id]++ & (RXQ - 1)];
        if (!beam_rx_byte(&l->rx, b, msg)) continue;
        l->last_rx_ms = to_ms_since_boot(get_absolute_time());
        if (id == LINK_VIS) {
            const size_t el = expected_len(msg->type);
            if (!vis_allowed(msg->type) || (el && msg->len != el)) { l->dropped_types++; continue; }
        }
        return true;
    }
    return false;
}

void links_send(link_id_t id, uint8_t type, const void *body, size_t len)
{
    static uint8_t wire[BEAM_WIRE_MAX];
    const size_t n = beam_frame_build(type, g_link[id].tx_seq++, body, len, wire);
    uart_write_blocking(s_uart[id], wire, n);
}
