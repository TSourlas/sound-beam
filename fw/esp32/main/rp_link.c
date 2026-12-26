/* UART1 link to the RP2350 (beam_proto.h framing). RX task parses frames and dispatches. */
#include <string.h>

#include "beam_esp.h"
#include "beam_link.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "pin_config.h"

#define LINK_UART ESP_LINK_UART_NUM   /* UART0: IO1/IO3, shared with the ROM flashing port */
#define LINK_BAUD 921600

static const char *TAG = "link";
static SemaphoreHandle_t s_tx_mtx;
static uint8_t s_seq;
static beam_rp_status_t s_status;
static beam_rp_event_t s_cal;       /* last EV_CAL */
static uint32_t s_cal_n;            /* how many EV_CAL arrived (the page waits for the next one) */
static int64_t s_last_rx_us;
static rp_fw_status_cb_t s_fw_cb;

void rp_link_send(uint8_t type, const void *body, size_t len)
{
    static uint8_t wire[BEAM_WIRE_MAX];
    xSemaphoreTake(s_tx_mtx, portMAX_DELAY);
    const size_t n = beam_frame_build(type, s_seq++, body, len, wire);
    uart_write_bytes(LINK_UART, wire, n);
    xSemaphoreGive(s_tx_mtx);
}

static void send_hello(void)
{
    const beam_hello_t h = {BEAM_PROTO_VERSION, 2, BEAM_FW_MAJOR, BEAM_FW_MINOR, BEAM_FW_PATCH, 0, 0};
    rp_link_send(MSG_HELLO, &h, sizeof h);
}

static void handle(const beam_msg_t *m)
{
    s_last_rx_us = esp_timer_get_time();
    switch (m->type) {
    case MSG_HELLO:
        send_hello();
        settings_push();
        break;
    case MSG_RP_STATUS:
        if (m->len >= sizeof s_status) memcpy(&s_status, m->body, sizeof s_status);
        break;
    case MSG_RP_EVENT: {
        const beam_rp_event_t *e = (const beam_rp_event_t *)m->body;
        switch (e->event) {
        case EV_BTN_SHORT:
            if (e->arg0 == 2) bt_audio_play_pause();          /* MAIN */
            else bt_audio_volume_step(e->arg0 == 3 ? +1 : -1);
            break;
        case EV_BTN_LONG:
            if (e->arg0 != 2) bt_audio_volume_step(e->arg0 == 3 ? +2 : -2);
            break;
        case EV_PAIRING_REQ:
            bt_audio_set_pairing(true);
            setup_web_start();
            break;
        case EV_FAULT:
            ESP_LOGW(TAG, "RP2350 fault %02x%02x", e->arg1, e->arg0);
            break;
        case EV_CAL:                                          /* motor / aim calibration step or state */
            s_cal = *e;
            s_cal_n++;
            break;
        default:
            break;
        }
        break;
    }
    case MSG_FW_STATUS:
        if (s_fw_cb && m->len >= sizeof(beam_fw_status_t)) s_fw_cb((const beam_fw_status_t *)m->body);
        break;
    default:
        break;   /* unknown types are ignored (forward compatibility) */
    }
}

static void rx_task(void *arg)
{
    static beam_rx_t rx;
    static beam_msg_t msg;
    static uint8_t buf[256];
    beam_rx_init(&rx);
    int64_t hello_t = 0;
    for (;;) {
        const int n = uart_read_bytes(LINK_UART, buf, sizeof buf, pdMS_TO_TICKS(20));
        for (int i = 0; i < n; i++)
            if (beam_rx_byte(&rx, buf[i], &msg)) handle(&msg);
        const int64_t now = esp_timer_get_time();
        if (!rp_link_up() && now - hello_t > 2000000) { hello_t = now; send_hello(); }
    }
}

void rp_link_init(void)
{
    s_tx_mtx = xSemaphoreCreateMutex();
    const uart_config_t c = {
        .baud_rate = LINK_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(LINK_UART, 4096, 2048, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(LINK_UART, &c));
    ESP_ERROR_CHECK(uart_set_pin(LINK_UART, ESP_PIN_LINK_TX, ESP_PIN_LINK_RX, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    xTaskCreatePinnedToCore(rx_task, "rplink", 4096, NULL, 10, NULL, 0);
}

void rp_link_status(beam_rp_status_t *out) { *out = s_status; }
uint32_t rp_link_cal(beam_rp_event_t *out) { *out = s_cal; return s_cal_n; }
bool rp_link_up(void) { return s_last_rx_us && esp_timer_get_time() - s_last_rx_us < 2000000; }
void rp_link_set_fw_status_cb(rp_fw_status_cb_t cb) { s_fw_cb = cb; }
void rp_link_set_baud(uint32_t baud) { uart_wait_tx_done(LINK_UART, pdMS_TO_TICKS(100)); uart_set_baudrate(LINK_UART, baud); }
