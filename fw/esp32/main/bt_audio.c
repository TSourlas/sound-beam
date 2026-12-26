/*
 * A2DP sink (SBC, 44.1/48 kHz) + AVRCP (controller for play/pause, target for absolute volume)
 * -> ring buffer -> I2S master to the RP2350.
 *
 * PCM is passed bit-exact (16-bit in the top of 32-bit Philips slots); volume is NOT applied here.
 * The AVRCP absolute volume (0..127) travels to the RP2350 in MSG_ESP_AUDIO, which applies it in
 * float before the limiter, so low volumes keep full resolution.
 * I2S runs continuously (silence when idle) because the RP2350 tracks this clock with its
 * resampler PI loop; restarting the clock would cost a re-lock.
 * Written against ESP-IDF 5.2/5.3 (mcc.cie.sbc[] byte array; 5.4 renamed it to sbc_info).
 */
#include <string.h>

#include "beam_esp.h"
#include "driver/i2s_std.h"
#include "esp_a2dp_api.h"
#include "esp_avrc_api.h"
#include "esp_bt.h"
#include "esp_bt_main.h"
#include "esp_gap_bt_api.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/ringbuf.h"
#include "freertos/task.h"
#include "freertos/timers.h"
#include "pin_config.h"

static const char *TAG = "bt";

#define RB_BYTES (16 * 1024)              /* 16-bit stereo: ~93 ms at 44.1 kHz */
#define RB_TARGET_MS 40                   /* start playback when this much is buffered */
#define I2S_FRAMES 240                    /* per DMA write: 5 ms at 48 kHz */

static RingbufHandle_t s_rb;
static i2s_chan_handle_t s_tx;
static volatile uint32_t s_fs = 44100;
static volatile bool s_fs_changed;
static volatile bool s_connected, s_streaming, s_pairing;
static volatile uint8_t s_vol = 64;       /* AVRCP absolute volume 0..127 */
static bool s_vol_ntf_registered;
static bool s_abs_vol_supported;
static char s_peer[24];
static uint32_t s_rp_latency_us;
static uint16_t s_last_delay;

/* ------------------------------------------------------------------ I2S task */
static void i2s_setup(uint32_t fs)
{
    i2s_chan_config_t cc = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
    cc.dma_desc_num = 4;
    cc.dma_frame_num = I2S_FRAMES;
    ESP_ERROR_CHECK(i2s_new_channel(&cc, &s_tx, NULL));
    i2s_std_config_t sc = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(fs),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_STEREO),
        .gpio_cfg = {
            .mclk = I2S_GPIO_UNUSED,
            .bclk = ESP_PIN_I2S_BCLK,
            .ws = ESP_PIN_I2S_LRCK,
            .dout = ESP_PIN_I2S_DOUT,
            .din = I2S_GPIO_UNUSED,
            .invert_flags = {0},
        },
    };
    sc.clk_cfg.clk_src = I2S_CLK_SRC_APLL;      /* exact 44.1k/48k family clocks */
    ESP_ERROR_CHECK(i2s_channel_init_std_mode(s_tx, &sc));
    ESP_ERROR_CHECK(i2s_channel_enable(s_tx));
}

static void i2s_task(void *arg)
{
    static int32_t out[I2S_FRAMES * 2];
    bool primed = false;
    for (;;) {
        if (s_fs_changed) {
            s_fs_changed = false;
            i2s_std_clk_config_t clk = I2S_STD_CLK_DEFAULT_CONFIG(s_fs);
            clk.clk_src = I2S_CLK_SRC_APLL;
            i2s_channel_disable(s_tx);
            i2s_channel_reconfig_std_clock(s_tx, &clk);
            i2s_channel_enable(s_tx);
            primed = false;
        }
        size_t have = 0;
        vRingbufferGetInfo(s_rb, NULL, NULL, NULL, NULL, &have);
        const size_t want = I2S_FRAMES * 4;
        if (!primed && have >= (size_t)(s_fs * RB_TARGET_MS / 1000) * 4) primed = true;
        size_t got = 0;
        if (primed) {
            /* byte ring buffer may wrap: up to two reads */
            while (got < want) {
                size_t n = 0;
                int16_t *p = xRingbufferReceiveUpTo(s_rb, &n, pdMS_TO_TICKS(2), want - got);
                if (!p) break;
                for (size_t i = 0; i < n / 2; i++) out[got / 2 + i] = (int32_t)p[i] << 16;
                got += n;
                vRingbufferReturnItem(s_rb, p);
            }
            if (got < want) primed = false;          /* underrun: re-buffer */
        }
        memset((uint8_t *)out + got * 2, 0, (want - got) * 2);
        size_t wr;
        i2s_channel_write(s_tx, out, sizeof out, &wr, portMAX_DELAY);   /* paced by the I2S clock */
    }
}

/* ------------------------------------------------------------------ A2DP */
static void a2d_data_cb(const uint8_t *data, uint32_t len)
{
    if (xRingbufferSend(s_rb, data, len, 0) != pdTRUE) {
        /* overflow: the source is ahead (should not happen with flow control); drop */
    }
}

static void update_delay_report(void)
{
    /* A2DP delay report in 1/10 ms: ESP buffering + I2S DMA + RP2350 pipeline */
    const uint32_t us = RB_TARGET_MS * 1000u + 4u * I2S_FRAMES * 1000000u / s_fs + s_rp_latency_us;
    const uint16_t v = (uint16_t)(us / 100u);
    if (v != s_last_delay && s_connected) {
        s_last_delay = v;
        esp_a2d_sink_set_delay_value(v);
    }
}

static void a2d_cb(esp_a2d_cb_event_t ev, esp_a2d_cb_param_t *p)
{
    switch (ev) {
    case ESP_A2D_CONNECTION_STATE_EVT:
        s_connected = p->conn_stat.state == ESP_A2D_CONNECTION_STATE_CONNECTED;
        if (s_connected) {
            bt_audio_set_pairing(false);
            esp_bt_gap_set_scan_mode(ESP_BT_NON_CONNECTABLE, ESP_BT_NON_DISCOVERABLE);
            esp_bt_gap_read_remote_name(p->conn_stat.remote_bda);
            s_last_delay = 0;
            update_delay_report();
        } else if (p->conn_stat.state == ESP_A2D_CONNECTION_STATE_DISCONNECTED) {
            s_streaming = false;
            esp_bt_gap_set_scan_mode(ESP_BT_CONNECTABLE, ESP_BT_NON_DISCOVERABLE);   /* paired phones reconnect */
        }
        break;
    case ESP_A2D_AUDIO_STATE_EVT:
        s_streaming = p->audio_stat.state == ESP_A2D_AUDIO_STATE_STARTED;
        break;
    case ESP_A2D_AUDIO_CFG_EVT:
        if (p->audio_cfg.mcc.type == ESP_A2D_MCT_SBC) {
            const uint8_t o = p->audio_cfg.mcc.cie.sbc[0];
            uint32_t fs = 44100;
            if (o & (1 << 6)) fs = 32000;
            else if (o & (1 << 5)) fs = 44100;
            else if (o & (1 << 4)) fs = 48000;
            else fs = 16000;
            if (fs != s_fs) { s_fs = fs; s_fs_changed = true; }
            ESP_LOGI(TAG, "SBC %lu Hz", (unsigned long)fs);
        }
        break;
    default:
        break;
    }
}

/* ------------------------------------------------------------------ AVRCP */
static void avrc_ct_cb(esp_avrc_ct_cb_event_t ev, esp_avrc_ct_cb_param_t *p)
{
    if (ev == ESP_AVRC_CT_REMOTE_FEATURES_EVT)
        s_abs_vol_supported = (p->rmt_feats.tg_feat_flag & ESP_AVRC_FEAT_FLAG_TG_ABS_VOL) != 0;
}

static void avrc_tg_cb(esp_avrc_tg_cb_event_t ev, esp_avrc_tg_cb_param_t *p)
{
    switch (ev) {
    case ESP_AVRC_TG_SET_ABSOLUTE_VOLUME_CMD_EVT:
        s_vol = p->set_abs_vol.volume & 0x7F;
        s_abs_vol_supported = true;
        break;
    case ESP_AVRC_TG_REGISTER_NOTIFICATION_EVT:
        if (p->reg_ntf.event_id == ESP_AVRC_RN_VOLUME_CHANGE) {
            s_vol_ntf_registered = true;
            esp_avrc_rn_param_t rn = {.volume = s_vol};
            esp_avrc_tg_send_rn_rsp(ESP_AVRC_RN_VOLUME_CHANGE, ESP_AVRC_RN_RSP_INTERIM, &rn);
        }
        break;
    default:
        break;
    }
}

/* ------------------------------------------------------------------ GAP */
static void gap_cb(esp_bt_gap_cb_event_t ev, esp_bt_gap_cb_param_t *p)
{
    switch (ev) {
    case ESP_BT_GAP_READ_REMOTE_NAME_EVT:
        if (p->read_rmt_name.stat == ESP_BT_STATUS_SUCCESS) {
            strncpy(s_peer, (const char *)p->read_rmt_name.rmt_name, sizeof s_peer - 1);
            s_peer[sizeof s_peer - 1] = 0;
        }
        break;
    case ESP_BT_GAP_CFM_REQ_EVT:   /* SSP numeric comparison: accept only while pairing is open */
        esp_bt_gap_ssp_confirm_reply(p->cfm_req.bda, s_pairing);
        break;
    case ESP_BT_GAP_AUTH_CMPL_EVT:
        ESP_LOGI(TAG, "auth %s", p->auth_cmpl.stat == ESP_BT_STATUS_SUCCESS ? "ok" : "failed");
        break;
    default:
        break;
    }
}

/* ------------------------------------------------------------------ API */
void bt_audio_init(const char *dev_name)
{
    s_rb = xRingbufferCreate(RB_BYTES, RINGBUF_TYPE_BYTEBUF);
    i2s_setup(s_fs);
    xTaskCreatePinnedToCore(i2s_task, "i2s", 4096, NULL, configMAX_PRIORITIES - 2, NULL, 1);

    ESP_ERROR_CHECK(esp_bt_controller_mem_release(ESP_BT_MODE_BLE));
    esp_bt_controller_config_t bc = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_bt_controller_init(&bc));
    ESP_ERROR_CHECK(esp_bt_controller_enable(ESP_BT_MODE_CLASSIC_BT));
    ESP_ERROR_CHECK(esp_bluedroid_init());
    ESP_ERROR_CHECK(esp_bluedroid_enable());

    esp_bt_gap_set_device_name(dev_name);
    esp_bt_gap_register_callback(gap_cb);
    esp_bt_sp_param_t pt = ESP_BT_SP_IOCAP_MODE;
    esp_bt_io_cap_t iocap = ESP_BT_IO_CAP_NONE;          /* "just works": no display/keyboard */
    esp_bt_gap_set_security_param(pt, &iocap, sizeof iocap);

    esp_avrc_ct_init();
    esp_avrc_ct_register_callback(avrc_ct_cb);
    esp_avrc_tg_init();
    esp_avrc_tg_register_callback(avrc_tg_cb);
    esp_avrc_rn_evt_cap_mask_t caps = {0};
    esp_avrc_rn_evt_bit_mask_operation(ESP_AVRC_BIT_MASK_OP_SET, &caps, ESP_AVRC_RN_VOLUME_CHANGE);
    esp_avrc_tg_set_rn_evt_cap(&caps);

    esp_a2d_register_callback(a2d_cb);
    esp_a2d_sink_register_data_callback(a2d_data_cb);
    esp_a2d_sink_init();

    /* Class of device: audio, loudspeaker */
    esp_bt_cod_t cod = {.major = ESP_BT_COD_MAJOR_DEV_AV, .minor = 0x05, .service = ESP_BT_COD_SRVC_RENDERING | ESP_BT_COD_SRVC_AUDIO};
    esp_bt_gap_set_cod(cod, ESP_BT_SET_COD_ALL);
    esp_bt_gap_set_scan_mode(ESP_BT_CONNECTABLE, ESP_BT_NON_DISCOVERABLE);
}

static void pairing_timeout(TimerHandle_t t) { bt_audio_set_pairing(false); }

void bt_audio_set_pairing(bool on)
{
    static TimerHandle_t tmr;
    if (!tmr) tmr = xTimerCreate("pair", pdMS_TO_TICKS(120000), pdFALSE, NULL, pairing_timeout);
    s_pairing = on;
    esp_bt_gap_set_scan_mode(ESP_BT_CONNECTABLE, on ? ESP_BT_GENERAL_DISCOVERABLE : ESP_BT_NON_DISCOVERABLE);
    if (on) xTimerReset(tmr, 0); else xTimerStop(tmr, 0);
}

void bt_audio_volume_step(int dir)
{
    int v = (int)s_vol + dir * 8;
    s_vol = (uint8_t)(v < 0 ? 0 : (v > 127 ? 127 : v));
    if (s_vol_ntf_registered) {
        /* tell the phone so its slider follows; it re-registers for the next change */
        esp_avrc_rn_param_t rn = {.volume = s_vol};
        esp_avrc_tg_send_rn_rsp(ESP_AVRC_RN_VOLUME_CHANGE, ESP_AVRC_RN_RSP_CHANGED, &rn);
        s_vol_ntf_registered = false;
    }
}

void bt_audio_play_pause(void)
{
    static uint8_t tl;
    const uint8_t cmd = s_streaming ? ESP_AVRC_PT_CMD_PAUSE : ESP_AVRC_PT_CMD_PLAY;
    esp_avrc_ct_send_passthrough_cmd(tl, cmd, ESP_AVRC_PT_CMD_STATE_PRESSED);
    esp_avrc_ct_send_passthrough_cmd(tl, cmd, ESP_AVRC_PT_CMD_STATE_RELEASED);
    tl = (tl + 1) & 0x0F;
}

void bt_audio_set_rp_latency_us(uint32_t us)
{
    s_rp_latency_us = us;
    update_delay_report();
}

void bt_audio_get(beam_esp_audio_t *o)
{
    memset(o, 0, sizeof *o);
    o->flags = (s_connected ? AUD_F_CONNECTED : 0) | (s_streaming ? AUD_F_STREAMING : 0) |
               (s_pairing ? AUD_F_PAIRING : 0) | (s_abs_vol_supported ? AUD_F_ABS_VOL : 0);
    o->avrcp_vol = s_vol;
    o->sample_rate = s_fs;
    o->esp_delay_ms = (uint16_t)(RB_TARGET_MS + 4u * I2S_FRAMES * 1000u / s_fs);
    memcpy(o->peer_name, s_peer, sizeof o->peer_name);
}
