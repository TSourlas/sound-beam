/* Shared declarations for the Beam ESP32 firmware. */
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "beam_proto.h"

#define BEAM_FW_MAJOR 0
#define BEAM_FW_MINOR 1
#define BEAM_FW_PATCH 0

/* ---- bt_audio.c: A2DP sink + AVRCP target -> I2S master */
void bt_audio_init(const char *dev_name);
void bt_audio_set_pairing(bool on);          /* discoverable + connectable for 120 s */
void bt_audio_volume_step(int dir);          /* local buttons: change + notify the phone (AVRCP) */
void bt_audio_play_pause(void);              /* AVRCP passthrough to the phone */
void bt_audio_set_rp_latency_us(uint32_t us);/* RP2350 pipeline latency for the delay report */
void bt_audio_get(beam_esp_audio_t *out);

/* ---- rp_link.c: UART link to the RP2350 */
void rp_link_init(void);
void rp_link_send(uint8_t type, const void *body, size_t len);
/* Latest RP2350 status (zeroed until the first one). */
void rp_link_status(beam_rp_status_t *out);
/* Last calibration event from the RP2350 (EV_CAL: arg0 what, arg1 error bits, arg2 flags) and how
 * many have arrived since boot. */
uint32_t rp_link_cal(beam_rp_event_t *out);
bool rp_link_up(void);
/* Firmware status replies for the relay (fw_update.c). */
typedef void (*rp_fw_status_cb_t)(const beam_fw_status_t *st);
void rp_link_set_fw_status_cb(rp_fw_status_cb_t cb);
void rp_link_set_baud(uint32_t baud);

/* ---- settings.c: NVS-backed user settings (mirrored to the RP2350) */
void settings_init(void);
const beam_esp_settings_t *settings_get(void);
void settings_set(const beam_esp_settings_t *s);   /* store + send MSG_ESP_SETTINGS */
void settings_push(void);                          /* re-send to the RP2350 (after its HELLO) */
const char *settings_device_name(void);            /* "Beam-XXXX" from the MAC */
const char *settings_ap_password(void);            /* 8 digits from the eFuse MAC, printed on the label */

/* ---- setup_web.c: SoftAP + beam.local + JSON API + embedded page */
void setup_web_start(void);
void setup_web_stop(void);
bool setup_web_running(void);

/* ---- fw_update.c */
typedef enum { FWU_ESP32 = 0, FWU_RP2350 = FW_T_RP2350, FWU_VISION_APP = FW_T_VISION_APP,
               FWU_VISION_MODELS = FW_T_VISION_MODELS } fwu_target_t;
/* Streamed update session (HTTP upload handler feeds the bytes in order). */
int fwu_begin(fwu_target_t t, uint32_t size, const uint8_t sha256[32], const uint8_t sig[64]);
int fwu_write(const uint8_t *data, size_t len);
int fwu_end(void);                 /* 0 ok (ESP32 reboots into the new slot) */
void fwu_confirm_running(void);    /* mark the running ESP32 image valid after a self-test */
