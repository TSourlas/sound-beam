/* User settings in NVS, mirrored to the RP2350 (which also keeps its own copy in flash). */
#include <stdio.h>
#include <string.h>

#include "beam_esp.h"
#include "esp_mac.h"
#include "nvs.h"

static beam_esp_settings_t s_set;
static char s_name[16], s_pw[12];

void settings_init(void)
{
    uint8_t mac[6];
    esp_read_mac(mac, ESP_MAC_BT);
    snprintf(s_name, sizeof s_name, "Beam-%02X%02X", mac[4], mac[5]);
    /* Setup AP password: 8 digits derived from the factory MAC (printed on the base label).
     * Not a secret against someone holding the device; it keeps neighbours off the setup AP. */
    uint32_t h = 2166136261u;
    esp_read_mac(mac, ESP_MAC_WIFI_STA);
    for (int i = 0; i < 6; i++) h = (h ^ mac[i]) * 16777619u;
    snprintf(s_pw, sizeof s_pw, "%08lu", (unsigned long)(h % 100000000u));

    memset(&s_set, 0, sizeof s_set);        /* version 0 = never set up */
    s_set.vol_cap_pct = 80;
    s_set.clarity = 1;
    s_set.us_limit_db = BEAM_US_DEFAULT_DB;
    s_set.us_boost_db = BEAM_US_BOOST_DB;
    s_set.led_level = 64;
    nvs_handle_t h_nvs;
    if (nvs_open("beam", NVS_READONLY, &h_nvs) == ESP_OK) {
        size_t n = sizeof s_set;
        beam_esp_settings_t tmp;
        if (nvs_get_blob(h_nvs, "settings", &tmp, &n) == ESP_OK && n == sizeof tmp) s_set = tmp;
        nvs_close(h_nvs);
    }
}

const beam_esp_settings_t *settings_get(void) { return &s_set; }

void settings_set(const beam_esp_settings_t *s)
{
    s_set = *s;
    s_set.version = 1;
    if (s_set.vol_cap_pct > 100) s_set.vol_cap_pct = 100;
    /* hard ceiling, not user-overridable; boost is never below the normal cap */
    if (s_set.us_boost_db > BEAM_US_CEILING_DB) s_set.us_boost_db = BEAM_US_CEILING_DB;
    if (s_set.us_limit_db > s_set.us_boost_db) s_set.us_limit_db = s_set.us_boost_db;
    if (s_set.boost_on > 1) s_set.boost_on = 1;
    if (s_set.clarity > 2) s_set.clarity = 2;
    nvs_handle_t h;
    if (nvs_open("beam", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_blob(h, "settings", &s_set, sizeof s_set);
        nvs_commit(h);
        nvs_close(h);
    }
    settings_push();
}

void settings_push(void) { rp_link_send(MSG_ESP_SETTINGS, &s_set, sizeof s_set); }
const char *settings_device_name(void) { return s_name; }
const char *settings_ap_password(void) { return s_pw; }
