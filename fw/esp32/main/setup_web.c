/*
 * Phone setup: SoftAP "Beam-XXXX" (WPA2, password on the base label) + mDNS beam.local +
 * HTTP server with one embedded page and a small JSON API. The AP runs only after the
 * pairing long-press (or on first boot) and shuts down after 10 min without requests.
 *
 *   GET  /                    page (index.html)
 *   GET  /api/status          RP2350 status + audio state
 *   GET  /api/settings        current settings
 *   POST /api/settings        k=v&... (vol_cap, night, privacy, aim_az, aim_el, mount, clarity, led)
 *   POST /api/cmd?c=N&a=M     beam_esp_cmd (enrol, forget owner, identify, test tone, motor cal 9,
 *                             aim cal 10 with a = step 1 start, 2 zero, 3 direction, 0 cancel)
 *   POST /api/pair            Bluetooth discoverable for 120 s
 *   POST /api/fw?t=T&sha=HEX[&sig=HEX]   raw image body, T = 0 esp32, 1 rp2350, 2 vision app, 3 models
 *
 * Privacy: no endpoint returns camera data; the ESP32 never receives any.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "beam_esp.h"
#include "esp_event.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "mdns.h"

static const char *TAG = "web";
extern const char index_html_start[] asm("_binary_index_html_start");
extern const char index_html_end[] asm("_binary_index_html_end");

static httpd_handle_t s_srv;
static esp_timer_handle_t s_idle;
static bool s_running;

static void touch(void) { if (s_idle) { esp_timer_stop(s_idle); esp_timer_start_once(s_idle, 600000000ULL); } }

static esp_err_t h_index(httpd_req_t *r)
{
    touch();
    httpd_resp_set_type(r, "text/html");
    return httpd_resp_send(r, index_html_start, index_html_end - index_html_start - 1);
}

static esp_err_t h_status(httpd_req_t *r)
{
    touch();
    beam_rp_status_t st;
    beam_esp_audio_t a;
    beam_rp_event_t cal;
    rp_link_status(&st);
    const uint32_t cal_n = rp_link_cal(&cal);
    bt_audio_get(&a);
    char b[720];
    snprintf(b, sizeof b,
             "{\"link\":%d,\"sys\":%u,\"trk\":%u,\"vis\":%u,\"idq\":%u,\"pan\":%.1f,\"tilt\":%.1f,"
             "\"dist_m\":%.2f,\"vbus\":%.2f,\"pd_v\":%u,\"array_w\":%.1f,\"us_db\":%u,\"us_cut_db\":%u,"
             "\"faults\":%u,\"latency_ms\":%.1f,\"temp\":%d,\"enrol\":%u,\"mount\":%u,"
             "\"cal\":{\"n\":%lu,\"what\":%u,\"err\":%u,\"flags\":%u},"
             "\"bt\":{\"flags\":%u,\"vol\":%u,\"fs\":%lu,\"peer\":\"%.23s\"}}",
             rp_link_up(), st.sys_state, st.track_state, st.vis_state, st.vis_id_q, st.pan_cdeg / 100.0,
             st.tilt_cdeg / 100.0, st.owner_dist_mm / 1000.0, st.vbus_mv / 1000.0, st.pd_contract_v,
             st.array_w_x10 / 10.0, st.us_db_est, st.out_gain_db_neg, st.fault_bits,
             st.pipeline_latency_us_div16 * 16 / 1000.0, st.temp_c, st.enrol_shots, st.mount_detected,
             (unsigned long)cal_n, cal.arg0, cal.arg1, cal.arg2,
             a.flags, a.avrcp_vol, (unsigned long)a.sample_rate, a.peer_name);
    httpd_resp_set_type(r, "application/json");
    return httpd_resp_sendstr(r, b);
}

static esp_err_t h_get_settings(httpd_req_t *r)
{
    touch();
    const beam_esp_settings_t *s = settings_get();
    char b[256];
    snprintf(b, sizeof b,
             "{\"vol_cap\":%u,\"night\":%u,\"privacy\":%u,\"aim_az\":%.1f,\"aim_el\":%.1f,\"mount\":%u,"
             "\"clarity\":%u,\"us_limit\":%u,\"led\":%u,\"name\":\"%s\"}",
             s->vol_cap_pct, s->night_mode, s->privacy, s->aim_az_cdeg / 100.0, s->aim_el_cdeg / 100.0,
             s->mount, s->clarity, s->us_limit_db, s->led_level, settings_device_name());
    httpd_resp_set_type(r, "application/json");
    return httpd_resp_sendstr(r, b);
}

static bool form_get(const char *body, const char *key, float *v)
{
    char tmp[16];
    if (httpd_query_key_value(body, key, tmp, sizeof tmp) != ESP_OK) return false;
    *v = strtof(tmp, NULL);
    return true;
}

static esp_err_t h_post_settings(httpd_req_t *r)
{
    touch();
    char body[256];
    const int n = httpd_req_recv(r, body, sizeof body - 1);
    if (n <= 0) return httpd_resp_send_err(r, HTTPD_400_BAD_REQUEST, "empty");
    body[n] = 0;
    beam_esp_settings_t s = *settings_get();
    float v;
    if (form_get(body, "vol_cap", &v)) s.vol_cap_pct = (uint8_t)v;
    if (form_get(body, "night", &v)) s.night_mode = v != 0;
    if (form_get(body, "privacy", &v)) s.privacy = v != 0;
    if (form_get(body, "aim_az", &v)) s.aim_az_cdeg = (int16_t)(v * 100);
    if (form_get(body, "aim_el", &v)) s.aim_el_cdeg = (int16_t)(v * 100);
    if (form_get(body, "mount", &v)) s.mount = (uint8_t)v;
    if (form_get(body, "clarity", &v)) s.clarity = (uint8_t)v;
    if (form_get(body, "led", &v)) s.led_level = (uint8_t)v;
    settings_set(&s);
    return h_get_settings(r);
}

static esp_err_t h_cmd(httpd_req_t *r)
{
    touch();
    char q[64], c[8] = "0", a[8] = "0";
    if (httpd_req_get_url_query_str(r, q, sizeof q) == ESP_OK) {
        httpd_query_key_value(q, "c", c, sizeof c);
        httpd_query_key_value(q, "a", a, sizeof a);
    }
    const beam_esp_cmd_t cmd = {(uint8_t)atoi(c), {(uint8_t)atoi(a), 0, 0}};
    rp_link_send(MSG_ESP_CMD, &cmd, sizeof cmd);
    return httpd_resp_sendstr(r, "{\"ok\":1}");
}

static esp_err_t h_pair(httpd_req_t *r)
{
    touch();
    bt_audio_set_pairing(true);
    return httpd_resp_sendstr(r, "{\"ok\":1}");
}

static int hex2bin(const char *h, uint8_t *o, int n)
{
    for (int i = 0; i < n; i++) {
        unsigned v;
        if (sscanf(h + 2 * i, "%2x", &v) != 1) return -1;
        o[i] = (uint8_t)v;
    }
    return 0;
}

static esp_err_t h_fw(httpd_req_t *r)
{
    touch();
    char q[300], t[4] = "0", sha[65] = "", sig[129] = "";
    if (httpd_req_get_url_query_str(r, q, sizeof q) != ESP_OK) return httpd_resp_send_err(r, HTTPD_400_BAD_REQUEST, "query");
    httpd_query_key_value(q, "t", t, sizeof t);
    httpd_query_key_value(q, "sha", sha, sizeof sha);
    httpd_query_key_value(q, "sig", sig, sizeof sig);
    uint8_t shab[32], sigb[64];
    if (strlen(sha) != 64 || hex2bin(sha, shab, 32)) return httpd_resp_send_err(r, HTTPD_400_BAD_REQUEST, "sha");
    const bool has_sig = strlen(sig) == 128 && hex2bin(sig, sigb, 64) == 0;
    const fwu_target_t tgt = (fwu_target_t)atoi(t);
    if ((tgt == FWU_VISION_APP || tgt == FWU_VISION_MODELS) && !has_sig)
        return httpd_resp_send_err(r, HTTPD_400_BAD_REQUEST, "signature required");
    if (fwu_begin(tgt, (uint32_t)r->content_len, shab, has_sig ? sigb : NULL) != 0)
        return httpd_resp_send_err(r, HTTPD_500_INTERNAL_SERVER_ERROR, "begin");
    static uint8_t buf[2048];
    size_t left = r->content_len;
    while (left) {
        const int n = httpd_req_recv(r, (char *)buf, left < sizeof buf ? left : sizeof buf);
        if (n == HTTPD_SOCK_ERR_TIMEOUT) continue;
        if (n <= 0 || fwu_write(buf, (size_t)n) != 0) return httpd_resp_send_err(r, HTTPD_500_INTERNAL_SERVER_ERROR, "write");
        left -= (size_t)n;
        touch();
    }
    const int e = fwu_end();
    if (e != 0) return httpd_resp_send_err(r, HTTPD_500_INTERNAL_SERVER_ERROR, "verify");
    return httpd_resp_sendstr(r, "{\"ok\":1}");
}

static void idle_cb(void *arg) { setup_web_stop(); }

void setup_web_start(void)
{
    if (s_running) { touch(); return; }
    static bool netif_done;
    if (!netif_done) {
        ESP_ERROR_CHECK(esp_netif_init());
        ESP_ERROR_CHECK(esp_event_loop_create_default());
        esp_netif_create_default_wifi_ap();
        wifi_init_config_t wc = WIFI_INIT_CONFIG_DEFAULT();
        ESP_ERROR_CHECK(esp_wifi_init(&wc));
        const esp_timer_create_args_t ta = {.callback = idle_cb, .name = "web_idle"};
        esp_timer_create(&ta, &s_idle);
        netif_done = true;
    }
    wifi_config_t ap = {0};
    strncpy((char *)ap.ap.ssid, settings_device_name(), sizeof ap.ap.ssid);
    ap.ap.ssid_len = (uint8_t)strlen(settings_device_name());
    strncpy((char *)ap.ap.password, settings_ap_password(), sizeof ap.ap.password);
    ap.ap.channel = 6;
    ap.ap.max_connection = 2;
    ap.ap.authmode = WIFI_AUTH_WPA2_PSK;
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &ap));
    ESP_ERROR_CHECK(esp_wifi_start());

    mdns_init();
    mdns_hostname_set("beam");
    mdns_instance_name_set(settings_device_name());
    mdns_service_add(NULL, "_http", "_tcp", 80, NULL, 0);

    httpd_config_t hc = HTTPD_DEFAULT_CONFIG();
    hc.max_uri_handlers = 10;
    hc.recv_wait_timeout = 10;
    hc.stack_size = 6144;
    if (httpd_start(&s_srv, &hc) == ESP_OK) {
        const httpd_uri_t u[] = {
            {.uri = "/", .method = HTTP_GET, .handler = h_index},
            {.uri = "/api/status", .method = HTTP_GET, .handler = h_status},
            {.uri = "/api/settings", .method = HTTP_GET, .handler = h_get_settings},
            {.uri = "/api/settings", .method = HTTP_POST, .handler = h_post_settings},
            {.uri = "/api/cmd", .method = HTTP_POST, .handler = h_cmd},
            {.uri = "/api/pair", .method = HTTP_POST, .handler = h_pair},
            {.uri = "/api/fw", .method = HTTP_POST, .handler = h_fw},
        };
        for (size_t i = 0; i < sizeof u / sizeof u[0]; i++) httpd_register_uri_handler(s_srv, &u[i]);
    }
    s_running = true;
    esp_timer_start_once(s_idle, 600000000ULL);
    ESP_LOGI(TAG, "setup AP %s up, http://beam.local", settings_device_name());
}

void setup_web_stop(void)
{
    if (!s_running) return;
    if (s_srv) { httpd_stop(s_srv); s_srv = NULL; }
    mdns_free();
    esp_wifi_stop();
    s_running = false;
    ESP_LOGI(TAG, "setup AP down");
}

bool setup_web_running(void) { return s_running; }
