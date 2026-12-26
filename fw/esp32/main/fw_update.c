/*
 * Firmware updates from the setup page.
 *   ESP32  : esp_ota_* into the other app slot, rollback enabled (confirmed after 10 s of link).
 *   RP2350 : streamed over the link as MSG_FW_BEGIN/CHUNK/END; the RP2350 writes its other
 *            A/B partition, checks SHA-256 and reboots TBYB (see fw/rp2350/src/ota.c).
 *   Luckfox: same messages, relayed by the RP2350; the Luckfox checks the Ed25519 signature.
 * Stop-and-wait per 240-byte chunk: ~3.5 ms/chunk at 921600 Bd -> ~68 kB/s
 * (RP2350 image ~80 kB: ~1.2 s; vision app ~2 MB: ~30 s; models ~10 MB: ~2.5 min).
 */
#include <string.h>

#include "beam_esp.h"
#include "esp_log.h"
#include "esp_ota_ops.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "mbedtls/sha256.h"

static const char *TAG = "fwu";
#define CHUNK 240

static struct {
    fwu_target_t t;
    uint32_t size, done;
    uint8_t sha[32];
    mbedtls_sha256_context h;
    esp_ota_handle_t ota;
    const esp_partition_t *part;
    uint8_t buf[CHUNK];
    uint32_t fill;
    bool active;
} s;

static SemaphoreHandle_t s_st_sem;
static beam_fw_status_t s_st;

static void on_status(const beam_fw_status_t *st)
{
    s_st = *st;
    xSemaphoreGive(s_st_sem);
}

static int wait_status(uint8_t want_state, uint32_t want_next, int timeout_ms)
{
    for (;;) {
        if (xSemaphoreTake(s_st_sem, pdMS_TO_TICKS(timeout_ms)) != pdTRUE) return -1;
        if (s_st.state == 4) return -2;
        if (s_st.state >= want_state && s_st.next_offset >= want_next) return 0;
    }
}

int fwu_begin(fwu_target_t t, uint32_t size, const uint8_t sha256[32], const uint8_t sig[64])
{
    if (!s_st_sem) { s_st_sem = xSemaphoreCreateBinary(); rp_link_set_fw_status_cb(on_status); }
    memset(&s, 0, sizeof s);
    s.t = t;
    s.size = size;
    memcpy(s.sha, sha256, 32);
    mbedtls_sha256_init(&s.h);
    mbedtls_sha256_starts(&s.h, 0);
    if (t == FWU_ESP32) {
        s.part = esp_ota_get_next_update_partition(NULL);
        if (!s.part || esp_ota_begin(s.part, size, &s.ota) != ESP_OK) return -1;
    } else {
        if (!rp_link_up()) return -1;
        beam_fw_begin_t b = {.target = (uint8_t)t, .size = size, .chunk = CHUNK};
        memcpy(b.sha256, sha256, 32);
        if (sig) memcpy(b.sig, sig, 64);
        xSemaphoreTake(s_st_sem, 0);
        rp_link_send(MSG_FW_BEGIN, &b, sizeof b);
        if (wait_status(1, 0, 3000) != 0) return -2;     /* Luckfox may need to wake its flash */
    }
    s.active = true;
    return 0;
}

static int send_chunk(void)
{
    beam_fw_chunk_t c;
    c.offset = s.done;
    memcpy(c.data, s.buf, s.fill);
    for (int tries = 0; tries < 5; tries++) {
        xSemaphoreTake(s_st_sem, 0);
        rp_link_send(MSG_FW_CHUNK, &c, 4 + s.fill);
        if (wait_status(1, s.done + s.fill, 500) == 0) {
            s.done += s.fill;
            s.fill = 0;
            return 0;
        }
    }
    return -1;
}

int fwu_write(const uint8_t *d, size_t n)
{
    if (!s.active) return -1;
    mbedtls_sha256_update(&s.h, d, n);
    if (s.t == FWU_ESP32) {
        s.done += n;
        return esp_ota_write(s.ota, d, n) == ESP_OK ? 0 : -1;
    }
    while (n) {
        const size_t k = CHUNK - s.fill < n ? CHUNK - s.fill : n;
        memcpy(s.buf + s.fill, d, k);
        s.fill += k;
        d += k;
        n -= k;
        if (s.fill == CHUNK && send_chunk() != 0) return -1;
    }
    return 0;
}

int fwu_end(void)
{
    if (!s.active) return -1;
    s.active = false;
    if (s.t != FWU_ESP32 && s.fill && send_chunk() != 0) return -1;
    uint8_t h[32];
    mbedtls_sha256_finish(&s.h, h);
    mbedtls_sha256_free(&s.h);
    if (memcmp(h, s.sha, 32) != 0) {
        ESP_LOGE(TAG, "sha256 mismatch");
        if (s.t == FWU_ESP32) esp_ota_abort(s.ota);
        return -3;
    }
    if (s.t == FWU_ESP32) {
        if (esp_ota_end(s.ota) != ESP_OK || esp_ota_set_boot_partition(s.part) != ESP_OK) return -1;
        ESP_LOGI(TAG, "rebooting into %s", s.part->label);
        vTaskDelay(pdMS_TO_TICKS(300));
        esp_restart();
    }
    xSemaphoreTake(s_st_sem, 0);
    rp_link_send(MSG_FW_END, NULL, 0);
    /* RP2350: verify + reboot (link drops). Luckfox: verify signature + install. */
    return wait_status(2, s.size, 20000) == 0 ? 0 : -4;
}

void fwu_confirm_running(void)
{
    esp_ota_img_states_t st;
    const esp_partition_t *p = esp_ota_get_running_partition();
    if (esp_ota_get_state_partition(p, &st) == ESP_OK && st == ESP_OTA_IMG_PENDING_VERIFY)
        esp_ota_mark_app_valid_cancel_rollback();
}
