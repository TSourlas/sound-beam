/*
 * Beam ESP32: Bluetooth audio front end and phone setup.
 *   - A2DP sink (SBC) + AVRCP absolute volume -> I2S master (32-bit slots) to the RP2350
 *   - UART link to the RP2350 (beam_proto.h), settings in NVS
 *   - setup: SoftAP "Beam-XXXX" + http://beam.local (pairing, volume cap, owner enrolment,
 *     privacy, night mode, aim offset, mount, firmware update)
 */
#include <string.h>

#include "beam_esp.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"

static const char *TAG = "beam";

void app_main(void)
{
    esp_err_t e = nvs_flash_init();
    if (e == ESP_ERR_NVS_NO_FREE_PAGES || e == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        e = nvs_flash_init();
    }
    ESP_ERROR_CHECK(e);

    settings_init();
    rp_link_init();
    bt_audio_init(settings_device_name());

    /* First boot (no phone ever paired): open the setup AP and make the speaker discoverable. */
    if (settings_get()->version == 0) {
        bt_audio_set_pairing(true);
        setup_web_start();
    }

    int64_t t_boot = esp_timer_get_time();
    bool confirmed = false;
    beam_esp_audio_t last = {0};
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(100));

        /* audio state to the RP2350 on change and at 1 Hz */
        static int tick;
        beam_esp_audio_t a;
        bt_audio_get(&a);
        if (memcmp(&a, &last, sizeof a) != 0 || ++tick >= 10) {
            rp_link_send(MSG_ESP_AUDIO, &a, sizeof a);
            last = a;
            tick = 0;
        }

        /* delay report: RP2350 pipeline latency */
        beam_rp_status_t st;
        rp_link_status(&st);
        if (st.pipeline_latency_us_div16) bt_audio_set_rp_latency_us(st.pipeline_latency_us_div16 * 16u);

        /* keep the new ESP32 image once the RP2350 link has been up for 10 s */
        if (!confirmed && rp_link_up() && esp_timer_get_time() - t_boot > 10000000) {
            fwu_confirm_running();
            confirmed = true;
            ESP_LOGI(TAG, "image confirmed");
        }
    }
}
