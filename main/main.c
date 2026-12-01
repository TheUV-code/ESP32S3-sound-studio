/*
 * ESP32-S3 Audio Lab - Phase 2
 *
 * USB Audio Class 2.0 device, 2 in / 2 out, 48 kHz.
 * Windows plays into the "speaker", the ESP routes/processes it together with
 * internal test generators, and sends the result back as the "microphone".
 *
 * Core 0: TinyUSB, UAC speaker/mic tasks, serial console
 * Core 1: DSP task (audio_engine.c), effect chains (chain.c, modules/)
 */
#include "audio_engine.h"
#include "console_cmds.h"
#include "esp_log.h"
#include "scenes.h"
#include "usb_audio_io.h"

static const char *TAG = "main";

void app_main(void)
{
    ESP_LOGI(TAG, "ESP32-S3 Audio Lab, phase 2");

    esp_err_t err = scenes_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "NVS init failed (%s): scenes unavailable", esp_err_to_name(err));
    }

    // Engine first, so the speaker callback always has somewhere to push.
    ESP_ERROR_CHECK(audio_engine_start(usb_audio_io_sink));

    // Boot scene is read before USB starts, so the flash access can't disturb audio.
    if (err == ESP_OK) {
        ae_params_t p;
        err = scene_load(SCENE_BOOT, &p);
        if (err == ESP_OK) {
            ae_set_params(&p);
            ESP_LOGI(TAG, "loaded scene '" SCENE_BOOT "'");
        } else if (err != ESP_ERR_NOT_FOUND) {
            ESP_LOGW(TAG, "scene '" SCENE_BOOT "' not loaded: %s", esp_err_to_name(err));
        }
    }

    ESP_ERROR_CHECK(usb_audio_io_start());
    ESP_ERROR_CHECK(console_start());

    ESP_LOGI(TAG, "ready - type 'help' on this console");
}
