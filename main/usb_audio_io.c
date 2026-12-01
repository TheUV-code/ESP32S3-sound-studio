#include "usb_audio_io.h"

#include <math.h>
#include <stdatomic.h>
#include <string.h>

#include "audio_engine.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "tusb.h"
#include "usb_device_uac.h"

static const char *TAG = "usb_io";

#define CH          2
#define BPS         CONFIG_UAC_BYTES_PER_SAMPLE      // bytes per sample slot: 2, 3 or 4
#define RES         CONFIG_UAC_BIT_RESOLUTION        // 16, 24 or 32
#define FRAME_BYTES (CH * BPS)
#define MIC_IDLE_US 10000u                           // no mic callback this long -> stream closed
#define CHUNK       64                               // frames per conversion chunk

_Static_assert(CONFIG_UAC_SPEAKER_CHANNEL_NUM == CH, "firmware expects 2 speaker channels");
_Static_assert(CONFIG_UAC_MIC_CHANNEL_NUM == CH, "firmware expects 2 mic channels");

static _Atomic uint32_t s_last_mic_us;
static _Atomic bool s_mic_seen;
static _Atomic uint32_t s_last_spk_us;
static _Atomic bool s_spk_seen;

static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static usb_io_stats_t s_stats;

/* ======================================================================== */
/* Sample conversion                                                        */
/* ======================================================================== */
static inline float sample_to_float(const uint8_t *p)
{
#if BPS == 2
    return (float)(int16_t)(p[0] | (p[1] << 8)) * (1.0f / 32768.0f);
#elif BPS == 3
    int32_t v = (int32_t)(((uint32_t)p[0] << 8) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 24)) >> 8;
    return (float)v * (1.0f / 8388608.0f);
#else
    int32_t v = (int32_t)((uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24));
#if RES == 24
    return (float)(v >> 8) * (1.0f / 8388608.0f);     // 24-in-32 is MSB-aligned
#else
    return (float)v * (1.0f / 2147483648.0f);
#endif
#endif
}

/* Returns true if the sample had to be clipped. */
static inline bool float_to_sample(float x, uint8_t *p)
{
    bool clip = false;
#if BPS == 2
    float v = x * 32768.0f;
    if (v > 32767.0f) { v = 32767.0f; clip = true; }
    if (v < -32768.0f) { v = -32768.0f; clip = true; }
    int32_t s = (int32_t)lrintf(v);
    p[0] = (uint8_t)s;
    p[1] = (uint8_t)(s >> 8);
#elif BPS == 3 || RES == 24
    float v = x * 8388608.0f;
    if (v > 8388607.0f) { v = 8388607.0f; clip = true; }
    if (v < -8388608.0f) { v = -8388608.0f; clip = true; }
    int32_t s = (int32_t)lrintf(v);
#if BPS == 3
    p[0] = (uint8_t)s;
    p[1] = (uint8_t)(s >> 8);
    p[2] = (uint8_t)(s >> 16);
#else
    uint32_t u = (uint32_t)s << 8;
    p[0] = (uint8_t)u;
    p[1] = (uint8_t)(u >> 8);
    p[2] = (uint8_t)(u >> 16);
    p[3] = (uint8_t)(u >> 24);
#endif
#else
    if (x > 0.99999994f) { x = 0.99999994f; clip = true; }
    if (x < -1.0f) { x = -1.0f; clip = true; }
    uint32_t u = (uint32_t)(int32_t)lrintf(x * 2147483648.0f);
    p[0] = (uint8_t)u;
    p[1] = (uint8_t)(u >> 8);
    p[2] = (uint8_t)(u >> 16);
    p[3] = (uint8_t)(u >> 24);
#endif
    return clip;
}

/* ======================================================================== */
/* UAC callbacks (core 0)                                                   */
/* ======================================================================== */

/* Speaker endpoint: Windows -> ESP. Called with ~1 ms of audio at a time. */
static esp_err_t uac_output_cb(uint8_t *buf, size_t len, void *ctx)
{
    (void)ctx;
    float tmp[CHUNK * CH];
    size_t frames = len / FRAME_BYTES;

    atomic_store(&s_last_spk_us, (uint32_t)esp_timer_get_time());
    atomic_store(&s_spk_seen, true);

    while (frames) {
        size_t n = frames > CHUNK ? CHUNK : frames;
        for (size_t i = 0; i < n * CH; i++) {
            tmp[i] = sample_to_float(buf + i * BPS);
        }
        audio_engine_push_speaker(tmp, n);
        buf += n * FRAME_BYTES;
        frames -= n;
    }
    return ESP_OK;
}

/*
 * Mic endpoint: ESP -> Windows.
 *
 * The component's own mic task would pull audio on the ESP's crystal clock,
 * which drifts against the USB host clock that delivers the speaker audio
 * (a dropped or repeated sample every second or so). Instead the DSP task
 * writes each processed block straight into TinyUSB's IN FIFO (see
 * usb_audio_io_sink) and TinyUSB's IN flow control (47/48/49-frame packets
 * around the half-full set-point) absorbs any rate difference. This callback
 * therefore delivers nothing and only tells us the stream is open.
 */
static esp_err_t uac_input_cb(uint8_t *buf, size_t len, size_t *bytes_read, void *ctx)
{
    (void)buf;
    (void)len;
    (void)ctx;
    atomic_store(&s_last_mic_us, (uint32_t)esp_timer_get_time());
    atomic_store(&s_mic_seen, true);
    *bytes_read = 0;
    return ESP_OK;
}

static void uac_set_mute_cb(uint32_t mute, void *ctx)
{
    (void)ctx;
    portENTER_CRITICAL(&s_mux);
    s_stats.host_mute = mute != 0;
    portEXIT_CRITICAL(&s_mux);
}

static void uac_set_volume_cb(uint32_t volume, void *ctx)
{
    (void)ctx;
    // Deliberately not applied: the test path should stay bit-exact
    // regardless of where the Windows slider sits.
    portENTER_CRITICAL(&s_mux);
    s_stats.host_volume = (int)volume;
    portEXIT_CRITICAL(&s_mux);
}

static inline bool recently(_Atomic bool *seen, _Atomic uint32_t *last_us, uint32_t window_us)
{
    return atomic_load(seen) && ((uint32_t)esp_timer_get_time() - atomic_load(last_us)) < window_us;
}

/* ======================================================================== */
/* Engine sink (core 1)                                                     */
/* ======================================================================== */
void usb_audio_io_sink(const float *interleaved, size_t frames)
{
    if (!recently(&s_mic_seen, &s_last_mic_us, MIC_IDLE_US)) {
        return;
    }
    tu_fifo_t *ff = tud_audio_get_ep_in_ff();
    if (ff == NULL) {
        return;
    }

    uint8_t buf[AE_BLOCK * FRAME_BYTES];
    uint32_t clips[CH] = {0};
    if (frames > AE_BLOCK) {
        frames = AE_BLOCK;
    }
    for (size_t i = 0; i < frames; i++) {
        for (int c = 0; c < CH; c++) {
            clips[c] += float_to_sample(interleaved[i * CH + c], buf + (i * CH + c) * BPS);
        }
    }

    uint16_t bytes = (uint16_t)(frames * FRAME_BYTES);
    bool overflow = tu_fifo_remaining(ff) < bytes;   // FIFO is overwritable: never write past the read pointer
    if (!overflow) {
        tud_audio_write(buf, bytes);
    }
    uint32_t level = tu_fifo_count(ff) / FRAME_BYTES;

    portENTER_CRITICAL(&s_mux);
    s_stats.in_fifo_overflows += overflow;
    s_stats.clips[0] += clips[0];
    s_stats.clips[1] += clips[1];
    if (level < s_stats.in_fifo_min) {
        s_stats.in_fifo_min = level;
    }
    if (level > s_stats.in_fifo_max) {
        s_stats.in_fifo_max = level;
    }
    s_stats.in_fifo_depth = tu_fifo_depth(ff) / FRAME_BYTES;
    portEXIT_CRITICAL(&s_mux);
}

/* ======================================================================== */
/* Public                                                                   */
/* ======================================================================== */
void usb_audio_io_get_stats(usb_io_stats_t *out)
{
    portENTER_CRITICAL(&s_mux);
    *out = s_stats;
    portEXIT_CRITICAL(&s_mux);
    out->spk_streaming = recently(&s_spk_seen, &s_last_spk_us, 20000);
    out->mic_streaming = recently(&s_mic_seen, &s_last_mic_us, MIC_IDLE_US);
    if (out->in_fifo_min == UINT32_MAX) {
        out->in_fifo_min = 0;
    }
}

void usb_audio_io_reset_stats(void)
{
    portENTER_CRITICAL(&s_mux);
    s_stats.in_fifo_min = UINT32_MAX;
    s_stats.in_fifo_max = 0;
    s_stats.in_fifo_overflows = 0;
    s_stats.clips[0] = s_stats.clips[1] = 0;
    portEXIT_CRITICAL(&s_mux);
}

esp_err_t usb_audio_io_start(void)
{
    usb_audio_io_reset_stats();
    s_stats.host_volume = -1;

    uac_device_config_t cfg = {
        .output_cb = uac_output_cb,
        .input_cb = uac_input_cb,
        .set_mute_cb = uac_set_mute_cb,
        .set_volume_cb = uac_set_volume_cb,
        .cb_ctx = NULL,
    };
    esp_err_t err = uac_device_init(&cfg);
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "UAC2 device: %d Hz, %d-bit in %d-byte slots, 2 in / 2 out",
                 CONFIG_UAC_SAMPLE_RATE, RES, BPS);
    }
    return err;
}
