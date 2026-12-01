#pragma once
/*
 * Glue between the USB Audio Class device (espressif/usb_device_uac) and the
 * audio engine: sample-format conversion and stream bookkeeping.
 */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    bool spk_streaming;          // Windows is sending to the speaker endpoint
    bool mic_streaming;          // Windows is reading from the mic endpoint
    uint32_t in_fifo_depth;      // frames
    uint32_t in_fifo_min;        // frames, since last reset (after each write)
    uint32_t in_fifo_max;
    uint32_t in_fifo_overflows;  // blocks dropped because the IN FIFO was full
    uint32_t clips[2];           // output samples clipped to full scale, micL/micR
    int host_volume;             // last value from the Windows volume slider (0..100), not applied
    bool host_mute;              // last mute request from Windows, not applied
} usb_io_stats_t;

esp_err_t usb_audio_io_start(void);

/* Engine sink: called from the DSP task with each processed block. */
void usb_audio_io_sink(const float *interleaved, size_t frames);

void usb_audio_io_get_stats(usb_io_stats_t *out);
void usb_audio_io_reset_stats(void);

#ifdef __cplusplus
}
#endif
