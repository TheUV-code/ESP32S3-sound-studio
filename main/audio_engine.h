#pragma once
/*
 * Audio engine: block-based float DSP running on core 1.
 *
 * Signal graph:
 *
 *   sources            strips                                    outputs (USB mic)
 *   spkL ─┐            ┌─ s0: chain → delay → gain/polarity/mute ─┐
 *   spkR ─┤  route in  ├─ s1: ...                                ├─ route out ─ micL
 *   genA ─┤ ─────────► ├─ s2: ...                                │ ──────────► micR
 *   genB ─┘ (4x4 gain) └─ s3: ...                                ┘ (2x8 gain, any
 *                                                                  source or strip)
 *   chain = up to AE_CHAIN_SLOTS effect modules (chain.h, modules/ae_module.h)
 *
 * Clocking:
 *   - While Windows is playing to the speaker endpoint, blocks are processed
 *     as soon as speaker data arrives ("host clock"): input and output share
 *     the USB clock, so there is no drift and no sample slipping.
 *   - Otherwise a 1 ms esp_timer paces the engine ("local clock"), so the
 *     generators keep streaming to the mic endpoint on their own.
 */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "chain.h"
#include "esp_err.h"
#include "generators.h"

#ifdef __cplusplus
extern "C" {
#endif

#define AE_SAMPLE_RATE      CONFIG_UAC_SAMPLE_RATE
#define AE_BLOCK            (AE_SAMPLE_RATE / 1000)   // 1 ms blocks (48 @ 48 kHz)
#define AE_NUM_SRC          4                          // spkL spkR genA genB
#define AE_NUM_STRIPS       4                          // s0..s3
#define AE_NUM_NODES        (AE_NUM_SRC + AE_NUM_STRIPS)
#define AE_NUM_OUT          2                          // micL micR
#define AE_NUM_GEN          2
#define AE_MAX_DELAY        (AE_SAMPLE_RATE / 10)      // 100 ms per strip

enum { NODE_SPK_L = 0, NODE_SPK_R, NODE_GEN_A, NODE_GEN_B, NODE_S0, NODE_S1, NODE_S2, NODE_S3 };

typedef struct {
    float gain;        // linear
    bool invert;
    bool mute;
    uint32_t delay;    // samples
    ae_slot_params_t chain[AE_CHAIN_SLOTS];      // effect chain, runs before delay and gain
} ae_strip_params_t;

/* Bump whenever ae_params_t (or anything inside it) changes layout or
 * meaning: saved scenes with another version are refused. */
#define AE_PARAMS_VERSION   2

typedef struct {
    float route_in[AE_NUM_STRIPS][AE_NUM_SRC];   // linear gains, 0 = not connected
    float route_out[AE_NUM_OUT][AE_NUM_NODES];   // linear gains, 0 = not connected
    ae_strip_params_t strip[AE_NUM_STRIPS];
    gen_config_t gen[AE_NUM_GEN];
    uint32_t gen_trigger[AE_NUM_GEN];            // bump to restart a generator (e.g. re-trigger a sweep)
    uint16_t next_id;                            // next chain instance id
} ae_params_t;

typedef struct {
    float peak;        // linear, since last reset
    float rms;         // linear, since last reset
} ae_meter_t;

typedef struct {
    bool host_clock;              // true = paced by incoming speaker audio
    uint64_t blocks;              // processed blocks
    uint64_t spk_frames;          // frames received from USB speaker endpoint
    uint32_t in_overflows;        // speaker ring full (DSP too slow)
    uint32_t local_ticks_missed;  // local clock ticks dropped (DSP too slow)
    uint32_t cycles_avg;          // CPU cycles per block (smoothed)
    uint32_t cycles_max;          // worst block since last reset
    uint32_t cycles_budget;       // cycles available per block
    ae_meter_t node[AE_NUM_NODES];
    ae_meter_t out[AE_NUM_OUT];
    uint32_t slot_cycles[AE_NUM_STRIPS][AE_CHAIN_SLOTS];   // smoothed, 0 = bypassed / empty
    float slot_gr[AE_NUM_STRIPS][AE_CHAIN_SLOTS];          // dynamics gain reduction, last block, dB
    float slot_gr_peak[AE_NUM_STRIPS][AE_CHAIN_SLOTS];     // most negative since last reset, dB
} ae_stats_t;

/* Receives each processed block, interleaved stereo float, from the DSP task. */
typedef void (*ae_sink_fn_t)(const float *interleaved, size_t frames);

esp_err_t audio_engine_start(ae_sink_fn_t sink);

/* Called from the USB speaker task: interleaved stereo float. */
void audio_engine_push_speaker(const float *interleaved, size_t frames);

/* Parameter access (thread-safe, cheap; applied at the next block boundary). */
void ae_get_params(ae_params_t *out);
void ae_set_params(const ae_params_t *in);

/* Power-on defaults (plain loopback, empty chains, generators off). */
void ae_default_params(ae_params_t *p);
/* Make externally sourced params (e.g. a loaded scene) safe to run. */
void ae_sanitize_params(ae_params_t *p);

void ae_get_stats(ae_stats_t *out);
void ae_reset_stats(void);

/* Meters and gain reduction since the previous ae_read_live() call (for a
 * polling GUI); independent of the 'since reset' values in ae_stats_t. */
typedef struct {
    ae_meter_t node[AE_NUM_NODES];
    ae_meter_t out[AE_NUM_OUT];
    float gr[AE_NUM_STRIPS][AE_CHAIN_SLOTS];     // most negative gain change, dB
} ae_live_t;
void ae_read_live(ae_live_t *out);

const char *ae_node_name(int node);
int ae_node_from_name(const char *name);   // -1 if unknown

#ifdef __cplusplus
}
#endif
