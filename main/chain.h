#pragma once
/*
 * Per-strip effect chain: up to AE_CHAIN_SLOTS module instances run in order.
 *
 * Configuration (ae_slot_params_t) lives in ae_params_t and is edited by the
 * console; the runtime (chain_t) lives in the DSP task. Every instance has a
 * unique id, so inserting, removing or reordering slots moves the running
 * state along with its module instead of resetting the whole chain.
 */
#include <stdbool.h>
#include <stdint.h>
#include "ae_module.h"

#ifdef __cplusplus
extern "C" {
#endif

#define AE_CHAIN_SLOTS      8
#define AE_BYPASS_XFADE_MS  10      // dry/wet crossfade when (un)bypassing or inserting

/* Console-side configuration of one slot. type == AE_MOD_NONE ends the chain. */
typedef struct {
    uint16_t id;                    // unique instance id, 0 = empty
    uint8_t type;                   // ae_module_id_t
    uint8_t bypass;
    float p[AE_MAX_PARAMS];         // parameter targets
} ae_slot_params_t;

/* DSP-side runtime of one slot. */
typedef struct {
    uint16_t id;
    uint8_t type;
    bool live;                      // state initialised and running
    float wet;                      // 0 = fully bypassed, 1 = fully processed
    float cur[AE_MAX_PARAMS];       // smoothed parameters
    uint32_t cycles;                // smoothed CPU cycles per block
    float gr;                       // dynamics: gain change in dB during the last block (<= 0)
    uint64_t state[AE_SLOT_STATE_BYTES / sizeof(uint64_t)];
} chain_slot_t;

typedef struct {
    chain_slot_t slot[AE_CHAIN_SLOTS];
} chain_t;

/* DSP task: match the runtime to a (possibly restructured) configuration. */
void chain_sync(chain_t *c, const ae_slot_params_t cfg[AE_CHAIN_SLOTS]);

/* DSP task: run the chain over x[n] in place. */
void chain_process(chain_t *c, const ae_slot_params_t cfg[AE_CHAIN_SLOTS], float *x, int n, float fs);

/* Any context: make a configuration safe to run (known types, no gaps,
 * clamped parameters, unique non-zero ids). *next_id is advanced past every id. */
void chain_sanitize(ae_slot_params_t cfg[AE_CHAIN_SLOTS], uint16_t *next_id);

/* Any context: number of used slots. */
int chain_length(const ae_slot_params_t cfg[AE_CHAIN_SLOTS]);

#ifdef __cplusplus
}
#endif
