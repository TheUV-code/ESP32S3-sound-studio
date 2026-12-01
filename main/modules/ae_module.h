#pragma once
/*
 * Effect-module interface.
 *
 * A module processes one mono block in place inside a strip's chain. The
 * framework (chain.c) owns everything around it:
 *   - parameter smoothing: targets come from the console / scenes, the module
 *     sees per-block smoothed values plus a "changed" flag, so it only
 *     recomputes coefficients while something is actually moving;
 *   - bypass: a dry/wet crossfade, and no process() call at all once fully
 *     bypassed (bit-exact and free);
 *   - state memory: AE_SLOT_STATE_BYTES per slot, zeroed before reset();
 *   - CPU accounting per slot.
 *
 * To add a module: write mod_<name>.c with a const ae_module_t, append an id
 * to ae_module_id_t (never renumber: ids are stored in saved scenes), and add
 * it to the table in modules.c.
 */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define AE_MAX_PARAMS        8
#define AE_SLOT_STATE_BYTES  2048       // inline per slot; big buffers (reverbs) will need PSRAM

typedef enum {
    AE_PARAM_LINEAR = 0,   // smoothed linearly (dB, %, ms)
    AE_PARAM_LOG,          // smoothed geometrically, min must be > 0 (Hz, Q, ratios)
    AE_PARAM_STEP,         // applied at once (switches, modes)
} ae_param_kind_t;

typedef struct {
    const char *name;
    const char *unit;              // printed after the value: "dB", "Hz", "" ...
    float min, max, def;
    ae_param_kind_t kind;
    const char *const *choices;    // STEP only: NULL-terminated names, value = index
} ae_param_desc_t;

typedef struct {
    const char *name;
    const char *help;
    uint8_t n_params;
    const ae_param_desc_t *params;
    uint16_t state_size;           // bytes, <= AE_SLOT_STATE_BYTES
    /* Start from silence with parameters p (state is zeroed before the call). */
    void (*reset)(void *state, const float *p, float fs);
    /* Process n samples of x in place. p = this block's smoothed parameters,
     * p_changed = p differs from the previous call. */
    void (*process)(void *state, const float *p, bool p_changed, float *x, int n);
    /* Optional (dynamics): gain change in dB applied during the last block,
     * the most negative value (<= 0). Called on the DSP task after process(). */
    float (*readout)(void *state);
} ae_module_t;

/* Stable ids - stored in saved scenes. Append only, never renumber. */
typedef enum {
    AE_MOD_NONE = 0,
    AE_MOD_GAIN = 1,
    AE_MOD_EQ = 2,
    AE_MOD_COMP = 3,
    AE_MOD_LIMIT = 4,
    AE_MOD_GATE = 5,
    AE_MOD_FILTER = 6,
    AE_MOD_COUNT
} ae_module_id_t;

const ae_module_t *ae_module_get(int id);          // NULL for NONE / unknown
int ae_module_find(const char *name);              // AE_MOD_NONE if unknown
int ae_param_find(const ae_module_t *m, const char *name);    // -1 if unknown

/* Parse "1000", "-6", or a choice name; clamps to the range. */
bool ae_param_parse(const ae_param_desc_t *d, const char *s, float *out);
float ae_param_clamp(const ae_param_desc_t *d, float v);
/* "1000Hz", "+6.0dB", "peak" ... */
void ae_param_format(const ae_param_desc_t *d, float v, char *buf, size_t len);

#ifdef __cplusplus
}
#endif
