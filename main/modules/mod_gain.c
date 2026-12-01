/*
 * gain - trim with optional polarity flip.
 * The framework smooths the dB value per block; here the linear gain is
 * ramped per sample across each block. Exactly 0 dB, not inverted, is a no-op
 * (bit-exact).
 */
#include <math.h>
#include "ae_module.h"

typedef struct {
    float g;            // linear gain applied at the end of the last block
} gain_state_t;

_Static_assert(sizeof(gain_state_t) <= AE_SLOT_STATE_BYTES, "state too big");

static const char *const k_onoff[] = { "off", "on", NULL };

static const ae_param_desc_t k_params[] = {
    { "gain",   "dB", -80.0f, 24.0f, 0.0f, AE_PARAM_LINEAR, NULL },
    { "invert", "",   0.0f,   1.0f,  0.0f, AE_PARAM_STEP,   k_onoff },
};

static float target(const float *p)
{
    float g = (p[0] <= -80.0f) ? 0.0f : powf(10.0f, p[0] / 20.0f);
    return p[1] >= 0.5f ? -g : g;
}

static void gain_reset(void *state, const float *p, float fs)
{
    (void)fs;
    ((gain_state_t *)state)->g = target(p);
}

static void gain_process(void *state, const float *p, bool p_changed, float *x, int n)
{
    gain_state_t *st = state;
    float g0 = st->g;
    float g1 = p_changed ? target(p) : g0;

    if (g0 == g1) {
        if (g0 == 1.0f) {
            return;
        }
        for (int i = 0; i < n; i++) {
            x[i] *= g0;
        }
    } else {
        float d = (g1 - g0) / (float)n, g = g0;
        for (int i = 0; i < n; i++) {
            g += d;
            x[i] *= g;
        }
    }
    st->g = g1;
}

const ae_module_t ae_mod_gain = {
    .name = "gain",
    .help = "trim and polarity",
    .n_params = sizeof(k_params) / sizeof(k_params[0]),
    .params = k_params,
    .state_size = sizeof(gain_state_t),
    .reset = gain_reset,
    .process = gain_process,
};
