/*
 * eq - one filter band.
 *
 * Trapezoidal state-variable filter (A. Simper, "Linear trapezoidal
 * integrated SVF"). Its responses equal the RBJ cookbook biquads (checked
 * offline: < 0.002 dB difference in float32, 10 Hz - 23 kHz, incl. 20 Hz
 * filters), but unlike a float Direct-Form biquad it stays accurate at low
 * frequencies and well-behaved while parameters glide.
 *
 * A peak/shelf at exactly 0 dB passes the input through bit-exact
 * (m0 = 1, m1 = m2 = 0).
 */
#include <math.h>
#include "ae_module.h"

typedef struct {
    float fs;
    float a1, a2, a3;   // SVF core
    float m0, m1, m2;   // output mix: m0*in + m1*band + m2*low
    float ic1, ic2;     // integrator states
} eq_state_t;

_Static_assert(sizeof(eq_state_t) <= AE_SLOT_STATE_BYTES, "state too big");

enum { EQ_PEAK, EQ_LOWSHELF, EQ_HIGHSHELF, EQ_LOWPASS, EQ_HIGHPASS, EQ_BANDPASS, EQ_NOTCH, EQ_ALLPASS };

static const char *const k_types[] = {
    "peak", "lowshelf", "highshelf", "lowpass", "highpass", "bandpass", "notch", "allpass", NULL,
};

static const ae_param_desc_t k_params[] = {
    { "type", "",   0.0f,   7.0f,     0.0f,   AE_PARAM_STEP,   k_types },
    { "freq", "Hz", 10.0f,  23000.0f, 1000.0f, AE_PARAM_LOG,   NULL },
    { "q",    "",   0.1f,   40.0f,    0.707f, AE_PARAM_LOG,    NULL },
    { "gain", "dB", -30.0f, 30.0f,    0.0f,   AE_PARAM_LINEAR, NULL },
};

static void eq_update(eq_state_t *st, const float *p)
{
    int type = (int)p[0];
    float f = p[1];
    if (f > 0.49f * st->fs) {
        f = 0.49f * st->fs;
    }
    float A = powf(10.0f, p[3] / 40.0f);
    float g = tanf((float)M_PI * f / st->fs);
    float k = 1.0f / p[2];
    float m0 = 0.0f, m1 = 0.0f, m2 = 0.0f;

    switch (type) {
    case EQ_PEAK:      k = 1.0f / (p[2] * A); m0 = 1.0f; m1 = k * (A * A - 1.0f); break;
    case EQ_LOWSHELF:  g /= sqrtf(A); m0 = 1.0f; m1 = k * (A - 1.0f); m2 = A * A - 1.0f; break;
    case EQ_HIGHSHELF: g *= sqrtf(A); m0 = A * A; m1 = k * (1.0f - A) * A; m2 = 1.0f - A * A; break;
    case EQ_LOWPASS:   m2 = 1.0f; break;
    case EQ_HIGHPASS:  m0 = 1.0f; m1 = -k; m2 = -1.0f; break;
    case EQ_BANDPASS:  m1 = k; break;
    case EQ_NOTCH:     m0 = 1.0f; m1 = -k; break;
    case EQ_ALLPASS:   m0 = 1.0f; m1 = -2.0f * k; break;
    default:           m0 = 1.0f; break;
    }
    st->a1 = 1.0f / (1.0f + g * (g + k));
    st->a2 = g * st->a1;
    st->a3 = g * st->a2;
    st->m0 = m0;
    st->m1 = m1;
    st->m2 = m2;
}

static void eq_reset(void *state, const float *p, float fs)
{
    eq_state_t *st = state;
    st->fs = fs;
    eq_update(st, p);
}

static void eq_process(void *state, const float *p, bool p_changed, float *x, int n)
{
    eq_state_t *st = state;
    if (p_changed) {
        eq_update(st, p);
    }
    const float a1 = st->a1, a2 = st->a2, a3 = st->a3;
    const float m0 = st->m0, m1 = st->m1, m2 = st->m2;
    float ic1 = st->ic1, ic2 = st->ic2;

    for (int i = 0; i < n; i++) {
        float v0 = x[i];
        float v3 = v0 - ic2;
        float v1 = a1 * ic1 + a2 * v3;
        float v2 = ic2 + a2 * ic1 + a3 * v3;
        ic1 = 2.0f * v1 - ic1;
        ic2 = 2.0f * v2 - ic2;
        x[i] = m0 * v0 + m1 * v1 + m2 * v2;
    }
    // Flush denormals so a decaying tail never slows the FPU down.
    st->ic1 = (fabsf(ic1) < 1e-20f) ? 0.0f : ic1;
    st->ic2 = (fabsf(ic2) < 1e-20f) ? 0.0f : ic2;
}

const ae_module_t ae_mod_eq = {
    .name = "eq",
    .help = "filter band: peak lowshelf highshelf lowpass highpass bandpass notch allpass",
    .n_params = sizeof(k_params) / sizeof(k_params[0]),
    .params = k_params,
    .state_size = sizeof(eq_state_t),
    .reset = eq_reset,
    .process = eq_process,
};
