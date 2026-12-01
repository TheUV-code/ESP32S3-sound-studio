/*
 * filter - steep lowpass / highpass, Butterworth or Linkwitz-Riley.
 *
 * slope = 6 dB/oct per order, 6..48.
 *   bw  Butterworth of that order: second-order sections with
 *       Q_k = 1 / (2 cos(phi_k)), phi_k = (2k-1) pi / 2N (N even) or k pi / N
 *       (N odd, plus a first-order section for the real pole).
 *   lr  Linkwitz-Riley: a Butterworth of half the order, applied twice
 *       (-6 dB at freq). Needs an even order: 6/18/30/42 are rounded up.
 *       A lowpass and highpass at the same freq sum to an allpass (flat
 *       magnitude); for LR12 and LR36 invert one side (strip pol inv).
 *
 * Sections are trapezoidal SVFs / one-poles (bilinear transform prewarped at
 * freq), so the response equals scipy.signal.butter(..., fs=48000).
 */
#include <math.h>
#include "ae_module.h"

#define MAX_SVF  4
#define MAX_OP   2

typedef struct {
    float fs;
    int hp;                          // 0 = lowpass, 1 = highpass
    int n_svf, n_op;
    float g;                         // tan(pi f / fs)
    float a1[MAX_SVF], a2[MAX_SVF], a3[MAX_SVF], k[MAX_SVF];
    float ic1[MAX_SVF], ic2[MAX_SVF];
    float op_G;                      // one-pole: g / (1 + g)
    float op_s[MAX_OP];
} filter_state_t;

_Static_assert(sizeof(filter_state_t) <= AE_SLOT_STATE_BYTES, "state too big");

static const char *const k_types[] = { "lowpass", "highpass", NULL };
static const char *const k_slopes[] = { "6", "12", "18", "24", "30", "36", "42", "48", NULL };
static const char *const k_align[] = { "bw", "lr", NULL };

enum { P_TYPE, P_FREQ, P_SLOPE, P_ALIGN };

static const ae_param_desc_t k_params[] = {
    [P_TYPE]  = { "type",  "",   0.0f,  1.0f,     0.0f,    AE_PARAM_STEP, k_types },
    [P_FREQ]  = { "freq",  "Hz", 10.0f, 23000.0f, 1000.0f, AE_PARAM_LOG,  NULL },
    [P_SLOPE] = { "slope", "",   0.0f,  7.0f,     3.0f,    AE_PARAM_STEP, k_slopes },   // dB/oct
    [P_ALIGN] = { "align", "",   0.0f,  1.0f,     1.0f,    AE_PARAM_STEP, k_align },
};

static void filter_update(filter_state_t *st, const float *p, bool restructure)
{
    int order = (int)p[P_SLOPE] + 1;
    bool lr = p[P_ALIGN] >= 0.5f;
    int bw_order = lr ? (order + 1) / 2 : order;     // Butterworth order per pass
    int passes = lr ? 2 : 1;

    float f = p[P_FREQ];
    if (f > 0.49f * st->fs) {
        f = 0.49f * st->fs;
    }
    st->g = tanf((float)M_PI * f / st->fs);
    st->hp = p[P_TYPE] >= 0.5f;

    int n2 = bw_order / 2, n1 = bw_order & 1;
    int ns = 0;
    for (int pass = 0; pass < passes; pass++) {
        for (int k = 1; k <= n2; k++, ns++) {
            // Pole-pair angle from the negative real axis: (2k-1)pi/2N for even N,
            // k*pi/N for odd N (the odd order's real pole is the one-pole section).
            float phi = (float)(2 * k - 1 + n1) * (float)M_PI / (2.0f * bw_order);
            float q = 1.0f / (2.0f * cosf(phi));
            float kk = 1.0f / q, g = st->g;
            st->k[ns] = kk;
            st->a1[ns] = 1.0f / (1.0f + g * (g + kk));
            st->a2[ns] = g * st->a1[ns];
            st->a3[ns] = g * st->a2[ns];
        }
    }
    st->op_G = st->g / (1.0f + st->g);
    if (restructure || ns != st->n_svf || n1 * passes != st->n_op) {
        for (int i = 0; i < MAX_SVF; i++) {
            st->ic1[i] = st->ic2[i] = 0.0f;
        }
        for (int i = 0; i < MAX_OP; i++) {
            st->op_s[i] = 0.0f;
        }
    }
    st->n_svf = ns;
    st->n_op = n1 * passes;
}

static void filter_reset(void *state, const float *p, float fs)
{
    filter_state_t *st = state;
    st->fs = fs;
    filter_update(st, p, true);
}

static void filter_process(void *state, const float *p, bool p_changed, float *x, int n)
{
    filter_state_t *st = state;
    if (p_changed) {
        filter_update(st, p, false);
    }
    const int hp = st->hp;

    for (int s = 0; s < st->n_svf; s++) {
        const float a1 = st->a1[s], a2 = st->a2[s], a3 = st->a3[s], k = st->k[s];
        float ic1 = st->ic1[s], ic2 = st->ic2[s];
        for (int i = 0; i < n; i++) {
            float v0 = x[i];
            float v3 = v0 - ic2;
            float v1 = a1 * ic1 + a2 * v3;
            float v2 = ic2 + a2 * ic1 + a3 * v3;
            ic1 = 2.0f * v1 - ic1;
            ic2 = 2.0f * v2 - ic2;
            x[i] = hp ? (v0 - k * v1 - v2) : v2;
        }
        st->ic1[s] = (fabsf(ic1) < 1e-20f) ? 0.0f : ic1;
        st->ic2[s] = (fabsf(ic2) < 1e-20f) ? 0.0f : ic2;
    }
    const float G = st->op_G;
    for (int s = 0; s < st->n_op; s++) {
        float z = st->op_s[s];
        for (int i = 0; i < n; i++) {
            float v0 = x[i];
            float v = (v0 - z) * G;
            float lp = v + z;
            z = lp + v;
            x[i] = hp ? (v0 - lp) : lp;
        }
        st->op_s[s] = (fabsf(z) < 1e-20f) ? 0.0f : z;
    }
}

const ae_module_t ae_mod_filter = {
    .name = "filter",
    .help = "lowpass/highpass 6..48 dB/oct, Butterworth (bw) or Linkwitz-Riley (lr) - crossovers",
    .n_params = sizeof(k_params) / sizeof(k_params[0]),
    .params = k_params,
    .state_size = sizeof(filter_state_t),
    .reset = filter_reset,
    .process = filter_process,
};
