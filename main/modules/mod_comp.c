/*
 * comp - feed-forward compressor (log domain).
 *
 *   level   peak: peak held over ~20 ms (dyn_util.h), so a steady tone gives
 *           exactly the static curve; rms: 10 ms mean square in dB
 *   curve   soft knee of width "knee" around "threshold", then 1:ratio
 *   smooth  on the gain (not the level): attack while gain reduction grows,
 *           release while it shrinks ("smooth decoupled" detector, Giannoulis,
 *           Massberg & Reiss, JAES 2012). Time constants = 63 % of a step in dB.
 *   output  x * 10^((gain + makeup) / 20)
 *
 * Below threshold with makeup 0 the signal passes bit-exact.
 * With rms detection a sine reads 3 dB below its peak.
 */
#include "ae_module.h"
#include "dyn_util.h"

typedef struct {
    float fs;
    float a_att, a_rel, a_rms;
    float thr, slope, knee, makeup;   // slope = 1/ratio - 1 (<= 0)
    int rms;
    float ms;                         // rms detector state
    float gs;                         // smoothed gain, dB (<= 0)
    float block_min;
    dyn_peak_t peak;
    dyn_gain_t gain;
} comp_state_t;

_Static_assert(sizeof(comp_state_t) <= AE_SLOT_STATE_BYTES, "state too big");

static const char *const k_detect[] = { "peak", "rms", NULL };

enum { P_THR, P_RATIO, P_KNEE, P_ATT, P_REL, P_MAKEUP, P_DETECT };

static const ae_param_desc_t k_params[] = {
    [P_THR]    = { "threshold", "dB", -80.0f, 0.0f,    -20.0f, AE_PARAM_LINEAR, NULL },
    [P_RATIO]  = { "ratio",     "",   1.0f,   100.0f,  4.0f,   AE_PARAM_LOG,    NULL },
    [P_KNEE]   = { "knee",      "dB", 0.0f,   30.0f,   6.0f,   AE_PARAM_LINEAR, NULL },
    [P_ATT]    = { "attack",    "ms", 0.05f,  500.0f,  5.0f,   AE_PARAM_LOG,    NULL },
    [P_REL]    = { "release",   "ms", 1.0f,   5000.0f, 100.0f, AE_PARAM_LOG,    NULL },
    [P_MAKEUP] = { "makeup",    "dB", -20.0f, 40.0f,   0.0f,   AE_PARAM_LINEAR, NULL },
    [P_DETECT] = { "detect",    "",   0.0f,   1.0f,    0.0f,   AE_PARAM_STEP,   k_detect },
};

static void comp_update(comp_state_t *st, const float *p)
{
    st->thr = p[P_THR];
    st->slope = 1.0f / p[P_RATIO] - 1.0f;
    st->knee = p[P_KNEE];
    st->a_att = dyn_coef(p[P_ATT], st->fs);
    st->a_rel = dyn_coef(p[P_REL], st->fs);
    st->makeup = p[P_MAKEUP];
    st->rms = p[P_DETECT] >= 0.5f;
}

static void comp_reset(void *state, const float *p, float fs)
{
    comp_state_t *st = state;
    st->fs = fs;
    st->a_rms = dyn_coef(10.0f, fs);
    dyn_peak_init(&st->peak);
    dyn_gain_init(&st->gain);
    comp_update(st, p);
}

/* Static curve: gain in dB (<= 0) for a detector level in dB. */
static inline float comp_curve(const comp_state_t *st, float lvl)
{
    float d = lvl - st->thr;
    float w = st->knee;
    if (2.0f * d <= -w) {
        return 0.0f;
    }
    if (2.0f * d < w) {                         // inside the knee (w > 0 here)
        float t = d + 0.5f * w;
        return st->slope * t * t / (2.0f * w);
    }
    return st->slope * d;
}

static void comp_process(void *state, const float *p, bool p_changed, float *x, int n)
{
    comp_state_t *st = state;
    if (p_changed) {
        comp_update(st, p);
    }
    const float a_att = st->a_att, a_rel = st->a_rel, a_rms = st->a_rms, makeup = st->makeup;
    float gs = st->gs, ms = st->ms, bmin = 0.0f;

    for (int i = 0; i < n; i++) {
        float v = x[i];
        float lvl;
        if (st->rms) {
            ms = a_rms * ms + (1.0f - a_rms) * v * v;
            lvl = dyn_pow2db(ms);
        } else {
            lvl = dyn_peak_db(&st->peak, dyn_peak_sample(&st->peak, v));
        }
        float gc = comp_curve(st, lvl);
        if (gs != gc) {
            float a = (gc < gs) ? a_att : a_rel;
            gs = a * gs + (1.0f - a) * gc;
            if (fabsf(gs - gc) < 1e-4f) {
                gs = gc;                        // settled: lets the gain cache hit
            }
            if (gs > DYN_ZERO_DB) {
                gs = 0.0f;
            }
        }
        if (gs < bmin) {
            bmin = gs;
        }
        float g = gs + makeup;
        if (g != 0.0f) {
            x[i] = v * dyn_gain_lin(&st->gain, g);
        }
    }
    dyn_peak_end_block(&st->peak);
    st->gs = gs;
    st->ms = (ms < 1e-30f) ? 0.0f : ms;
    st->block_min = bmin;
}

static float comp_readout(void *state)
{
    return ((comp_state_t *)state)->block_min;
}

const ae_module_t ae_mod_comp = {
    .name = "comp",
    .help = "compressor: soft knee, attack/release on the gain, peak or rms detection",
    .n_params = sizeof(k_params) / sizeof(k_params[0]),
    .params = k_params,
    .state_size = sizeof(comp_state_t),
    .reset = comp_reset,
    .process = comp_process,
    .readout = comp_readout,
};
