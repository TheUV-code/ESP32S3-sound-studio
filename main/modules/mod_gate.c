/*
 * gate - downward expander / noise gate.
 *
 *   level   peak held over ~20 ms (dyn_util.h): instant rise, rides over troughs
 *   curve   above threshold: 0 dB. Below: (level - threshold) * (ratio - 1),
 *           limited to -range. ratio 2 = gentle expander, 100 = hard gate.
 *   hold    after the level drops below threshold the gate stays open for
 *           `hold` ms before it starts closing
 *   smooth  attack = opening speed, release = closing speed (63 % in dB)
 *
 * While open (above threshold, no gain change) the signal passes bit-exact.
 */
#include "ae_module.h"
#include "dyn_util.h"

typedef struct {
    float fs;
    float a_att, a_rel;
    float thr, rm1, range;          // rm1 = ratio - 1
    int hold_n, hold_left;
    float gs;                       // smoothed gain, dB (<= 0)
    float block_min;
    dyn_peak_t peak;
    dyn_gain_t gain;
} gate_state_t;

_Static_assert(sizeof(gate_state_t) <= AE_SLOT_STATE_BYTES, "state too big");

enum { P_THR, P_RATIO, P_RANGE, P_ATT, P_HOLD, P_REL };

static const ae_param_desc_t k_params[] = {
    [P_THR]   = { "threshold", "dB", -100.0f, 0.0f,    -50.0f, AE_PARAM_LINEAR, NULL },
    [P_RATIO] = { "ratio",     "",   1.0f,    100.0f,  100.0f, AE_PARAM_LOG,    NULL },
    [P_RANGE] = { "range",     "dB", 0.0f,    100.0f,  60.0f,  AE_PARAM_LINEAR, NULL },
    [P_ATT]   = { "attack",    "ms", 0.05f,   200.0f,  0.5f,   AE_PARAM_LOG,    NULL },
    [P_HOLD]  = { "hold",      "ms", 0.0f,    2000.0f, 20.0f,  AE_PARAM_LINEAR, NULL },
    [P_REL]   = { "release",   "ms", 1.0f,    5000.0f, 100.0f, AE_PARAM_LOG,    NULL },
};

static void gate_update(gate_state_t *st, const float *p)
{
    st->thr = p[P_THR];
    st->rm1 = p[P_RATIO] - 1.0f;
    st->range = p[P_RANGE];
    st->a_att = dyn_coef(p[P_ATT], st->fs);
    st->a_rel = dyn_coef(p[P_REL], st->fs);
    st->hold_n = (int)(p[P_HOLD] * 0.001f * st->fs + 0.5f);
}

static void gate_reset(void *state, const float *p, float fs)
{
    gate_state_t *st = state;
    st->fs = fs;
    dyn_peak_init(&st->peak);
    dyn_gain_init(&st->gain);
    gate_update(st, p);
    st->gs = -p[P_RANGE];           // start closed: no burst of noise when inserted
}

static void gate_process(void *state, const float *p, bool p_changed, float *x, int n)
{
    gate_state_t *st = state;
    if (p_changed) {
        gate_update(st, p);
    }
    const float a_att = st->a_att, a_rel = st->a_rel;
    const float thr = st->thr, rm1 = st->rm1, range = st->range;
    float gs = st->gs, bmin = 0.0f;
    int hold = st->hold_left;

    for (int i = 0; i < n; i++) {
        float v = x[i];
        float lvl = dyn_peak_db(&st->peak, dyn_peak_sample(&st->peak, v));

        float tgt;
        if (lvl >= thr) {
            hold = st->hold_n;
            tgt = 0.0f;
        } else if (hold > 0) {
            hold--;
            tgt = 0.0f;
        } else {
            tgt = (lvl - thr) * rm1;
            if (tgt < -range) {
                tgt = -range;
            }
        }
        if (gs != tgt) {
            float c = (tgt > gs) ? a_att : a_rel;
            gs = c * gs + (1.0f - c) * tgt;
            if (fabsf(gs - tgt) < 1e-4f) {
                gs = tgt;                       // settled: lets the gain cache hit
            }
            if (gs > DYN_ZERO_DB) {
                gs = 0.0f;
            }
        }
        if (gs < bmin) {
            bmin = gs;
        }
        if (gs != 0.0f) {
            x[i] = v * dyn_gain_lin(&st->gain, gs);
        }
    }
    dyn_peak_end_block(&st->peak);
    st->gs = gs;
    st->hold_left = hold;
    st->block_min = bmin;
}

static float gate_readout(void *state)
{
    return ((gate_state_t *)state)->block_min;
}

const ae_module_t ae_mod_gate = {
    .name = "gate",
    .help = "noise gate / downward expander with hold and range",
    .n_params = sizeof(k_params) / sizeof(k_params[0]),
    .params = k_params,
    .state_size = sizeof(gate_state_t),
    .reset = gate_reset,
    .process = gate_process,
    .readout = gate_readout,
};
