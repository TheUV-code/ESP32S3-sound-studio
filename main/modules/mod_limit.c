/*
 * limit - brickwall peak limiter with lookahead.
 *
 * Per sample the gain needed to keep that sample under the ceiling is
 * r = min(1, ceiling / |x|). The applied gain is the moving average (over
 * L = lookahead + 1 samples) of the moving minimum (over L samples) of r,
 * applied to the input delayed by `lookahead` samples. Every term of that
 * average is <= the r of the sample it is applied to, so the output cannot
 * exceed the ceiling, and gain reduction ramps in linearly over the lookahead
 * (no clicks). Release is a one-pole recovery that never rises above the
 * average, so it stays safe. A final clamp catches float rounding.
 *
 * Latency = lookahead samples (shows up as linear phase in `tf`).
 * Below the ceiling the delayed signal passes bit-exact.
 */
#include <string.h>
#include "ae_module.h"
#include "dyn_util.h"

#define LIM_MAX_LA  96               // 2 ms at 48 kHz
#define DQ_SIZE     128              // power of 2, > LIM_MAX_LA + 1
#define DQ_MASK     (DQ_SIZE - 1)

typedef struct {
    float fs;
    float ceil;                      // linear
    float a_rel;
    int L;                           // window = lookahead + 1
    int pos;
    float g;                         // applied gain (linear)
    float msum;
    float block_min;                 // linear
    float delay[LIM_MAX_LA + 1];
    float mh[LIM_MAX_LA + 1];        // moving-minimum history (for the moving average)
    // Moving minimum of the required gain: monotonic deque, O(1) per sample.
    uint32_t t, head, tail;
    float dq_v[DQ_SIZE];
    uint32_t dq_t[DQ_SIZE];
} limit_state_t;

_Static_assert(sizeof(limit_state_t) <= AE_SLOT_STATE_BYTES, "state too big");

enum { P_CEIL, P_REL, P_LA };

static const ae_param_desc_t k_params[] = {
    [P_CEIL] = { "ceiling",   "dB",  -40.0f, 0.0f,     -1.0f, AE_PARAM_LINEAR, NULL },
    [P_REL]  = { "release",   "ms",  1.0f,   5000.0f,  50.0f, AE_PARAM_LOG,    NULL },
    [P_LA]   = { "lookahead", "smp", 0.0f,   (float)LIM_MAX_LA, 48.0f, AE_PARAM_STEP, NULL },
};

static void limit_window(limit_state_t *st, int L)
{
    st->L = L;
    st->pos = 0;
    st->msum = (float)L;
    for (int i = 0; i <= LIM_MAX_LA; i++) {
        st->delay[i] = 0.0f;
        st->mh[i] = 1.0f;
    }
    st->t = st->head = st->tail = 0;     // empty deque = window of 1.0s (r is never above 1)
}

static void limit_update(limit_state_t *st, const float *p)
{
    st->ceil = dyn_db2lin(p[P_CEIL]);
    st->a_rel = dyn_coef(p[P_REL], st->fs);
    int L = (int)p[P_LA] + 1;
    if (L != st->L) {
        limit_window(st, L);         // latency changes: restart the window
    }
}

static void limit_reset(void *state, const float *p, float fs)
{
    limit_state_t *st = state;
    st->fs = fs;
    st->g = 1.0f;
    st->L = 0;
    limit_update(st, p);
}

static void limit_process(void *state, const float *p, bool p_changed, float *x, int n)
{
    limit_state_t *st = state;
    if (p_changed) {
        limit_update(st, p);
    }
    const int L = st->L;
    const float ceil = st->ceil, a_rel = st->a_rel, invL = 1.0f / (float)L;
    float g = st->g, msum = st->msum, gmin = 1.0f;
    int pos = st->pos;
    uint32_t t = st->t, head = st->head, tail = st->tail;

    for (int i = 0; i < n; i++) {
        float v = x[i];
        float a = fabsf(v);
        float r = (a > ceil) ? ceil / a : 1.0f;

        // Moving minimum over the last L samples: keep only candidates that can still be the minimum.
        while (tail != head && st->dq_v[(tail - 1) & DQ_MASK] >= r) {
            tail--;
        }
        st->dq_v[tail & DQ_MASK] = r;
        st->dq_t[tail & DQ_MASK] = t;
        tail++;
        if (t - st->dq_t[head & DQ_MASK] >= (uint32_t)L) {   // unsigned: survives counter wrap
            head++;                  // oldest candidate left the window
        }
        float m = st->dq_v[head & DQ_MASK];
        t++;

        msum += m - st->mh[pos];
        st->mh[pos] = m;
        float b = msum * invL;
        if (b > 1.0f) {
            b = 1.0f;
        }

        st->delay[pos] = v;
        int rd = pos + 1 == L ? 0 : pos + 1;
        float y = st->delay[rd];     // input from L-1 samples ago
        pos = rd;

        if (b <= g) {
            g = b;
        } else {
            g = a_rel * g + (1.0f - a_rel) * b;
            if (b == 1.0f && g > 0.9999999f) {
                g = 1.0f;
            }
        }
        if (g < gmin) {
            gmin = g;
        }
        if (g != 1.0f) {
            y *= g;
            if (y > ceil) {
                y = ceil;
            } else if (y < -ceil) {
                y = -ceil;
            }
        }
        x[i] = y;
    }
    // Re-sum exactly once per block so rounding in the running sum never builds up.
    msum = 0.0f;
    for (int k = 0; k < L; k++) {
        msum += st->mh[k];
    }
    st->msum = msum;
    st->pos = pos;
    st->t = t;
    st->head = head;
    st->tail = tail;
    st->g = g;
    st->block_min = gmin;
}

static float limit_readout(void *state)
{
    float g = ((limit_state_t *)state)->block_min;
    return g >= 1.0f ? 0.0f : dyn_lin2db(g);
}

const ae_module_t ae_mod_limit = {
    .name = "limit",
    .help = "brickwall limiter: output never exceeds ceiling; latency = lookahead samples",
    .n_params = sizeof(k_params) / sizeof(k_params[0]),
    .params = k_params,
    .state_size = sizeof(limit_state_t),
    .reset = limit_reset,
    .process = limit_process,
    .readout = limit_readout,
};
