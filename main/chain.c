#include "chain.h"

#include <math.h>
#include <string.h>
#include "esp_cpu.h"

#define SMOOTH_COEF      0.2f   // per-block one-pole, ~4.5 ms time constant at 1 ms blocks
#define CHAIN_MAX_BLOCK  96     // up to 96 kHz with 1 ms blocks

/* ======================================================================== */
/* Structure                                                                */
/* ======================================================================== */
int chain_length(const ae_slot_params_t cfg[AE_CHAIN_SLOTS])
{
    int n = 0;
    while (n < AE_CHAIN_SLOTS && cfg[n].type != AE_MOD_NONE) {
        n++;
    }
    return n;
}

void chain_sync(chain_t *c, const ae_slot_params_t cfg[AE_CHAIN_SLOTS])
{
    bool same = true;
    for (int i = 0; i < AE_CHAIN_SLOTS && same; i++) {
        same = c->slot[i].id == cfg[i].id && c->slot[i].type == cfg[i].type;
    }
    if (same) {
        return;
    }

    // Rebuild in a scratch copy, carrying each surviving instance's state along.
    // Static: only the DSP task calls this, one strip at a time.
    static chain_t tmp;
    for (int i = 0; i < AE_CHAIN_SLOTS; i++) {
        chain_slot_t *dst = &tmp.slot[i];
        const ae_slot_params_t *sc = &cfg[i];
        if (sc->type == AE_MOD_NONE || !ae_module_get(sc->type)) {
            memset(dst, 0, offsetof(chain_slot_t, state));
            continue;
        }
        int j = 0;
        while (j < AE_CHAIN_SLOTS && !(c->slot[j].id == sc->id && c->slot[j].type == sc->type)) {
            j++;
        }
        if (j < AE_CHAIN_SLOTS) {
            *dst = c->slot[j];
        } else {
            memset(dst, 0, offsetof(chain_slot_t, state));
            dst->id = sc->id;
            dst->type = sc->type;
            dst->live = false;      // reset() on first process; fades in from dry
            dst->wet = 0.0f;
        }
    }
    *c = tmp;
}

/* ======================================================================== */
/* Processing                                                               */
/* ======================================================================== */
static bool smooth_params(const ae_module_t *m, float *cur, const float *tgt)
{
    bool changed = false;
    for (int i = 0; i < m->n_params; i++) {
        float c = cur[i], t = tgt[i];
        if (c == t) {
            continue;
        }
        changed = true;
        switch (m->params[i].kind) {
        case AE_PARAM_LOG: {
            if (!(c > 0.0f) || !(t > 0.0f)) {
                cur[i] = t;
                break;
            }
            float next = c * powf(t / c, SMOOTH_COEF);
            cur[i] = (fabsf(next / t - 1.0f) < 1e-5f) ? t : next;
            break;
        }
        case AE_PARAM_LINEAR: {
            float next = c + (t - c) * SMOOTH_COEF;
            float tol = 1e-5f * (m->params[i].max - m->params[i].min);
            cur[i] = (fabsf(t - next) < tol) ? t : next;
            break;
        }
        default:
            cur[i] = t;
            break;
        }
    }
    return changed;
}

void chain_process(chain_t *c, const ae_slot_params_t cfg[AE_CHAIN_SLOTS], float *x, int n, float fs)
{
    // The crossfade needs a dry copy; blocks are 1 ms (48 samples at 48 kHz).
    float dry[CHAIN_MAX_BLOCK];
    if (n > CHAIN_MAX_BLOCK) {
        return;
    }
    // Fraction of the crossfade covered per block.
    const float xfade_step = (float)n * 1000.0f / (AE_BYPASS_XFADE_MS * fs);

    for (int i = 0; i < AE_CHAIN_SLOTS; i++) {
        const ae_slot_params_t *sc = &cfg[i];
        chain_slot_t *sl = &c->slot[i];
        if (sc->type == AE_MOD_NONE) {
            break;
        }
        const ae_module_t *m = ae_module_get(sc->type);
        if (!m || sl->id != sc->id) {
            continue;                       // not synced yet (cannot happen after chain_sync)
        }

        float wet_tgt = sc->bypass ? 0.0f : 1.0f;
        if (sl->wet == 0.0f && wet_tgt == 0.0f) {
            sl->live = false;               // fully bypassed: untouched, bit-exact, free
            sl->cycles = 0;
            sl->gr = 0.0f;
            continue;
        }

        uint32_t t0 = esp_cpu_get_cycle_count();
        bool changed;
        if (!sl->live) {
            // (Re)start from silence at the target values: no glide from stale settings.
            memcpy(sl->cur, sc->p, sizeof(sl->cur));
            memset(sl->state, 0, sizeof(sl->state));
            m->reset(sl->state, sl->cur, fs);
            sl->live = true;
            changed = false;
        } else {
            changed = smooth_params(m, sl->cur, sc->p);
        }

        float w0 = sl->wet, w1;
        if (w0 < wet_tgt) {
            w1 = fminf(w0 + xfade_step, wet_tgt);
        } else {
            w1 = fmaxf(w0 - xfade_step, wet_tgt);
        }

        if (w0 == 1.0f && w1 == 1.0f) {
            m->process(sl->state, sl->cur, changed, x, n);
        } else {
            memcpy(dry, x, (size_t)n * sizeof(float));
            m->process(sl->state, sl->cur, changed, x, n);
            float dw = (w1 - w0) / (float)n, w = w0;
            for (int k = 0; k < n; k++) {
                w += dw;
                x[k] = dry[k] + w * (x[k] - dry[k]);
            }
        }
        sl->wet = w1;
        sl->gr = m->readout ? m->readout(sl->state) : 0.0f;

        uint32_t cyc = esp_cpu_get_cycle_count() - t0;
        sl->cycles = sl->cycles ? sl->cycles + ((int32_t)(cyc - sl->cycles) >> 5) : cyc;
    }
}

/* ======================================================================== */
/* Validation                                                               */
/* ======================================================================== */
void chain_sanitize(ae_slot_params_t cfg[AE_CHAIN_SLOTS], uint16_t *next_id)
{
    // Drop unknown types and close gaps.
    int w = 0;
    for (int r = 0; r < AE_CHAIN_SLOTS; r++) {
        if (ae_module_get(cfg[r].type)) {
            if (w != r) {
                cfg[w] = cfg[r];
            }
            w++;
        }
    }
    for (int i = w; i < AE_CHAIN_SLOTS; i++) {
        memset(&cfg[i], 0, sizeof(cfg[i]));
    }

    for (int i = 0; i < w; i++) {
        ae_slot_params_t *s = &cfg[i];
        const ae_module_t *m = ae_module_get(s->type);
        s->bypass = s->bypass ? 1 : 0;
        for (int k = 0; k < AE_MAX_PARAMS; k++) {
            s->p[k] = (k < m->n_params) ? ae_param_clamp(&m->params[k], s->p[k]) : 0.0f;
        }
        // Unique, non-zero ids.
        bool dup = s->id == 0;
        for (int k = 0; k < i && !dup; k++) {
            dup = cfg[k].id == s->id;
        }
        if (dup) {
            s->id = 0;
        }
    }
    uint16_t nid = *next_id;
    for (int i = 0; i < w; i++) {
        if (cfg[i].id >= nid) {
            nid = cfg[i].id + 1;
        }
    }
    for (int i = 0; i < w; i++) {
        if (cfg[i].id == 0) {
            cfg[i].id = nid++;
        }
    }
    if (nid == 0) {
        nid = 1;
    }
    *next_id = nid;
}
