#include "generators.h"

#include <math.h>
#include <string.h>

#define TWO_PI_F 6.28318530717958647692f

static inline float db_to_lin(float db) { return powf(10.0f, db / 20.0f); }

static inline uint32_t xorshift32(uint32_t *s)
{
    uint32_t x = *s;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    *s = x;
    return x;
}

/* Uniform in [-1, 1) */
static inline float rand_bipolar(uint32_t *s)
{
    return (float)(int32_t)xorshift32(s) * (1.0f / 2147483648.0f);
}

const char *gen_type_name(gen_type_t t)
{
    switch (t) {
    case GEN_OFF:     return "off";
    case GEN_SINE:    return "sine";
    case GEN_SWEEP:   return "sweep";
    case GEN_WHITE:   return "white";
    case GEN_PINK:    return "pink";
    case GEN_IMPULSE: return "impulse";
    }
    return "?";
}

/* Reload the sweep's instantaneous increment from the exact formula.
 * Called once per render() call (i.e. per block) so float error in the
 * per-sample multiplicative update never accumulates. */
static void sweep_resync(gen_state_t *g)
{
    double t = (double)g->sweep_pos;
    g->sweep_inc = (float)((double)g->cfg.f1 / g->fs * exp(t / g->sweep_L));
}

void gen_init(gen_state_t *g, const gen_config_t *cfg, float fs)
{
    memset(g, 0, sizeof(*g));
    g->cfg = *cfg;
    g->fs = fs;
    g->amp = db_to_lin(cfg->level_db);
    g->rng = 0x12345678u;

    switch (cfg->type) {
    case GEN_SINE: {
        double inc = (double)cfg->f1 / fs * 4294967296.0;
        g->phase_inc = (uint32_t)(inc + 0.5);
        break;
    }
    case GEN_SWEEP: {
        float f1 = fmaxf(cfg->f1, 1.0f);
        float f2 = fminf(fmaxf(cfg->f2, f1 * 1.001f), fs * 0.5f);
        g->cfg.f1 = f1;
        g->cfg.f2 = f2;
        g->sweep_len = (uint32_t)(fmaxf(cfg->duration_s, 0.05f) * fs);
        g->sweep_total = g->sweep_len + (uint32_t)(fmaxf(cfg->gap_s, 0.0f) * fs);
        g->sweep_L = (double)g->sweep_len / log((double)f2 / f1);
        g->sweep_ratio = (float)exp(1.0 / g->sweep_L);
        sweep_resync(g);
        break;
    }
    case GEN_IMPULSE:
        g->imp_period = (uint32_t)(fmaxf(cfg->period_ms, 1.0f) * fs / 1000.0f);
        break;
    default:
        break;
    }
}

void gen_render(gen_state_t *g, float *out, size_t n)
{
    const float a = g->amp;

    switch (g->cfg.type) {
    case GEN_SINE:
        for (size_t i = 0; i < n; i++) {
            out[i] = a * sinf((float)g->phase * (TWO_PI_F / 4294967296.0f));
            g->phase += g->phase_inc;
        }
        break;

    case GEN_SWEEP:
        sweep_resync(g);
        for (size_t i = 0; i < n; i++) {
            if (g->sweep_pos < g->sweep_len) {
                out[i] = a * sinf(TWO_PI_F * g->sweep_phase);
                g->sweep_phase += g->sweep_inc;
                g->sweep_phase -= floorf(g->sweep_phase);
                g->sweep_inc *= g->sweep_ratio;
            } else {
                out[i] = 0.0f;
            }
            if (++g->sweep_pos >= g->sweep_total) {
                g->sweep_pos = 0;
                g->sweep_phase = 0.0f;
                sweep_resync(g);
            }
        }
        break;

    case GEN_WHITE:
        for (size_t i = 0; i < n; i++) {
            out[i] = a * rand_bipolar(&g->rng);
        }
        break;

    case GEN_PINK: {
        float *b = g->pink_b;
        for (size_t i = 0; i < n; i++) {
            float w = rand_bipolar(&g->rng);
            b[0] = 0.99886f * b[0] + w * 0.0555179f;
            b[1] = 0.99332f * b[1] + w * 0.0750759f;
            b[2] = 0.96900f * b[2] + w * 0.1538520f;
            b[3] = 0.86650f * b[3] + w * 0.3104856f;
            b[4] = 0.55000f * b[4] + w * 0.5329522f;
            b[5] = -0.7616f * b[5] - w * 0.0168980f;
            float p = b[0] + b[1] + b[2] + b[3] + b[4] + b[5] + b[6] + w * 0.5362f;
            b[6] = w * 0.115926f;
            out[i] = a * p * 0.12f;  // peak ~0.95 of level for uniform input
        }
        break;
    }

    case GEN_IMPULSE:
        for (size_t i = 0; i < n; i++) {
            out[i] = (g->imp_pos == 0) ? a : 0.0f;
            if (++g->imp_pos >= g->imp_period) {
                g->imp_pos = 0;
            }
        }
        break;

    case GEN_OFF:
    default:
        memset(out, 0, n * sizeof(float));
        break;
    }
}
