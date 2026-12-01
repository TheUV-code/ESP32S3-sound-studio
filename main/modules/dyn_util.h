#pragma once
/* Small helpers shared by the dynamics modules. */
#include <math.h>
#include <stdint.h>

#define DYN_FLOOR_LIN  1e-10f        // -200 dB: log of silence
#define DYN_ZERO_DB    -1e-5f        // gain closer to 0 dB than this snaps to exactly 0 (bit-exact)

/*
 * Fast log2 / exp2. newlib's log2f / exp2f cost hundreds of cycles on the
 * ESP32-S3, and a compressor whose gain is moving needs one of each per
 * sample. Checked in float32 against float64 over 1e-10..1e3 / -126..20:
 * log2 within 2e-6 (1.2e-5 dB), exp2 within 9.2e-8 relative (8e-7 dB).
 */
static inline float dyn_fast_log2(float x)       // x must be a normal positive float
{
    union { float f; uint32_t u; } v = { .f = x };
    int e = (int)((v.u >> 23) & 0xff) - 127;
    v.u = (v.u & 0x007fffffu) | 0x3f800000u;     // mantissa in [1, 2)
    float m = v.f;
    if (m > 1.41421356f) {                       // centre on 1: m in [0.707, 1.414)
        m *= 0.5f;
        e += 1;
    }
    float z = (m - 1.0f) / (m + 1.0f);           // |z| <= 0.172
    float z2 = z * z;
    // log2(m) = (2 / ln 2) * atanh(z), odd series to z^9
    float p = z * (2.8853900818f + z2 * (0.9617966939f + z2 * (0.5770780164f +
                   z2 * (0.4121985831f + z2 * 0.3205988980f))));
    return (float)e + p;
}

static inline float dyn_fast_exp2(float x)
{
    if (x < -126.0f) {
        return 0.0f;
    }
    if (x > 127.0f) {
        x = 127.0f;
    }
    int i = (int)(x >= 0.0f ? x + 0.5f : x - 0.5f);
    float r = x - (float)i;                      // [-0.5, 0.5]
    // 2^r = e^(r ln 2), Taylor to degree 7
    float p = 1.0f + r * (0.69314718f + r * (0.24022651f + r * (0.05550411f + r * (0.00961813f +
              r * (0.00133336f + r * (0.00015404f + r * 0.0000152527f))))));
    union { uint32_t u; float f; } s = { .u = (uint32_t)(i + 127) << 23 };
    return p * s.f;
}

static inline float dyn_lin2db(float x)          // 20 log10 |x|
{
    return 6.0205999f * dyn_fast_log2(x > DYN_FLOOR_LIN ? x : DYN_FLOOR_LIN);
}

static inline float dyn_pow2db(float x)          // 10 log10 x (x = mean square)
{
    return 3.0103f * dyn_fast_log2(x > 1e-20f ? x : 1e-20f);
}

static inline float dyn_db2lin(float db)
{
    return dyn_fast_exp2(db * 0.16609640f);      // 10^(db/20)
}

/* One-pole coefficient for a time constant (63 % of a step) in ms. */
static inline float dyn_coef(float ms, float fs)
{
    return (ms > 0.0f) ? expf(-1000.0f / (ms * fs)) : 0.0f;
}

/*
 * Peak-hold level detector: the largest |x| of the current block and the
 * DYN_HOLD_BLOCKS blocks before it (~20 ms at 1 ms blocks). Rises instantly,
 * holds over the troughs of anything above ~50 Hz, so a steady tone reads a
 * steady level (the static curve is exact and the dB conversion can be
 * cached). Release of the level starts after the hold; the module's own
 * release smoothing follows.
 */
#define DYN_HOLD_BLOCKS  20

typedef struct {
    float blk[DYN_HOLD_BLOCKS];      // max |x| of each previous block
    int idx;
    float held;                      // max over blk[]
    float cur;                       // max |x| so far in the current block
    float lin, db;                   // cache for the dB conversion
} dyn_peak_t;

static inline void dyn_peak_init(dyn_peak_t *d)
{
    *d = (dyn_peak_t) { .lin = -1.0f };          // no cached value yet
}

static inline float dyn_peak_sample(dyn_peak_t *d, float x)
{
    float a = fabsf(x);
    if (a > d->cur) {
        d->cur = a;
    }
    return d->cur > d->held ? d->cur : d->held;
}

static inline void dyn_peak_end_block(dyn_peak_t *d)
{
    d->blk[d->idx] = d->cur;
    d->idx = (d->idx + 1 == DYN_HOLD_BLOCKS) ? 0 : d->idx + 1;
    d->cur = 0.0f;
    float h = 0.0f;
    for (int i = 0; i < DYN_HOLD_BLOCKS; i++) {
        h = d->blk[i] > h ? d->blk[i] : h;
    }
    d->held = h;
}

static inline float dyn_peak_db(dyn_peak_t *d, float lin)
{
    if (lin != d->lin) {
        d->lin = lin;
        d->db = dyn_lin2db(lin);
    }
    return d->db;
}

/* Cached 10^(db/20) for a gain that is constant most of the time. */
typedef struct {
    float db, lin;
} dyn_gain_t;

static inline void dyn_gain_init(dyn_gain_t *g)
{
    g->db = 0.0f;
    g->lin = 1.0f;
}

static inline float dyn_gain_lin(dyn_gain_t *g, float db)
{
    if (db != g->db) {
        g->db = db;
        g->lin = dyn_db2lin(db);
    }
    return g->lin;
}
