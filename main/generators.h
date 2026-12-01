#pragma once
/*
 * Test-signal generators. Rendered inside the DSP task, so they are
 * sample-accurate and share the same clock as the processed audio.
 */
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    GEN_OFF = 0,
    GEN_SINE,      // f1 [Hz]
    GEN_SWEEP,     // exponential (Farina) sweep f1 -> f2 over duration_s, then gap_s silence, repeats
    GEN_WHITE,     // uniform white noise
    GEN_PINK,      // white noise through Paul Kellet's pinking filter (-3 dB/oct)
    GEN_IMPULSE,   // single-sample impulse every period_ms
} gen_type_t;

typedef struct {
    gen_type_t type;
    float level_db;     // peak level in dBFS (approximate for pink noise)
    float f1;           // sine frequency / sweep start
    float f2;           // sweep end
    float duration_s;   // sweep length
    float gap_s;        // silence after each sweep (lets reverb tails decay)
    float period_ms;    // impulse period
} gen_config_t;

typedef struct {
    gen_config_t cfg;
    float fs;
    float amp;
    // sine (32-bit DDS)
    uint32_t phase;
    uint32_t phase_inc;
    // sweep
    float sweep_phase;      // cycles, wrapped to [0,1)
    float sweep_inc;        // cycles/sample at current position
    float sweep_ratio;      // per-sample multiplicative increment growth
    uint32_t sweep_pos;     // sample index inside one period
    uint32_t sweep_len;     // samples of active sweep
    uint32_t sweep_total;   // sweep + gap
    double sweep_L;         // T / ln(f2/f1) in samples
    // noise
    uint32_t rng;
    float pink_b[7];
    // impulse
    uint32_t imp_pos;
    uint32_t imp_period;
} gen_state_t;

void gen_init(gen_state_t *g, const gen_config_t *cfg, float fs);
void gen_render(gen_state_t *g, float *out, size_t n);
const char *gen_type_name(gen_type_t t);

#ifdef __cplusplus
}
#endif
