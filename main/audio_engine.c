#include "audio_engine.h"

#include <math.h>
#include <stdatomic.h>
#include <string.h>
#include <strings.h>

#include "esp_check.h"
#include "esp_cpu.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "engine";

#define DSP_TASK_CORE       1
#define DSP_TASK_PRIO       20
#define DSP_TASK_STACK      8192                 // sync_params() copies ae_params_t (~1.5 KB)

#define RING_FRAMES         2048u                // speaker input ring, power of 2
#define RING_MASK           (RING_FRAMES - 1u)
#define DELAY_LEN           8192u                // >= AE_MAX_DELAY + AE_BLOCK, power of 2
#define DELAY_MASK          (DELAY_LEN - 1u)
#define SPK_IDLE_US         20000u               // speaker silent this long -> local clock
#define MAX_CATCHUP_BLOCKS  4u
#define SMOOTH_COEF         0.2f                 // per-block gain smoothing (~4.5 ms time constant)

/* ------------------------------------------------------------------------ */
/* Speaker input ring: single producer (USB spk task, core 0),              */
/* single consumer (DSP task, core 1). Interleaved stereo float.            */
/* ------------------------------------------------------------------------ */
static float s_ring[RING_FRAMES * 2];
static _Atomic uint32_t s_ring_wr;
static _Atomic uint32_t s_ring_rd;
static _Atomic uint32_t s_last_spk_us;
static _Atomic bool s_spk_seen;
static _Atomic uint32_t s_local_ticks;

/* ------------------------------------------------------------------------ */
/* Shared parameters / stats                                                */
/* ------------------------------------------------------------------------ */
static portMUX_TYPE s_param_mux = portMUX_INITIALIZER_UNLOCKED;
static ae_params_t s_shared_params;
static volatile uint32_t s_param_version;

typedef struct {
    float peak;
    float sumsq;
    uint32_t count;
} meter_acc_t;

static portMUX_TYPE s_stats_mux = portMUX_INITIALIZER_UNLOCKED;
static struct {
    uint64_t blocks;
    uint64_t spk_frames;
    uint32_t in_overflows;
    uint32_t local_ticks_missed;
    uint32_t cycles_avg;
    uint32_t cycles_max;
    bool host_clock;
    meter_acc_t node[AE_NUM_NODES];
    meter_acc_t out[AE_NUM_OUT];
    uint32_t slot_cycles[AE_NUM_STRIPS][AE_CHAIN_SLOTS];
    float slot_gr[AE_NUM_STRIPS][AE_CHAIN_SLOTS];
    float slot_gr_peak[AE_NUM_STRIPS][AE_CHAIN_SLOTS];
    // Live view: same meters / gain reduction, cleared by every ae_read_live() (GUI polling).
    meter_acc_t live_node[AE_NUM_NODES];
    meter_acc_t live_out[AE_NUM_OUT];
    float live_gr[AE_NUM_STRIPS][AE_CHAIN_SLOTS];
} s_stats;

/* ------------------------------------------------------------------------ */
/* DSP-task private state (only touched on core 1)                          */
/* ------------------------------------------------------------------------ */
static struct {
    ae_params_t p;                                   // last applied target params
    uint32_t version;
    float route_in_cur[AE_NUM_STRIPS][AE_NUM_SRC];   // smoothed gains
    float route_out_cur[AE_NUM_OUT][AE_NUM_NODES];
    float strip_gain_cur[AE_NUM_STRIPS];
    gen_state_t gen[AE_NUM_GEN];
    float *delay_buf[AE_NUM_STRIPS];
    uint32_t delay_wr[AE_NUM_STRIPS];
    chain_t chain[AE_NUM_STRIPS];                    // effect chain runtime (~18 KB, internal RAM)
    float node[AE_NUM_NODES][AE_BLOCK];
    float out[AE_NUM_OUT][AE_BLOCK];
    float inter[AE_BLOCK * AE_NUM_OUT];
    meter_acc_t m_node[AE_NUM_NODES];
    meter_acc_t m_out[AE_NUM_OUT];
} s_dsp;

static TaskHandle_t s_dsp_task;
static ae_sink_fn_t s_sink;
static esp_timer_handle_t s_tick_timer;

/* ======================================================================== */
/* Node names                                                               */
/* ======================================================================== */
static const char *const k_node_names[AE_NUM_NODES] = {
    "spkL", "spkR", "genA", "genB", "s0", "s1", "s2", "s3",
};

const char *ae_node_name(int node)
{
    return (node >= 0 && node < AE_NUM_NODES) ? k_node_names[node] : "?";
}

int ae_node_from_name(const char *name)
{
    for (int i = 0; i < AE_NUM_NODES; i++) {
        if (strcasecmp(name, k_node_names[i]) == 0) {
            return i;
        }
    }
    return -1;
}

/* ======================================================================== */
/* Speaker ring                                                             */
/* ======================================================================== */
void audio_engine_push_speaker(const float *interleaved, size_t frames)
{
    uint32_t wr = atomic_load_explicit(&s_ring_wr, memory_order_relaxed);
    uint32_t rd = atomic_load_explicit(&s_ring_rd, memory_order_acquire);
    uint32_t space = RING_FRAMES - (wr - rd);

    if (frames > space) {
        portENTER_CRITICAL(&s_stats_mux);
        s_stats.in_overflows++;
        portEXIT_CRITICAL(&s_stats_mux);
        frames = space;
    }
    for (size_t i = 0; i < frames; i++) {
        uint32_t idx = ((wr + i) & RING_MASK) * 2;
        s_ring[idx] = interleaved[2 * i];
        s_ring[idx + 1] = interleaved[2 * i + 1];
    }
    atomic_store_explicit(&s_ring_wr, wr + frames, memory_order_release);
    atomic_store_explicit(&s_last_spk_us, (uint32_t)esp_timer_get_time(), memory_order_relaxed);
    atomic_store_explicit(&s_spk_seen, true, memory_order_relaxed);

    portENTER_CRITICAL(&s_stats_mux);
    s_stats.spk_frames += frames;
    portEXIT_CRITICAL(&s_stats_mux);

    if (s_dsp_task) {
        xTaskNotifyGive(s_dsp_task);
    }
}

static inline uint32_t ring_level(void)
{
    return atomic_load_explicit(&s_ring_wr, memory_order_acquire) -
           atomic_load_explicit(&s_ring_rd, memory_order_relaxed);
}

static void ring_pop_planar(float *l, float *r, size_t frames)
{
    uint32_t rd = atomic_load_explicit(&s_ring_rd, memory_order_relaxed);
    for (size_t i = 0; i < frames; i++) {
        uint32_t idx = ((rd + i) & RING_MASK) * 2;
        l[i] = s_ring[idx];
        r[i] = s_ring[idx + 1];
    }
    atomic_store_explicit(&s_ring_rd, rd + frames, memory_order_release);
}

static void ring_flush(void)
{
    atomic_store_explicit(&s_ring_rd, atomic_load_explicit(&s_ring_wr, memory_order_acquire),
                          memory_order_release);
}

/* ======================================================================== */
/* Parameters                                                               */
/* ======================================================================== */
void ae_default_params(ae_params_t *p)
{
    memset(p, 0, sizeof(*p));
    p->next_id = 1;
    // Each strip listens to "its" source by default.
    for (int s = 0; s < AE_NUM_STRIPS; s++) {
        p->route_in[s][s] = 1.0f;
        p->strip[s].gain = 1.0f;
    }
    // Plain loopback: micL <- spkL, micR <- spkR (bit-exact path).
    p->route_out[0][NODE_SPK_L] = 1.0f;
    p->route_out[1][NODE_SPK_R] = 1.0f;
    for (int g = 0; g < AE_NUM_GEN; g++) {
        p->gen[g] = (gen_config_t) {
            .type = GEN_OFF, .level_db = -20.0f, .f1 = 1000.0f, .f2 = 20000.0f,
            .duration_s = 5.0f, .gap_s = 1.0f, .period_ms = 500.0f,
        };
    }
}

static float sane_gain(float g, float max_abs)
{
    if (!isfinite(g)) {
        return 0.0f;
    }
    return g > max_abs ? max_abs : (g < -max_abs ? -max_abs : g);
}

void ae_sanitize_params(ae_params_t *p)
{
    for (int s = 0; s < AE_NUM_STRIPS; s++) {
        for (int src = 0; src < AE_NUM_SRC; src++) {
            p->route_in[s][src] = sane_gain(p->route_in[s][src], 16.0f);
        }
        ae_strip_params_t *sp = &p->strip[s];
        sp->gain = sane_gain(sp->gain, 16.0f);
        sp->invert = sp->invert ? true : false;
        sp->mute = sp->mute ? true : false;
        if (sp->delay > AE_MAX_DELAY) {
            sp->delay = AE_MAX_DELAY;
        }
    }
    for (int o = 0; o < AE_NUM_OUT; o++) {
        for (int n = 0; n < AE_NUM_NODES; n++) {
            p->route_out[o][n] = sane_gain(p->route_out[o][n], 16.0f);
        }
    }
    for (int g = 0; g < AE_NUM_GEN; g++) {
        gen_config_t *c = &p->gen[g];
        if ((unsigned)c->type > GEN_IMPULSE || !isfinite(c->level_db) || !isfinite(c->f1) ||
            !isfinite(c->f2) || !isfinite(c->duration_s) || !isfinite(c->gap_s) || !isfinite(c->period_ms)) {
            c->type = GEN_OFF;
        }
        if (c->level_db > 0.0f) {
            c->level_db = 0.0f;
        }
    }
    if (p->next_id == 0) {
        p->next_id = 1;
    }
    for (int s = 0; s < AE_NUM_STRIPS; s++) {
        chain_sanitize(p->strip[s].chain, &p->next_id);
    }
}

void ae_get_params(ae_params_t *out)
{
    portENTER_CRITICAL(&s_param_mux);
    *out = s_shared_params;
    portEXIT_CRITICAL(&s_param_mux);
}

void ae_set_params(const ae_params_t *in)
{
    portENTER_CRITICAL(&s_param_mux);
    s_shared_params = *in;
    s_param_version++;
    portEXIT_CRITICAL(&s_param_mux);
}

/* DSP side: pull in new params at a block boundary. */
static void sync_params(void)
{
    if (s_param_version == s_dsp.version) {
        return;
    }
    ae_params_t p;
    portENTER_CRITICAL(&s_param_mux);
    p = s_shared_params;
    s_dsp.version = s_param_version;
    portEXIT_CRITICAL(&s_param_mux);

    for (int g = 0; g < AE_NUM_GEN; g++) {
        if (memcmp(&p.gen[g], &s_dsp.p.gen[g], sizeof(gen_config_t)) != 0 ||
            p.gen_trigger[g] != s_dsp.p.gen_trigger[g]) {
            gen_init(&s_dsp.gen[g], &p.gen[g], (float)AE_SAMPLE_RATE);
        }
    }
    for (int s = 0; s < AE_NUM_STRIPS; s++) {
        if (p.strip[s].delay > AE_MAX_DELAY) {
            p.strip[s].delay = AE_MAX_DELAY;
        }
        chain_sync(&s_dsp.chain[s], p.strip[s].chain);
    }
    s_dsp.p = p;
}

/* ======================================================================== */
/* Stats                                                                    */
/* ======================================================================== */
static void meter_block(meter_acc_t *m, const float *x, size_t n)
{
    float peak = m->peak, sumsq = 0.0f;
    for (size_t i = 0; i < n; i++) {
        float a = fabsf(x[i]);
        peak = a > peak ? a : peak;
        sumsq += x[i] * x[i];
    }
    m->peak = peak;
    m->sumsq += sumsq;
    m->count += n;
}

static void meter_add(meter_acc_t *dst, const meter_acc_t *src)
{
    if (src->peak > dst->peak) {
        dst->peak = src->peak;
    }
    dst->sumsq += src->sumsq;
    dst->count += src->count;
}

static ae_meter_t meter_read(const meter_acc_t *m)
{
    ae_meter_t r = { .peak = m->peak, .rms = 0.0f };
    if (m->count) {
        r.rms = sqrtf(m->sumsq / (float)m->count);
    }
    return r;
}

void ae_get_stats(ae_stats_t *out)
{
    memset(out, 0, sizeof(*out));
    portENTER_CRITICAL(&s_stats_mux);
    out->host_clock = s_stats.host_clock;
    out->blocks = s_stats.blocks;
    out->spk_frames = s_stats.spk_frames;
    out->in_overflows = s_stats.in_overflows;
    out->local_ticks_missed = s_stats.local_ticks_missed;
    out->cycles_avg = s_stats.cycles_avg;
    out->cycles_max = s_stats.cycles_max;
    for (int i = 0; i < AE_NUM_NODES; i++) {
        out->node[i] = meter_read(&s_stats.node[i]);
    }
    for (int i = 0; i < AE_NUM_OUT; i++) {
        out->out[i] = meter_read(&s_stats.out[i]);
    }
    memcpy(out->slot_cycles, s_stats.slot_cycles, sizeof(out->slot_cycles));
    memcpy(out->slot_gr, s_stats.slot_gr, sizeof(out->slot_gr));
    memcpy(out->slot_gr_peak, s_stats.slot_gr_peak, sizeof(out->slot_gr_peak));
    portEXIT_CRITICAL(&s_stats_mux);
    out->cycles_budget = (uint32_t)((uint64_t)CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ * 1000000ULL * AE_BLOCK / AE_SAMPLE_RATE);
}

void ae_read_live(ae_live_t *out)
{
    portENTER_CRITICAL(&s_stats_mux);
    for (int i = 0; i < AE_NUM_NODES; i++) {
        out->node[i] = meter_read(&s_stats.live_node[i]);
    }
    for (int i = 0; i < AE_NUM_OUT; i++) {
        out->out[i] = meter_read(&s_stats.live_out[i]);
    }
    memcpy(out->gr, s_stats.live_gr, sizeof(out->gr));
    memset(s_stats.live_node, 0, sizeof(s_stats.live_node));
    memset(s_stats.live_out, 0, sizeof(s_stats.live_out));
    memset(s_stats.live_gr, 0, sizeof(s_stats.live_gr));
    portEXIT_CRITICAL(&s_stats_mux);
}

void ae_reset_stats(void)
{
    portENTER_CRITICAL(&s_stats_mux);
    s_stats.in_overflows = 0;
    s_stats.local_ticks_missed = 0;
    s_stats.cycles_max = 0;
    memset(s_stats.node, 0, sizeof(s_stats.node));
    memset(s_stats.out, 0, sizeof(s_stats.out));
    memset(s_stats.slot_gr_peak, 0, sizeof(s_stats.slot_gr_peak));
    portEXIT_CRITICAL(&s_stats_mux);
}

/* ======================================================================== */
/* DSP primitives                                                           */
/* ======================================================================== */
static inline float smooth_step(float cur, float tgt)
{
    float next = cur + (tgt - cur) * SMOOTH_COEF;
    return (fabsf(tgt - next) < 1e-5f) ? tgt : next;
}

/* dst += g * src, with g ramping linearly across the block if it is changing.
 * At a steady gain of exactly 1.0 this is bit-exact. */
static void mix_ramp(float *restrict dst, const float *restrict src, float *cur, float tgt)
{
    float g0 = *cur;
    if (g0 == 0.0f && tgt == 0.0f) {
        return;
    }
    float g1 = smooth_step(g0, tgt);
    if (g0 == g1) {
        for (int i = 0; i < AE_BLOCK; i++) {
            dst[i] += g0 * src[i];
        }
    } else {
        float d = (g1 - g0) / (float)AE_BLOCK, g = g0;
        for (int i = 0; i < AE_BLOCK; i++) {
            g += d;
            dst[i] += g * src[i];
        }
    }
    *cur = g1;
}

static void gain_ramp(float *x, float *cur, float tgt)
{
    float g0 = *cur;
    if (g0 == 1.0f && tgt == 1.0f) {
        return;                         // bypass: keep it bit-exact
    }
    float g1 = smooth_step(g0, tgt);
    float d = (g1 - g0) / (float)AE_BLOCK, g = g0;
    for (int i = 0; i < AE_BLOCK; i++) {
        g += d;
        x[i] *= g;
    }
    *cur = g1;
}

static void delay_process(int s, float *x, uint32_t delay)
{
    float *buf = s_dsp.delay_buf[s];
    if (!buf) {
        return;
    }
    uint32_t wr = s_dsp.delay_wr[s];
    for (int i = 0; i < AE_BLOCK; i++) {
        buf[(wr + i) & DELAY_MASK] = x[i];      // always write, so changing delay stays continuous
    }
    if (delay) {
        for (int i = 0; i < AE_BLOCK; i++) {
            x[i] = buf[(wr + i - delay) & DELAY_MASK];
        }
    }
    s_dsp.delay_wr[s] = wr + AE_BLOCK;
}

/* ======================================================================== */
/* Block processing                                                         */
/* ======================================================================== */
static void process_block(bool from_ring)
{
    const uint32_t t0 = esp_cpu_get_cycle_count();
    const ae_params_t *p = &s_dsp.p;

    /* 1. Sources */
    if (from_ring) {
        ring_pop_planar(s_dsp.node[NODE_SPK_L], s_dsp.node[NODE_SPK_R], AE_BLOCK);
    } else {
        memset(s_dsp.node[NODE_SPK_L], 0, sizeof(s_dsp.node[0]));
        memset(s_dsp.node[NODE_SPK_R], 0, sizeof(s_dsp.node[0]));
    }
    gen_render(&s_dsp.gen[0], s_dsp.node[NODE_GEN_A], AE_BLOCK);
    gen_render(&s_dsp.gen[1], s_dsp.node[NODE_GEN_B], AE_BLOCK);

    /* 2. Strips: input mix -> effect chain -> delay -> gain/polarity/mute. */
    for (int s = 0; s < AE_NUM_STRIPS; s++) {
        float *x = s_dsp.node[NODE_S0 + s];
        memset(x, 0, sizeof(s_dsp.node[0]));
        for (int src = 0; src < AE_NUM_SRC; src++) {
            mix_ramp(x, s_dsp.node[src], &s_dsp.route_in_cur[s][src], p->route_in[s][src]);
        }
        chain_process(&s_dsp.chain[s], p->strip[s].chain, x, AE_BLOCK, (float)AE_SAMPLE_RATE);
        delay_process(s, x, p->strip[s].delay);
        const ae_strip_params_t *sp = &p->strip[s];
        float tgt = sp->mute ? 0.0f : (sp->invert ? -sp->gain : sp->gain);
        gain_ramp(x, &s_dsp.strip_gain_cur[s], tgt);
    }

    /* 3. Output mix */
    for (int o = 0; o < AE_NUM_OUT; o++) {
        memset(s_dsp.out[o], 0, sizeof(s_dsp.out[0]));
        for (int n = 0; n < AE_NUM_NODES; n++) {
            mix_ramp(s_dsp.out[o], s_dsp.node[n], &s_dsp.route_out_cur[o][n], p->route_out[o][n]);
        }
    }

    /* 4. Meters */
    for (int n = 0; n < AE_NUM_NODES; n++) {
        meter_block(&s_dsp.m_node[n], s_dsp.node[n], AE_BLOCK);
    }
    for (int o = 0; o < AE_NUM_OUT; o++) {
        meter_block(&s_dsp.m_out[o], s_dsp.out[o], AE_BLOCK);
    }

    /* 5. Hand off to USB mic endpoint */
    for (int i = 0; i < AE_BLOCK; i++) {
        s_dsp.inter[2 * i] = s_dsp.out[0][i];
        s_dsp.inter[2 * i + 1] = s_dsp.out[1][i];
    }
    if (s_sink) {
        s_sink(s_dsp.inter, AE_BLOCK);
    }

    const uint32_t cycles = esp_cpu_get_cycle_count() - t0;

    portENTER_CRITICAL(&s_stats_mux);
    s_stats.blocks++;
    s_stats.host_clock = from_ring;
    s_stats.cycles_avg = s_stats.cycles_avg ? s_stats.cycles_avg + ((int32_t)(cycles - s_stats.cycles_avg) >> 6)
                                            : cycles;
    if (cycles > s_stats.cycles_max) {
        s_stats.cycles_max = cycles;
    }
    for (int n = 0; n < AE_NUM_NODES; n++) {
        meter_add(&s_stats.node[n], &s_dsp.m_node[n]);
        meter_add(&s_stats.live_node[n], &s_dsp.m_node[n]);
        s_dsp.m_node[n] = (meter_acc_t) {0};
    }
    for (int o = 0; o < AE_NUM_OUT; o++) {
        meter_add(&s_stats.out[o], &s_dsp.m_out[o]);
        meter_add(&s_stats.live_out[o], &s_dsp.m_out[o]);
        s_dsp.m_out[o] = (meter_acc_t) {0};
    }
    for (int s = 0; s < AE_NUM_STRIPS; s++) {
        for (int i = 0; i < AE_CHAIN_SLOTS; i++) {
            const chain_slot_t *sl = &s_dsp.chain[s].slot[i];
            s_stats.slot_cycles[s][i] = sl->cycles;
            s_stats.slot_gr[s][i] = sl->gr;
            if (sl->gr < s_stats.slot_gr_peak[s][i]) {
                s_stats.slot_gr_peak[s][i] = sl->gr;
            }
            if (sl->gr < s_stats.live_gr[s][i]) {
                s_stats.live_gr[s][i] = sl->gr;
            }
        }
    }
    portEXIT_CRITICAL(&s_stats_mux);
}

/* ======================================================================== */
/* Task + clocking                                                          */
/* ======================================================================== */
static void tick_cb(void *arg)
{
    (void)arg;
    atomic_fetch_add_explicit(&s_local_ticks, 1, memory_order_relaxed);
    xTaskNotifyGive(s_dsp_task);
}

static void dsp_task(void *arg)
{
    (void)arg;
    for (;;) {
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(5));
        sync_params();

        uint32_t now = (uint32_t)esp_timer_get_time();
        bool host_clock = atomic_load(&s_spk_seen) &&
                          (now - atomic_load(&s_last_spk_us)) < SPK_IDLE_US;

        if (host_clock) {
            atomic_store(&s_local_ticks, 0);
            while (ring_level() >= AE_BLOCK) {
                process_block(true);
            }
        } else {
            if (ring_level()) {
                ring_flush();               // leftovers from a stream that just stopped
            }
            uint32_t ticks = atomic_exchange(&s_local_ticks, 0);
            if (ticks > MAX_CATCHUP_BLOCKS) {
                portENTER_CRITICAL(&s_stats_mux);
                s_stats.local_ticks_missed += ticks - MAX_CATCHUP_BLOCKS;
                portEXIT_CRITICAL(&s_stats_mux);
                ticks = MAX_CATCHUP_BLOCKS;
            }
            while (ticks--) {
                process_block(false);
            }
        }
    }
}

esp_err_t audio_engine_start(ae_sink_fn_t sink)
{
    s_sink = sink;

    ae_default_params(&s_shared_params);
    s_param_version = 1;
    s_dsp.version = 0;
    // Make the first sync_params() initialise the generators.
    memset(&s_dsp.p.gen, 0xff, sizeof(s_dsp.p.gen));
    for (int s = 0; s < AE_NUM_STRIPS; s++) {
        s_dsp.strip_gain_cur[s] = 1.0f;
        s_dsp.route_in_cur[s][s] = 1.0f;
    }
    s_dsp.route_out_cur[0][NODE_SPK_L] = 1.0f;
    s_dsp.route_out_cur[1][NODE_SPK_R] = 1.0f;

    // Delay lines live in PSRAM: 4 x 32 KB, plenty of room left for reverbs later.
    for (int s = 0; s < AE_NUM_STRIPS; s++) {
        s_dsp.delay_buf[s] = heap_caps_calloc(DELAY_LEN, sizeof(float), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!s_dsp.delay_buf[s]) {
            s_dsp.delay_buf[s] = heap_caps_calloc(DELAY_LEN, sizeof(float), MALLOC_CAP_INTERNAL);
        }
        ESP_RETURN_ON_FALSE(s_dsp.delay_buf[s], ESP_ERR_NO_MEM, TAG, "delay alloc");
    }

    BaseType_t ok = xTaskCreatePinnedToCore(dsp_task, "dsp", DSP_TASK_STACK, NULL,
                                            DSP_TASK_PRIO, &s_dsp_task, DSP_TASK_CORE);
    ESP_RETURN_ON_FALSE(ok == pdPASS, ESP_FAIL, TAG, "dsp task");

    const esp_timer_create_args_t targs = {
        .callback = tick_cb,
        .name = "ae_tick",
    };
    ESP_RETURN_ON_ERROR(esp_timer_create(&targs, &s_tick_timer), TAG, "timer");
    ESP_RETURN_ON_ERROR(esp_timer_start_periodic(s_tick_timer, 1000000ULL * AE_BLOCK / AE_SAMPLE_RATE),
                        TAG, "timer start");

    ESP_LOGI(TAG, "engine up: %d Hz, block %d, %d strips, DSP on core %d",
             AE_SAMPLE_RATE, AE_BLOCK, AE_NUM_STRIPS, DSP_TASK_CORE);
    return ESP_OK;
}
