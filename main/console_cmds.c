#include "console_cmds.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

#include "audio_engine.h"
#include "esp_console.h"
#include "esp_heap_caps.h"
#include "scenes.h"
#include "usb_audio_io.h"

/* ======================================================================== */
/* Helpers                                                                  */
/* ======================================================================== */
static float lin_to_db(float g)
{
    return (g <= 0.0f) ? -INFINITY : 20.0f * log10f(g);
}

/* "off" -> 0 (disconnected); a number -> dB. */
static bool parse_gain(const char *s, float *lin)
{
    if (strcasecmp(s, "off") == 0) {
        *lin = 0.0f;
        return true;
    }
    char *end;
    float db = strtof(s, &end);
    if (end == s || *end) {
        return false;
    }
    *lin = powf(10.0f, db / 20.0f);
    return true;
}

static bool parse_float(const char *s, float *v)
{
    char *end;
    *v = strtof(s, &end);
    return end != s && *end == 0;
}

static int parse_strip(const char *s)
{
    int n = ae_node_from_name(s);
    return (n >= NODE_S0) ? n - NODE_S0 : -1;
}

static void print_gain(float g)
{
    if (g == 0.0f) {
        printf("   off ");
    } else {
        printf(" %+6.1f", lin_to_db(fabsf(g)));
    }
}

static void print_meter(const char *name, ae_meter_t m)
{
    printf("  %-5s peak %7.1f dBFS   rms %7.1f dBFS\n", name, lin_to_db(m.peak), lin_to_db(m.rms));
}

/* ======================================================================== */
/* status / meters / reset                                                  */
/* ======================================================================== */
static int cmd_status(int argc, char **argv)
{
    ae_stats_t st;
    usb_io_stats_t io;
    ae_get_stats(&st);
    usb_audio_io_get_stats(&io);

    printf("USB    speaker %s, mic %s\n", io.spk_streaming ? "STREAMING" : "idle",
           io.mic_streaming ? "STREAMING" : "idle");
    printf("Clock  %s\n", st.host_clock ? "host (locked to speaker stream)" : "local (1 ms timer)");
    printf("DSP    %.1f%% avg, %.1f%% peak of core 1  (%lu / %lu cycles per %d-sample block)\n",
           100.0f * st.cycles_avg / st.cycles_budget, 100.0f * st.cycles_max / st.cycles_budget,
           (unsigned long)st.cycles_avg, (unsigned long)st.cycles_budget, AE_BLOCK);
    printf("Blocks %llu processed, %llu speaker frames received\n",
           (unsigned long long)st.blocks, (unsigned long long)st.spk_frames);
    printf("IN FIFO level %lu..%lu of %lu frames, %lu overflows\n",
           (unsigned long)io.in_fifo_min, (unsigned long)io.in_fifo_max,
           (unsigned long)io.in_fifo_depth, (unsigned long)io.in_fifo_overflows);
    printf("Errors spk ring overflows %lu, local ticks missed %lu, clipped L %lu / R %lu\n",
           (unsigned long)st.in_overflows, (unsigned long)st.local_ticks_missed,
           (unsigned long)io.clips[0], (unsigned long)io.clips[1]);
    printf("Host   volume slider %d (ignored), mute %d (ignored)\n", io.host_volume, io.host_mute);
    printf("Heap   internal %u B free, PSRAM %u B free\n",
           (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
           (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
    return 0;
}

static int cmd_meters(int argc, char **argv)
{
    ae_stats_t st;
    ae_get_stats(&st);
    printf("Since last 'reset':\n");
    for (int n = 0; n < AE_NUM_NODES; n++) {
        print_meter(ae_node_name(n), st.node[n]);
    }
    print_meter("micL", st.out[0]);
    print_meter("micR", st.out[1]);
    return 0;
}

static int cmd_reset(int argc, char **argv)
{
    ae_reset_stats();
    usb_audio_io_reset_stats();
    printf("counters and meters cleared\n");
    return 0;
}

/* ======================================================================== */
/* route / preset                                                           */
/* ======================================================================== */
static void print_routes(const ae_params_t *p)
{
    printf("route in (dB, rows = strips):\n        ");
    for (int s = 0; s < AE_NUM_SRC; s++) {
        printf(" %6s", ae_node_name(s));
    }
    printf("\n");
    for (int st = 0; st < AE_NUM_STRIPS; st++) {
        printf("  %-5s ", ae_node_name(NODE_S0 + st));
        for (int s = 0; s < AE_NUM_SRC; s++) {
            print_gain(p->route_in[st][s]);
        }
        printf("\n");
    }
    printf("route out (dB, rows = mic channels):\n        ");
    for (int n = 0; n < AE_NUM_NODES; n++) {
        printf(" %6s", ae_node_name(n));
    }
    printf("\n");
    for (int o = 0; o < AE_NUM_OUT; o++) {
        printf("  %-5s ", o ? "micR" : "micL");
        for (int n = 0; n < AE_NUM_NODES; n++) {
            print_gain(p->route_out[o][n]);
        }
        printf("\n");
    }
}

static int cmd_route(int argc, char **argv)
{
    ae_params_t p;
    ae_get_params(&p);

    if (argc == 1) {
        print_routes(&p);
        return 0;
    }
    if (argc == 2 && strcmp(argv[1], "clear") == 0) {
        memset(p.route_out, 0, sizeof(p.route_out));
        ae_set_params(&p);
        printf("all outputs disconnected\n");
        return 0;
    }
    if (argc == 5 && strcmp(argv[1], "in") == 0) {
        int st = parse_strip(argv[2]);
        int src = ae_node_from_name(argv[3]);
        float g;
        if (st < 0 || src < 0 || src >= AE_NUM_SRC || !parse_gain(argv[4], &g)) {
            printf("usage: route in <s0..s3> <spkL|spkR|genA|genB> <dB|off>\n");
            return 1;
        }
        p.route_in[st][src] = g;
        ae_set_params(&p);
        return 0;
    }
    if (argc == 5 && strcmp(argv[1], "out") == 0) {
        int o = (strcasecmp(argv[2], "L") == 0 || strcasecmp(argv[2], "micL") == 0) ? 0
              : (strcasecmp(argv[2], "R") == 0 || strcasecmp(argv[2], "micR") == 0) ? 1 : -1;
        int n = ae_node_from_name(argv[3]);
        float g;
        if (o < 0 || n < 0 || !parse_gain(argv[4], &g)) {
            printf("usage: route out <L|R> <spkL|spkR|genA|genB|s0..s3> <dB|off>\n");
            return 1;
        }
        p.route_out[o][n] = g;
        ae_set_params(&p);
        return 0;
    }
    printf("usage: route | route clear | route in ... | route out ...\n");
    return 1;
}

static int cmd_preset(int argc, char **argv)
{
    static const char *usage =
        "presets:\n"
        "  passthru  micL<-spkL      micR<-spkR      (bit-exact loopback)\n"
        "  swap      micL<-spkR      micR<-spkL\n"
        "  fx        micL<-s0        micR<-s1        (both channels processed)\n"
        "  abL       micL<-spkL dry  micR<-s0 wet    (A/B: left channel through s0)\n"
        "  abR       micL<-spkR dry  micR<-s1 wet    (A/B: right channel through s1)\n"
        "  gens      micL<-genA      micR<-genB\n"
        "  genfx     micL<-genA dry  micR<-s2 wet    (A/B: generator A through s2)\n";
    if (argc != 2) {
        printf("%s", usage);
        return 1;
    }

    ae_params_t p;
    ae_get_params(&p);
    memset(p.route_out, 0, sizeof(p.route_out));
    // Strip inputs back to the default 1:1 wiring.
    memset(p.route_in, 0, sizeof(p.route_in));
    for (int s = 0; s < AE_NUM_STRIPS; s++) {
        p.route_in[s][s] = 1.0f;
    }

    const char *n = argv[1];
    int l, r;
    if (!strcasecmp(n, "passthru"))   { l = NODE_SPK_L; r = NODE_SPK_R; }
    else if (!strcasecmp(n, "swap"))  { l = NODE_SPK_R; r = NODE_SPK_L; }
    else if (!strcasecmp(n, "fx"))    { l = NODE_S0;    r = NODE_S1; }
    else if (!strcasecmp(n, "abL"))   { l = NODE_SPK_L; r = NODE_S0; }
    else if (!strcasecmp(n, "abR"))   { l = NODE_SPK_R; r = NODE_S1; }
    else if (!strcasecmp(n, "gens"))  { l = NODE_GEN_A; r = NODE_GEN_B; }
    else if (!strcasecmp(n, "genfx")) { l = NODE_GEN_A; r = NODE_S2; }
    else {
        printf("%s", usage);
        return 1;
    }
    p.route_out[0][l] = 1.0f;
    p.route_out[1][r] = 1.0f;
    ae_set_params(&p);
    printf("micL <- %s, micR <- %s\n", ae_node_name(l), ae_node_name(r));
    return 0;
}

/* ======================================================================== */
/* strip                                                                    */
/* ======================================================================== */
static int cmd_strip(int argc, char **argv)
{
    ae_params_t p;
    ae_get_params(&p);

    if (argc == 1) {
        for (int s = 0; s < AE_NUM_STRIPS; s++) {
            ae_strip_params_t *sp = &p.strip[s];
            printf("  s%d: gain %+.1f dB, polarity %s, %s, delay %lu smp (%.2f ms), chain: ", s,
                   lin_to_db(sp->gain), sp->invert ? "INV" : "norm", sp->mute ? "MUTED" : "on",
                   (unsigned long)sp->delay, 1000.0f * sp->delay / AE_SAMPLE_RATE);
            int n = chain_length(sp->chain);
            for (int i = 0; i < n; i++) {
                printf("%s%s%s", i ? " > " : "", ae_module_get(sp->chain[i].type)->name,
                       sp->chain[i].bypass ? "(off)" : "");
            }
            printf("%s\n", n ? "" : "-");
        }
        return 0;
    }

    int s = (argc == 4) ? parse_strip(argv[1]) : -1;
    if (s < 0) {
        goto usage;
    }
    ae_strip_params_t *sp = &p.strip[s];
    const char *what = argv[2], *val = argv[3];
    float f;

    if (!strcmp(what, "gain") && parse_float(val, &f)) {
        sp->gain = powf(10.0f, f / 20.0f);
    } else if (!strcmp(what, "pol") && (!strcmp(val, "norm") || !strcmp(val, "inv"))) {
        sp->invert = !strcmp(val, "inv");
    } else if (!strcmp(what, "mute") && (!strcmp(val, "on") || !strcmp(val, "off"))) {
        sp->mute = !strcmp(val, "on");
    } else if (!strcmp(what, "delay") && parse_float(val, &f) && f >= 0) {
        sp->delay = (uint32_t)f;
        if (sp->delay > AE_MAX_DELAY) {
            sp->delay = AE_MAX_DELAY;
            printf("clamped to %d samples\n", AE_MAX_DELAY);
        }
    } else {
        goto usage;
    }
    ae_set_params(&p);
    return 0;

usage:
    printf("usage: strip | strip <s0..s3> gain <dB> | pol <norm|inv> | mute <on|off> | delay <samples>\n");
    return 1;
}

/* ======================================================================== */
/* gen                                                                      */
/* ======================================================================== */
static int cmd_gen(int argc, char **argv)
{
    ae_params_t p;
    ae_get_params(&p);

    if (argc == 1) {
        for (int g = 0; g < AE_NUM_GEN; g++) {
            gen_config_t *c = &p.gen[g];
            printf("  gen%c: %-7s %.1f dBFS", 'A' + g, gen_type_name(c->type), c->level_db);
            switch (c->type) {
            case GEN_SINE:    printf("  %.2f Hz", c->f1); break;
            case GEN_SWEEP:   printf("  %.1f -> %.1f Hz in %.2f s, gap %.2f s", c->f1, c->f2, c->duration_s, c->gap_s); break;
            case GEN_IMPULSE: printf("  every %.1f ms", c->period_ms); break;
            default: break;
            }
            printf("\n");
        }
        return 0;
    }

    int g = (argc >= 3 && (argv[1][0] == 'A' || argv[1][0] == 'a')) ? 0
          : (argc >= 3 && (argv[1][0] == 'B' || argv[1][0] == 'b')) ? 1 : -1;
    if (g < 0) {
        goto usage;
    }
    gen_config_t c = p.gen[g];
    const char *t = argv[2];
    float a, b, d, e, lvl;

    if (!strcmp(t, "off") && argc == 3) {
        c.type = GEN_OFF;
    } else if (!strcmp(t, "sine") && argc == 5 && parse_float(argv[3], &a) && parse_float(argv[4], &lvl)) {
        c.type = GEN_SINE; c.f1 = a; c.level_db = lvl;
    } else if (!strcmp(t, "sweep") && argc == 8 && parse_float(argv[3], &a) && parse_float(argv[4], &b) &&
               parse_float(argv[5], &d) && parse_float(argv[6], &e) && parse_float(argv[7], &lvl)) {
        c.type = GEN_SWEEP; c.f1 = a; c.f2 = b; c.duration_s = d; c.gap_s = e; c.level_db = lvl;
    } else if ((!strcmp(t, "white") || !strcmp(t, "pink")) && argc == 4 && parse_float(argv[3], &lvl)) {
        c.type = !strcmp(t, "white") ? GEN_WHITE : GEN_PINK; c.level_db = lvl;
    } else if (!strcmp(t, "impulse") && argc == 5 && parse_float(argv[3], &a) && parse_float(argv[4], &lvl)) {
        c.type = GEN_IMPULSE; c.period_ms = a; c.level_db = lvl;
    } else {
        goto usage;
    }
    if (c.level_db > 0.0f) {
        c.level_db = 0.0f;
    }
    p.gen[g] = c;
    p.gen_trigger[g]++;     // restart even if unchanged (e.g. re-trigger a sweep)
    ae_set_params(&p);
    return 0;

usage:
    printf("usage: gen\n"
           "       gen <A|B> off\n"
           "       gen <A|B> sine <Hz> <dBFS>\n"
           "       gen <A|B> sweep <f1 Hz> <f2 Hz> <seconds> <gap seconds> <dBFS>\n"
           "       gen <A|B> white|pink <dBFS>\n"
           "       gen <A|B> impulse <period ms> <dBFS>\n");
    return 1;
}

/* ======================================================================== */
/* chain / modules                                                          */
/* ======================================================================== */
/* st == NULL: print the configuration only (right after an edit). */
static void print_slot(int s, int i, const ae_slot_params_t *sl, const ae_stats_t *st)
{
    const ae_module_t *m = ae_module_get(sl->type);
    char buf[24];
    printf("  [%d] %-6s %-3s", i, m->name, sl->bypass ? "off" : "on");
    for (int k = 0; k < m->n_params; k++) {
        ae_param_format(&m->params[k], sl->p[k], buf, sizeof(buf));
        printf("  %s %s", m->params[k].name, buf);
    }
    if (st && st->slot_cycles[s][i]) {
        if (m->readout) {
            printf("   GR %5.1f dB (peak %5.1f)", st->slot_gr[s][i], st->slot_gr_peak[s][i]);
        }
        printf("   [%.2f%% cpu, %lu cyc]", 100.0f * st->slot_cycles[s][i] / st->cycles_budget,
               (unsigned long)st->slot_cycles[s][i]);
    }
    printf("\n");
}

static void print_chain(int s, const ae_params_t *p, const ae_stats_t *st)
{
    const ae_slot_params_t *c = p->strip[s].chain;
    int n = chain_length(c);
    printf("s%d:%s\n", s, n ? "" : " (empty)");
    for (int i = 0; i < n; i++) {
        print_slot(s, i, &c[i], st);
    }
}

static void print_param_help(const ae_module_t *m)
{
    for (int k = 0; k < m->n_params; k++) {
        const ae_param_desc_t *d = &m->params[k];
        printf("    %-7s ", d->name);
        if (d->choices) {
            for (int c = 0; d->choices[c]; c++) {
                printf("%s%s", c ? "|" : "", d->choices[c]);
            }
            printf("  (default %s)\n", d->choices[(int)d->def]);
        } else {
            printf("%g .. %g %s  (default %g%s)\n", d->min, d->max, d->unit, d->def,
                   d->kind == AE_PARAM_LOG ? ", log-smoothed" : "");
        }
    }
}

/* "<name> <value> [<name> <value> ...]" applied to a copy; commits only if all parse. */
static bool apply_params(const ae_module_t *m, ae_slot_params_t *sl, int argc, char **argv)
{
    if (argc % 2) {
        printf("parameters come in pairs: <name> <value>\n");
        return false;
    }
    ae_slot_params_t tmp = *sl;
    for (int a = 0; a < argc; a += 2) {
        int k = ae_param_find(m, argv[a]);
        if (k < 0) {
            printf("'%s' has no parameter '%s'. Parameters:\n", m->name, argv[a]);
            print_param_help(m);
            return false;
        }
        if (!ae_param_parse(&m->params[k], argv[a + 1], &tmp.p[k])) {
            printf("bad value '%s' for %s. Expected:\n", argv[a + 1], argv[a]);
            print_param_help(m);
            return false;
        }
    }
    *sl = tmp;
    return true;
}

static int parse_index(const char *s, int n)
{
    char *end;
    long v = strtol(s, &end, 10);
    return (end != s && *end == 0 && v >= 0 && v < n) ? (int)v : -1;
}

static int cmd_chain(int argc, char **argv)
{
    static ae_params_t p;            // console task only; keeps 1.5 KB off its stack
    ae_stats_t st;
    ae_get_params(&p);
    ae_get_stats(&st);

    if (argc == 1) {
        for (int s = 0; s < AE_NUM_STRIPS; s++) {
            print_chain(s, &p, &st);
        }
        return 0;
    }
    int s = parse_strip(argv[1]);
    if (s < 0) {
        goto usage;
    }
    ae_slot_params_t *c = p.strip[s].chain;
    int n = chain_length(c);
    if (argc == 2) {
        print_chain(s, &p, &st);
        return 0;
    }
    const char *op = argv[2];

    if (!strcmp(op, "add") && argc >= 4) {
        int type = ae_module_find(argv[3]);
        if (type == AE_MOD_NONE) {
            printf("unknown module '%s' - see 'modules'\n", argv[3]);
            return 1;
        }
        if (n >= AE_CHAIN_SLOTS) {
            printf("chain full (%d slots)\n", AE_CHAIN_SLOTS);
            return 1;
        }
        int at = n, a = 4;
        if (argc >= 6 && !strcmp(argv[4], "at")) {
            at = parse_index(argv[5], n + 1);
            if (at < 0) {
                printf("position must be 0..%d\n", n);
                return 1;
            }
            a = 6;
        }
        const ae_module_t *m = ae_module_get(type);
        ae_slot_params_t ns = { .type = (uint8_t)type };
        for (int k = 0; k < m->n_params; k++) {
            ns.p[k] = m->params[k].def;
        }
        if (!apply_params(m, &ns, argc - a, argv + a)) {
            return 1;
        }
        ns.id = p.next_id++;
        if (p.next_id == 0) {
            p.next_id = 1;
        }
        memmove(&c[at + 1], &c[at], (size_t)(n - at) * sizeof(*c));
        c[at] = ns;
        ae_set_params(&p);
        print_slot(s, at, &c[at], NULL);
        return 0;
    }
    if (!strcmp(op, "rm") && argc == 4) {
        int i = parse_index(argv[3], n);
        if (i < 0) {
            printf("no slot %s in s%d (has %d)\n", argv[3], s, n);
            return 1;
        }
        memmove(&c[i], &c[i + 1], (size_t)(n - i - 1) * sizeof(*c));
        memset(&c[n - 1], 0, sizeof(*c));
        ae_set_params(&p);
        return 0;
    }
    if (!strcmp(op, "clear") && argc == 3) {
        memset(c, 0, sizeof(p.strip[s].chain));
        ae_set_params(&p);
        return 0;
    }
    if (!strcmp(op, "move") && argc == 5) {
        int from = parse_index(argv[3], n), to = parse_index(argv[4], n);
        if (from < 0 || to < 0) {
            printf("positions must be 0..%d\n", n - 1);
            return 1;
        }
        ae_slot_params_t tmp = c[from];
        if (from < to) {
            memmove(&c[from], &c[from + 1], (size_t)(to - from) * sizeof(*c));
        } else {
            memmove(&c[to + 1], &c[to], (size_t)(from - to) * sizeof(*c));
        }
        c[to] = tmp;
        ae_set_params(&p);
        print_chain(s, &p, &st);
        return 0;
    }

    // chain s0 <slot> ...
    int i = parse_index(op, n);
    if (i < 0) {
        goto usage;
    }
    ae_slot_params_t *sl = &c[i];
    const ae_module_t *m = ae_module_get(sl->type);
    if (argc == 3) {
        print_slot(s, i, sl, &st);
        print_param_help(m);
        return 0;
    }
    if (argc == 4 && (!strcmp(argv[3], "on") || !strcmp(argv[3], "off"))) {
        sl->bypass = !strcmp(argv[3], "off");
    } else if (argc == 4 && !strcmp(argv[3], "default")) {
        for (int k = 0; k < m->n_params; k++) {
            sl->p[k] = m->params[k].def;
        }
    } else if (!apply_params(m, sl, argc - 3, argv + 3)) {
        return 1;
    }
    ae_set_params(&p);
    print_slot(s, i, sl, NULL);
    return 0;

usage:
    printf("usage: chain                                 all chains\n"
           "       chain <s0..s3>                         one chain, with CPU per slot\n"
           "       chain <s> add <module> [at <pos>] [<param> <value> ...]\n"
           "       chain <s> rm <pos> | move <from> <to> | clear\n"
           "       chain <s> <pos>                        show slot and its parameters\n"
           "       chain <s> <pos> on | off | default     bypass off/on, reset parameters\n"
           "       chain <s> <pos> <param> <value> [...]  set parameters (smoothed)\n"
           "e.g.   chain s0 add eq type highpass freq 80 q 0.707\n");
    return 1;
}

static int cmd_modules(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    for (int id = 1; id < AE_MOD_COUNT; id++) {
        const ae_module_t *m = ae_module_get(id);
        if (m) {
            printf("%s - %s\n", m->name, m->help);
            print_param_help(m);
        }
    }
    return 0;
}

/* ======================================================================== */
/* scene                                                                    */
/* ======================================================================== */
static void list_cb(const char *name, size_t bytes, void *ctx)
{
    (void)ctx;
    printf("  %-15s %u B%s\n", name, (unsigned)bytes,
           strcmp(name, SCENE_BOOT) == 0 ? "   (loaded at power-up)" : "");
}

static bool audio_busy(void)
{
    usb_io_stats_t io;
    usb_audio_io_get_stats(&io);
    return io.spk_streaming || io.mic_streaming;
}

static int cmd_scene(int argc, char **argv)
{
    static ae_params_t p;            // console task only
    esp_err_t err;

    if (argc == 1) {
        if (scene_list(list_cb, NULL) == 0) {
            printf("no saved scenes\n");
        }
        return 0;
    }
    const char *op = argv[1];
    bool force = argc == 4 && !strcmp(argv[3], "force");
    if (argc < 3 || (argc == 4 && !force) || argc > 4) {
        goto usage;
    }
    const char *name = argv[2];
    if (!scene_name_valid(name)) {
        printf("scene names: 1-%d chars of A-Z a-z 0-9 _ -\n", SCENE_NAME_MAX);
        return 1;
    }

    if (!strcmp(op, "save") || !strcmp(op, "del")) {
        if (audio_busy() && !force) {
            printf("USB audio is streaming: a flash write stalls the DSP for tens of ms (audible glitch).\n"
                   "Stop playback/recording on the PC first, or add 'force'.\n");
            return 1;
        }
        if (!strcmp(op, "save")) {
            ae_get_params(&p);
            err = scene_save(name, &p);
        } else {
            err = scene_delete(name);
        }
    } else if (!strcmp(op, "load") && !force) {
        err = scene_load(name, &p);
        if (err == ESP_OK) {
            ae_set_params(&p);
        }
    } else {
        goto usage;
    }

    if (err == ESP_OK) {
        printf("%s '%s'\n", !strcmp(op, "save") ? "saved" : !strcmp(op, "load") ? "loaded" : "deleted", name);
        return 0;
    }
    if (err == ESP_ERR_NOT_FOUND) {
        printf("no scene '%s'\n", name);
    } else if (err == ESP_ERR_INVALID_VERSION) {
        printf("scene '%s' was saved by firmware with a different parameter layout - delete and re-create it\n", name);
    } else {
        printf("failed: %s\n", esp_err_to_name(err));
    }
    return 1;

usage:
    printf("usage: scene                       list saved scenes\n"
           "       scene save <name> [force]   save the whole setup ('" SCENE_BOOT "' = loaded at power-up)\n"
           "       scene load <name>\n"
           "       scene del <name> [force]\n");
    return 1;
}

/* ======================================================================== */
/* dump: one-line JSON for host tools (host/lab_gui.py)                     */
/* ======================================================================== */
static void json_str(const char *s)
{
    putchar('"');
    for (; s && *s; s++) {
        if (*s == '"' || *s == '\\') {
            putchar('\\');
        }
        putchar((unsigned char)*s < 0x20 ? ' ' : *s);
    }
    putchar('"');
}

/* Linear gain -> dB, or null for "not connected". */
static void json_gain(float g)
{
    if (g == 0.0f) {
        printf("null");
    } else {
        printf("%.2f", lin_to_db(fabsf(g)));
    }
}

/* Linear level -> dBFS, floored so silence stays a number. */
static void json_level(float x)
{
    printf("%.1f", x > 1e-8f ? lin_to_db(x) : -160.0f);
}

static void json_num(float v)
{
    printf("%.6g", isfinite(v) ? v : 0.0f);
}

static void dump_modules(void)
{
    static const char *const kinds[] = { "linear", "log", "step" };
    printf("{\"modules\":[");
    bool first = true;
    for (int id = 1; id < AE_MOD_COUNT; id++) {
        const ae_module_t *m = ae_module_get(id);
        if (!m) {
            continue;
        }
        printf("%s{\"id\":%d,\"name\":", first ? "" : ",", id);
        first = false;
        json_str(m->name);
        printf(",\"help\":");
        json_str(m->help);
        printf(",\"readout\":%d,\"params\":[", m->readout != NULL);
        for (int k = 0; k < m->n_params; k++) {
            const ae_param_desc_t *d = &m->params[k];
            printf("%s{\"name\":", k ? "," : "");
            json_str(d->name);
            printf(",\"unit\":");
            json_str(d->unit ? d->unit : "");
            printf(",\"min\":");
            json_num(d->min);
            printf(",\"max\":");
            json_num(d->max);
            printf(",\"def\":");
            json_num(d->def);
            printf(",\"kind\":\"%s\",\"choices\":", kinds[d->kind <= AE_PARAM_STEP ? d->kind : 0]);
            if (d->choices) {
                putchar('[');
                for (int c = 0; d->choices[c]; c++) {
                    if (c) {
                        putchar(',');
                    }
                    json_str(d->choices[c]);
                }
                putchar(']');
            } else {
                printf("null");
            }
            putchar('}');
        }
        printf("]}");
    }
    printf("]}\n");
}

static void dump_state(void)
{
    static ae_params_t p;            // console task only
    ae_get_params(&p);
    printf("{\"nodes\":[");
    for (int n = 0; n < AE_NUM_NODES; n++) {
        printf("%s\"%s\"", n ? "," : "", ae_node_name(n));
    }
    printf("],\"max_delay\":%d,\"route_in\":[", AE_MAX_DELAY);
    for (int st = 0; st < AE_NUM_STRIPS; st++) {
        printf("%s[", st ? "," : "");
        for (int src = 0; src < AE_NUM_SRC; src++) {
            printf("%s", src ? "," : "");
            json_gain(p.route_in[st][src]);
        }
        putchar(']');
    }
    printf("],\"route_out\":[");
    for (int o = 0; o < AE_NUM_OUT; o++) {
        printf("%s[", o ? "," : "");
        for (int n = 0; n < AE_NUM_NODES; n++) {
            printf("%s", n ? "," : "");
            json_gain(p.route_out[o][n]);
        }
        putchar(']');
    }
    printf("],\"strips\":[");
    for (int s = 0; s < AE_NUM_STRIPS; s++) {
        const ae_strip_params_t *sp = &p.strip[s];
        printf("%s{\"gain\":%.2f,\"inv\":%d,\"mute\":%d,\"delay\":%lu,\"chain\":[", s ? "," : "",
               lin_to_db(sp->gain), sp->invert, sp->mute, (unsigned long)sp->delay);
        int n = chain_length(sp->chain);
        for (int i = 0; i < n; i++) {
            const ae_slot_params_t *sl = &sp->chain[i];
            const ae_module_t *m = ae_module_get(sl->type);
            printf("%s{\"id\":%u,\"type\":", i ? "," : "", (unsigned)sl->id);
            json_str(m->name);
            printf(",\"on\":%d,\"p\":[", !sl->bypass);
            for (int k = 0; k < m->n_params; k++) {
                printf("%s", k ? "," : "");
                json_num(sl->p[k]);
            }
            printf("]}");
        }
        printf("]}");
    }
    printf("],\"gens\":[");
    for (int g = 0; g < AE_NUM_GEN; g++) {
        const gen_config_t *c = &p.gen[g];
        printf("%s{\"type\":\"%s\",\"level\":", g ? "," : "", gen_type_name(c->type));
        json_num(c->level_db);
        printf(",\"f1\":");
        json_num(c->f1);
        printf(",\"f2\":");
        json_num(c->f2);
        printf(",\"dur\":");
        json_num(c->duration_s);
        printf(",\"gap\":");
        json_num(c->gap_s);
        printf(",\"period\":");
        json_num(c->period_ms);
        putchar('}');
    }
    printf("]}\n");
}

/* Stream state, CPU, and meters / gain reduction since the previous 'dump live'. */
static void dump_live(void)
{
    static ae_params_t p;            // console task only
    ae_stats_t st;
    ae_live_t lv;
    usb_io_stats_t io;
    ae_get_params(&p);
    ae_get_stats(&st);
    ae_read_live(&lv);
    usb_audio_io_get_stats(&io);
    printf("{\"spk\":%d,\"mic\":%d,\"host_clock\":%d,\"cpu\":%.1f,\"cpu_peak\":%.1f,"
           "\"spk_ovf\":%lu,\"ticks_missed\":%lu,\"fifo_ovf\":%lu,\"clip\":[%lu,%lu],\"nodes\":[",
           io.spk_streaming, io.mic_streaming, st.host_clock,
           100.0f * st.cycles_avg / st.cycles_budget, 100.0f * st.cycles_max / st.cycles_budget,
           (unsigned long)st.in_overflows, (unsigned long)st.local_ticks_missed,
           (unsigned long)io.in_fifo_overflows, (unsigned long)io.clips[0], (unsigned long)io.clips[1]);
    for (int n = 0; n < AE_NUM_NODES; n++) {
        printf("%s[", n ? "," : "");
        json_level(lv.node[n].peak);
        putchar(',');
        json_level(lv.node[n].rms);
        putchar(']');
    }
    printf("],\"out\":[");
    for (int o = 0; o < AE_NUM_OUT; o++) {
        printf("%s[", o ? "," : "");
        json_level(lv.out[o].peak);
        putchar(',');
        json_level(lv.out[o].rms);
        putchar(']');
    }
    // per used slot: [cpu %, gain change since last poll dB, gain change peak since reset dB]
    printf("],\"slots\":[");
    for (int s = 0; s < AE_NUM_STRIPS; s++) {
        printf("%s[", s ? "," : "");
        int n = chain_length(p.strip[s].chain);
        for (int i = 0; i < n; i++) {
            printf("%s[%.2f,%.1f,%.1f]", i ? "," : "", 100.0f * st.slot_cycles[s][i] / st.cycles_budget,
                   lv.gr[s][i], st.slot_gr_peak[s][i]);
        }
        putchar(']');
    }
    printf("]}\n");
}

static int cmd_dump(int argc, char **argv)
{
    if (argc == 2 && !strcmp(argv[1], "modules")) {
        dump_modules();
    } else if (argc == 2 && !strcmp(argv[1], "state")) {
        dump_state();
    } else if (argc == 2 && !strcmp(argv[1], "live")) {
        dump_live();
    } else {
        printf("usage: dump modules | state | live      (one line of JSON each)\n");
        return 1;
    }
    return 0;
}

/* ======================================================================== */
/* Registration                                                             */
/* ======================================================================== */
esp_err_t console_start(void)
{
    esp_console_repl_t *repl = NULL;
    esp_console_repl_config_t repl_cfg = ESP_CONSOLE_REPL_CONFIG_DEFAULT();
    repl_cfg.prompt = "lab>";
    repl_cfg.max_cmdline_length = 160;
    repl_cfg.task_core_id = 0;
    repl_cfg.task_stack_size = 8192;     // commands copy ae_params_t (~1.5 KB) and printf floats

    const esp_console_cmd_t cmds[] = {
        { .command = "status", .help = "Stream state, clock source, CPU load, error counters", .func = cmd_status },
        { .command = "meters", .help = "Peak / RMS of every node and output since last reset", .func = cmd_meters },
        { .command = "reset",  .help = "Clear meters and error counters", .func = cmd_reset },
        { .command = "route",  .help = "Show or edit routing: route | route clear | "
                                       "route in <s0..s3> <src> <dB|off> | route out <L|R> <node> <dB|off>",
          .func = cmd_route },
        { .command = "preset", .help = "Routing presets: passthru swap fx abL abR gens genfx", .func = cmd_preset },
        { .command = "strip",  .help = "Show or edit strips: strip <s0..s3> gain|pol|mute|delay <value>",
          .func = cmd_strip },
        { .command = "gen",    .help = "Show or set generators: gen <A|B> off|sine|sweep|white|pink|impulse ...",
          .func = cmd_gen },
        { .command = "chain",  .help = "Effect chains: chain [<s>] | chain <s> add|rm|move|clear ... | "
                                       "chain <s> <pos> on|off|<param> <value>",
          .func = cmd_chain },
        { .command = "modules", .help = "List effect modules and their parameters", .func = cmd_modules },
        { .command = "scene",  .help = "Saved setups in flash: scene | scene save|load|del <name> [force]",
          .func = cmd_scene },
        { .command = "dump",   .help = "One-line JSON for host tools: dump modules|state|live", .func = cmd_dump },
    };
    for (size_t i = 0; i < sizeof(cmds) / sizeof(cmds[0]); i++) {
        ESP_ERROR_CHECK(esp_console_cmd_register(&cmds[i]));
    }
    ESP_ERROR_CHECK(esp_console_register_help_command());

    esp_console_dev_uart_config_t uart_cfg = ESP_CONSOLE_DEV_UART_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_console_new_repl_uart(&uart_cfg, &repl_cfg, &repl));
    return esp_console_start_repl(repl);
}
