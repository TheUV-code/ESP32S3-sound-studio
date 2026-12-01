#include "ae_module.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <strings.h>

extern const ae_module_t ae_mod_gain;
extern const ae_module_t ae_mod_eq;
extern const ae_module_t ae_mod_comp;
extern const ae_module_t ae_mod_limit;
extern const ae_module_t ae_mod_gate;
extern const ae_module_t ae_mod_filter;

static const ae_module_t *const k_modules[AE_MOD_COUNT] = {
    [AE_MOD_NONE] = NULL,
    [AE_MOD_GAIN] = &ae_mod_gain,
    [AE_MOD_EQ] = &ae_mod_eq,
    [AE_MOD_COMP] = &ae_mod_comp,
    [AE_MOD_LIMIT] = &ae_mod_limit,
    [AE_MOD_GATE] = &ae_mod_gate,
    [AE_MOD_FILTER] = &ae_mod_filter,
};

const ae_module_t *ae_module_get(int id)
{
    return (id > AE_MOD_NONE && id < AE_MOD_COUNT) ? k_modules[id] : NULL;
}

int ae_module_find(const char *name)
{
    for (int i = 1; i < AE_MOD_COUNT; i++) {
        if (k_modules[i] && strcasecmp(k_modules[i]->name, name) == 0) {
            return i;
        }
    }
    return AE_MOD_NONE;
}

int ae_param_find(const ae_module_t *m, const char *name)
{
    for (int i = 0; i < m->n_params; i++) {
        if (strcasecmp(m->params[i].name, name) == 0) {
            return i;
        }
    }
    return -1;
}

float ae_param_clamp(const ae_param_desc_t *d, float v)
{
    if (!(v >= d->min)) {          // also catches NaN
        v = d->min;
    }
    if (v > d->max) {
        v = d->max;
    }
    if (d->kind == AE_PARAM_STEP) {
        v = roundf(v);
    }
    return v;
}

bool ae_param_parse(const ae_param_desc_t *d, const char *s, float *out)
{
    if (d->choices) {
        for (int i = 0; d->choices[i]; i++) {
            if (strcasecmp(d->choices[i], s) == 0) {
                *out = (float)i;
                return true;
            }
        }
    }
    char *end;
    float v = strtof(s, &end);
    if (end == s || *end) {
        return false;
    }
    *out = ae_param_clamp(d, v);
    return true;
}

void ae_param_format(const ae_param_desc_t *d, float v, char *buf, size_t len)
{
    if (d->choices) {
        int i = (int)v;
        for (int k = 0; d->choices[k]; k++) {
            if (k == i) {
                snprintf(buf, len, "%s", d->choices[k]);
                return;
            }
        }
    }
    if (d->unit && strcasecmp(d->unit, "dB") == 0) {
        snprintf(buf, len, "%+.1f%s", v, d->unit);
    } else {
        snprintf(buf, len, "%.4g%s", v, d->unit ? d->unit : "");
    }
}
