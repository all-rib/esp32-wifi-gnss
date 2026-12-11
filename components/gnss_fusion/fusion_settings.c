#include "fusion_settings.h"
#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

const fusion_param_entry_t fusion_param_catalog[FUSION_PARAM_COUNT] = {
#define FUSION_PARAM(id, name, def, min, max, integer) { name, def, min, max, integer },
#include "fusion_params.def"
#undef FUSION_PARAM
};
_Static_assert(FUSION_PARAM_COUNT <= 64, "settings mask capacity");

void fusion_params_defaults(fusion_params_t *out)
{
    for (int i = 0; i < FUSION_PARAM_COUNT; i++) out->value[i] = fusion_param_catalog[i].initial;
}

static bool valid_value(int i, double value)
{
    const fusion_param_entry_t *e = &fusion_param_catalog[i];
    /* Range tolerance only for float32 representation of an exact boundary. */
    return isfinite(value) && value >= (double)(float)e->min && value <= (double)(float)e->max &&
           (!e->integer || trunc(value) == value);
}

bool fusion_params_valid(const fusion_params_t *params)
{
    for (int i = 0; i < FUSION_PARAM_COUNT; i++)
        if (!valid_value(i, params->value[i])) return false;
    return true;
}

bool fusion_settings_parse(const char *body, size_t len, fusion_settings_request_t *out)
{
    if (!body || !len || len > FUSION_SETTINGS_BODY_MAX || memchr(body, 0, len)) return false;
    fusion_settings_request_t q = {0};
    bool command = false;
    size_t pos = 0;
    while (pos < len) {
        char line[96];
        size_t n = 0;
        while (pos < len && body[pos] != '\n') {
            const unsigned char ch = (unsigned char)body[pos++];
            if (ch != '\r' && (ch < 32 || ch > 126)) return false;
            if (n + 1 >= sizeof line) return false;
            line[n++] = (char)ch;
        }
        if (pos < len) pos++;
        if (n && line[n - 1] == '\r') n--;
        if (!n) continue;
        line[n] = 0;
        char *eq = strchr(line, '=');
        if (!eq || eq == line || !eq[1]) return false;
        *eq++ = 0;
        if (!strcmp(line, "cmd")) {
            if (command || q.mask) return false;
            static const char *names[] = { "", "mount_relearn", "raw_on", "raw_off", "filter_restart", "imu_reinit" };
            for (int i = 1; i <= FC_IMU_REINIT; i++)
                if (!strcmp(eq, names[i])) q.command = (fusion_command_t)i;
            if (q.command == FC_SETTINGS) return false;
            command = true;
            continue;
        }
        if (command) return false;
        int i = 0;
        while (i < FUSION_PARAM_COUNT && strcmp(line, fusion_param_catalog[i].name)) i++;
        if (i == FUSION_PARAM_COUNT || (q.mask & (UINT64_C(1) << i))) return false;
        /* Decimal grammar only (no NaN, inf, hex, locale, whitespace or hidden suffix). */
        const char *p = eq;
        if (*p == '+' || *p == '-') p++;
        bool digit = false;
        while (isdigit((unsigned char)*p)) { digit = true; p++; }
        if (*p == '.') { p++; while (isdigit((unsigned char)*p)) { digit = true; p++; } }
        if (!digit || *p) return false;
        char *end;
        const double value = strtod(eq, &end);
        if (*end || !isfinite(value)) return false;
        const fusion_param_entry_t *e = &fusion_param_catalog[i];
        if (value < e->min || value > e->max || (e->integer && trunc(value) != value)) return false;
        q.params.value[i] = (float)value;
        q.mask |= UINT64_C(1) << i;
    }
    if (!command && !q.mask) return false;
    *out = q;
    return true;
}

void fusion_params_merge(fusion_params_t *inout, const fusion_settings_request_t *q)
{
    for (int i = 0; i < FUSION_PARAM_COUNT; i++)
        if (q->mask & (UINT64_C(1) << i)) inout->value[i] = q->params.value[i];
}

size_t fusion_settings_format(char *out, size_t cap, const char *mac, const char *state,
                             bool raw, const fusion_params_t *params)
{
    if (!cap) return 0;
    int n = snprintf(out, cap, "mac=%s\nfusion=%s\nforce_raw=%d\nrestart_pending=0\n", mac, state, raw);
    if (n < 0 || (size_t)n >= cap) return 0;
    size_t used = (size_t)n;
    for (int i = 0; i < FUSION_PARAM_COUNT; i++) {
        n = snprintf(out + used, cap - used, "%s=%.6g\n", fusion_param_catalog[i].name,
                     (double)params->value[i]);
        if (n < 0 || (size_t)n >= cap - used) return 0;
        used += (size_t)n;
    }
    return used;
}
