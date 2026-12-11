#pragma once
/* Bounded, transactional text protocol; plain C so host tests use the firmware parser. */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum {
#define FUSION_PARAM(id, name, def, min, max, integer) FP_##id,
#include "fusion_params.def"
#undef FUSION_PARAM
    FUSION_PARAM_COUNT
};
#define FUSION_SETTINGS_BODY_MAX 2048
#define FUSION_SETTINGS_TEXT_MAX 2048
typedef struct { float value[FUSION_PARAM_COUNT]; } fusion_params_t;
typedef struct {
    const char *name;
    double initial, min, max;
    bool integer;
} fusion_param_entry_t;
extern const fusion_param_entry_t fusion_param_catalog[FUSION_PARAM_COUNT];
typedef enum {
    FC_SETTINGS, FC_MOUNT_RELEARN, FC_RAW_ON, FC_RAW_OFF, FC_FILTER_RESTART, FC_IMU_REINIT
} fusion_command_t;
typedef struct {
    fusion_command_t command;
    uint64_t mask;
    fusion_params_t params;
} fusion_settings_request_t;
void fusion_params_defaults(fusion_params_t *out);
bool fusion_params_valid(const fusion_params_t *params);
/* Failure leaves out unchanged. Duplicates, mixed commands/settings and non-finite numbers fail. */
bool fusion_settings_parse(const char *body, size_t len, fusion_settings_request_t *out);
void fusion_params_merge(fusion_params_t *inout, const fusion_settings_request_t *request);
size_t fusion_settings_format(char *out, size_t cap, const char *mac, const char *state,
                             bool force_raw, const fusion_params_t *params);
