#pragma once

/*
 * Plain-text wire format of the /gnss/config route (antenna <-> tablet
 * contract). Kept free of ESP-IDF dependencies so the body parser and the
 * response formatter are unit-tested on the host
 * (tools/test/gnss_m10_host_test.c).
 *
 * GET body, one key=value per line, '\n' endings:
 *
 *   beidou=1
 *   beidou_saved=0
 *   rate_hz=10
 *   fix_hz=9.8
 *   module=ok
 *
 * POST body: exactly one of "beidou=0", "beidou=1", "beidou=default", at most
 * GNSS_CONFIG_BODY_MAX_LEN bytes, with an optional trailing newline.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "gnss_m10.h"

#define GNSS_CONFIG_BODY_MAX_LEN 64
/* Comfortably larger than the five-line body with maximum-width values. */
#define GNSS_CONFIG_STATUS_TEXT_MAX 128

typedef enum {
	GNSS_BEIDOU_CHOICE_OFF = 0,
	GNSS_BEIDOU_CHOICE_ON = 1,
	GNSS_BEIDOU_CHOICE_DEFAULT = 2, /* Back to the Kconfig default. */
} gnss_beidou_choice_t;

typedef enum {
	GNSS_MODULE_CONFIGURING,
	GNSS_MODULE_OK,
	GNSS_MODULE_NOT_RESPONDING,
} gnss_module_state_t;

typedef struct {
	bool beidou;            /* Effective BeiDou B1C state being applied. */
	bool beidou_saved;      /* A tablet set is kept (RAM and RTC memory). */
	uint32_t rate_hz;       /* Navigation rate the module is configured for. */
	uint32_t fix_hz_tenths; /* Valid physical UART fixes/s over 10 s, x10. */
	gnss_module_state_t module;
} gnss_config_status_t;

const char *gnss_module_state_name(gnss_module_state_t state);

/*
 * Parses a POST body. Returns true and the choice on success; otherwise
 * returns false and points *reason at a one-line, '\n'-terminated message
 * suitable for a 400 response.
 */
bool gnss_config_body_parse(const char *body, size_t len, gnss_beidou_choice_t *choice,
			    const char **reason);

/*
 * Formats the GET body. Returns the number of characters written (excluding
 * the terminator), or 0 if cap is too small.
 */
size_t gnss_config_status_format(char *out, size_t cap, const gnss_config_status_t *status);

/*
 * --- /gnss/settings (contract v2): every catalog key, tablet-driven --------
 *
 * GET body: status lines (module, rate_hz, fix_hz, and keep_pending, keep_want
 * when the caller fills them) then one NAME=value line
 * per catalog key that was read; NAME=unsupported for keys the module does
 * not know. POST body: NAME=value lines (any subset), or the single line
 * "reset". See README "GNSS settings sync".
 */
#define GNSS_SETTINGS_BODY_MAX_LEN 2048
#define GNSS_SETTINGS_TEXT_MAX 2560
#define GNSS_SETTINGS_REASON_MAX 96

/*
 * ESP-side setting carried next to the u-blox keys: the filtering index N.
 * The ESP publishes the lowest-HDOP pair of every N consecutive GGA+RMC pairs,
 * so the stream runs at the module's rate / N. It never touches the module.
 */
#define GNSS_FILTER_INDEX_NAME "ESP-FILTERING_INDEX"
#define GNSS_FILTER_INDEX_MIN 1
#define GNSS_FILTER_INDEX_MAX 20

typedef struct {
	gnss_module_state_t module;
	uint32_t rate_hz;
	uint32_t fix_hz_tenths;
	uint8_t state[GNSS_M10_MAX_SETTINGS]; /* gnss_m10_key_state_t per catalog index */
	uint32_t value[GNSS_M10_MAX_SETTINGS];
	uint32_t filter_index; /* ESP-FILTERING_INDEX; 0 = not reported */
	bool keep_lines;       /* add keep_pending= and keep_want= after the status lines (/keep) */
	uint32_t keep_pending;
	bool keep_want;
} gnss_settings_snapshot_t;

/*
 * Parses and validates a POST body. On success, values[i]/present[i] hold the
 * canonical value of every catalog key that was sent, or *reset is true. On
 * failure nothing is meant to be applied and reason holds a one-line message.
 */
bool gnss_settings_parse(const char *body, size_t len, uint32_t *values, bool *present,
			 bool *reset, uint32_t *filter_index, bool *filter_present,
			 char *reason, size_t reason_cap);

/* Formats a GET/POST response body. Returns its length, or 0 if cap is too small. */
size_t gnss_settings_format(char *out, size_t cap, const gnss_settings_snapshot_t *snapshot);
