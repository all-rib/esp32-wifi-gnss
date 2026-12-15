/*
 * /gnss/config body parser and response formatter. See gnss_config_text.h.
 */

#include <stdio.h>
#include <string.h>

#include "gnss_config_text.h"

const char *gnss_module_state_name(gnss_module_state_t state)
{
	switch (state) {
	case GNSS_MODULE_OK:
		return "ok";
	case GNSS_MODULE_CONFIGURING:
		return "configuring";
	case GNSS_MODULE_NOT_RESPONDING:
	default:
		return "not_responding";
	}
}

bool gnss_config_body_parse(const char *body, size_t len, gnss_beidou_choice_t *choice,
			    const char **reason)
{
	static const char key[] = "beidou=";

	if (len > GNSS_CONFIG_BODY_MAX_LEN) {
		*reason = "body too long (max 64 bytes)\n";
		return false;
	}

	if (body == NULL || len == 0) {
		*reason = "empty body; expected beidou=0, beidou=1 or beidou=default\n";
		return false;
	}

	/* Contract: one optional trailing newline ("\n" or "\r\n"). */
	if (body[len - 1] == '\n') {
		len--;
		if (len > 0 && body[len - 1] == '\r') {
			len--;
		}
	}

	if (len < sizeof(key) - 1 || memcmp(body, key, sizeof(key) - 1) != 0) {
		*reason = "unknown key; expected beidou=0, beidou=1 or beidou=default\n";
		return false;
	}

	const char *value = body + sizeof(key) - 1;
	const size_t value_len = len - (sizeof(key) - 1);

	if (value_len == 1 && value[0] == '0') {
		*choice = GNSS_BEIDOU_CHOICE_OFF;
		return true;
	}

	if (value_len == 1 && value[0] == '1') {
		*choice = GNSS_BEIDOU_CHOICE_ON;
		return true;
	}

	if (value_len == 7 && memcmp(value, "default", 7) == 0) {
		*choice = GNSS_BEIDOU_CHOICE_DEFAULT;
		return true;
	}

	*reason = "unknown value for beidou; expected 0, 1 or default\n";
	return false;
}

size_t gnss_config_status_format(char *out, size_t cap, const gnss_config_status_t *status)
{
	if (out == NULL || cap == 0) {
		return 0;
	}

	const int written = snprintf(out, cap,
				     "beidou=%d\n"
				     "beidou_saved=%d\n"
				     "rate_hz=%lu\n"
				     "fix_hz=%lu.%lu\n"
				     "module=%s\n",
				     status->beidou ? 1 : 0,
				     status->beidou_saved ? 1 : 0,
				     (unsigned long)status->rate_hz,
				     (unsigned long)(status->fix_hz_tenths / 10),
				     (unsigned long)(status->fix_hz_tenths % 10),
				     gnss_module_state_name(status->module));

	if (written < 0 || (size_t)written >= cap) {
		out[0] = '\0';
		return 0;
	}

	return (size_t)written;
}

/* Parses an optional '-' and decimal digits; rejects anything else. */
static bool parse_long(const char *text, size_t len, long *value)
{
	size_t i = 0;
	bool negative = false;
	long result = 0;

	if (len > 0 && text[0] == '-') {
		negative = true;
		i = 1;
	}
	if (i == len || len - i > 9) {
		return false;
	}
	for (; i < len; i++) {
		if (text[i] < '0' || text[i] > '9') {
			return false;
		}
		result = result * 10 + (text[i] - '0');
	}
	*value = negative ? -result : result;
	return true;
}

bool gnss_settings_parse(const char *body, size_t len, uint32_t *values, bool *present,
			 bool *reset, uint32_t *filter_index, bool *filter_present,
			 char *reason, size_t reason_cap)
{
	size_t count;
	(void)gnss_m10_settings(&count);
	memset(present, 0, count * sizeof(present[0]));
	*reset = false;
	*filter_present = false;

	if (body == NULL || len == 0) {
		snprintf(reason, reason_cap, "empty body\n");
		return false;
	}
	if (len > GNSS_SETTINGS_BODY_MAX_LEN) {
		snprintf(reason, reason_cap, "body too long (max %d bytes)\n", GNSS_SETTINGS_BODY_MAX_LEN);
		return false;
	}

	size_t lines = 0;
	size_t start = 0;
	while (start < len) {
		size_t end = start;
		while (end < len && body[end] != '\n') {
			end++;
		}
		size_t line_len = end - start;
		if (line_len > 0 && body[start + line_len - 1] == '\r') {
			line_len--;
		}
		const char *line = body + start;
		start = end + 1;

		if (line_len == 0) {
			continue;
		}
		lines++;

		if (line_len == 5 && memcmp(line, "reset", 5) == 0) {
			*reset = true;
			continue;
		}

		const char *equals = memchr(line, '=', line_len);
		if (equals == NULL) {
			snprintf(reason, reason_cap, "expected NAME=value: %.*s\n", (int)(line_len > 48 ? 48 : line_len), line);
			return false;
		}

		const size_t name_len = (size_t)(equals - line);

		if (name_len == sizeof(GNSS_FILTER_INDEX_NAME) - 1 &&
		    memcmp(line, GNSS_FILTER_INDEX_NAME, name_len) == 0) {
			long value;
			if (!parse_long(equals + 1, line_len - name_len - 1, &value) ||
			    value < GNSS_FILTER_INDEX_MIN || value > GNSS_FILTER_INDEX_MAX) {
				snprintf(reason, reason_cap, "invalid value for %s (1..20)\n",
					 GNSS_FILTER_INDEX_NAME);
				return false;
			}
			*filter_index = (uint32_t)value;
			*filter_present = true;
			continue;
		}

		const int index = gnss_m10_find(line, name_len);
		if (index < 0) {
			snprintf(reason, reason_cap, "unknown key %.*s\n", (int)(name_len > 48 ? 48 : name_len), line);
			return false;
		}

		const gnss_m10_setting_t *setting = &gnss_m10_settings(&count)[index];
		long value;
		uint32_t stored;
		if (!parse_long(equals + 1, line_len - name_len - 1, &value) ||
		    !gnss_m10_value_accept(setting, value, &stored)) {
			snprintf(reason, reason_cap, "invalid value for %s\n", setting->name);
			return false;
		}
		values[index] = stored;
		present[index] = true;
	}

	if (*reset && lines != 1) {
		snprintf(reason, reason_cap, "reset must be the only line\n");
		return false;
	}
	if (lines == 0) {
		snprintf(reason, reason_cap, "empty body\n");
		return false;
	}
	return true;
}

size_t gnss_settings_format(char *out, size_t cap, const gnss_settings_snapshot_t *snapshot)
{
	size_t count;
	const gnss_m10_setting_t *settings = gnss_m10_settings(&count);
	size_t used = 0;
	int written;

	if (out == NULL || cap == 0) {
		return 0;
	}

	written = snprintf(out, cap, "module=%s\nrate_hz=%lu\nfix_hz=%lu.%lu\n",
			   gnss_module_state_name(snapshot->module),
			   (unsigned long)snapshot->rate_hz,
			   (unsigned long)(snapshot->fix_hz_tenths / 10),
			   (unsigned long)(snapshot->fix_hz_tenths % 10));
	if (written < 0 || (size_t)written >= cap) {
		out[0] = '\0';
		return 0;
	}
	used = (size_t)written;

	if (snapshot->keep_lines) {
		written = snprintf(out + used, cap - used, "keep_pending=%lu\nkeep_want=%d\n",
				   (unsigned long)snapshot->keep_pending, snapshot->keep_want ? 1 : 0);
		if (written < 0 || (size_t)written >= cap - used) {
			out[0] = '\0';
			return 0;
		}
		used += (size_t)written;
	}

	for (size_t i = 0; i < count; i++) {
		if (snapshot->state[i] == GNSS_M10_KEY_VALUE) {
			written = snprintf(out + used, cap - used, "%s=%ld\n", settings[i].name,
					   gnss_m10_value_display(&settings[i], snapshot->value[i]));
		} else if (snapshot->state[i] == GNSS_M10_KEY_UNSUPPORTED) {
			written = snprintf(out + used, cap - used, "%s=unsupported\n", settings[i].name);
		} else {
			continue;
		}
		if (written < 0 || (size_t)written >= cap - used) {
			out[0] = '\0';
			return 0;
		}
		used += (size_t)written;
	}

	if (snapshot->filter_index > 0) {
		written = snprintf(out + used, cap - used, "%s=%lu\n", GNSS_FILTER_INDEX_NAME,
				   (unsigned long)snapshot->filter_index);
		if (written < 0 || (size_t)written >= cap - used) {
			out[0] = '\0';
			return 0;
		}
		used += (size_t)written;
	}

	return used;
}
