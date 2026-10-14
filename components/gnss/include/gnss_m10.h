#pragma once

/*
 * u-blox M10 receiver configuration over UBX, RAM layer only.
 *
 * All settings live in ONE data table (GNSS_M10_SETTINGS in gnss_m10.c):
 * key ID, value size, target value, u-blox key name, and a human
 * description. The procedure below is driven entirely by that table so a
 * later "device register descriptor" library can take it over unchanged.
 *
 * The procedure is transport-agnostic: gnss.c supplies a gnss_m10_io_t that
 * owns UART2, demultiplexes UBX frames from the NMEA stream, and keeps NMEA
 * flowing to the parser while configuration runs. The host test supplies a
 * simulated receiver instead.
 *
 * Never written: BBR, flash, OTP. Never sent: UBX class 0x06 id 0x41.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "ubx.h"

/*
 * UART1 baud the module is switched to (IFD 4.9.27 CFG-UART1-BAUDRATE; IM
 * 3.2.1 Table 16 lists 115200 8N1 as supported). gnss.c keeps this rate in
 * its baud scan list so an ESP reboot finds a module still running at it.
 */
#define GNSS_M10_UART_BAUD 115200

/* Capacity for the catalog; one VALGET can read at most 64 keys. */
#define GNSS_M10_MAX_SETTINGS 48

typedef enum {
	GNSS_M10_GROUP_OUTPUT = 0, /* UART1 protocols + NMEA message rates. */
	GNSS_M10_GROUP_BAUD,       /* UART1 baud, applied with switch-and-confirm. */
	GNSS_M10_GROUP_NAV,        /* Navigation rate and navigation filters. */
	GNSS_M10_GROUP_SIGNAL,     /* Constellations/signals: one VALSET, GNSS restart. */
} gnss_m10_group_t;

typedef enum {
	GNSS_M10_VALUE_FIXED = 0, /* Target is .value (compile time / Kconfig). */
	GNSS_M10_VALUE_BEIDOU,    /* Target is the runtime BeiDou choice (0/1). */
} gnss_m10_value_source_t;

typedef struct {
	uint32_t key;            /* Configuration key ID (IFD 4.2). */
	uint8_t size;            /* Value storage size in bytes (key bits 30..28). */
	uint8_t group;           /* gnss_m10_group_t */
	uint8_t source;          /* gnss_m10_value_source_t */
	uint32_t value;          /* Raw target value (already scaled per the IFD). */
	const char *name;        /* u-blox key name, e.g. "CFG-RATE-MEAS". */
	const char *description; /* What the value means and why it is chosen. */
} gnss_m10_setting_t;

const gnss_m10_setting_t *gnss_m10_settings(size_t *count);

/*
 * Firmware default of one catalog entry. The tablet owns the desired values
 * (POST /gnss/settings); these defaults apply only until it has sent a set.
 */
uint32_t gnss_m10_setting_target(const gnss_m10_setting_t *setting, bool beidou);

/* Catalog index of a u-blox key name, or -1. */
int gnss_m10_find(const char *name, size_t len);

/* True for keys whose value is signed (I1), e.g. CFG-NAVSPG-INFIL_MINELEV. */
bool gnss_m10_value_is_signed(const gnss_m10_setting_t *setting);

/*
 * Range check for a value coming from the tablet (contract v2, "Allowed
 * values"). On success *stored is the canonical raw value: masked to the
 * key's size, so it compares equal to what VALGET reads back.
 */
bool gnss_m10_value_accept(const gnss_m10_setting_t *setting, long value, uint32_t *stored);

/* Raw stored value as the tablet sees it (sign-extended for I1 keys). */
long gnss_m10_value_display(const gnss_m10_setting_t *setting, uint32_t stored);

typedef struct {
	void *ctx;
	/* Write raw bytes to the receiver and wait until they left the UART. */
	bool (*write)(void *ctx, const uint8_t *data, size_t len);
	/*
	 * Read and demultiplex receiver output for up to timeout_ms (0 = only
	 * what is already available). NMEA bytes keep flowing to the NMEA
	 * pipeline. Returns true as soon as one checksum-valid UBX frame has
	 * been copied to *frame.
	 */
	bool (*read_frame)(void *ctx, ubx_frame_t *frame, uint32_t timeout_ms);
	/* Monotonic count of checksum-valid NMEA sentences seen on the link. */
	uint32_t (*nmea_sentences)(void *ctx);
	/* Switch the host side of the link; flushes partial input. */
	void (*set_baud)(void *ctx, uint32_t baud);
	uint32_t (*get_baud)(void *ctx);
	uint32_t (*now_ms)(void *ctx);
} gnss_m10_io_t;

typedef struct {
	/* Desired raw value per catalog index (canonical, see gnss_m10_value_accept). */
	const uint32_t *desired;
	bool allow_baud_change; /* False after repeated failed baud switches. */
} gnss_m10_request_t;

/* Per-key outcome of the last read of the module (report->state). */
typedef enum {
	GNSS_M10_KEY_UNKNOWN = 0,     /* Not read (module silent or not asked). */
	GNSS_M10_KEY_VALUE = 1,       /* report->value holds the RAM value. */
	GNSS_M10_KEY_UNSUPPORTED = 2, /* The module firmware does not know it. */
} gnss_m10_key_state_t;

typedef enum {
	GNSS_M10_OK,          /* Every supported key verified by VALGET in RAM. */
	GNSS_M10_NO_RESPONSE, /* No UBX answer at all; nothing was written. */
	GNSS_M10_FAILED,      /* Answered, but a write was NAKed/unacknowledged or
			       * the read-back differs. */
	GNSS_M10_LINK_LOST,   /* No NMEA at the new or the old baud after a baud
			       * change: the caller must rescan. */
} gnss_m10_result_t;

typedef struct {
	gnss_m10_result_t result;
	uint16_t keys_total;
	uint16_t keys_unsupported;
	uint16_t keys_differing; /* Before writing. */
	uint16_t keys_written;
	bool signals_written;    /* GNSS engine restarted. */
	bool baud_changed;       /* Link now runs at GNSS_M10_UART_BAUD. */
	bool baud_change_failed;
	uint16_t rate_meas_ms;   /* Read back (0 = unknown). */
	uint16_t rate_nav;       /* Read back (0 = unknown). */
	/* Last values read from the module's RAM, per catalog index. */
	uint8_t state[GNSS_M10_MAX_SETTINGS];
	uint32_t value[GNSS_M10_MAX_SETTINGS];
} gnss_m10_report_t;

/*
 * Read RAM values, write only what differs (output -> baud -> nav ->
 * signals), then verify everything by VALGET. Blocking; the caller must own
 * the link for the whole call.
 */
void gnss_m10_configure(const gnss_m10_io_t *io, const gnss_m10_request_t *request,
			gnss_m10_report_t *report);

/*
 * Read-only pass: reads every catalog key from RAM into report->state/value.
 * result is OK when the module answered, NO_RESPONSE otherwise. Writes nothing.
 */
void gnss_m10_read(const gnss_m10_io_t *io, gnss_m10_report_t *report);

/*
 * Forget per-module knowledge (keys found unsupported). Call when the link
 * was lost, since a different receiver may answer after the rescan.
 */
void gnss_m10_forget_module(void);

const char *gnss_m10_result_name(gnss_m10_result_t result);
