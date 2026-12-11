/*
 * GNSS UART ingestion, NMEA pairing, and timer-based quality selection.
 *
 * The parser and UART2 baud scan are adapted from the GNSS path of the
 * author's usb-serial-mocker bridge (main/main.c). Unlike that bridge,
 * this firmware publishes the best pair on a timer instead of after N pairs.
 *
 * The tasks deliberately communicate through bounded queues:
 *
 *   init task -> UART2 baud lock -> UART2 bytes ----\
 *   HTTP /write override -> uploaded mock bytes -----+-> parsed GGA/RMC candidates
 *                                                    -> timer filter task
 *                                                    -> latest publication queue
 *                                                    -> HTTP dispatcher
 *
 * A slow HTTP client must never cause an unbounded GNSS backlog.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "freertos/timers.h"
#include "nvs.h"

#include "gnss.h"
#include "gnss_m10.h"
#include "reset_ctl.h"
#include "test_hooks.h"
#include "ubx.h"
#if CONFIG_GNSS_FUSION
#include "gnss_fusion.h"
#endif
#if CONFIG_GNSS_FUSION_CONSOLE_ECHO
#include <stdio.h>
#endif

#define UART2_PORT UART_NUM_1
#define UART2_TX_PIN GPIO_NUM_17
#define UART2_RX_PIN GPIO_NUM_16

/* UART1 probe — GPIO9 RX / GPIO10 TX (safe at runtime with DIO flash mode). */
#define UART1_PORT              UART_NUM_2
#define UART1_TX_PIN            GPIO_NUM_10
#define UART1_RX_PIN            GPIO_NUM_9
#define UART1_PROBE_TASK_STACK  3072
#define UART1_PROBE_TASK_PRIO   (tskIDLE_PRIORITY + 2)

#define UART_DRIVER_RX_BUFFER_SIZE 2048
#define UART_READ_CHUNK_SIZE 512
#define UART_READ_WAIT_MS 20

#define NMEA_PREFIX_LEN 6
#define NMEA_TYPE_OFFSET 3

#define GNSS_CANDIDATE_QUEUE_LENGTH 8
#define GNSS_TIMER_EVENT_QUEUE_LENGTH 1
#define GNSS_FILTER_CONTROL_QUEUE_LENGTH 1
#define GNSS_PUBLICATION_QUEUE_LENGTH 1

#define GNSS_UART_TASK_STACK_SIZE 4096
#define GNSS_INIT_TASK_STACK_SIZE 4096
#define GNSS_FILTER_TASK_STACK_SIZE 3072
#define GNSS_UART_TASK_PRIORITY (tskIDLE_PRIORITY + 3)
#define GNSS_INIT_TASK_PRIORITY (tskIDLE_PRIORITY + 3)
#define GNSS_FILTER_TASK_PRIORITY (tskIDLE_PRIORITY + 4)

/*
 * Module configuration (gnss_m10.c) runs in its own task so a slow or silent
 * receiver never blocks UART draining, HTTP, or the boot sequence. Its stack
 * holds several UBX frames (VALSET up to ~780 bytes, received frames ~520).
 */
#define GNSS_CFG_TASK_STACK_SIZE 8192
#define GNSS_CFG_TASK_PRIORITY (tskIDLE_PRIORITY + 2)
#define GNSS_CFG_REQUEST_QUEUE_LENGTH 1
/* Only ACK and CFG frames are queued; anything else is dropped at the demux. */
#define GNSS_UBX_FRAME_QUEUE_LENGTH 4
/* fix_hz is averaged over this many one-second buckets. */
#define GNSS_FIX_RATE_WINDOW_S 10
#define GNSS_NVS_NAMESPACE "gnss"
/* Legacy single BeiDou choice (firmware before /gnss/settings); migrated on load. */
#define GNSS_NVS_KEY_BEIDOU "beidou"
/* The tablet's last applied set: (key ID, value) pairs, so catalog changes are tolerated. */
#define GNSS_NVS_KEY_SETTINGS "settings"
/* Pseudo key ID for the ESP-side filtering index inside that blob (not a u-blox key). */
#define GNSS_NVS_FILTER_INDEX_KEY 0xE5000001u

#ifdef CONFIG_GNSS_SELECTION_PAIRS
#define GNSS_FILTER_INDEX_DEFAULT CONFIG_GNSS_SELECTION_PAIRS
#else
#define GNSS_FILTER_INDEX_DEFAULT 1
#endif

typedef struct {
	int baud_rate;
	uint32_t dwell_ms;
} baud_scan_rate_t;

/*
 * Dwell is sized by the antenna's 1 Hz output period, NOT by the baud rate.
 *
 * A 1 Hz module emits one burst per second and is silent in between, so a
 * higher baud rate makes that burst SHORTER and therefore harder to catch,
 * not easier. uart2_baud_set() flushes the RX FIFO and resets the probe on
 * every rate change, so each dwell gets exactly one independent chance to
 * see a whole checksum-valid sentence -- nothing carries across visits.
 *
 * A dwell shorter than one output period can therefore miss a perfectly
 * healthy antenna depending on where the burst happens to fall. Sizing every
 * dwell at one full period plus one sentence time plus margin makes the first
 * visit to the correct rate a guaranteed hit, at any phase.
 *
 * Do not "optimise" these back down in proportion to baud: that is the bug
 * this table already had, and it made 115200 fail roughly a quarter of the
 * time while every rate up to 38400 looked fine.
 */
static const baud_scan_rate_t UART2_BAUD_SCAN_RATES[] = {
	{ 4800, 1300 },   /* longest sentence time (~150 ms), so slightly longer */
	{ 9600, 1200 },
	{ 19200, 1200 },
	/* Not a typo and not a standard rate: some units in the field were
	 * factory-configured at 34800 instead of 38400. Kept in the sweep so
	 * those antennas lock instead of falling through to the loopback test. */
	{ 34800, 1200 },
	{ 38400, 1200 },
	{ 57600, 1200 },
	{ 115200, 1200 },
};

#define UART2_BAUD_SCAN_RATE_COUNT \
	(sizeof(UART2_BAUD_SCAN_RATES) / sizeof(UART2_BAUD_SCAN_RATES[0]))

/* Byte sequence highly unlikely to appear as device noise and not a valid
 * NMEA start byte ('$'). Shared by the UART2 and UART1 loopback tests. */
static const uint8_t LOOPBACK_PATTERN[] = {
	0xAA, 0x55, 0xDE, 0xAD, 0xBE, 0xEF, 0x01, 0x23,
	0x45, 0x67, 0x89, 0xAB, 0xCD, 0xEF, 0xFF, 0x00,
};
#define LOOPBACK_PATTERN_LEN ((int)sizeof(LOOPBACK_PATTERN))
#define LOOPBACK_ECHO_TIMEOUT_MS 100

typedef struct {
	bool locked;
	size_t index;
	TickType_t started_at;
} uart2_baud_scan_state_t;

typedef struct {
	bool in_sentence;
	uint16_t sentence_len;
	uint8_t sentence[GNSS_NMEA_MAX_SENTENCE_LEN];
} nmea_probe_state_t;

typedef struct {
	uint16_t gga_len;
	uint8_t gga[GNSS_NMEA_MAX_SENTENCE_LEN];
	uint16_t rmc_len;
	uint8_t rmc[GNSS_NMEA_MAX_SENTENCE_LEN];
	int hdop_milli;
	uint32_t input_epoch;
#if CONFIG_GNSS_FUSION
	int64_t rx_us; /* when the pair completed (its epoch): fallback epoch for the fusion rewrite */
#endif
} gnss_candidate_t;

typedef struct {
	bool in_sentence;
	uint16_t sentence_len;
	uint8_t sentence[GNSS_NMEA_MAX_SENTENCE_LEN];
	bool has_pending_gga;
	uint16_t pending_gga_len;
	uint8_t pending_gga[GNSS_NMEA_MAX_SENTENCE_LEN];
	int pending_gga_hdop_milli;
	bool pending_gga_has_fix;
	bool pending_gga_dropped; /* failed the HDOP gate: its RMC is consumed, not paired */
	/* The M10 sends RMC before GGA in each epoch: an RMC waits here for its GGA. */
	bool has_pending_rmc;
	uint16_t pending_rmc_len;
	uint8_t pending_rmc[GNSS_NMEA_MAX_SENTENCE_LEN];
} nmea_parser_state_t;

typedef enum {
	GNSS_FILTER_FLUSH_OVERRIDE,
} gnss_filter_control_type_t;

typedef struct {
	gnss_filter_control_type_t type;
	uint32_t input_epoch;
} gnss_filter_control_t;

static const char *TAG = "gnss";
static QueueHandle_t s_candidate_queue;
static QueueHandle_t s_timer_event_queue;
static QueueHandle_t s_filter_control_queue;
static QueueHandle_t s_publication_queue;
static QueueSetHandle_t s_filter_queue_set;
#if CONFIG_GNSS_SELECTION_WINDOW_MS > 0
static TimerHandle_t s_selection_timer;
#endif
static SemaphoreHandle_t s_parser_mutex;
static SemaphoreHandle_t s_override_flush_done;
/* Serialises all uart_read_bytes / uart_write_bytes calls on UART2 so the
 * loopback test can take exclusive access without racing the GNSS tasks. */
static SemaphoreHandle_t s_uart2_access;
static uart2_baud_scan_state_t s_baud_scan_state;
static nmea_probe_state_t s_probe_state;
static nmea_parser_state_t s_parser_state;
static bool s_input_override_active;
static bool s_input_override_closing;
static uint32_t s_input_epoch = 1;

/*
 * UART2 receive demultiplexer. UBX frames (0xB5 0x62 ...) are cut out of the
 * byte stream before NMEA parsing, so binary payload bytes such as '$' never
 * reach the NMEA side. Owned by whichever task currently reads UART2.
 */
static ubx_rx_t s_ubx_rx;
/* ACK and CFG frames for the configuration task; others are dropped. */
static QueueHandle_t s_ubx_frame_queue;
/* Counts checksum-valid NMEA on the physical link, even during /write mocks. */
static nmea_probe_state_t s_link_probe;
static volatile uint32_t s_link_nmea_count;
/* Baud rate UART2 is currently set to (scan, lock, or configuration change). */
static volatile uint32_t s_uart2_baud;

typedef enum {
	GNSS_CFG_REQUEST_BOOT,  /* Apply the stored set after the baud lock. */
	GNSS_CFG_REQUEST_APPLY, /* Apply the stored set after an HTTP change. */
	GNSS_CFG_REQUEST_BACKUP,
	GNSS_CFG_REQUEST_WAKE,
	GNSS_CFG_REQUEST_READ,  /* Read every key for GET /gnss/settings; writes nothing. */
} gnss_cfg_request_type_t;

typedef struct {
	gnss_cfg_request_type_t type;
} gnss_cfg_request_t;

static QueueHandle_t s_cfg_request_queue;
static SemaphoreHandle_t s_cfg_done;
/* Guards the status fields below and the busy flag. */
static SemaphoreHandle_t s_cfg_mutex;
static bool s_cfg_busy;
static bool s_power_busy, s_power_asleep;
static esp_err_t s_power_result;
static bool s_cfg_link_ready;
/* Nothing has answered before the first configuration pass completes. */
static gnss_module_state_t s_module_state = GNSS_MODULE_NOT_RESPONDING;
/*
 * Desired value of every catalog key. The tablet owns it (POST /gnss/settings);
 * the antenna caches the last applied set in NVS and reapplies it at boot.
 * Until a tablet has sent a set, the firmware defaults of gnss_m10.c apply.
 */
static uint32_t s_desired[GNSS_M10_MAX_SETTINGS];
static bool s_desired_saved;
/*
 * Filtering index N (ESP-FILTERING_INDEX): the filter task publishes the
 * lowest-HDOP pair of every N consecutive pairs. Set by the tablet at runtime,
 * stored with the set; GNSS_SELECTION_PAIRS is only the default.
 */
static volatile uint32_t s_filter_index = GNSS_FILTER_INDEX_DEFAULT;
/* Last read of the module's RAM (from a configuration pass or a read). */
static gnss_m10_report_t s_last_report;
static uint32_t s_rate_hz;

/* Valid UART fixes before output selection; HTTP mocks do not affect fix_hz. */
static portMUX_TYPE s_fix_rate_lock = portMUX_INITIALIZER_UNLOCKED;
static uint32_t s_fix_total;
static uint32_t s_fix_snapshots[GNSS_FIX_RATE_WINDOW_S + 1];
static uint32_t s_fix_snapshot_index;
static TimerHandle_t s_fix_rate_timer;
/* gnss_stack_start_tasks() ran: off at boot after a crash loop (reset_ctl), until the retry. */
static volatile bool s_tasks_started;
/*
 * The looping GNSS tasks are on the task watchdog (reset_ctl counts its reset as a crash). Their
 * waits for work are cut into GNSS_WDT_WAIT_MS slices; the configuration task also feeds it from
 * the M10 I/O callbacks, since one configuration pass can take longer than the watchdog timeout.
 */
#define GNSS_WDT_WAIT_MS 1000
static TaskHandle_t s_cfg_task;

static void cfg_wdt_feed(void)
{
	if (s_cfg_task && xTaskGetCurrentTaskHandle() == s_cfg_task) {
		esp_task_wdt_reset();
	}
}

static inline int hex_digit_value(uint8_t digit)
{
	if (digit >= '0' && digit <= '9') {
		return digit - '0';
	}

	if (digit >= 'A' && digit <= 'F') {
		return digit - 'A' + 10;
	}

	if (digit >= 'a' && digit <= 'f') {
		return digit - 'a' + 10;
	}

	return -1;
}

static bool nmea_checksum_ok(const uint8_t *sentence, int len)
{
	while (len > 0 && (sentence[len - 1] == '\r' || sentence[len - 1] == '\n')) {
		len--;
	}

	/* Short or non-NMEA-looking buffers cannot carry "$...*hh". */
	if (len < 10 || sentence[0] != '$') {
		return false;
	}

	const uint8_t *star = memchr(sentence + 1, '*', (size_t)(len - 1));

	/* The '*' must be followed by exactly two hexadecimal checksum digits. */
	if (star == NULL || (sentence + len) - star != 3) {
		return false;
	}

	const int high = hex_digit_value(star[1]);
	const int low = hex_digit_value(star[2]);
	if (high < 0 || low < 0) {
		return false;
	}

	/* NMEA checksum is XOR of payload bytes after '$' and before '*'. */
	uint8_t checksum = 0;
	for (const uint8_t *ptr = sentence + 1; ptr < star; ptr++) {
		checksum ^= *ptr;
	}

	return checksum == (uint8_t)((high << 4) | low);
}

static inline void nmea_probe_reset(nmea_probe_state_t *state)
{
	state->in_sentence = false;
	state->sentence_len = 0;
}

static inline bool nmea_sentence_looks_valid(const uint8_t *sentence, int len)
{
	if (len < NMEA_PREFIX_LEN || sentence[0] != '$') {
		return false;
	}

	const uint8_t *type = sentence + NMEA_TYPE_OFFSET;
	return (type[0] == 'G' && type[1] == 'G' && type[2] == 'A') ||
	       (type[0] == 'R' && type[1] == 'M' && type[2] == 'C') ||
	       (type[0] == 'G' && type[1] == 'L' && type[2] == 'L') ||
	       (type[0] == 'V' && type[1] == 'T' && type[2] == 'G') ||
	       (type[0] == 'G' && type[1] == 'S' && type[2] == 'A') ||
	       (type[0] == 'G' && type[1] == 'S' && type[2] == 'V');
}

static bool nmea_probe_feed(nmea_probe_state_t *state, const uint8_t *data, int len)
{
	for (int index = 0; index < len; index++) {
		const uint8_t byte = data[index];

		/* '$' restarts assembly even if an earlier sentence was malformed. */
		if (byte == '$') {
			state->sentence[0] = byte;
			state->sentence_len = 1;
			state->in_sentence = true;
			continue;
		}

		if (!state->in_sentence) {
			continue;
		}

		if (state->sentence_len >= GNSS_NMEA_MAX_SENTENCE_LEN) {
			nmea_probe_reset(state);
			continue;
		}

		state->sentence[state->sentence_len++] = byte;
		if (byte == '\n') {
			const bool valid = nmea_sentence_looks_valid(state->sentence,
								    state->sentence_len) &&
					   nmea_checksum_ok(state->sentence,
							    state->sentence_len);
			nmea_probe_reset(state);
			if (valid) {
				return true;
			}
		}
	}

	return false;
}

static bool nmea_get_field_range(const uint8_t *sentence, int len, int field_number,
				 const uint8_t **field_start, int *field_len)
{
	while (len > 0 && (sentence[len - 1] == '\r' || sentence[len - 1] == '\n')) {
		len--;
	}

	const uint8_t *end = sentence + len;
	const uint8_t *cursor = memchr(sentence, ',', (size_t)len);
	int current_field = 1;

	if (cursor == NULL) {
		return false;
	}

	const uint8_t *start = cursor + 1;
	for (cursor = start; cursor <= end; cursor++) {
		if (cursor == end || *cursor == ',' || *cursor == '*') {
			if (current_field == field_number) {
				*field_start = start;
				*field_len = (int)(cursor - start);
				return *field_len > 0;
			}

			if (cursor == end || *cursor == '*') {
				return false;
			}

			current_field++;
			start = cursor + 1;
		}
	}

	return false;
}

static bool nmea_parse_decimal_milli(const uint8_t *field, int len, int *value)
{
	int integer_part = 0;
	int fractional_part = 0;
	int fractional_digits = 0;
	bool seen_dot = false;
	bool seen_digit = false;

	/* Compare HDOP as integer thousandths: "1.23" becomes 1230. */
	for (int index = 0; index < len; index++) {
		const uint8_t byte = field[index];

		if (byte == '.') {
			if (seen_dot) {
				return false;
			}
			seen_dot = true;
			continue;
		}

		if (byte < '0' || byte > '9') {
			return false;
		}

		seen_digit = true;
		if (!seen_dot) {
			integer_part = (integer_part * 10) + (byte - '0');
		} else if (fractional_digits < 3) {
			fractional_part = (fractional_part * 10) + (byte - '0');
			fractional_digits++;
		}
	}

	if (!seen_digit) {
		return false;
	}

	while (fractional_digits < 3) {
		fractional_part *= 10;
		fractional_digits++;
	}

	*value = (integer_part * 1000) + fractional_part;
	return true;
}

static bool nmea_parse_hdop_milli(const uint8_t *sentence, int len, int *hdop_milli)
{
	const uint8_t *field = NULL;
	int field_len = 0;

	/*
	 * HDOP is GGA field 8. Fix quality is checked by the pairing function.
	 * Returns false only for a sentence that is not a GGA.
	 */
	if (len < NMEA_PREFIX_LEN ||
	    sentence[0] != '$' ||
	    memcmp(sentence + NMEA_TYPE_OFFSET, "GGA", 3) != 0) {
		return false;
	}

	/*
	 * Some receivers leave HDOP empty while they have no fix. Such a GGA must
	 * still pair with its RMC: dropping it would make /stream silent for as
	 * long as the fix is lost, and the tablet would read the silence as a lost
	 * antenna. Use the value u-blox reports without a fix, so any real fix in
	 * the same group still wins.
	 */
	if (!nmea_get_field_range(sentence, len, 8, &field, &field_len) ||
	    !nmea_parse_decimal_milli(field, field_len, hdop_milli)) {
		*hdop_milli = 99990;
	}

	return true;
}

static void gnss_candidate_send(const gnss_candidate_t *candidate)
{
	/*
	 * The filter task has a higher priority than the UART task and should drain
	 * this bounded queue promptly. Do not remove old items from here: members of
	 * a FreeRTOS queue set must be consumed by the task that selected them, one
	 * item per readiness event, or the queue set can retain stale markers.
	 */
	if (xQueueSend(s_candidate_queue, candidate, 0) != pdTRUE) {
		ESP_LOGW(TAG, "candidate queue is full; newest pair was dropped");
	}
}

/* True if field `field_number` exists and starts with `expected`. */
static bool nmea_field_starts_with(const uint8_t *sentence, int len, int field_number,
				   uint8_t expected)
{
	const uint8_t *field = NULL;
	int field_len = 0;

	return nmea_get_field_range(sentence, len, field_number, &field, &field_len) &&
	       field_len > 0 && field[0] == expected;
}

/*
 * True if two sentences carry the same UTC time (field 1, byte for byte; both empty counts as the
 * same, as a receiver without time yet sends both empty). GGA and RMC pair only within one epoch.
 */
static bool nmea_same_time(const uint8_t *a, int a_len, const uint8_t *b, int b_len)
{
	const uint8_t *fa = NULL, *fb = NULL;
	int la = 0, lb = 0;

	/* nmea_get_field_range() is false for an empty field: that reads as "no time" (length 0). */
	if (!nmea_get_field_range(a, a_len, 1, &fa, &la)) {
		la = 0;
	}
	if (!nmea_get_field_range(b, b_len, 1, &fb, &lb)) {
		lb = 0;
	}
	return la == lb && (la == 0 || memcmp(fa, fb, (size_t)la) == 0);
}

/* Hands one GGA+RMC pair of the same epoch to the filter task (GGA first, as published). */
static void nmea_pair_emit(const uint8_t *gga, uint16_t gga_len, int hdop_milli, bool gga_has_fix,
			   const uint8_t *rmc, uint16_t rmc_len)
{
	/*
	 * RMC field 2 is the status: 'A' valid, 'V' warning (no usable fix). Only
	 * a pair where both GGA and RMC report a fix counts as one; anything else
	 * is still forwarded as a no-fix pair (see the GGA quality gate).
	 */
	const bool pair_has_fix = gga_has_fix && nmea_field_starts_with(rmc, rmc_len, 2, 'A');

	gnss_candidate_t candidate = {
		.gga_len = gga_len,
		.rmc_len = rmc_len,
		.hdop_milli = hdop_milli,
		/*
		 * nmea_parser_feed() is always called while s_parser_mutex is held.
		 * Capturing the source generation lets the filter discard candidates
		 * that were queued immediately before a UART/HTTP source switch.
		 */
		.input_epoch = s_input_epoch,
#if CONFIG_GNSS_FUSION
		.rx_us = esp_timer_get_time(),
#endif
	};
	memcpy(candidate.gga, gga, candidate.gga_len);
	memcpy(candidate.rmc, rmc, candidate.rmc_len);
	/* Count the physical receiver's fixes before a selection window can discard any. */
	if (pair_has_fix && !s_input_override_active) {
		portENTER_CRITICAL(&s_fix_rate_lock);
		s_fix_total++;
		portEXIT_CRITICAL(&s_fix_rate_lock);
	}
	gnss_candidate_send(&candidate);
}

static void nmea_parser_complete_sentence(nmea_parser_state_t *state)
{
	int hdop_milli = 0;

	/* Corrupted lines must not modify GGA/RMC pairing state. */
	if (!nmea_checksum_ok(state->sentence, state->sentence_len)) {
		return;
	}

	if (nmea_parse_hdop_milli(state->sentence, state->sentence_len, &hdop_milli)) {
		/*
		 * Quality gate. GGA field 6 is the fix quality: 0 means no fix, which
		 * is also how the module reports a fix that failed its own PDOP or
		 * accuracy masks.
		 *
		 * A real fix above the HDOP limit is discarded. Clearing the pending
		 * GGA keeps the next RMC from pairing with an older one.
		 *
		 * A no-fix pair is NOT discarded: it is forwarded unchanged, exactly
		 * as the receiver sent it. The tablet app treats an address as an
		 * antenna only once /stream delivers NMEA, and shows "connected, no
		 * GNSS signal" from these sentences; dropping them would make an
		 * antenna without sky view look disconnected. Consumers already see
		 * quality 0 / status V and never use such a pair as a position.
		 */
		const uint8_t *quality = NULL;
		int quality_len = 0;
		const bool has_fix = nmea_get_field_range(state->sentence,
						       state->sentence_len, 6,
						       &quality, &quality_len) &&
				     quality_len == 1 && quality[0] >= '1' && quality[0] <= '8';
		if (CONFIG_GNSS_MAX_HDOP_TENTHS > 0 && has_fix &&
		    hdop_milli > CONFIG_GNSS_MAX_HDOP_TENTHS * 100) {
			/* The whole epoch goes: its RMC (waiting, or still to come) is never paired. */
			if (state->has_pending_rmc &&
			    nmea_same_time(state->sentence, state->sentence_len,
					   state->pending_rmc, state->pending_rmc_len)) {
				state->has_pending_rmc = false;
				state->has_pending_gga = false;
				state->pending_gga_len = 0;
				return;
			}
			memcpy(state->pending_gga, state->sentence, (size_t)state->sentence_len);
			state->pending_gga_len = state->sentence_len;
			state->pending_gga_dropped = true;
			state->has_pending_gga = true;
			return;
		}

		/*
		 * The M10 sends RMC first: its RMC of this epoch is already waiting.
		 * (Pairing a GGA with the NEXT RMC, as before 2026-12-09, mixed two
		 * epochs 0.1 s apart in every pair and published each one an epoch late.)
		 */
		if (state->has_pending_rmc &&
		    nmea_same_time(state->sentence, state->sentence_len,
				   state->pending_rmc, state->pending_rmc_len)) {
			nmea_pair_emit(state->sentence, state->sentence_len, hdop_milli, has_fix,
				       state->pending_rmc, state->pending_rmc_len);
			state->has_pending_rmc = false;
			state->has_pending_gga = false;
			return;
		}

		memcpy(state->pending_gga, state->sentence, (size_t)state->sentence_len);
		state->pending_gga_len = state->sentence_len;
		state->pending_gga_hdop_milli = hdop_milli;
		state->pending_gga_has_fix = has_fix;
		state->pending_gga_dropped = false;
		state->has_pending_gga = true;
		return;
	}

	if (state->sentence_len < NMEA_PREFIX_LEN ||
	    memcmp(state->sentence + NMEA_TYPE_OFFSET, "RMC", 3) != 0) {
		return;
	}

	/*
	 * An RMC completes a pair only with the GGA of its own epoch (a receiver
	 * that sends GGA first). Otherwise it waits for that GGA. Keeping both
	 * original lines allows the HTTP stream to output bytes without
	 * reformatting NMEA.
	 */
	if (state->has_pending_gga &&
	    nmea_same_time(state->pending_gga, state->pending_gga_len,
			   state->sentence, state->sentence_len)) {
		if (!state->pending_gga_dropped) {
			nmea_pair_emit(state->pending_gga, state->pending_gga_len,
				       state->pending_gga_hdop_milli, state->pending_gga_has_fix,
				       state->sentence, state->sentence_len);
		}
		state->has_pending_gga = false;
		state->pending_gga_len = 0;
		state->has_pending_rmc = false;
		return;
	}

	memcpy(state->pending_rmc, state->sentence, (size_t)state->sentence_len);
	state->pending_rmc_len = state->sentence_len;
	state->has_pending_rmc = true;
}

static void nmea_parser_feed(nmea_parser_state_t *state, const uint8_t *data, int len)
{
	for (int index = 0; index < len; index++) {
		const uint8_t byte = data[index];

		if (byte == '$') {
			state->sentence[0] = byte;
			state->sentence_len = 1;
			state->in_sentence = true;
			continue;
		}

		if (!state->in_sentence) {
			continue;
		}

		/* Ignore malformed overlong lines until the next '$'. */
		if (state->sentence_len >= GNSS_NMEA_MAX_SENTENCE_LEN) {
			state->in_sentence = false;
			state->sentence_len = 0;
			continue;
		}

		state->sentence[state->sentence_len++] = byte;
		if (byte == '\n') {
			nmea_parser_complete_sentence(state);
			state->in_sentence = false;
			state->sentence_len = 0;
		}
	}
}

static uint32_t gnss_input_epoch_get(void)
{
	uint32_t input_epoch;

	xSemaphoreTake(s_parser_mutex, portMAX_DELAY);
	input_epoch = s_input_epoch;
	xSemaphoreGive(s_parser_mutex);

	return input_epoch;
}

static void gnss_input_epoch_advance(void)
{
	s_input_epoch++;

	/* Reserve zero as an easy-to-recognize uninitialized value in diagnostics. */
	if (s_input_epoch == 0) {
		s_input_epoch++;
	}
}

/*
 * Counts every checksum-valid NMEA sentence. nmea_probe_feed() stops at the
 * first one; the configuration task needs a running count to tell whether
 * the link survived a baud change.
 */
static void link_nmea_count_feed(nmea_probe_state_t *state, const uint8_t *data, int len)
{
	for (int index = 0; index < len; index++) {
		const uint8_t byte = data[index];

		if (byte == '$') {
			state->sentence[0] = byte;
			state->sentence_len = 1;
			state->in_sentence = true;
			continue;
		}

		if (!state->in_sentence) {
			continue;
		}

		if (state->sentence_len >= GNSS_NMEA_MAX_SENTENCE_LEN) {
			nmea_probe_reset(state);
			continue;
		}

		state->sentence[state->sentence_len++] = byte;
		if (byte == '\n') {
			if (nmea_checksum_ok(state->sentence, state->sentence_len)) {
				s_link_nmea_count++;
			}
			nmea_probe_reset(state);
		}
	}
}

/* --- Satellites (UBX-NAV-SAT, polled by GET /gnss/sats) ----------------- */

static portMUX_TYPE s_sats_lock = portMUX_INITIALIZER_UNLOCKED;
static gnss_sats_t s_sats;
static int64_t s_sats_rx_us;
static volatile uint32_t s_sats_replies;

/* Called from the UART task with a complete NAV-SAT payload (layout: IFD UBX-NAV-SAT). */
static void gnss_nav_sat_store(const uint8_t *p, uint16_t len)
{
	if (len < 8 || p[4] != 0x01) {
		return;
	}
	const uint8_t count = p[5];
	if (count > GNSS_SATS_MAX || len != 8u + 12u * count) {
		return;
	}

	portENTER_CRITICAL(&s_sats_lock);
	s_sats.itow_ms = (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
	s_sats.count = count;
	for (uint8_t i = 0; i < count; i++) {
		const uint8_t *s = p + 8 + 12 * i;
		gnss_sat_t *out = &s_sats.sat[i];
		out->gnss_id = s[0];
		out->sv_id = s[1];
		out->cno = s[2];
		out->elev = (int8_t)s[3];
		out->azim = (int16_t)((uint16_t)s[4] | (uint16_t)s[5] << 8);
		out->quality = s[8] & 0x07;
		out->used = (s[8] & 0x08) != 0;
	}
	s_sats_rx_us = esp_timer_get_time();
	s_sats_replies++;
	portEXIT_CRITICAL(&s_sats_lock);
}

esp_err_t gnss_sats_read(gnss_sats_t *sats, TickType_t timeout)
{
	uint8_t frame[UBX_FRAME_OVERHEAD];
	const size_t n = ubx_frame_encode(frame, sizeof frame, 0x01, 0x35, NULL, 0);
	const uint32_t before = s_sats_replies;

	/*
	 * The poll is written with s_cfg_mutex held: a power request cannot slip in between the
	 * check and the write, so a module in backup (which wakes on UART input) is never woken.
	 */
	xSemaphoreTake(s_cfg_mutex, portMAX_DELAY);
	if (!s_cfg_link_ready || s_cfg_busy || s_power_busy || s_power_asleep || n == 0) {
		xSemaphoreGive(s_cfg_mutex);
		return ESP_ERR_INVALID_STATE;
	}
	xSemaphoreTake(s_uart2_access, portMAX_DELAY);
	const bool written = uart_write_bytes(UART2_PORT, (const char *)frame, n) == (int)n;
	xSemaphoreGive(s_uart2_access);
	xSemaphoreGive(s_cfg_mutex);
	if (!written) {
		return ESP_FAIL;
	}

	const TickType_t start = xTaskGetTickCount();
	while (s_sats_replies == before) {
		if (xTaskGetTickCount() - start >= timeout) {
			return ESP_ERR_TIMEOUT;
		}
		vTaskDelay(pdMS_TO_TICKS(20));
	}

	portENTER_CRITICAL(&s_sats_lock);
	*sats = s_sats;
	const int64_t rx_us = s_sats_rx_us;
	portEXIT_CRITICAL(&s_sats_lock);
	sats->age_ms = (uint32_t)((esp_timer_get_time() - rx_us) / 1000);
	return ESP_OK;
}

static void gnss_uart_input_feed(const uint8_t *data, int len)
{
	uint8_t nmea[UART_READ_CHUNK_SIZE];
	int nmea_len = 0;

	/*
	 * Cut UBX frames out first. 0xB5 never occurs in NMEA text, while a UBX
	 * payload may contain '$' or '\n'; demultiplexing here keeps both
	 * parsers clean. Only acknowledgements and CFG replies are queued for
	 * the configuration task; periodic output such as UBX-NAV-PVT is dropped.
	 */
	for (int index = 0; index < len && nmea_len < (int)sizeof(nmea); index++) {
		const ubx_rx_result_t rx = ubx_rx_push(&s_ubx_rx, data[index]);

		if (rx == UBX_RX_PASS) {
			nmea[nmea_len++] = data[index];
		} else if (rx == UBX_RX_FRAME &&
			   (s_ubx_rx.frame.cls == UBX_CLASS_ACK ||
			    s_ubx_rx.frame.cls == UBX_CLASS_CFG)) {
			xQueueSend(s_ubx_frame_queue, &s_ubx_rx.frame, 0);
		}
		else if (rx == UBX_RX_FRAME && s_ubx_rx.frame.cls == 0x01 && s_ubx_rx.frame.id == 0x35) {
			/* UBX-NAV-SAT: the reply to a GET /gnss/sats poll */
			gnss_nav_sat_store(s_ubx_rx.frame.payload, s_ubx_rx.frame.len);
		}
#if CONFIG_GNSS_FUSION
		else if (rx == UBX_RX_FRAME && s_ubx_rx.frame.cls == 0x01 && s_ubx_rx.frame.id == 0x07) {
			/* UBX-NAV-PVT: the fusion's GNSS input (the module sends it only with an IMU found) */
			gnss_fusion_nav_pvt(s_ubx_rx.frame.payload, s_ubx_rx.frame.len);
		}
#endif
	}

	link_nmea_count_feed(&s_link_probe, nmea, nmea_len);

	xSemaphoreTake(s_parser_mutex, portMAX_DELAY);

	/*
	 * UART2 continues to be drained while an HTTP mock stream is active. This
	 * prevents the hardware driver buffer from overflowing, but none of those
	 * bytes enter the parser or affect the selected HTTP output.
	 */
	if (!s_input_override_active) {
		nmea_parser_feed(&s_parser_state, nmea, nmea_len);
	}

	xSemaphoreGive(s_parser_mutex);
}

static void uart2_baud_set(size_t index)
{
	s_baud_scan_state.index = index % UART2_BAUD_SCAN_RATE_COUNT;
	s_baud_scan_state.started_at = xTaskGetTickCount();
	s_uart2_baud = (uint32_t)UART2_BAUD_SCAN_RATES[s_baud_scan_state.index].baud_rate;
	nmea_probe_reset(&s_probe_state);

	ESP_ERROR_CHECK(uart_set_baudrate(
		UART2_PORT,
		(uint32_t)UART2_BAUD_SCAN_RATES[s_baud_scan_state.index].baud_rate));
	ESP_ERROR_CHECK(uart_flush_input(UART2_PORT));

	ESP_LOGI(TAG, "probing UART2 at %d baud",
		 UART2_BAUD_SCAN_RATES[s_baud_scan_state.index].baud_rate);
}

static void uart2_baud_scan_service(void)
{
	if (s_baud_scan_state.locked) {
		return;
	}

	const uint32_t dwell_ms = UART2_BAUD_SCAN_RATES[s_baud_scan_state.index].dwell_ms;
	if ((xTaskGetTickCount() - s_baud_scan_state.started_at) >= pdMS_TO_TICKS(dwell_ms)) {
		uart2_baud_set(s_baud_scan_state.index + 1);
	}
}

static void setup_uart2(void)
{
	const uart_config_t uart_config = {
		.baud_rate = UART2_BAUD_SCAN_RATES[0].baud_rate,
		.data_bits = UART_DATA_8_BITS,
		.parity = UART_PARITY_DISABLE,
		.stop_bits = UART_STOP_BITS_1,
		.flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
		.source_clk = UART_SCLK_DEFAULT,
	};

	ESP_ERROR_CHECK(uart_driver_install(UART2_PORT,
					    UART_DRIVER_RX_BUFFER_SIZE,
					    0,
					    0,
					    NULL,
					    0));
	ESP_ERROR_CHECK(uart_param_config(UART2_PORT, &uart_config));
	ESP_ERROR_CHECK(uart_set_pin(UART2_PORT,
				     UART2_TX_PIN,
				     UART2_RX_PIN,
				     UART_PIN_NO_CHANGE,
				     UART_PIN_NO_CHANGE));
	ESP_ERROR_CHECK(uart_flush_input(UART2_PORT));
}

static void gnss_uart_task(void *arg)
{
	uint8_t buffer[UART_READ_CHUNK_SIZE];

	ESP_ERROR_CHECK(esp_task_wdt_add(NULL));
	const int64_t started_us = esp_timer_get_time(); /* the GNSS part starts with this task */
#if CONFIG_GNSS_TEST_HANG_S > 0
	const int64_t hang_at_us = esp_timer_get_time() + (int64_t)CONFIG_GNSS_TEST_HANG_S * 1000000;
#endif
	while (true) {
		esp_task_wdt_reset();
		test_hooks_point(TH_TASK_GNSS_UART, RP_PART_GNSS,
				 (uint32_t)((esp_timer_get_time() - started_us) / 1000000));
#if CONFIG_GNSS_TEST_HANG_S > 0
		if (esp_timer_get_time() >= hang_at_us) {
			ESP_LOGE(TAG, "test hang (CONFIG_GNSS_TEST_HANG_S): gnss_uart stops feeding the task watchdog");
			for (;;) {
				vTaskDelay(pdMS_TO_TICKS(1000));
			}
		}
#endif
		xSemaphoreTake(s_uart2_access, portMAX_DELAY);
		const int read_len = uart_read_bytes(UART2_PORT,
						    buffer,
						    sizeof(buffer),
						    pdMS_TO_TICKS(UART_READ_WAIT_MS));
		xSemaphoreGive(s_uart2_access);

		if (read_len > 0) {
			gnss_uart_input_feed(buffer, read_len);
		}
	}
}

static void gnss_init_task(void *arg)
{
	uint8_t buffer[UART_READ_CHUNK_SIZE];

	/*
	 * Hardware setup and baud probing live in their own task because an absent
	 * device must not block SoftAP or HTTP initialization. Only this task reads
	 * UART2 until a checksum-valid NMEA sentence proves the active baud rate.
	 */
	setup_uart2();
#if CONFIG_POWER_SAVE
    /* The receiver remains in backup across an ESP reset, including a motion wake.
     * Any RX activity wakes it before the passive baud scan starts. */
    const uint8_t wake_bytes[] = { 0xff, 0xff, 0xff, 0xff };
    uart_write_bytes(UART2_PORT, wake_bytes, sizeof wake_bytes);
    uart_wait_tx_done(UART2_PORT, pdMS_TO_TICKS(100));
#endif
	xSemaphoreTake(s_parser_mutex, portMAX_DELAY);
	memset(&s_parser_state, 0, sizeof(s_parser_state));
	xSemaphoreGive(s_parser_mutex);
	nmea_probe_reset(&s_probe_state);
	s_baud_scan_state.locked = false;
	uart2_baud_set(0);

	bool loopback_tested = false;
	size_t prev_scan_index = 0;

	for (;;) {
		xSemaphoreTake(s_uart2_access, portMAX_DELAY);
		const int read_len = uart_read_bytes(UART2_PORT,
						    buffer,
						    sizeof(buffer),
						    pdMS_TO_TICKS(UART_READ_WAIT_MS));
		const bool locked_now = (read_len > 0) &&
					nmea_probe_feed(&s_probe_state, buffer, read_len);
		if (locked_now) {
			s_baud_scan_state.locked = true;
		} else {
			uart2_baud_scan_service();
		}
		const size_t current_scan_index = s_baud_scan_state.index;
		xSemaphoreGive(s_uart2_access);

		if (locked_now) {
			/*
			 * Re-feed the chunk that established the baud rate: it contains a
			 * valid line and may also contain the matching line or later data.
			 * The input wrapper intentionally discards it if /write currently
			 * owns the parser.
			 */
			gnss_uart_input_feed(buffer, read_len);
			ESP_LOGI(TAG, "UART2 locked at %d baud",
				 UART2_BAUD_SCAN_RATES[s_baud_scan_state.index].baud_rate);
			break;
		}

		/*
		 * After one complete scan cycle with no valid NMEA, check whether a
		 * TX→RX loopback wire is present on the UART2 pins. The result is
		 * logged to UART0 so the host test can read it without WiFi.
		 */
		if (!loopback_tested &&
		    current_scan_index == 0 &&
		    prev_scan_index == UART2_BAUD_SCAN_RATE_COUNT - 1) {
			loopback_tested = true;
			const gnss_loopback_result_t lb =
				gnss_uart_loopback_test(pdMS_TO_TICKS(2000));
			if (lb.detected) {
				ESP_LOGI(TAG, "UART2 loopback: yes baud=%d", lb.baud_rate);
			} else {
				ESP_LOGI(TAG, "UART2 loopback: no");
			}
		}
		prev_scan_index = current_scan_index;
	}

	BaseType_t created = xTaskCreatePinnedToCore(gnss_uart_task,
						    "gnss_uart",
						    GNSS_UART_TASK_STACK_SIZE,
						    NULL,
						    GNSS_UART_TASK_PRIORITY,
						    NULL,
						    tskNO_AFFINITY);
	ESP_ERROR_CHECK(created == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);

	/*
	 * The reader now demultiplexes UBX replies, so the module can be
	 * configured. HTTP requests that arrived earlier only saved their choice;
	 * this boot pass applies whatever is current.
	 */
	xSemaphoreTake(s_cfg_mutex, portMAX_DELAY);
	s_cfg_link_ready = true;
	xSemaphoreGive(s_cfg_mutex);
	const gnss_cfg_request_t boot = { .type = GNSS_CFG_REQUEST_BOOT };
	xQueueSend(s_cfg_request_queue, &boot, portMAX_DELAY);

	/* Initialization has transferred UART2 ownership to the steady-state task. */
	vTaskDelete(NULL);
}

/* --- gnss_m10_io_t over UART2 ------------------------------------------- */

static bool m10_io_write(void *ctx, const uint8_t *data, size_t len)
{
	/* Replies to an earlier request must not be mistaken for this one's. */
	xQueueReset(s_ubx_frame_queue);
	cfg_wdt_feed();

	xSemaphoreTake(s_uart2_access, portMAX_DELAY);
	const int written = uart_write_bytes(UART2_PORT, (const char *)data, len);
	const esp_err_t done = uart_wait_tx_done(UART2_PORT, pdMS_TO_TICKS(500));
	xSemaphoreGive(s_uart2_access);

	return written == (int)len && done == ESP_OK;
}

static bool m10_io_read_frame(void *ctx, ubx_frame_t *frame, uint32_t timeout_ms)
{
	cfg_wdt_feed(); /* a timeout is at most ACK_TIMEOUT_MS (gnss_m10.c) */
	return xQueueReceive(s_ubx_frame_queue, frame, pdMS_TO_TICKS(timeout_ms)) == pdTRUE;
}

static uint32_t m10_io_nmea_sentences(void *ctx)
{
	return s_link_nmea_count;
}

static void m10_io_set_baud(void *ctx, uint32_t baud)
{
	xSemaphoreTake(s_uart2_access, portMAX_DELAY);
	uart_set_baudrate(UART2_PORT, baud);
	uart_flush_input(UART2_PORT);
	s_uart2_baud = baud;
	xSemaphoreGive(s_uart2_access);
	ESP_LOGI(TAG, "UART2 switched to %lu baud", (unsigned long)baud);
}

static uint32_t m10_io_get_baud(void *ctx)
{
	return s_uart2_baud;
}

static uint32_t m10_io_now_ms(void *ctx)
{
	cfg_wdt_feed(); /* called in every wait loop of gnss_m10.c */
	return (uint32_t)(esp_timer_get_time() / 1000);
}

static const gnss_m10_io_t s_m10_io = {
	.ctx = NULL,
	.write = m10_io_write,
	.read_frame = m10_io_read_frame,
	.nmea_sentences = m10_io_nmea_sentences,
	.set_baud = m10_io_set_baud,
	.get_baud = m10_io_get_baud,
	.now_ms = m10_io_now_ms,
};

/* --- Configuration task, NVS and status ---------------------------------- */

typedef struct {
	uint32_t key;
	uint32_t value;
} gnss_nvs_pair_t;

typedef struct {
	uint32_t count;
	gnss_nvs_pair_t pairs[GNSS_M10_MAX_SETTINGS + 1]; /* + the filtering index */
} gnss_nvs_settings_t;

static int gnss_bds_index(void)
{
	static const char name[] = "CFG-SIGNAL-BDS_ENA";
	return gnss_m10_find(name, sizeof(name) - 1);
}

static void gnss_desired_defaults(uint32_t *values)
{
	size_t count;
	const gnss_m10_setting_t *settings = gnss_m10_settings(&count);

	for (size_t i = 0; i < count; i++) {
		values[i] = gnss_m10_setting_target(&settings[i], CONFIG_GNSS_M10_BEIDOU_DEFAULT);
	}
}

/* Defaults, then the legacy BeiDou choice, then the tablet's stored set. */
static void gnss_desired_load(void)
{
	size_t count;
	const gnss_m10_setting_t *settings = gnss_m10_settings(&count);
	uint32_t values[GNSS_M10_MAX_SETTINGS];
	uint32_t filter_index = GNSS_FILTER_INDEX_DEFAULT;
	bool saved = false;
	nvs_handle_t handle;

	gnss_desired_defaults(values);

	if (nvs_open(GNSS_NVS_NAMESPACE, NVS_READONLY, &handle) == ESP_OK) {
		uint8_t beidou = 0;
		if (nvs_get_u8(handle, GNSS_NVS_KEY_BEIDOU, &beidou) == ESP_OK && gnss_bds_index() >= 0) {
			values[gnss_bds_index()] = beidou != 0;
			saved = true;
		}

		gnss_nvs_settings_t *stored = calloc(1, sizeof(*stored));
		size_t size = sizeof(*stored);
		if (stored != NULL &&
		    nvs_get_blob(handle, GNSS_NVS_KEY_SETTINGS, stored, &size) == ESP_OK &&
		    stored->count <= GNSS_M10_MAX_SETTINGS + 1) {
			for (uint32_t p = 0; p < stored->count; p++) {
				if (stored->pairs[p].key == GNSS_NVS_FILTER_INDEX_KEY &&
				    stored->pairs[p].value >= GNSS_FILTER_INDEX_MIN &&
				    stored->pairs[p].value <= GNSS_FILTER_INDEX_MAX) {
					filter_index = stored->pairs[p].value;
				}
				for (size_t i = 0; i < count; i++) {
					if (settings[i].key == stored->pairs[p].key) {
						values[i] = stored->pairs[p].value;
					}
				}
			}
			saved = true;
		}
		free(stored);
		nvs_close(handle);
	}

	xSemaphoreTake(s_cfg_mutex, portMAX_DELAY);
	memcpy(s_desired, values, sizeof(s_desired));
	s_desired_saved = saved;
	s_filter_index = filter_index;
	xSemaphoreGive(s_cfg_mutex);
}

/* Stores the full set (values != NULL) or erases it (values == NULL). */
static esp_err_t gnss_desired_store(const uint32_t *values, uint32_t filter_index)
{
	size_t count;
	const gnss_m10_setting_t *settings = gnss_m10_settings(&count);
	nvs_handle_t handle;
	esp_err_t err = nvs_open(GNSS_NVS_NAMESPACE, NVS_READWRITE, &handle);

	if (err != ESP_OK) {
		return err;
	}

	/* The legacy single-choice key is superseded either way. */
	err = nvs_erase_key(handle, GNSS_NVS_KEY_BEIDOU);
	if (err == ESP_ERR_NVS_NOT_FOUND) {
		err = ESP_OK;
	}

	if (err == ESP_OK && values == NULL) {
		err = nvs_erase_key(handle, GNSS_NVS_KEY_SETTINGS);
		if (err == ESP_ERR_NVS_NOT_FOUND) {
			err = ESP_OK;
		}
	} else if (err == ESP_OK) {
		gnss_nvs_settings_t *stored = calloc(1, sizeof(*stored));
		if (stored == NULL) {
			err = ESP_ERR_NO_MEM;
		} else {
			stored->count = (uint32_t)count + 1;
			for (size_t i = 0; i < count; i++) {
				stored->pairs[i].key = settings[i].key;
				stored->pairs[i].value = values[i];
			}
			stored->pairs[count].key = GNSS_NVS_FILTER_INDEX_KEY;
			stored->pairs[count].value = filter_index;
			err = nvs_set_blob(handle, GNSS_NVS_KEY_SETTINGS, stored,
					   sizeof(stored->count) + (count + 1) * sizeof(stored->pairs[0]));
			free(stored);
		}
	}

	if (err == ESP_OK) {
		err = nvs_commit(handle);
	}
	nvs_close(handle);
	return err;
}

static const char *gnss_cfg_request_name(gnss_cfg_request_type_t type)
{
	switch (type) {
	case GNSS_CFG_REQUEST_BOOT:
		return "boot";
	case GNSS_CFG_REQUEST_APPLY:
		return "apply";
	case GNSS_CFG_REQUEST_READ:
	default:
		return "read";
	}
}

#if CONFIG_GNSS_FUSION
/* Sets CFG-MSGOUT-UBX_NAV_PVT_UART1 to every epoch in a desired set (the fusion's input). */
static void gnss_nav_pvt_force(uint32_t *values)
{
	size_t count;
	const gnss_m10_setting_t *settings = gnss_m10_settings(&count);

	for (size_t i = 0; i < count; i++) {
		if (settings[i].key == 0x20910007u) {
			values[i] = 1;
		}
	}
}

/*
 * The fusion task found an IMU (its probe runs in parallel with the baud scan). If the boot
 * configuration already ran, run it again so the module starts sending NAV-PVT; otherwise
 * the boot pass, still to come, includes it.
 */
static void gnss_fusion_imu_found(void)
{
	xSemaphoreTake(s_cfg_mutex, portMAX_DELAY);
	const bool ready = s_cfg_link_ready;
	xSemaphoreGive(s_cfg_mutex);
	if (ready) {
		const gnss_cfg_request_t request = { .type = GNSS_CFG_REQUEST_BOOT };
		xQueueSend(s_cfg_request_queue, &request, pdMS_TO_TICKS(1000));
	}
}
#endif

static void gnss_cfg_task(void *arg)
{
	gnss_cfg_request_t request;
	bool allow_baud_change = true;
	static uint32_t desired[GNSS_M10_MAX_SETTINGS];
	static gnss_m10_report_t report;

	s_cfg_task = xTaskGetCurrentTaskHandle();
	ESP_ERROR_CHECK(esp_task_wdt_add(NULL));
	for (;;) {
		esp_task_wdt_reset();
		if (xQueueReceive(s_cfg_request_queue, &request, pdMS_TO_TICKS(GNSS_WDT_WAIT_MS)) != pdTRUE) {
			continue;
		}

        if (request.type == GNSS_CFG_REQUEST_BACKUP) {
            uint8_t payload[16] = {0}, frame[UBX_FRAME_OVERHEAD + 16];
            payload[8] = 0x06; /* RXM-PMREQ: backup + force; not CFG-OTP */
            payload[12] = 0x08; /* wake on UART RX */
            const size_t n = ubx_frame_encode(frame, sizeof frame, 0x02, 0x41, payload, sizeof payload);
            const esp_err_t result = n && m10_io_write(NULL, frame, n) ? ESP_OK : ESP_FAIL;
            xSemaphoreTake(s_cfg_mutex, portMAX_DELAY);
            s_power_asleep = result == ESP_OK;
            s_power_result = result;
            s_power_busy = s_cfg_busy = false;
            xSemaphoreGive(s_cfg_mutex);
            ESP_LOGI(TAG, "power: M10 backup %s", esp_err_to_name(result));
            continue;
        }
        if (request.type == GNSS_CFG_REQUEST_WAKE) {
            const uint8_t wake[16] = { [0 ... 15] = 0xff };
            const bool ok = m10_io_write(NULL, wake, sizeof wake);
            vTaskDelay(pdMS_TO_TICKS(100));
            xSemaphoreTake(s_cfg_mutex, portMAX_DELAY);
            s_power_asleep = false;
            xSemaphoreGive(s_cfg_mutex);
            if (!ok) {
                xSemaphoreTake(s_cfg_mutex, portMAX_DELAY);
                s_power_result = ESP_FAIL;
                s_power_busy = s_cfg_busy = false;
                xSemaphoreGive(s_cfg_mutex);
                continue;
            }
        }
        xSemaphoreTake(s_cfg_mutex, portMAX_DELAY);
        if (s_power_asleep) {
            /* A late boot request must never wake an intentionally sleeping module. */
            xSemaphoreGive(s_cfg_mutex);
            continue;
        }
        memcpy(desired, s_desired, sizeof(desired));
#if CONFIG_GNSS_FUSION
		/* The fusion needs UBX-NAV-PVT; the stored (tablet) set is left as it is. */
		if (gnss_fusion_active()) {
			gnss_nav_pvt_force(desired);
		}
#endif
		/* Every pass is busy, the boot pass too: HTTP requests meanwhile get 409. */
		s_cfg_busy = true;
		if (request.type != GNSS_CFG_REQUEST_READ) {
			s_module_state = GNSS_MODULE_CONFIGURING;
		}
		xSemaphoreGive(s_cfg_mutex);

		const gnss_m10_request_t m10_request = {
			.desired = desired,
			.allow_baud_change = allow_baud_change,
		};

#if CONFIG_GNSS_M10_CONFIGURE
		if (request.type == GNSS_CFG_REQUEST_READ) {
			gnss_m10_read(&s_m10_io, &report);
		} else {
			gnss_m10_configure(&s_m10_io, &m10_request, &report);
		}
#else
		/* Configuration disabled in menuconfig: only ever read. */
		(void)m10_request;
		gnss_m10_read(&s_m10_io, &report);
#endif

		if (report.baud_change_failed) {
			/* Do not retry a refused baud change on every apply. */
			allow_baud_change = false;
		}
		if (report.result == GNSS_M10_LINK_LOST) {
			gnss_m10_forget_module();
		}

		if (request.type == GNSS_CFG_REQUEST_READ) {
			ESP_LOGI(TAG, "module read: %s; %u keys, %u unsupported",
				 gnss_m10_result_name(report.result), report.keys_total,
				 report.keys_unsupported);
		} else {
			ESP_LOGI(TAG,
				 "module config (%s): %s; %u keys, %u differed, %u written, "
				 "%u unsupported, signals %s, rate %u ms x %u",
				 gnss_cfg_request_name(request.type), gnss_m10_result_name(report.result),
				 report.keys_total, report.keys_differing, report.keys_written,
				 report.keys_unsupported, report.signals_written ? "restarted" : "unchanged",
				 report.rate_meas_ms, report.rate_nav);
		}

		xSemaphoreTake(s_cfg_mutex, portMAX_DELAY);
		/*
		 * "not_responding" means only that the module was silent (or the link
		 * was lost): nothing reached it, so a client may send the same set
		 * again. A module that answered but refused a value (NAK or read-back
		 * mismatch) is "ok"; the refused keys show up as differences.
		 */
		s_module_state = (report.result == GNSS_M10_OK || report.result == GNSS_M10_FAILED)
					 ? GNSS_MODULE_OK
					 : GNSS_MODULE_NOT_RESPONDING;
		if (report.rate_meas_ms > 0 && report.rate_nav > 0) {
			s_rate_hz = 1000u / ((uint32_t)report.rate_meas_ms * report.rate_nav);
		}
        s_last_report = report;
        if (request.type == GNSS_CFG_REQUEST_WAKE) {
            s_power_result = s_module_state == GNSS_MODULE_OK ? ESP_OK : ESP_FAIL;
            s_power_busy = false;
        }
        s_cfg_busy = false;
		xSemaphoreGive(s_cfg_mutex);

		if (request.type == GNSS_CFG_REQUEST_READ || request.type == GNSS_CFG_REQUEST_APPLY) {
			xSemaphoreGive(s_cfg_done);
		}
	}
}

static uint32_t gnss_fix_hz_tenths(void)
{
	/* Snapshots are taken once per second; compare now with 10 s ago. */
	portENTER_CRITICAL(&s_fix_rate_lock);
	const uint32_t newest = s_fix_snapshots[s_fix_snapshot_index];
	const uint32_t oldest = s_fix_snapshots[(s_fix_snapshot_index + 1) %
						(GNSS_FIX_RATE_WINDOW_S + 1)];
	portEXIT_CRITICAL(&s_fix_rate_lock);

	return (newest - oldest) * 10u / GNSS_FIX_RATE_WINDOW_S;
}

/* Call with s_cfg_mutex held. */
static void gnss_snapshot_fill(gnss_settings_snapshot_t *snapshot)
{
	snapshot->module = s_module_state;
	snapshot->rate_hz = s_rate_hz;
	snapshot->fix_hz_tenths = gnss_fix_hz_tenths();
	memcpy(snapshot->state, s_last_report.state, sizeof(snapshot->state));
	memcpy(snapshot->value, s_last_report.value, sizeof(snapshot->value));
	snapshot->filter_index = s_filter_index;
}

/* Call with s_cfg_mutex held. */
static void gnss_status_fill(gnss_config_status_t *status)
{
	const int bds = gnss_bds_index();

	status->beidou = bds >= 0 && s_desired[bds] != 0;
	status->beidou_saved = s_desired_saved;
	status->rate_hz = s_rate_hz;
	status->fix_hz_tenths = gnss_fix_hz_tenths();
	status->module = s_module_state;
}

void gnss_config_status_get(gnss_config_status_t *status)
{
	xSemaphoreTake(s_cfg_mutex, portMAX_DELAY);
	gnss_status_fill(status);
	xSemaphoreGive(s_cfg_mutex);
}

/* Claims the configuration task for one HTTP request; false means 409. */
static bool gnss_cfg_claim(void)
{
	xSemaphoreTake(s_cfg_mutex, portMAX_DELAY);
	const bool claimed = !s_cfg_busy && !s_power_asleep;
	if (claimed) { s_cfg_busy = true; }
	xSemaphoreGive(s_cfg_mutex);
	return claimed;
}

/*
 * Runs one request on the configuration task (which clears the busy flag
 * when done). ESP_ERR_TIMEOUT also covers "no module locked yet".
 */
static esp_err_t gnss_cfg_run(gnss_cfg_request_type_t type, TickType_t timeout)
{
	xSemaphoreTake(s_cfg_mutex, portMAX_DELAY);
	if (!s_cfg_link_ready) {
		s_cfg_busy = false;
		xSemaphoreGive(s_cfg_mutex);
		return ESP_ERR_TIMEOUT;
	}
	xSemaphoreGive(s_cfg_mutex);

	xSemaphoreTake(s_cfg_done, 0);
	const gnss_cfg_request_t request = { .type = type };
	if (xQueueSend(s_cfg_request_queue, &request, timeout) == pdTRUE &&
	    xSemaphoreTake(s_cfg_done, timeout) == pdTRUE) {
		return ESP_OK;
	}
	return ESP_ERR_TIMEOUT;
}

esp_err_t gnss_settings_read(gnss_settings_snapshot_t *snapshot, TickType_t timeout)
{
	if (!gnss_cfg_claim()) {
		return ESP_ERR_INVALID_STATE;
	}

	esp_err_t result = gnss_cfg_run(GNSS_CFG_REQUEST_READ, timeout);

	xSemaphoreTake(s_cfg_mutex, portMAX_DELAY);
	gnss_snapshot_fill(snapshot);
	if (result == ESP_OK && snapshot->module != GNSS_MODULE_OK) {
		result = ESP_FAIL;
	}
	xSemaphoreGive(s_cfg_mutex);
	return result;
}

esp_err_t gnss_settings_apply(const uint32_t *values, const bool *present, bool reset,
			      uint32_t filter_index, bool filter_present,
			      TickType_t timeout, gnss_settings_snapshot_t *snapshot)
{
	size_t count;
	(void)gnss_m10_settings(&count);
	uint32_t merged[GNSS_M10_MAX_SETTINGS];
	uint32_t merged_filter;
	bool module_keys = reset;

	if (!gnss_cfg_claim()) {
		return ESP_ERR_INVALID_STATE;
	}

	xSemaphoreTake(s_cfg_mutex, portMAX_DELAY);
	if (reset) {
		gnss_desired_defaults(merged);
		merged_filter = GNSS_FILTER_INDEX_DEFAULT;
	} else {
		memcpy(merged, s_desired, sizeof(merged));
		for (size_t i = 0; i < count; i++) {
			if (present[i]) {
				merged[i] = values[i];
				module_keys = true;
			}
		}
		merged_filter = filter_present ? filter_index : s_filter_index;
	}
	xSemaphoreGive(s_cfg_mutex);

	/* Save first: the set must survive even if the module never answers. */
	const esp_err_t stored = gnss_desired_store(reset ? NULL : merged, merged_filter);
	if (stored != ESP_OK) {
		ESP_LOGE(TAG, "saving GNSS settings failed: %s", esp_err_to_name(stored));
		xSemaphoreTake(s_cfg_mutex, portMAX_DELAY);
		s_cfg_busy = false;
		gnss_snapshot_fill(snapshot);
		xSemaphoreGive(s_cfg_mutex);
		return stored;
	}

	xSemaphoreTake(s_cfg_mutex, portMAX_DELAY);
	memcpy(s_desired, merged, sizeof(s_desired));
	s_desired_saved = !reset;
	s_filter_index = merged_filter;
	if (!module_keys) {
		/* Only the ESP-side filtering index changed: the module is not touched. */
		s_cfg_busy = false;
		gnss_snapshot_fill(snapshot);
		xSemaphoreGive(s_cfg_mutex);
		ESP_LOGI(TAG, "filtering index set to %lu", (unsigned long)merged_filter);
		return ESP_OK;
	}
	xSemaphoreGive(s_cfg_mutex);

	esp_err_t result = gnss_cfg_run(GNSS_CFG_REQUEST_APPLY, timeout);

	xSemaphoreTake(s_cfg_mutex, portMAX_DELAY);
	gnss_snapshot_fill(snapshot);
	if (result == ESP_OK) {
		/* 200 only if every key read back equals the stored set. */
		for (size_t i = 0; i < count; i++) {
			if ((reset || present[i]) &&
			    (snapshot->state[i] != GNSS_M10_KEY_VALUE || snapshot->value[i] != merged[i])) {
				result = ESP_FAIL;
			}
		}
		if (snapshot->module != GNSS_MODULE_OK) {
			result = ESP_FAIL;
		}
	}
	xSemaphoreGive(s_cfg_mutex);
	return result;
}

esp_err_t gnss_config_beidou_set(gnss_beidou_choice_t choice, TickType_t timeout,
				 gnss_config_status_t *status)
{
	uint32_t values[GNSS_M10_MAX_SETTINGS] = { 0 };
	bool present[GNSS_M10_MAX_SETTINGS] = { false };
	gnss_settings_snapshot_t *snapshot = calloc(1, sizeof(*snapshot));
	const int bds = gnss_bds_index();

	if (snapshot == NULL || bds < 0) {
		free(snapshot);
		return ESP_ERR_NO_MEM;
	}

	/* Legacy route: only CFG-SIGNAL-BDS_ENA changes in the stored set. */
	values[bds] = choice == GNSS_BEIDOU_CHOICE_DEFAULT ? (CONFIG_GNSS_M10_BEIDOU_DEFAULT ? 1 : 0)
							    : (choice == GNSS_BEIDOU_CHOICE_ON ? 1 : 0);
	present[bds] = true;

	const esp_err_t result = gnss_settings_apply(values, present, false, 0, false, timeout, snapshot);
	free(snapshot);

	if (result != ESP_ERR_INVALID_STATE) {
		gnss_config_status_get(status);
	}
	return result;
}

#if CONFIG_GNSS_SELECTION_WINDOW_MS > 0
static void selection_timer_callback(TimerHandle_t timer)
{
	const uint8_t expired = 1;

	/*
	 * FreeRTOS runs callbacks in its timer service task. Keep this non-blocking:
	 * the GNSS filter task performs copies and queue publication later.
	 */
	xQueueOverwrite(s_timer_event_queue, &expired);
}

#endif

static void fix_rate_timer_callback(TimerHandle_t timer)
{
	/* One snapshot of the receiver-fix total per second (timer task). */
	portENTER_CRITICAL(&s_fix_rate_lock);
	const uint32_t next = (s_fix_snapshot_index + 1) % (GNSS_FIX_RATE_WINDOW_S + 1);

	s_fix_snapshots[next] = s_fix_total;
	s_fix_snapshot_index = next;
	portEXIT_CRITICAL(&s_fix_rate_lock);
#if CONFIG_GNSS_TEST_CRASH_S > 0
	static uint32_t seconds;
	if (++seconds >= CONFIG_GNSS_TEST_CRASH_S) {
		ESP_LOGE(TAG, "test crash (CONFIG_GNSS_TEST_CRASH_S)");
		abort();
	}
#endif
}

/* Returns false for a stale candidate (queued before a source switch). */
static bool consider_candidate(gnss_candidate_t *best_candidate,
			       bool *has_best_candidate,
			       const gnss_candidate_t *candidate)
{
	const uint32_t input_epoch = gnss_input_epoch_get();

	/*
	 * Source switches invalidate queued work without mutating a queue-set member
	 * from a second task. Removing queue items here would leave stale queue-set
	 * readiness markers and break future selection.
	 */
	if (candidate->input_epoch != input_epoch) {
		return false;
	}

	if (*has_best_candidate && best_candidate->input_epoch != input_epoch) {
		*has_best_candidate = false;
	}

#if CONFIG_GNSS_FUSION
	/*
	 * With the fusion on, the newest pair is published (rewritten with the filter's output):
	 * an older, lower-HDOP pair would be further behind the filter than it can look back.
	 */
	const bool take = !*has_best_candidate || gnss_fusion_active() ||
			  candidate->hdop_milli < best_candidate->hdop_milli;
#else
	const bool take = !*has_best_candidate || candidate->hdop_milli < best_candidate->hdop_milli;
#endif
	if (take) {
		*best_candidate = *candidate;
		*has_best_candidate = true;
	}
	return true;
}

static void publish_best_candidate(const gnss_candidate_t *best_candidate,
				   bool *has_best_candidate,
				   uint32_t *next_sequence)
{
	const uint32_t input_epoch = gnss_input_epoch_get();

	if (*has_best_candidate && best_candidate->input_epoch != input_epoch) {
		*has_best_candidate = false;
	}

	if (!*has_best_candidate) {
		/*
		 * No stale repeat is sent. Consumers wait until the device produces a
		 * new valid pair, which keeps silence distinguishable from fresh data.
		 */
		return;
	}

#if CONFIG_GNSS_FUSION
	gnss_candidate_t fused = *best_candidate;
	gnss_fusion_rewrite(fused.gga, &fused.gga_len, fused.rmc, &fused.rmc_len,
			    GNSS_NMEA_MAX_SENTENCE_LEN, fused.rx_us);
	best_candidate = &fused;
#endif
	gnss_publication_t publication = {
		.sequence = (*next_sequence)++,
		.len = best_candidate->gga_len + best_candidate->rmc_len,
		.hdop_milli = best_candidate->hdop_milli,
	};
	memcpy(publication.data, best_candidate->gga, best_candidate->gga_len);
	memcpy(publication.data + best_candidate->gga_len,
	       best_candidate->rmc,
	       best_candidate->rmc_len);
#if CONFIG_GNSS_FUSION_CONSOLE_ECHO
	/* bench and car tests over USB: the /stream pair on the console too */
	printf("%.*s", (int)publication.len, (const char *)publication.data);
#endif

	/*
	 * The queue length is intentionally one. If HTTP dispatch is momentarily
	 * late, overwrite an obsolete publication instead of building latency.
	 */
	xQueueOverwrite(s_publication_queue, &publication);
	*has_best_candidate = false;

	ESP_LOGD(TAG, "published GNSS seq=%lu hdop_milli=%d bytes=%u",
		 (unsigned long)publication.sequence,
		 publication.hdop_milli,
		 publication.len);
}

static void gnss_filter_task(void *arg)
{
	gnss_candidate_t best_candidate;
	bool has_best_candidate = false;
	uint32_t next_sequence = 1;
#if CONFIG_GNSS_SELECTION_WINDOW_MS == 0
	/* Pairs considered in the current best-of-N group, and their source. */
	uint32_t group_count = 0;
	uint32_t group_epoch = 0;
#endif

	ESP_ERROR_CHECK(esp_task_wdt_add(NULL));
	while (true) {
		esp_task_wdt_reset();
		QueueSetMemberHandle_t ready = xQueueSelectFromSet(s_filter_queue_set,
								   pdMS_TO_TICKS(GNSS_WDT_WAIT_MS));
		if (ready == NULL) {
			continue;
		}

		if (ready == s_candidate_queue) {
			gnss_candidate_t candidate;

			/*
			 * Receive exactly one item for this queue-set readiness event.
			 * A later select consumes the marker for the next queued item.
			 */
			if (xQueueReceive(s_candidate_queue, &candidate, 0) == pdTRUE) {
#if CONFIG_GNSS_SELECTION_WINDOW_MS == 0
				/*
				 * Best of N: keep the lowest-HDOP pair of every N consecutive
				 * pairs and publish it when the group is complete, so /stream
				 * runs at the navigation rate / N, aligned with the epochs.
				 * A source switch (UART <-> /write) starts a new group.
				 */
				if (consider_candidate(&best_candidate, &has_best_candidate, &candidate)) {
					if (candidate.input_epoch != group_epoch) {
						group_epoch = candidate.input_epoch;
						group_count = 0;
					}
					if (++group_count >= s_filter_index) {
						publish_best_candidate(&best_candidate,
								       &has_best_candidate,
								       &next_sequence);
						group_count = 0;
					}
				}
#else
				consider_candidate(&best_candidate, &has_best_candidate, &candidate);
#endif
			}
		} else if (ready == s_timer_event_queue) {
			uint8_t expired;

			xQueueReceive(s_timer_event_queue, &expired, 0);

			/*
			 * Queue-set events retain send order. Candidates queued before this
			 * marker were already considered; later candidates belong to the
			 * next fixed-rate quality window.
			 */
			publish_best_candidate(&best_candidate,
					       &has_best_candidate,
					       &next_sequence);
		} else if (ready == s_filter_control_queue) {
			gnss_filter_control_t control;

			if (xQueueReceive(s_filter_control_queue, &control, 0) != pdTRUE) {
				continue;
			}

			/*
			 * A short mock file can finish before the periodic timer fires.
			 * Flush its best candidate before parser ownership returns to UART.
			 */
			if (control.type == GNSS_FILTER_FLUSH_OVERRIDE &&
			    control.input_epoch == gnss_input_epoch_get()) {
				publish_best_candidate(&best_candidate,
						       &has_best_candidate,
						       &next_sequence);
#if CONFIG_GNSS_SELECTION_WINDOW_MS == 0
				group_count = 0;
#endif
			}
			xSemaphoreGive(s_override_flush_done);
		}
	}
}

esp_err_t gnss_stack_init(void)
{
	s_candidate_queue = xQueueCreate(GNSS_CANDIDATE_QUEUE_LENGTH,
					 sizeof(gnss_candidate_t));
	s_timer_event_queue = xQueueCreate(GNSS_TIMER_EVENT_QUEUE_LENGTH,
					  sizeof(uint8_t));
	s_filter_control_queue = xQueueCreate(GNSS_FILTER_CONTROL_QUEUE_LENGTH,
					     sizeof(gnss_filter_control_t));
	s_publication_queue = xQueueCreate(GNSS_PUBLICATION_QUEUE_LENGTH,
					  sizeof(gnss_publication_t));
	s_filter_queue_set = xQueueCreateSet(GNSS_CANDIDATE_QUEUE_LENGTH +
					    GNSS_TIMER_EVENT_QUEUE_LENGTH +
					    GNSS_FILTER_CONTROL_QUEUE_LENGTH);
	s_parser_mutex = xSemaphoreCreateMutex();
	s_override_flush_done = xSemaphoreCreateBinary();
	s_uart2_access = xSemaphoreCreateMutex();

	if (s_candidate_queue == NULL ||
	    s_timer_event_queue == NULL ||
	    s_filter_control_queue == NULL ||
	    s_publication_queue == NULL ||
	    s_filter_queue_set == NULL ||
	    s_parser_mutex == NULL ||
	    s_override_flush_done == NULL ||
	    s_uart2_access == NULL) {
		return ESP_ERR_NO_MEM;
	}

	if (xQueueAddToSet(s_candidate_queue, s_filter_queue_set) != pdPASS ||
	    xQueueAddToSet(s_timer_event_queue, s_filter_queue_set) != pdPASS ||
	    xQueueAddToSet(s_filter_control_queue, s_filter_queue_set) != pdPASS) {
		return ESP_FAIL;
	}

#if CONFIG_GNSS_SELECTION_WINDOW_MS > 0
	s_selection_timer = xTimerCreate("gnss_window",
					 pdMS_TO_TICKS(CONFIG_GNSS_SELECTION_WINDOW_MS),
					 pdTRUE,
					 NULL,
					 selection_timer_callback);
	if (s_selection_timer == NULL) {
		return ESP_ERR_NO_MEM;
	}
#endif

	s_ubx_frame_queue = xQueueCreate(GNSS_UBX_FRAME_QUEUE_LENGTH, sizeof(ubx_frame_t));
	s_cfg_request_queue = xQueueCreate(GNSS_CFG_REQUEST_QUEUE_LENGTH,
					   sizeof(gnss_cfg_request_t));
	s_cfg_done = xSemaphoreCreateBinary();
	s_cfg_mutex = xSemaphoreCreateMutex();
	s_fix_rate_timer = xTimerCreate("gnss_fix_rate", pdMS_TO_TICKS(1000), pdTRUE, NULL,
					fix_rate_timer_callback);
	if (s_ubx_frame_queue == NULL || s_cfg_request_queue == NULL || s_cfg_done == NULL ||
	    s_cfg_mutex == NULL || s_fix_rate_timer == NULL) {
		return ESP_ERR_NO_MEM;
	}

	ubx_rx_init(&s_ubx_rx);
	nmea_probe_reset(&s_link_probe);
	gnss_desired_load();

	return ESP_OK;
}

static gnss_loopback_result_t uart_loopback_test(uart_port_t port)
{
	gnss_loopback_result_t result = { .detected = false, .baud_rate = 0 };

	for (size_t i = 0; i < UART2_BAUD_SCAN_RATE_COUNT; i++) {
		const int baud = UART2_BAUD_SCAN_RATES[i].baud_rate;

		uart_set_baudrate(port, (uint32_t)baud);
		uart_flush_input(port);
		uart_write_bytes(port, (const char *)LOOPBACK_PATTERN, (size_t)LOOPBACK_PATTERN_LEN);

		uint8_t echo[sizeof(LOOPBACK_PATTERN)];
		int received = 0;
		const TickType_t deadline = xTaskGetTickCount() + pdMS_TO_TICKS(LOOPBACK_ECHO_TIMEOUT_MS);

		while (received < LOOPBACK_PATTERN_LEN && xTaskGetTickCount() < deadline) {
			const int n = uart_read_bytes(port,
						      echo + received,
						      (uint32_t)(LOOPBACK_PATTERN_LEN - received),
						      pdMS_TO_TICKS(10));
			if (n > 0) {
				received += n;
			}
		}

		if (received == LOOPBACK_PATTERN_LEN &&
		    memcmp(echo, LOOPBACK_PATTERN, (size_t)LOOPBACK_PATTERN_LEN) == 0) {
			result.detected = true;
			result.baud_rate = baud;
			break;
		}
	}

	return result;
}

static void uart1_probe_task(void *arg)
{
	const uart_config_t uart_config = {
		.baud_rate  = UART2_BAUD_SCAN_RATES[0].baud_rate,
		.data_bits  = UART_DATA_8_BITS,
		.parity     = UART_PARITY_DISABLE,
		.stop_bits  = UART_STOP_BITS_1,
		.flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
		.source_clk = UART_SCLK_DEFAULT,
	};

	if (uart_driver_install(UART1_PORT, UART_DRIVER_RX_BUFFER_SIZE,
				0, 0, NULL, 0) != ESP_OK) {
		ESP_LOGW(TAG, "UART1: driver install failed, skipping probe");
		vTaskDelete(NULL);
		return;
	}
	uart_param_config(UART1_PORT, &uart_config);
	uart_set_pin(UART1_PORT, UART1_TX_PIN, UART1_RX_PIN,
		     UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
	uart_flush_input(UART1_PORT);

	nmea_probe_state_t probe;
	nmea_probe_reset(&probe);

	size_t scan_index = 0;
	TickType_t baud_started = xTaskGetTickCount();
	uint8_t buf[UART_READ_CHUNK_SIZE];

	ESP_LOGI(TAG, "UART1: probing at %d baud",
		 UART2_BAUD_SCAN_RATES[0].baud_rate);

	for (;;) {
		const int n = uart_read_bytes(UART1_PORT, buf, sizeof(buf),
					      pdMS_TO_TICKS(UART_READ_WAIT_MS));
		if (n > 0 && nmea_probe_feed(&probe, buf, n)) {
			ESP_LOGI(TAG, "UART1 locked at %d baud",
				 UART2_BAUD_SCAN_RATES[scan_index].baud_rate);
			break;
		}

		const uint32_t dwell = UART2_BAUD_SCAN_RATES[scan_index].dwell_ms;
		if ((xTaskGetTickCount() - baud_started) < pdMS_TO_TICKS(dwell)) {
			continue;
		}

		const size_t old_index = scan_index;
		scan_index = (scan_index + 1) % UART2_BAUD_SCAN_RATE_COUNT;
		baud_started = xTaskGetTickCount();
		nmea_probe_reset(&probe);
		uart_set_baudrate(UART1_PORT,
				  (uint32_t)UART2_BAUD_SCAN_RATES[scan_index].baud_rate);
		uart_flush_input(UART1_PORT);
		ESP_LOGI(TAG, "UART1: probing at %d baud",
			 UART2_BAUD_SCAN_RATES[scan_index].baud_rate);

		if (old_index != UART2_BAUD_SCAN_RATE_COUNT - 1) {
			continue;
		}

		/* Full scan cycle with no valid NMEA — run loopback test. */
		const gnss_loopback_result_t lb = uart_loopback_test(UART1_PORT);
		if (lb.detected) {
			ESP_LOGI(TAG, "UART1 loopback: yes baud=%d", lb.baud_rate);
		} else {
			ESP_LOGI(TAG, "UART1 loopback: no");
		}
		break;
	}

	uart_driver_delete(UART1_PORT);
	vTaskDelete(NULL);
}

uint32_t gnss_link_sentences(void)
{
	return s_link_nmea_count;
}

esp_err_t gnss_start_fusion(void)
{
#if CONFIG_GNSS_FUSION
	/* Probes the IMU in the background; nothing changes for /stream until one answers. */
	return gnss_fusion_start(gnss_fusion_imu_found);
#else
	return ESP_OK;
#endif
}

esp_err_t gnss_stack_start_tasks(void)
{
	if (s_tasks_started) {
		return ESP_OK;
	}
	s_tasks_started = true;
	reset_ctl_running(RP_PART_GNSS, true);
	ESP_ERROR_CHECK(gnss_start_fusion());
	BaseType_t created = xTaskCreatePinnedToCore(gnss_filter_task,
						    "gnss_filter",
						    GNSS_FILTER_TASK_STACK_SIZE,
						    NULL,
						    GNSS_FILTER_TASK_PRIORITY,
						    NULL,
						    tskNO_AFFINITY);
	if (created != pdPASS) {
		return ESP_ERR_NO_MEM;
	}

#if CONFIG_GNSS_SELECTION_WINDOW_MS > 0
	/*
	 * Start timed quality windows before UART detection. A /write mock stream
	 * must work even when there is no physical device connected.
	 */
	if (xTimerStart(s_selection_timer, 0) != pdPASS) {
		return ESP_FAIL;
	}
#endif

	if (xTimerStart(s_fix_rate_timer, 0) != pdPASS) {
		return ESP_FAIL;
	}

	created = xTaskCreatePinnedToCore(gnss_cfg_task,
					  "gnss_cfg",
					  GNSS_CFG_TASK_STACK_SIZE,
					  NULL,
					  GNSS_CFG_TASK_PRIORITY,
					  NULL,
					  tskNO_AFFINITY);
	if (created != pdPASS) {
		return ESP_ERR_NO_MEM;
	}

	created = xTaskCreatePinnedToCore(gnss_init_task,
					 "gnss_init",
					 GNSS_INIT_TASK_STACK_SIZE,
					 NULL,
					 GNSS_INIT_TASK_PRIORITY,
					 NULL,
					 tskNO_AFFINITY);
	if (created != pdPASS) {
		return ESP_ERR_NO_MEM;
	}

	/* Probe UART1 in parallel — logs "UART1 locked/loopback/no" to UART0. */
	created = xTaskCreatePinnedToCore(uart1_probe_task,
					  "uart1_probe",
					  UART1_PROBE_TASK_STACK,
					  NULL,
					  UART1_PROBE_TASK_PRIO,
					  NULL,
					  tskNO_AFFINITY);
	if (created != pdPASS) {
		return ESP_ERR_NO_MEM;
	}

	/*
	 * gnss_init_task() launches gnss_uart_task() only after baud detection
	 * succeeds. The independent timer already serves /write mock input.
	 */
	return ESP_OK;
}

bool gnss_publication_receive(gnss_publication_t *publication, TickType_t ticks_to_wait)
{
	return xQueueReceive(s_publication_queue, publication, ticks_to_wait) == pdTRUE;
}

esp_err_t gnss_input_override_begin(void)
{
	if (!s_tasks_started) {
		return ESP_ERR_INVALID_STATE; /* safe mode: no filter task to flush the upload */
	}
	xSemaphoreTake(s_parser_mutex, portMAX_DELAY);

	if (s_input_override_active) {
		xSemaphoreGive(s_parser_mutex);
		return ESP_ERR_INVALID_STATE;
	}

	/*
	 * Reset partial sentence state at each source boundary. Joining half a UART
	 * sentence with half an uploaded sentence could otherwise create misleading
	 * but occasionally checksum-valid input.
	 */
	s_input_override_active = true;
	s_input_override_closing = false;
	gnss_input_epoch_advance();
	memset(&s_parser_state, 0, sizeof(s_parser_state));
	xSemaphoreGive(s_parser_mutex);

	ESP_LOGI(TAG, "HTTP GNSS input override started");
	return ESP_OK;
}

esp_err_t gnss_input_override_feed(const uint8_t *data, size_t len)
{
	if (data == NULL && len > 0) {
		return ESP_ERR_INVALID_ARG;
	}

	xSemaphoreTake(s_parser_mutex, portMAX_DELAY);

	if (!s_input_override_active || s_input_override_closing) {
		xSemaphoreGive(s_parser_mutex);
		return ESP_ERR_INVALID_STATE;
	}

	nmea_parser_feed(&s_parser_state, data, (int)len);

	xSemaphoreGive(s_parser_mutex);
	return ESP_OK;
}

void gnss_input_override_end(void)
{
	bool should_flush = false;
	gnss_filter_control_t control;

	xSemaphoreTake(s_parser_mutex, portMAX_DELAY);

	if (s_input_override_active && !s_input_override_closing) {
		/*
		 * Keep UART ignored until the filter confirms that all uploaded
		 * candidates ahead of this control marker have been considered.
		 */
		s_input_override_closing = true;
		control.type = GNSS_FILTER_FLUSH_OVERRIDE;
		control.input_epoch = s_input_epoch;
		should_flush = true;
	}

	xSemaphoreGive(s_parser_mutex);

	if (!should_flush) {
		return;
	}

	/* Discard any impossible stale acknowledgement before issuing this flush. */
	xSemaphoreTake(s_override_flush_done, 0);
	xQueueSend(s_filter_control_queue, &control, portMAX_DELAY);
	xSemaphoreTake(s_override_flush_done, portMAX_DELAY);

	xSemaphoreTake(s_parser_mutex, portMAX_DELAY);
	s_input_override_active = false;
	s_input_override_closing = false;
	gnss_input_epoch_advance();
	memset(&s_parser_state, 0, sizeof(s_parser_state));
	xSemaphoreGive(s_parser_mutex);

	ESP_LOGI(TAG, "HTTP GNSS input override ended");
}

gnss_loopback_result_t gnss_uart_loopback_test(TickType_t timeout_ticks)
{
	gnss_loopback_result_t result = { .detected = false, .baud_rate = 0 };

	if (xSemaphoreTake(s_uart2_access, timeout_ticks) != pdTRUE) {
		ESP_LOGW(TAG, "loopback test: could not acquire UART2 access mutex");
		return result;
	}

	result = uart_loopback_test(UART2_PORT);
	if (result.detected) {
		ESP_LOGI(TAG, "UART2 loopback confirmed at %d baud", result.baud_rate);
	}

	/*
	 * Restore a clean scan state. If the baud was already locked by the init
	 * task (real device), put the hardware back to the locked baud rate so
	 * gnss_uart_task keeps working. If not locked, restart the scan from the
	 * lowest rate so gnss_init_task can continue normally.
	 */
	if (s_baud_scan_state.locked) {
		/* The configuration task may have moved the link off the scan rate. */
		uart_set_baudrate(UART2_PORT, s_uart2_baud);
	} else {
		uart2_baud_set(0);
	}

	xSemaphoreGive(s_uart2_access);
	return result;
}

void gnss_power_status(gnss_power_status_t *st)
{
    xSemaphoreTake(s_cfg_mutex, portMAX_DELAY);
    *st = (gnss_power_status_t){ .busy = s_power_busy, .asleep = s_power_asleep,
        .ready = s_cfg_link_ready && !s_cfg_busy && s_module_state == GNSS_MODULE_OK,
        .result = s_power_result, .sentences = s_link_nmea_count };
    xSemaphoreGive(s_cfg_mutex);
}

esp_err_t gnss_power_request(bool asleep)
{
    xSemaphoreTake(s_cfg_mutex, portMAX_DELAY);
    if (!s_cfg_link_ready || s_cfg_busy || uxQueueMessagesWaiting(s_cfg_request_queue)) {
        xSemaphoreGive(s_cfg_mutex);
        return ESP_ERR_INVALID_STATE;
    }
    s_power_busy = s_cfg_busy = true;
    s_power_result = ESP_ERR_NOT_FINISHED;
    const gnss_cfg_request_t q = { .type = asleep ? GNSS_CFG_REQUEST_BACKUP : GNSS_CFG_REQUEST_WAKE };
    if (xQueueSend(s_cfg_request_queue, &q, 0) != pdTRUE) {
        s_power_busy = s_cfg_busy = false;
        xSemaphoreGive(s_cfg_mutex);
        return ESP_ERR_TIMEOUT;
    }
    xSemaphoreGive(s_cfg_mutex);
    return ESP_OK;
}
