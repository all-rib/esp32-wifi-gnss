#pragma once
/*
 * Black box, the part without ESP-IDF (host-tested, tools/test/blackbox_host_test.c): the event
 * log kept in RTC memory, its clock, the boot token, and the events seen from one second to the
 * next. The ESP side is blackbox.c; the codes are bb_events.h.
 *
 * The log is what the contract calls `bb.events`: a ring of BB_RING events of 3 bytes (seconds
 * since power-on mod 65536, little-endian, and the code), each with a sequence number counted from
 * 1 since power-on. RTC memory survives a panic, a watchdog reset, a brownout reset, a software
 * restart and deep sleep; a power-on loses it, and with it the events the tablet did not keep.
 * Nothing is in flash.
 */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define BB_RING 64                /* events kept until the tablet acknowledges them */
#define BB_EVENT_BYTES 3
#define BB_LOG_MAGIC 0x42424c31u  /* "BBL1": change it with the layout */
#define BB_PAYLOAD_VERSION 1
#define BB_PAYLOAD_MAX (1 + 4 + BB_RING * BB_EVENT_BYTES) /* 197 B: version, first sequence number, events */

/*
 * In RTC memory, sealed (rtc_seal.h). 232 bytes, no padding.
 *
 * Clock: `now` is microseconds since power-on. Within a boot it is esp_timer plus an offset; across
 * a reset or deep sleep the RTC timer measures the gap from the last (at_us, at_rtc_us) pair. The
 * RTC timer keeps counting through every reset but a power-on; if it ever goes back (it should not),
 * the gap counts as 0, so `now` never goes back.
 */
typedef struct {
	uint32_t magic;
	uint32_t boot;      /* the boot token: random at power-on, the same until the next power-on */
	uint64_t at_us;     /* `now` at the last clock update */
	uint64_t at_rtc_us; /* the RTC timer at that moment */
	uint32_t first;     /* sequence number of the oldest event kept (== next when empty) */
	uint32_t next;      /* sequence number of the next event; the first event of a power cycle is 1 */
	uint32_t dropped;   /* events pushed out of a full ring before the tablet kept them (keep_dropped) */
	uint8_t ev[BB_RING][BB_EVENT_BYTES]; /* slot seq % BB_RING: time LE16, code */
	uint32_t crc;
} bb_log_t;

/*
 * At boot. After any reset but a power-on a valid log is kept (true): same token, its clock goes on
 * by the RTC timer's gap since the last update. Otherwise (power-on, damaged or another layout) a
 * new empty log with token() (0 becomes 1), clock rtc_us (false). *now_us: `now` at this boot.
 */
bool bb_log_open(bb_log_t *g, uint8_t reset_reason, uint64_t rtc_us, uint32_t (*token)(void), uint64_t *now_us);

/* True when *g holds a valid sealed log. */
bool bb_log_valid(const bb_log_t *g);

/* Remembers the clock pair (now_us, rtc_us) and seals. Call at least once a second. */
void bb_log_clock(bb_log_t *g, uint64_t now_us, uint64_t rtc_us);

/*
 * Adds an event at now_us and remembers the clock pair (as bb_log_clock). A full ring drops its
 * oldest event and counts it in `dropped`. Seals.
 */
void bb_log_push(bb_log_t *g, uint64_t now_us, uint64_t rtc_us, uint8_t code);

/* The tablet kept every event up to seq: drops them. False (nothing changes) for a seq not kept. */
bool bb_log_ack(bb_log_t *g, uint32_t seq);

/* Events not acknowledged yet. */
uint32_t bb_log_count(const bb_log_t *g);

/* The event with sequence number seq, if still kept. */
bool bb_log_get(const bb_log_t *g, uint32_t seq, uint16_t *t, uint8_t *code);

/*
 * The `bb.events` payload of every event kept: version, first sequence number (LE32), events.
 * Returns its length, 0 when there is no event (or cap is too small); *rev = the newest event's
 * sequence number.
 */
size_t bb_log_payload(const bb_log_t *g, uint8_t *out, size_t cap, uint32_t *rev);

/* The boot event for an esp_reset_reason_t; abort: the panic came from abort() or assert(). */
uint8_t bb_boot_event(uint8_t reset_reason, bool abort);

/* --- events from one second to the next --- */

#define BB_AGE_NONE 0xFFFF    /* nothing received yet this boot, or the part is not built */
#define BB_TEMP_NONE INT16_MIN
#define BB_GNSS_SILENT_S 5    /* the module sends 10 Hz */
#define BB_IMU_SILENT_S 2
#define BB_HEAP_LOW_KB 16
#define BB_HEAP_BACK_KB 24
#define BB_TEMP_HIGH_C10 700  /* IMU die temperature, 0.1 °C */
#define BB_TEMP_NORMAL_C10 650

typedef struct {
	uint16_t gnss_age_s; /* since the last NMEA sentence; BB_AGE_NONE = none yet */
	uint16_t imu_age_s;  /* since the last IMU sample; BB_AGE_NONE = none yet */
	bool gnss_off;       /* off on purpose (safe mode, asleep): no verdict */
	bool imu_off;
	int16_t temp_c10;    /* BB_TEMP_NONE = not known */
	uint16_t heap_kb;
} bb_tick_t;

typedef struct {
	bool gnss_silent, imu_silent, heap_low, temp_high;
} bb_detect_t;

/* Event codes from the previous state to this second, at most max (4 is always enough). */
int bb_detect(bb_detect_t *d, const bb_tick_t *in, uint8_t *codes, int max);

/* esp_reset_reason_t names, for /blackbox and the boot log. */
const char *bb_reason_name(uint8_t reason);  /* "PANIC", "BROWNOUT", ... */
const char *bb_reason_text(uint8_t reason);  /* a short plain-language meaning */
