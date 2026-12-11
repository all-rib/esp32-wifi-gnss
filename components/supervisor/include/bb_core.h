#pragma once
/*
 * Black box, the part without ESP-IDF (host-tested, tools/test/blackbox_host_test.c): the record
 * layout, the events seen from one snapshot to the next, and the text and JSON that the boot log
 * and GET /blackbox show. The ESP side is blackbox.c.
 */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define BB_SNAPS 64       /* one a second: the last minute of a boot, kept in RTC memory */
#define BB_EVENTS 24      /* events of a boot, kept in RTC memory */
#define BB_REC_EVENTS 10  /* the last events, kept in a record */
#define BB_BT 8           /* backtrace depth kept from a crash */
#define BB_ELF_LEN 17     /* ELF SHA-256 prefix: 16 hex characters and the NUL */

#define BB_TEMP_NONE INT16_MIN /* no IMU, or no reading yet */
#define BB_AGE_NONE 0xFFFF     /* nothing received yet this boot */

/* Snapshot flags. */
#define BB_F_GNSS_OFF 0x01  /* the reset controller keeps the GNSS off (safe mode) */
#define BB_F_IMU_OFF 0x02   /* the reset controller keeps the fusion off (safe mode) */
#define BB_F_NO_WIFI 0x04   /* the AP's station list could not be read */

/* The antenna's state at one second. 24 bytes. */
typedef struct {
	uint32_t uptime_s;
	uint32_t utc;          /* GNSS UTC, Unix seconds; 0 = not known */
	int16_t temp_c10;      /* IMU die temperature, 0.1 °C; BB_TEMP_NONE = not known */
	uint16_t heap_kb;      /* free heap */
	uint16_t heap_min_kb;  /* lowest free heap since boot */
	uint16_t gnss_age_s;   /* since the last NMEA sentence from the module; BB_AGE_NONE = none yet */
	uint16_t imu_age_s;    /* since the last IMU sample; BB_AGE_NONE = none yet */
	uint8_t stations;      /* Wi-Fi stations on the AP */
	int8_t rssi;           /* the strongest station, dBm; 0 = none */
	uint8_t clients;       /* /stream clients */
	uint8_t cpu_mhz;
	uint8_t flags;         /* BB_F_* */
	uint8_t reserved;
} bb_snap_t;

enum {
	BB_EV_NONE,
	BB_EV_GNSS_SILENT, /* b = seconds without a sentence */
	BB_EV_GNSS_BACK,
	BB_EV_IMU_SILENT,  /* b = seconds without a sample */
	BB_EV_IMU_BACK,
	BB_EV_TEMP_UP,     /* a = threshold crossed, °C; b = temperature, 0.1 °C */
	BB_EV_TEMP_DOWN,   /* a = threshold left, °C; b = temperature, 0.1 °C */
	BB_EV_HEAP_LOW,    /* b = free heap, KB */
	BB_EV_HEAP_OK,     /* b = free heap, KB */
	BB_EV_STA_JOIN,    /* a = AID */
	BB_EV_STA_LEAVE,   /* a = AID, b = Wi-Fi reason code */
	BB_EV_COUNT
};

/* 8 bytes. */
typedef struct {
	uint32_t uptime_s;
	uint8_t code; /* BB_EV_* */
	uint8_t a;
	int16_t b;
} bb_event_t;

/* Exceptions, as ESP-IDF's panic_exception_t (checked in blackbox.c). */
enum { BB_EXC_DEBUG, BB_EXC_IWDT, BB_EXC_TWDT, BB_EXC_ABORT, BB_EXC_FAULT };

/* What the panic handler and the task watchdog saw, written in RTC memory as they run. */
typedef struct {
	uint32_t pc;             /* where it crashed */
	uint32_t exccause;       /* Xtensa EXCCAUSE */
	uint32_t excvaddr;       /* the address a load or store faulted on */
	uint32_t bt[BB_BT];      /* backtrace PCs, innermost first; 0 ends it */
	uint32_t wdt_uptime_s;   /* the task watchdog fired at this uptime; 0 = it did not */
	uint8_t exception;       /* BB_EXC_* */
	uint8_t core;
	uint8_t valid;           /* 1 = the panic handler ran */
	uint8_t reserved;
	char reason[32];         /* the panic handler's reason, e.g. "LoadProhibited" */
	char detail[64];         /* the abort() or assert() message */
	char task[16];           /* the task running on the crashing core */
	char wdt[64];            /* the tasks that did not feed the task watchdog */
} bb_crash_t;

/* Where a record's data came from. */
enum {
	BB_SRC_NONE,       /* nothing known about the boot that ended */
	BB_SRC_RTC,        /* RTC memory: the last second before the end (crash, watchdog, brownout, restart) */
	BB_SRC_CHECKPOINT, /* RTC memory was lost (power cut): the last minute checkpoint in flash */
};

/* How one boot ended, written once at the next boot. */
typedef struct {
	uint32_t seq;          /* record number, counts up */
	uint32_t boot;         /* the boot that ended, by boot count */
	uint8_t reason;        /* esp_reset_reason_t of the next boot, i.e. how this one ended */
	uint8_t source;        /* BB_SRC_* */
	uint8_t n_events;
	uint8_t reserved;
	char elf[BB_ELF_LEN + 3]; /* the image that ran: its crash PCs belong to this ELF */
	bb_snap_t last;        /* the last snapshot */
	int16_t temp_max_c10;  /* hottest reading of that boot; BB_TEMP_NONE = none */
	uint16_t reserved2;
	bb_crash_t crash;      /* only when crash.valid or crash.wdt_uptime_s */
	bb_event_t ev[BB_REC_EVENTS]; /* the last events, oldest first */
} bb_record_t;

/* --- events between two snapshots --- */

#define BB_GNSS_SILENT_S 5  /* the module sends 10 Hz */
#define BB_IMU_SILENT_S 2
#define BB_HEAP_LOW_KB 16
#define BB_HEAP_OK_KB 24
#define BB_TEMP_HYST_C10 30 /* a threshold is left 3 °C below it */
#define BB_TEMP_LEVELS 4    /* 50, 60, 70, 80 °C */

typedef struct {
	bool gnss_silent;
	bool imu_silent;
	bool heap_low;
	uint8_t temp_level; /* thresholds now above */
} bb_detect_t;

/* Threshold n (0-based) in 0.1 °C. */
int16_t bb_temp_threshold(int n);

/* Events from the previous state to snapshot s, at most max (8 is always enough). Returns how many. */
int bb_detect(bb_detect_t *d, const bb_snap_t *s, bb_event_t *out, int max);

/* --- names and text --- */

const char *bb_reason_name(uint8_t reason);  /* "PANIC", "BROWNOUT", ... */
const char *bb_reason_text(uint8_t reason);  /* a short plain-language meaning */
const char *bb_event_name(uint8_t code);
const char *bb_exception_name(uint8_t exception);
const char *bb_source_name(uint8_t source);

/*
 * One line for the boot log: how the boot ended and the state just before. Always NUL-terminated,
 * cut short if cap is too small. Returns the length written.
 */
size_t bb_summary(char *buf, size_t cap, const bb_record_t *r);

/* One event as text ("1234 s TEMP_UP 70 C (70.4)"). Same buffer rules as bb_summary. */
size_t bb_event_text(char *buf, size_t cap, const bb_event_t *e);

/* JSON objects (no trailing newline). Same buffer rules as bb_summary. */
size_t bb_json_snap(char *buf, size_t cap, const bb_snap_t *s);
size_t bb_json_record(char *buf, size_t cap, const bb_record_t *r);
