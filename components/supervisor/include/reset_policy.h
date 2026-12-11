#pragma once
/*
 * Reset policy: what stays off after a crash loop, and when the antenna may restart the ESP for a
 * silent part. Plain C, no ESP-IDF: host-tested in tools/test/reset_policy_host_test.c.
 *
 * The promise behind every rule: the antenna never locks itself out of OTA.
 * - A crash loop (RP_CRASH_LIMIT boots in a row that end in a panic or watchdog before
 *   RP_STABLE_S of uptime) switches a part off at the next boot: the fusion first when it was
 *   running, then every part. The AP, HTTP, OTA and /log never depend on them, so a firmware bug
 *   in a part leaves time for an OTA.
 * - The ESP restarts for a silent part only after RP_STABLE_S of uptime, and at most
 *   RP_RESTART_LIMIT times in a row for that part. Past that the policy gives up on restarts:
 *   only the part itself is retried.
 * - A part that was switched off gets another try every RP_STABLE_S. A part that then works for
 *   RP_STABLE_S is back to normal (rp_part_ok).
 * The caller keeps the record per firmware image (a new image starts from zero), in RTC memory
 * (rp_rtc_t below): it survives crashes, watchdog resets, restarts and deep sleep, and a power-on
 * starts from zero. Nothing of it is in flash.
 */
#include <stdbool.h>
#include <stdint.h>

#if __has_include("sdkconfig.h")
#include "sdkconfig.h"
#endif

/* A boot this old is stable; also the retry period. 600 s in product builds (Kconfig
 * SUPERVISOR_STABLE_S, lower only in bench test builds); the host test uses 600. */
#ifdef CONFIG_SUPERVISOR_STABLE_S
#define RP_STABLE_S ((unsigned)CONFIG_SUPERVISOR_STABLE_S)
#else
#define RP_STABLE_S 600u
#endif
#define RP_CRASH_LIMIT 2u   /* crash boots in a row (each before RP_STABLE_S) that switch a part off */
#define RP_RESTART_LIMIT 2u /* ESP restarts in a row for one silent part */

/* Parts the antenna can run without (bit mask). */
#define RP_PART_IMU 0x01u  /* the IMU and the fusion task */
#define RP_PART_GNSS 0x02u /* the M10 and the GNSS tasks (the fusion needs them too) */
#define RP_PARTS 2u        /* number of part bits */

typedef enum {
	RP_BOOT_POWER_ON = 0, /* power-on, reset pin, unknown */
	RP_BOOT_RESTART,      /* esp_restart(): an OTA, the reset controller, a test */
	RP_BOOT_CRASH,        /* panic, interrupt / task / other watchdog, CPU lockup */
	RP_BOOT_DEEP_SLEEP,   /* woke from deep sleep */
	RP_BOOT_BROWNOUT,     /* supply dip (engine start), power glitch */
} rp_boot_t;

typedef struct {
	uint8_t crash_boots;        /* crash boots in a row, each before RP_STABLE_S */
	uint8_t off;                /* RP_PART_*: not started at boot (crash loop) */
	uint8_t given_up;           /* RP_PART_*: no more ESP restarts for it, only the part is retried */
	uint8_t restarts[RP_PARTS]; /* ESP restarts in a row asked for each part (index = bit number) */
} rp_record_t;

typedef enum {
	RP_RESTART_NOW,     /* restart the ESP now (the record counts it: store it first) */
	RP_RESTART_LATER,   /* not before RP_STABLE_S of uptime: ask again then */
	RP_RESTART_GIVE_UP, /* limit reached: keep running without the part, retry the part only */
} rp_restart_t;

/*
 * At boot, once. last_stable: the previous boot reached RP_STABLE_S. running: RP_PART_* whose task
 * was running when the previous boot ended. parts: RP_PART_* this build has. Returns true when the
 * record changed (store it).
 */
bool rp_boot(rp_record_t *r, rp_boot_t boot, bool last_stable, uint8_t running, uint8_t parts);

/*
 * Uptime reached RP_STABLE_S: the crash count goes back to 0. Returns the parts that are off, to
 * be tried again now. *changed tells whether the record changed (store it).
 */
uint8_t rp_stable(rp_record_t *r, bool *changed);

/* The silent part asks for an ESP restart. Returns what to do; see rp_restart_t. */
rp_restart_t rp_restart(rp_record_t *r, uint8_t part, uint32_t uptime_s);

/*
 * The part worked for RP_STABLE_S (delivered data, or ran without a crash after a retry): it is
 * on again at boot, ESP restarts are allowed again and its restart count is 0. Returns true when
 * the record changed (store it).
 */
bool rp_part_ok(rp_record_t *r, uint8_t part);

/* --- the record in RTC memory --- */

#define RP_ELF_LEN 17             /* ELF SHA-256 prefix: 16 hex digits and the NUL */
#define RP_RTC_MAGIC 0x52535432u  /* "RST2" */

/*
 * What reset_ctl keeps in RTC memory (RTC_NOINIT_ATTR): the record, what runs now and whether this
 * boot is stable. Valid only when sealed (rtc_seal.h) and written by the same image (elf); a
 * power-on, another image or a bad CRC read as "nothing kept". 32 bytes, no padding.
 */
typedef struct {
	uint32_t magic;
	char elf[RP_ELF_LEN]; /* the image that wrote it */
	uint8_t running;      /* RP_PART_* whose task runs now */
	uint8_t stable;       /* 1 = this boot reached RP_STABLE_S */
	rp_record_t rec;
	uint32_t crc;
} rp_rtc_t;

/*
 * At boot, once, before any part starts: takes what the previous boot left in *rtc when it is valid
 * for this image, applies rp_boot to it, and leaves *rtc sealed for this boot (nothing running, not
 * stable). Fills *rec (zero when nothing was kept), *last_stable and *running (what the previous
 * boot left). Returns true when the previous boot's record was kept.
 */
bool rp_rtc_boot(rp_rtc_t *rtc, const char *elf, rp_boot_t boot, uint8_t parts, rp_record_t *rec,
		 bool *last_stable, uint8_t *running);

/* After a change of the record (rp_stable, rp_restart, rp_part_ok): stores it and seals. */
void rp_rtc_put(rp_rtc_t *rtc, const rp_record_t *rec);

/* The part's task started (true) or stopped (false); seals. */
void rp_rtc_running(rp_rtc_t *rtc, uint8_t part, bool running);

/* This boot reached RP_STABLE_S; seals. */
void rp_rtc_stable(rp_rtc_t *rtc);

/* "imu", "gnss", "imu+gnss" or "none", for logs. */
const char *rp_parts_name(uint8_t parts);

/* "power-on", "restart", "crash", "deep-sleep", "brownout", for logs. */
const char *rp_boot_name(rp_boot_t boot);
