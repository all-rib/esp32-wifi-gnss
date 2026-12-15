/* Black box, the part without ESP-IDF: see bb_core.h. */
#include "bb_core.h"

#include <string.h>

#include "bb_events.h"
#include "rtc_seal.h"

RTC_SEAL_LAYOUT(bb_log_t);
_Static_assert(sizeof(bb_log_t) == 232, "no padding in the RTC log");
_Static_assert(BB_PAYLOAD_MAX == 197, "bb.events payload limit of the contract");

/* esp_reset_reason_t values (checked against ESP-IDF in blackbox.c). */
enum {
	R_UNKNOWN, R_POWERON, R_EXT, R_SW, R_PANIC, R_INT_WDT, R_TASK_WDT, R_WDT, R_DEEPSLEEP, R_BROWNOUT,
	R_SDIO, R_USB, R_JTAG, R_EFUSE, R_PWR_GLITCH, R_CPU_LOCKUP,
};

static void seal(bb_log_t *g)
{
	rtc_seal(g, sizeof *g, BB_LOG_MAGIC);
}

bool bb_log_valid(const bb_log_t *g)
{
	return rtc_sealed(g, sizeof *g, BB_LOG_MAGIC) && g->first >= 1 && g->first <= g->next &&
	       g->next - g->first <= BB_RING && g->boot != 0;
}

bool bb_log_open(bb_log_t *g, uint8_t reset_reason, uint64_t rtc_us, uint32_t (*token)(void), uint64_t *now_us)
{
	const bool kept = reset_reason != R_POWERON && bb_log_valid(g);
	if (kept) {
		g->at_us += rtc_us >= g->at_rtc_us ? rtc_us - g->at_rtc_us : 0; /* the gap: reset or deep sleep */
	} else {
		const uint32_t t = token();
		memset(g, 0, sizeof *g);
		g->boot = t ? t : 1;
		g->first = g->next = 1;
		g->at_us = rtc_us; /* the RTC timer starts at power-on: the time the boot took so far */
	}
	g->at_rtc_us = rtc_us;
	seal(g);
	*now_us = g->at_us;
	return kept;
}

static void set_clock(bb_log_t *g, uint64_t now_us, uint64_t rtc_us)
{
	if (now_us < g->at_us) {
		now_us = g->at_us; /* never back */
	}
	g->at_us = now_us;
	g->at_rtc_us = rtc_us;
}

void bb_log_clock(bb_log_t *g, uint64_t now_us, uint64_t rtc_us)
{
	set_clock(g, now_us, rtc_us);
	seal(g);
}

static uint16_t ev_time(uint64_t now_us)
{
	return (uint16_t)(now_us / 1000000u); /* seconds since power-on, mod 65536 */
}

void bb_log_push(bb_log_t *g, uint64_t now_us, uint64_t rtc_us, uint8_t code)
{
	if (g->next - g->first >= BB_RING) {
		g->first++;
		g->dropped++;
	}
	uint8_t *e = g->ev[g->next % BB_RING];
	const uint16_t t = ev_time(now_us);
	e[0] = (uint8_t)t;
	e[1] = (uint8_t)(t >> 8);
	e[2] = code;
	g->next++;
	set_clock(g, now_us, rtc_us);
	seal(g);
}

bool bb_log_ack(bb_log_t *g, uint32_t seq)
{
	if (seq < g->first || seq >= g->next) {
		return false; /* older (already dropped) or not given out yet: ignored */
	}
	g->first = seq + 1;
	seal(g);
	return true;
}

uint32_t bb_log_count(const bb_log_t *g)
{
	return g->next - g->first;
}

bool bb_log_get(const bb_log_t *g, uint32_t seq, uint16_t *t, uint8_t *code)
{
	if (seq < g->first || seq >= g->next) {
		return false;
	}
	const uint8_t *e = g->ev[seq % BB_RING];
	*t = (uint16_t)(e[0] | e[1] << 8);
	*code = e[2];
	return true;
}

size_t bb_log_payload(const bb_log_t *g, uint8_t *out, size_t cap, uint32_t *rev)
{
	const uint32_t n = bb_log_count(g);
	const size_t len = 1 + 4 + (size_t)n * BB_EVENT_BYTES;
	if (!n || len > cap) {
		return 0;
	}
	out[0] = BB_PAYLOAD_VERSION;
	for (int i = 0; i < 4; i++) {
		out[1 + i] = (uint8_t)(g->first >> (8 * i));
	}
	for (uint32_t i = 0; i < n; i++) {
		memcpy(out + 5 + i * BB_EVENT_BYTES, g->ev[(g->first + i) % BB_RING], BB_EVENT_BYTES);
	}
	*rev = g->next - 1;
	return len;
}

uint8_t bb_boot_event(uint8_t reset_reason, bool abort)
{
	switch (reset_reason) {
	case R_POWERON:
		return BB_EV_BOOT_POWER_ON;
	case R_PANIC:
		return abort ? BB_EV_BOOT_ABORT : BB_EV_BOOT_PANIC;
	case R_INT_WDT:
		return BB_EV_BOOT_INT_WDT;
	case R_TASK_WDT:
		return BB_EV_BOOT_TASK_WDT;
	case R_BROWNOUT:
	case R_PWR_GLITCH:
		return BB_EV_BOOT_BROWNOUT;
	case R_SW:
		return BB_EV_BOOT_SW;
	case R_DEEPSLEEP:
		return BB_EV_WAKE;
	default:
		return BB_EV_BOOT_OTHER; /* external pin, other watchdogs, CPU lockup, unknown */
	}
}

/* --- events from one second to the next --- */

int bb_detect(bb_detect_t *d, const bb_tick_t *in, uint8_t *codes, int max)
{
	int n = 0;
#define EMIT(c)                     \
	do {                        \
		if (n < max) {      \
			codes[n++] = (c); \
		}                   \
	} while (0)

	/* A part that is off on purpose (or never sent anything) is not silent. */
	if (in->gnss_age_s != BB_AGE_NONE && !in->gnss_off) {
		if (!d->gnss_silent && in->gnss_age_s >= BB_GNSS_SILENT_S) {
			d->gnss_silent = true;
			EMIT(BB_EV_GNSS_SILENT);
		} else if (d->gnss_silent && in->gnss_age_s <= 1) {
			d->gnss_silent = false;
			EMIT(BB_EV_GNSS_BACK);
		}
	}
	if (in->imu_age_s != BB_AGE_NONE && !in->imu_off) {
		if (!d->imu_silent && in->imu_age_s >= BB_IMU_SILENT_S) {
			d->imu_silent = true;
			EMIT(BB_EV_IMU_SILENT);
		} else if (d->imu_silent && in->imu_age_s == 0) {
			d->imu_silent = false;
			EMIT(BB_EV_IMU_BACK);
		}
	}
	if (in->temp_c10 != BB_TEMP_NONE) {
		if (!d->temp_high && in->temp_c10 >= BB_TEMP_HIGH_C10) {
			d->temp_high = true;
			EMIT(BB_EV_TEMP_HIGH);
		} else if (d->temp_high && in->temp_c10 < BB_TEMP_NORMAL_C10) {
			d->temp_high = false;
			EMIT(BB_EV_TEMP_NORMAL);
		}
	}
	if (!d->heap_low && in->heap_kb < BB_HEAP_LOW_KB) {
		d->heap_low = true;
		EMIT(BB_EV_HEAP_LOW);
	} else if (d->heap_low && in->heap_kb >= BB_HEAP_BACK_KB) {
		d->heap_low = false;
		EMIT(BB_EV_HEAP_BACK);
	}
#undef EMIT
	return n;
}

/* --- names --- */

const char *bb_event_name(uint8_t code)
{
	static const char *const NAME[BB_EV_END] = {
		[BB_EV_BOOT_POWER_ON] = "boot after power-on",
		[BB_EV_BOOT_PANIC] = "boot after panic",
		[BB_EV_BOOT_INT_WDT] = "boot after interrupt watchdog",
		[BB_EV_BOOT_TASK_WDT] = "boot after task watchdog",
		[BB_EV_BOOT_BROWNOUT] = "boot after brownout",
		[BB_EV_BOOT_SW] = "boot after software restart",
		[BB_EV_WAKE] = "wake from deep sleep",
		[BB_EV_SAFE_MODE] = "safe mode entered",
		[BB_EV_GNSS_SILENT] = "GNSS silent",
		[BB_EV_GNSS_BACK] = "GNSS back",
		[BB_EV_IMU_SILENT] = "IMU silent",
		[BB_EV_IMU_BACK] = "IMU back",
		[BB_EV_TEMP_HIGH] = "temperature high",
		[BB_EV_TEMP_NORMAL] = "temperature back to normal",
		[BB_EV_HEAP_LOW] = "free heap low",
		[BB_EV_HEAP_BACK] = "free heap back",
		[BB_EV_TABLET_JOINED] = "tablet joined the Wi-Fi",
		[BB_EV_TABLET_LEFT] = "tablet left the Wi-Fi",
		[BB_EV_OTA_RECEIVED] = "firmware update received, waiting for confirmation",
		[BB_EV_OTA_CONFIRMED] = "firmware update confirmed",
		[BB_EV_OTA_ROLLED_BACK] = "firmware update rolled back",
		[BB_EV_DEEP_SLEEP] = "deep sleep entered",
		[BB_EV_MOUNT_LEARNED] = "mount learned",
		[BB_EV_MOUNT_DROPPED] = "mount dropped",
		[BB_EV_BOOT_ABORT] = "boot after abort",
		[BB_EV_BOOT_OTHER] = "boot after other reset",
	};
	return code < BB_EV_END && NAME[code] ? NAME[code] : "?";
}

/* esp_reset_reason_t, in order (checked in blackbox.c). */
static const char *const REASON[][2] = {
	{ "UNKNOWN", "reset reason unknown" },
	{ "POWERON", "power was cut (or first power-on)" },
	{ "EXT", "external reset pin" },
	{ "SW", "software restart (OTA, reset controller, esp_restart)" },
	{ "PANIC", "crash: exception, abort() or assert()" },
	{ "INT_WDT", "interrupt watchdog: an interrupt or a critical section hung" },
	{ "TASK_WDT", "task watchdog: a task stopped running" },
	{ "WDT", "other watchdog (RTC or main timer)" },
	{ "DEEPSLEEP", "woke from deep sleep" },
	{ "BROWNOUT", "supply voltage fell below the brownout level" },
	{ "SDIO", "SDIO reset" },
	{ "USB", "USB peripheral reset" },
	{ "JTAG", "JTAG reset" },
	{ "EFUSE", "eFuse error" },
	{ "PWR_GLITCH", "power glitch" },
	{ "CPU_LOCKUP", "CPU lockup (double exception)" },
};

const char *bb_reason_name(uint8_t reason)
{
	return reason < sizeof REASON / sizeof REASON[0] ? REASON[reason][0] : "?";
}

const char *bb_reason_text(uint8_t reason)
{
	return reason < sizeof REASON / sizeof REASON[0] ? REASON[reason][1] : "?";
}
