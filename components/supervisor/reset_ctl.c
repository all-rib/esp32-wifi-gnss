/* Reset controller: see reset_ctl.h. */
#include "reset_ctl.h"

#include <inttypes.h>
#include <string.h>

#include "esp_app_desc.h"
#include "esp_attr.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "bb_events.h"
#include "rtc_seal.h"

#define RESTART_LOG_FLUSH_MS 200

static const char *TAG = "reset";

/*
 * The record, what runs now and whether this boot is stable, sealed (magic, image, CRC): survives a
 * panic, a watchdog reset, a software restart and deep sleep, not a power-on. Nothing in flash.
 */
static RTC_NOINIT_ATTR rp_rtc_t s_rtc;
static portMUX_TYPE s_rtc_lock = portMUX_INITIALIZER_UNLOCKED; /* guards s_rtc */
static bool s_booted;                                          /* s_rtc is sealed for this boot */

static SemaphoreHandle_t s_lock; /* guards s_rec */
static rp_record_t s_rec;
static uint8_t s_parts; /* RP_PART_* this build has */
static volatile uint8_t s_on; /* RP_PART_* allowed to run now */
static void (*s_start)(uint8_t parts);
static bool s_stable;
static uint8_t s_retry; /* parts started for their retry this boot */
static uint32_t s_retry_at;

/* The record changed (caller holds s_lock): into RTC memory, sealed. */
static void store(void)
{
	portENTER_CRITICAL(&s_rtc_lock);
	rp_rtc_put(&s_rtc, &s_rec);
	portEXIT_CRITICAL(&s_rtc_lock);
}

static rp_boot_t boot_kind(esp_reset_reason_t why)
{
	switch (why) {
	case ESP_RST_PANIC:
	case ESP_RST_INT_WDT:
	case ESP_RST_TASK_WDT:
	case ESP_RST_WDT:
	case ESP_RST_CPU_LOCKUP:
		return RP_BOOT_CRASH;
	case ESP_RST_SW:
		return RP_BOOT_RESTART;
	case ESP_RST_DEEPSLEEP:
		return RP_BOOT_DEEP_SLEEP;
	case ESP_RST_BROWNOUT:
	case ESP_RST_PWR_GLITCH:
		return RP_BOOT_BROWNOUT;
	default:
		return RP_BOOT_POWER_ON;
	}
}

void reset_ctl_boot(uint8_t parts)
{
	s_lock = xSemaphoreCreateMutex();
	configASSERT(s_lock);
	s_parts = parts;

	/* What the last boot left in RTC memory (this image only), then this boot's record, sealed. */
	char elf[RP_ELF_LEN];
	esp_app_get_elf_sha256(elf, sizeof elf);
	const esp_reset_reason_t why = esp_reset_reason();
	const rp_boot_t kind = boot_kind(why);
	bool last_stable;
	uint8_t running;
	const bool valid = rtc_sealed(&s_rtc, sizeof s_rtc, RP_RTC_MAGIC) && !strncmp(s_rtc.elf, elf, RP_ELF_LEN);
	const uint8_t off_before = valid ? s_rtc.rec.off : 0;
	const bool kept = rp_rtc_boot(&s_rtc, elf, kind, parts, &s_rec, &last_stable, &running);
	s_booted = true;
	const rp_record_t *r = &s_rec;
	s_on = parts & (uint8_t)~r->off;

	ESP_LOGI(TAG, "reset: boot=%s (reason %d), record %s, last boot %s, running then: %s; crash boots %u of %u, "
		      "off: %s, ESP restarts given up: %s",
		 rp_boot_name(kind), (int)why, kept ? "kept in RTC" : "new (RTC empty: power-on or another image)",
		 last_stable ? "stable" : "not stable", rp_parts_name(running), r->crash_boots, RP_CRASH_LIMIT,
		 rp_parts_name(r->off), rp_parts_name(r->given_up));
	if (r->off & parts) {
		ESP_LOGE(TAG, "safe mode: %s off after a crash loop with this image%s; AP, HTTP, OTA and /log stay up; "
			      "retry after %u s",
			 rp_parts_name(r->off & parts), (r->off & ~off_before) ? " (just now)" : "", RP_STABLE_S);
		if (r->off & ~off_before) {
			bb_event(BB_EV_SAFE_MODE);
		}
	}
}

bool reset_ctl_part_on(uint8_t part)
{
	return (s_on & part) == part;
}

void reset_ctl_running(uint8_t part, bool running)
{
	if (!s_booted) {
		return;
	}
	portENTER_CRITICAL(&s_rtc_lock);
	rp_rtc_running(&s_rtc, part, running);
	portEXIT_CRITICAL(&s_rtc_lock);
}

void reset_ctl_set_starter(void (*start)(uint8_t parts))
{
	s_start = start;
}

void reset_ctl_part_ok(uint8_t part)
{
	xSemaphoreTake(s_lock, portMAX_DELAY);
	const bool changed = rp_part_ok(&s_rec, part);
	if (changed) {
		store();
	}
	xSemaphoreGive(s_lock);
	if (changed) {
		ESP_LOGI(TAG, "%s back to normal", rp_parts_name(part));
	}
}

void reset_ctl_tick(uint32_t uptime_s)
{
	if (!s_stable && uptime_s >= RP_STABLE_S) {
		s_stable = true;
		portENTER_CRITICAL(&s_rtc_lock);
		rp_rtc_stable(&s_rtc);
		portEXIT_CRITICAL(&s_rtc_lock);

		bool changed = false;
		xSemaphoreTake(s_lock, portMAX_DELAY);
		const uint8_t retry = rp_stable(&s_rec, &changed) & s_parts & (uint8_t)~s_on;
		if (changed) {
			store();
		}
		xSemaphoreGive(s_lock);
		ESP_LOGI(TAG, "%u s up: boot stable, crash count cleared", (unsigned)uptime_s);

		if (retry && s_start) {
			ESP_LOGW(TAG, "retry: starting %s; it is back to normal after %u s without a crash",
				 rp_parts_name(retry), RP_STABLE_S);
			s_on |= retry;
			s_retry = retry;
			s_retry_at = uptime_s;
			s_start(retry);
		}
	}
	if (s_retry && uptime_s >= s_retry_at + RP_STABLE_S) {
		const uint8_t done = s_retry;
		s_retry = 0;
		for (unsigned i = 0; i < RP_PARTS; i++) {
			if (done & (1u << i)) {
				reset_ctl_part_ok((uint8_t)(1u << i));
			}
		}
	}
}

rp_restart_t reset_ctl_restart(uint8_t part, const char *why)
{
	const uint32_t uptime_s = (uint32_t)(esp_timer_get_time() / 1000000);
	xSemaphoreTake(s_lock, portMAX_DELAY);
	const uint8_t given_up_before = s_rec.given_up;
	const rp_restart_t d = rp_restart(&s_rec, part, uptime_s);
	const unsigned i = part == RP_PART_GNSS ? 1u : 0u;
	const unsigned count = s_rec.restarts[i];
	if (d == RP_RESTART_NOW || s_rec.given_up != given_up_before) {
		store();
	}
	xSemaphoreGive(s_lock);

	switch (d) {
	case RP_RESTART_NOW:
		ESP_LOGE(TAG, "restart: %s (%s); ESP restart %u of %u", rp_parts_name(part), why, count,
			 RP_RESTART_LIMIT);
		vTaskDelay(pdMS_TO_TICKS(RESTART_LOG_FLUSH_MS));
		esp_restart();
		break;
	case RP_RESTART_LATER:
		break;
	case RP_RESTART_GIVE_UP:
		if (!(given_up_before & part)) {
			ESP_LOGE(TAG, "restart: %s (%s); %u ESP restarts did not help: running without it, only the "
				      "part is retried",
				 rp_parts_name(part), why, RP_RESTART_LIMIT);
		}
		break;
	}
	return d;
}
