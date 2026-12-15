/* Black box: see blackbox.h. */
#include "blackbox.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "bootloader_random.h"
#include "esp_attr.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_private/panic_internal.h"
#include "esp_random.h"
#include "esp_rtc_time.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "flash_count.h"
#include "reset_ctl.h"

#define PANIC_MAGIC 0x42425041u /* "BBPA": the panic handler ran and set `abort` */
#define JSON_BUF 512

static const char *TAG = "blackbox";

/* bb_core.c maps and names reasons by these values. */
_Static_assert(ESP_RST_UNKNOWN == 0 && ESP_RST_POWERON == 1 && ESP_RST_EXT == 2 && ESP_RST_SW == 3 &&
		       ESP_RST_PANIC == 4 && ESP_RST_INT_WDT == 5 && ESP_RST_TASK_WDT == 6 && ESP_RST_WDT == 7 &&
		       ESP_RST_DEEPSLEEP == 8 && ESP_RST_BROWNOUT == 9 && ESP_RST_PWR_GLITCH == 14 &&
		       ESP_RST_CPU_LOCKUP == 15,
	       "bb_core.c follows esp_reset_reason_t");

/* The event log, sealed (bb_core.h). RTC slow memory: kept through every reset but a power-on. */
static RTC_NOINIT_ATTR bb_log_t s_log;
/* Written by the panic handler: whether the crash was an abort() (code 25) or not (code 2). */
static RTC_NOINIT_ATTR struct {
	uint32_t magic;
	uint32_t abort;
} s_panic;
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED; /* guards s_log */

static bool s_ready;        /* s_log belongs to this boot */
static uint8_t s_reason;    /* how the previous boot ended (esp_reset_reason_t) */
static int64_t s_offset_us; /* `now` = esp_timer + this */
static const blackbox_sources_t *s_src;
static bb_detect_t s_det;

typedef struct {
	uint32_t last; /* counter value at its last change */
	uint32_t at;   /* uptime of that change */
	bool seen;
} liveness_t;
static liveness_t s_gnss, s_imu;

/* --- clock and events --- */

static uint64_t now_us(void)
{
	return (uint64_t)(esp_timer_get_time() + s_offset_us);
}

uint64_t blackbox_now_s(void)
{
	return s_ready ? now_us() / 1000000u : 0;
}

uint32_t blackbox_boot_token(void)
{
	return s_ready ? s_log.boot : 0;
}

void bb_event(uint8_t code)
{
	if (!s_ready) {
		return;
	}
	const uint64_t rtc = esp_rtc_get_time_us(); /* takes its own lock: outside ours */
	taskENTER_CRITICAL(&s_lock);
	const uint64_t now = now_us();
	bb_log_push(&s_log, now, rtc, code);
	const uint32_t seq = s_log.next - 1;
	taskEXIT_CRITICAL(&s_lock);
	/* wifi_ap.c already logs stations joining and leaving, from the small event-loop stack */
	if (code != BB_EV_TABLET_JOINED && code != BB_EV_TABLET_LEFT) {
		ESP_LOGI(TAG, "event %u at %u s: %s (code %u)", (unsigned)seq, (unsigned)(now / 1000000u),
			 bb_event_name(code), code);
	}
}

void blackbox_log_copy(bb_log_t *out)
{
	taskENTER_CRITICAL(&s_lock);
	*out = s_log;
	taskEXIT_CRITICAL(&s_lock);
}

void blackbox_events_ack(uint32_t seq)
{
	if (!s_ready) {
		return;
	}
	taskENTER_CRITICAL(&s_lock);
	bb_log_ack(&s_log, seq);
	taskEXIT_CRITICAL(&s_lock);
}

void blackbox_events_counts(uint32_t *pending, uint32_t *dropped)
{
	taskENTER_CRITICAL(&s_lock);
	*pending = s_ready ? bb_log_count(&s_log) : 0;
	*dropped = s_ready ? s_log.dropped : 0;
	taskEXIT_CRITICAL(&s_lock);
}

/* --- panic: abort or not (panic handler context: no locks, no logging) --- */

extern void __real_esp_panic_handler(panic_info_t *info);

/* Linked in place of esp_panic_handler (-Wl,--wrap, CMakeLists.txt): notes the kind, then hands over. */
void __wrap_esp_panic_handler(panic_info_t *info)
{
	s_panic.abort = g_panic_abort ? 1 : 0;
	s_panic.magic = PANIC_MAGIC;
	__real_esp_panic_handler(info);
}

/* --- boot --- */

/* 32 random bits with the SAR ADC entropy source on (Wi-Fi is not up yet: see bootloader_random.h). */
static uint32_t random_token(void)
{
	bootloader_random_enable();
	uint32_t t = 0;
	for (int i = 0; i < 4; i++) {
		t ^= esp_random();
	}
	bootloader_random_disable();
	return t;
}

void blackbox_boot(void)
{
	const esp_reset_reason_t why = esp_reset_reason();
	s_reason = (uint8_t)why;
	const bool abort = why == ESP_RST_PANIC && s_panic.magic == PANIC_MAGIC && s_panic.abort;
	s_panic.magic = 0;
	const uint64_t rtc = esp_rtc_get_time_us();

	uint64_t now;
	const bool kept = bb_log_open(&s_log, (uint8_t)why, rtc, random_token, &now);
	s_offset_us = (int64_t)now - esp_timer_get_time();
	s_ready = true;
	if (!kept && why != ESP_RST_POWERON) {
		ESP_LOGW(TAG, "event log in RTC memory was not valid after %s: new boot token", bb_reason_name(s_reason));
	}
	bb_event(bb_boot_event((uint8_t)why, abort));
	ESP_LOGI(TAG, "boot %08lx (%s), %u s since power-on, after %s; %u event(s) not kept by the tablet, %u dropped; "
		      "GET %s",
		 (unsigned long)s_log.boot, kept ? "kept in RTC memory" : "new", (unsigned)(now / 1000000u),
		 bb_reason_name(s_reason), (unsigned)bb_log_count(&s_log), (unsigned)s_log.dropped, BLACKBOX_ROUTE);
}

void blackbox_set_sources(const blackbox_sources_t *sources)
{
	s_src = sources;
}

/* --- every second --- */

/* Seconds since the counter last changed; a part that is off on purpose counts as just seen. */
static uint16_t age(uint32_t (*count)(void), bool off, liveness_t *l, uint32_t now)
{
	if (!count) {
		return BB_AGE_NONE;
	}
	const uint32_t c = count();
	if (c != l->last || (off && l->seen)) {
		l->last = c;
		l->at = now;
		l->seen = l->seen || c != 0;
	}
	if (!l->seen) {
		return BB_AGE_NONE;
	}
	const uint32_t a = now - l->at;
	return (uint16_t)(a < BB_AGE_NONE ? a : BB_AGE_NONE - 1);
}

void blackbox_tick(uint32_t uptime_s)
{
	if (!s_ready) {
		return;
	}
	bb_tick_t in = {
		.gnss_age_s = BB_AGE_NONE,
		.imu_age_s = BB_AGE_NONE,
		.temp_c10 = BB_TEMP_NONE,
	};
	if (s_src) {
		in.gnss_off = (s_src->gnss_sentences && !reset_ctl_part_on(RP_PART_GNSS)) ||
			      (s_src->gnss_resting && s_src->gnss_resting());
		in.imu_off = (s_src->imu_samples && !reset_ctl_part_on(RP_PART_IMU)) ||
			     (s_src->imu_resting && s_src->imu_resting());
		in.gnss_age_s = age(s_src->gnss_sentences, in.gnss_off, &s_gnss, uptime_s);
		in.imu_age_s = age(s_src->imu_samples, in.imu_off, &s_imu, uptime_s);
		in.temp_c10 = s_src->temp_c10 ? s_src->temp_c10() : BB_TEMP_NONE;
	}
	const uint32_t heap_kb = esp_get_free_heap_size() / 1024;
	in.heap_kb = (uint16_t)(heap_kb < 0xFFFF ? heap_kb : 0xFFFF);

	uint8_t codes[4];
	const int n = bb_detect(&s_det, &in, codes, 4);
	for (int i = 0; i < n; i++) {
		bb_event(codes[i]);
	}
	/* the clock pair, so a reset or deep sleep later measures its gap from at most a second ago */
	const uint64_t rtc = esp_rtc_get_time_us();
	taskENTER_CRITICAL(&s_lock);
	bb_log_clock(&s_log, now_us(), rtc);
	taskEXIT_CRITICAL(&s_lock);
}

/* --- Wi-Fi stations --- */

static void wifi_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
	if (id == WIFI_EVENT_AP_STACONNECTED) {
		bb_event(BB_EV_TABLET_JOINED);
	} else if (id == WIFI_EVENT_AP_STADISCONNECTED) {
		bb_event(BB_EV_TABLET_LEFT);
	}
}

void blackbox_start(void)
{
	esp_err_t err = esp_event_handler_register(WIFI_EVENT, WIFI_EVENT_AP_STACONNECTED, wifi_event, NULL);
	if (err == ESP_OK) {
		err = esp_event_handler_register(WIFI_EVENT, WIFI_EVENT_AP_STADISCONNECTED, wifi_event, NULL);
	}
	if (err != ESP_OK) {
		ESP_LOGW(TAG, "station events not recorded: %s", esp_err_to_name(err));
	}
}

/* --- GET /blackbox --- */

static esp_err_t blackbox_get(httpd_req_t *req)
{
	char *buf = malloc(JSON_BUF);
	bb_log_t *g = malloc(sizeof *g);
	if (!buf || !g) {
		free(buf);
		free(g);
		return httpd_resp_send_500(req);
	}
	blackbox_log_copy(g);
	const uint64_t now_s = blackbox_now_s();
	flash_count_t fc;
	flash_count_get(&fc);
	httpd_resp_set_type(req, "application/json");
	httpd_resp_set_hdr(req, "Cache-Control", "no-store");
	int n = snprintf(buf, JSON_BUF,
			 "{\"boot\":\"%08lx\",\"now\":%u,\"since_power_on_s\":%llu,\"boot_after\":\"%s\",\"meaning\":\"%s\","
			 "\"uptime_s\":%u,\"keep_dropped\":%lu,\"flash_writes\":%lu,\"flash_writes_ota\":%lu,\"flash_last\":",
			 (unsigned long)g->boot, (unsigned)(uint16_t)now_s, (unsigned long long)now_s,
			 bb_reason_name(s_reason), bb_reason_text(s_reason), (unsigned)(esp_timer_get_time() / 1000000),
			 (unsigned long)g->dropped, (unsigned long)fc.writes, (unsigned long)fc.writes_ota);
	n += fc.writes ? snprintf(buf + n, JSON_BUF - n, "{\"op\":\"%s\",\"addr\":\"0x%06lx\",\"len\":%lu}",
				  fc.last_op == 'e' ? "erase" : "write", (unsigned long)fc.last_addr,
				  (unsigned long)fc.last_len)
			 : snprintf(buf + n, JSON_BUF - n, "null");
	n += snprintf(buf + n, JSON_BUF - n, ",\"first\":%lu,\"next\":%lu,\"events\":[", (unsigned long)g->first,
		      (unsigned long)g->next);
	esp_err_t err = httpd_resp_send_chunk(req, buf, n);
	for (uint32_t seq = g->first; err == ESP_OK && seq < g->next; seq++) {
		uint16_t t;
		uint8_t code;
		bb_log_get(g, seq, &t, &code);
		const unsigned ago = (uint16_t)((uint16_t)now_s - t); /* the tablet's rule: (now - t) mod 65536 */
		n = snprintf(buf, JSON_BUF, "%s{\"seq\":%lu,\"t\":%u,\"ago_s\":%u,\"code\":%u,\"event\":\"%s\"}",
			     seq == g->first ? "" : ",", (unsigned long)seq, t, ago, code, bb_event_name(code));
		err = httpd_resp_send_chunk(req, buf, n);
	}
	if (err == ESP_OK) {
		err = httpd_resp_send_chunk(req, "]}\n", 3);
	}
	if (err == ESP_OK) {
		err = httpd_resp_send_chunk(req, NULL, 0);
	}
	free(buf);
	free(g);
	return err;
}

static const httpd_uri_t s_uri = {
	.uri = BLACKBOX_ROUTE,
	.method = HTTP_GET,
	.handler = blackbox_get,
};

esp_err_t blackbox_register_http_handlers(httpd_handle_t server)
{
	return httpd_register_uri_handler(server, &s_uri);
}
