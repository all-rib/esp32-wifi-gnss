/* Black box: see blackbox.h. */
#include "blackbox.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_app_desc.h"
#include "esp_attr.h"
#include "esp_cpu_utils.h"
#include "esp_debug_helpers.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_memory_utils.h"
#include "esp_private/panic_internal.h"
#include "esp_rom_sys.h"
#include "esp_system.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs.h"
#include "xtensa/corebits.h"
#include "xtensa_context.h"

#include "flash_count.h"
#include "reset_ctl.h"

#define NVS_NS "bbox"
#define NVS_META "meta"
#define NVS_CKPT "ckpt"
#define META_VERSION 1
#define CKPT_VERSION 1
#define CHECKPOINT_S 60
#define RTC_MAGIC 0x42423031u /* "BB01": the RTC box below was set up by a boot */
#define JSON_BUF 2048

static const char *TAG = "blackbox";

/* bb_core.c names reasons and exceptions by these values. */
_Static_assert(ESP_RST_UNKNOWN == 0 && ESP_RST_POWERON == 1 && ESP_RST_EXT == 2 && ESP_RST_SW == 3 &&
		       ESP_RST_PANIC == 4 && ESP_RST_INT_WDT == 5 && ESP_RST_TASK_WDT == 6 && ESP_RST_WDT == 7 &&
		       ESP_RST_DEEPSLEEP == 8 && ESP_RST_BROWNOUT == 9 && ESP_RST_PWR_GLITCH == 14 &&
		       ESP_RST_CPU_LOCKUP == 15,
	       "bb_reason_name() follows esp_reset_reason_t");
_Static_assert((int)PANIC_EXCEPTION_DEBUG == BB_EXC_DEBUG && (int)PANIC_EXCEPTION_IWDT == BB_EXC_IWDT &&
		       (int)PANIC_EXCEPTION_TWDT == BB_EXC_TWDT && (int)PANIC_EXCEPTION_ABORT == BB_EXC_ABORT &&
		       (int)PANIC_EXCEPTION_FAULT == BB_EXC_FAULT,
	       "bb_exception_name() follows panic_exception_t");

/* This boot's ring. RTC slow memory: kept through every reset but a power cut. */
typedef struct {
	uint32_t magic;
	uint32_t boot; /* the boot that writes it */
	char elf[BB_ELF_LEN + 3];
	uint16_t head; /* next snapshot slot */
	uint16_t count;
	uint16_t ev_head; /* next event slot */
	uint16_t ev_count;
	int16_t temp_max_c10;
	uint16_t reserved;
	bb_snap_t snap[BB_SNAPS];
	bb_event_t ev[BB_EVENTS];
	bb_crash_t crash;
} rtc_box_t;

static RTC_NOINIT_ATTR rtc_box_t s_rtc;
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED; /* guards s_rtc outside the panic handler */

/* NVS: boot count and the next record number. */
typedef struct {
	uint8_t version;
	uint8_t reserved[3];
	uint32_t boot; /* the latest boot; 0 = none yet */
	uint32_t next_seq;
} meta_t;

/* NVS: the latest snapshot, for a boot whose RTC memory a power cut wiped. */
typedef struct {
	uint8_t version;
	uint8_t n_events;
	int16_t temp_max_c10;
	uint32_t boot;
	char elf[BB_ELF_LEN + 3];
	bb_snap_t last;
	bb_event_t ev[BB_REC_EVENTS];
} ckpt_t;

static meta_t s_meta;
static uint32_t s_boot; /* this boot's number; 0 = the black box is not running */
static uint8_t s_reason; /* how the previous boot ended */
static const blackbox_sources_t *s_src;
static bb_detect_t s_det;
static bb_snap_t *s_prev; /* the ended boot's last minute, oldest first (RTC source only) */
static uint16_t s_prev_count;
static uint32_t s_next_ckpt;

typedef struct {
	uint32_t last; /* counter value at its last change */
	uint32_t at;   /* uptime of that change */
	bool seen;
} liveness_t;
static liveness_t s_gnss, s_imu;

/* --- RTC ring --- */

static bool rtc_valid(void)
{
	return s_rtc.magic == RTC_MAGIC && s_rtc.head < BB_SNAPS && s_rtc.count <= BB_SNAPS &&
	       s_rtc.ev_head < BB_EVENTS && s_rtc.ev_count <= BB_EVENTS;
}

/* The ring's last events, oldest first (caller holds s_lock, or runs alone at boot). */
static uint8_t last_events(bb_event_t *out, int max)
{
	const int n = s_rtc.ev_count < max ? s_rtc.ev_count : max;
	for (int i = 0; i < n; i++) {
		out[i] = s_rtc.ev[(s_rtc.ev_head + BB_EVENTS - n + i) % BB_EVENTS];
	}
	return (uint8_t)n;
}

static void push_event(const bb_event_t *e)
{
	taskENTER_CRITICAL(&s_lock);
	if (s_rtc.magic == RTC_MAGIC) {
		s_rtc.ev[s_rtc.ev_head] = *e;
		s_rtc.ev_head = (uint16_t)((s_rtc.ev_head + 1) % BB_EVENTS);
		if (s_rtc.ev_count < BB_EVENTS) {
			s_rtc.ev_count++;
		}
	}
	taskEXIT_CRITICAL(&s_lock);

	/* wifi_ap.c already logs stations joining and leaving, from the small event-loop stack */
	if (e->code != BB_EV_STA_JOIN && e->code != BB_EV_STA_LEAVE) {
		char line[96];
		bb_event_text(line, sizeof line, e);
		ESP_LOGW(TAG, "event: %s", line);
	}
	s_next_ckpt = 0; /* to flash at the next tick, in case the power goes next */
}

void blackbox_event(uint8_t code, uint8_t a, int16_t b)
{
	if (!s_boot) {
		return;
	}
	const bb_event_t e = { (uint32_t)(esp_timer_get_time() / 1000000), code, a, b };
	push_event(&e);
}

/* --- crash capture (panic handler context: the other core is stalled; no locks, no logging) --- */

static void copy_str(char *dst, size_t cap, const char *src)
{
	size_t i = 0;
	if (src) {
		for (; i + 1 < cap && src[i]; i++) {
			dst[i] = src[i];
		}
	}
	dst[i] = '\0';
}

extern void __real_esp_panic_handler(panic_info_t *info);

/* Linked in place of esp_panic_handler (-Wl,--wrap, CMakeLists.txt): records, then hands over. */
void __wrap_esp_panic_handler(panic_info_t *info)
{
	if (s_rtc.magic == RTC_MAGIC) {
		bb_crash_t *c = &s_rtc.crash;
		c->exception = (uint8_t)(g_panic_abort ? PANIC_EXCEPTION_ABORT : info->exception);
		c->core = (uint8_t)info->core;
		c->pc = (uint32_t)(uintptr_t)info->addr;
		copy_str(c->reason, sizeof c->reason, g_panic_abort ? NULL : info->reason);
		copy_str(c->detail, sizeof c->detail, g_panic_abort ? g_panic_abort_details : NULL);
		const TaskHandle_t task = xTaskGetCurrentTaskHandleForCore(info->core);
		copy_str(c->task, sizeof c->task, task ? pcTaskGetName(task) : "(no task)");

		/* The backtrace as ESP-IDF prints it (esp_backtrace_print_from_frame). */
		const XtExcFrame *f = info->frame;
		memset(c->bt, 0, sizeof c->bt);
		if (f) {
			c->exccause = f->exccause;
			c->excvaddr = f->excvaddr;
			esp_backtrace_frame_t bt = { .pc = f->pc, .sp = f->a1, .next_pc = f->a0, .exc_frame = f };
			c->bt[0] = esp_cpu_process_stack_pc(bt.pc);
			bool ok = esp_stack_ptr_is_sane(bt.sp) &&
				  (esp_ptr_executable((void *)(uintptr_t)esp_cpu_process_stack_pc(bt.pc)) ||
				   f->exccause == EXCCAUSE_INSTR_PROHIBITED);
			for (int i = 1; ok && i < BB_BT && bt.next_pc; i++) {
				ok = esp_backtrace_get_next_frame(&bt);
				c->bt[i] = esp_cpu_process_stack_pc(bt.pc);
			}
		}
		c->valid = 1;
	}
	__real_esp_panic_handler(info);
}

typedef struct {
	int calls;
	size_t n;
} wdt_names_t;

/* esp_task_wdt_print_triggered_tasks() lines: a caption, then "\n - ", name, " (CPU n)" per task. */
static void wdt_name(void *opaque, const char *msg)
{
	wdt_names_t *w = opaque;
	char *dst = s_rtc.crash.wdt;
	if (w->calls++ == 0) {
		return; /* the caption */
	}
	if (!strcmp(msg, "\n - ")) {
		msg = w->n ? ", " : "";
	}
	for (; *msg && w->n + 1 < sizeof s_rtc.crash.wdt; msg++) {
		dst[w->n++] = *msg;
	}
	dst[w->n] = '\0';
}

/* Called by the task watchdog's ISR when it fires, before the panic (esp_task_wdt.h). */
void esp_task_wdt_isr_user_handler(void)
{
	if (s_rtc.magic != RTC_MAGIC) {
		return;
	}
	wdt_names_t w = { 0, 0 };
	s_rtc.crash.wdt[0] = '\0';
	s_rtc.crash.wdt_uptime_s = (uint32_t)(esp_timer_get_time() / 1000000);
	if (!s_rtc.crash.wdt_uptime_s) {
		s_rtc.crash.wdt_uptime_s = 1; /* 0 means "did not fire" */
	}
	esp_task_wdt_print_triggered_tasks(wdt_name, &w, NULL);
}

/* --- flash --- */

static bool nvs_read(const char *key, void *dst, size_t size)
{
	nvs_handle_t h;
	if (nvs_open(NVS_NS, NVS_READONLY, &h) != ESP_OK) {
		return false;
	}
	size_t len = size;
	const bool ok = nvs_get_blob(h, key, dst, &len) == ESP_OK && len == size;
	nvs_close(h);
	return ok;
}

static void nvs_write(const char *key, const void *src, size_t size)
{
	nvs_handle_t h;
	esp_err_t err = nvs_open(NVS_NS, NVS_READWRITE, &h);
	if (err == ESP_OK) {
		err = nvs_set_blob(h, key, src, size);
		if (err == ESP_OK) {
			err = nvs_commit(h);
		}
		nvs_close(h);
	}
	if (err != ESP_OK) {
		ESP_LOGW(TAG, "%s not stored: %s", key, esp_err_to_name(err));
	}
}

static void record_key(char key[8], uint32_t seq)
{
	snprintf(key, 8, "r%u", (unsigned)(seq % BLACKBOX_RECORDS));
}

static bool record_read(uint32_t seq, bb_record_t *r)
{
	char key[8];
	record_key(key, seq);
	return nvs_read(key, r, sizeof *r) && r->seq == seq;
}

static void checkpoint(const bb_snap_t *s)
{
	ckpt_t c;
	memset(&c, 0, sizeof c);
	c.version = CKPT_VERSION;
	c.boot = s_boot;
	c.last = *s;
	taskENTER_CRITICAL(&s_lock);
	memcpy(c.elf, s_rtc.elf, sizeof c.elf);
	c.temp_max_c10 = s_rtc.temp_max_c10;
	c.n_events = last_events(c.ev, BB_REC_EVENTS);
	taskEXIT_CRITICAL(&s_lock);
	nvs_write(NVS_CKPT, &c, sizeof c);
}

/* --- boot --- */

static void empty_snap(bb_snap_t *s)
{
	memset(s, 0, sizeof *s);
	s->temp_c10 = BB_TEMP_NONE;
	s->gnss_age_s = BB_AGE_NONE;
	s->imu_age_s = BB_AGE_NONE;
}

/* What is known about the boot that just ended. */
static void build_record(bb_record_t *r, esp_reset_reason_t why)
{
	memset(r, 0, sizeof *r);
	r->seq = s_meta.next_seq;
	r->boot = s_meta.boot;
	r->reason = (uint8_t)why;
	r->temp_max_c10 = BB_TEMP_NONE;
	empty_snap(&r->last);

	ckpt_t c;
	if (why != ESP_RST_POWERON && rtc_valid() && s_rtc.boot == s_meta.boot) {
		r->source = BB_SRC_RTC;
		memcpy(r->elf, s_rtc.elf, sizeof r->elf);
		r->temp_max_c10 = s_rtc.temp_max_c10;
		r->n_events = last_events(r->ev, BB_REC_EVENTS);
		if (s_rtc.crash.valid || s_rtc.crash.wdt_uptime_s) {
			r->crash = s_rtc.crash;
		}
		if (s_rtc.count) {
			r->last = s_rtc.snap[(s_rtc.head + BB_SNAPS - 1) % BB_SNAPS];
			s_prev = malloc(s_rtc.count * sizeof *s_prev);
			if (s_prev) {
				for (int i = 0; i < s_rtc.count; i++) {
					s_prev[i] = s_rtc.snap[(s_rtc.head + BB_SNAPS - s_rtc.count + i) % BB_SNAPS];
				}
				s_prev_count = s_rtc.count;
			}
		}
	} else if (nvs_read(NVS_CKPT, &c, sizeof c) && c.version == CKPT_VERSION && c.boot == s_meta.boot) {
		r->source = BB_SRC_CHECKPOINT;
		memcpy(r->elf, c.elf, sizeof r->elf);
		r->last = c.last;
		r->temp_max_c10 = c.temp_max_c10;
		r->n_events = c.n_events <= BB_REC_EVENTS ? c.n_events : BB_REC_EVENTS;
		memcpy(r->ev, c.ev, sizeof r->ev);
	}
	r->elf[BB_ELF_LEN - 1] = '\0';
}

void blackbox_boot(void)
{
	const esp_reset_reason_t why = esp_reset_reason();
	s_reason = (uint8_t)why;
	if (!nvs_read(NVS_META, &s_meta, sizeof s_meta) || s_meta.version != META_VERSION) {
		memset(&s_meta, 0, sizeof s_meta);
		s_meta.version = META_VERSION;
	}

	if (s_meta.boot) {
		bb_record_t *r = malloc(sizeof *r);
		if (r) {
			build_record(r, why);
			char key[8];
			record_key(key, r->seq);
			nvs_write(key, r, sizeof *r);
			s_meta.next_seq++;
			const size_t cap = 768;
			char *line = malloc(cap);
			if (line) {
				bb_summary(line, cap, r);
				/* a power cut is how a tractor stops; a restart is asked for */
				if (why == ESP_RST_SW || why == ESP_RST_DEEPSLEEP || why == ESP_RST_POWERON) {
					ESP_LOGI(TAG, "%s", line);
				} else {
					ESP_LOGE(TAG, "%s", line);
				}
				free(line);
			}
			free(r);
		}
	} else {
		ESP_LOGI(TAG, "first boot with the black box: nothing recorded before it");
	}
	s_meta.boot++;
	s_boot = s_meta.boot;
	nvs_write(NVS_META, &s_meta, sizeof s_meta);

	char elf[BB_ELF_LEN];
	esp_app_get_elf_sha256(elf, sizeof elf);
	taskENTER_CRITICAL(&s_lock);
	memset(&s_rtc, 0, sizeof s_rtc);
	s_rtc.boot = s_boot;
	memcpy(s_rtc.elf, elf, sizeof elf);
	s_rtc.temp_max_c10 = BB_TEMP_NONE;
	s_rtc.magic = RTC_MAGIC;
	taskEXIT_CRITICAL(&s_lock);
	ESP_LOGI(TAG, "boot %u, image %s; GET %s for the records", (unsigned)s_boot, elf, BLACKBOX_ROUTE);
}

void blackbox_set_sources(const blackbox_sources_t *sources)
{
	s_src = sources;
}

/* --- every second --- */

static uint16_t age(uint32_t (*count)(void), liveness_t *l, uint32_t now)
{
	if (!count) {
		return BB_AGE_NONE;
	}
	const uint32_t c = count();
	if (c != l->last) {
		l->last = c;
		l->at = now;
		l->seen = true;
	}
	if (!l->seen) {
		return BB_AGE_NONE;
	}
	const uint32_t a = now - l->at;
	return (uint16_t)(a < BB_AGE_NONE ? a : BB_AGE_NONE - 1);
}

static uint16_t kb(uint32_t bytes)
{
	return (uint16_t)(bytes / 1024 < 0xFFFF ? bytes / 1024 : 0xFFFF);
}

void blackbox_tick(uint32_t uptime_s)
{
	if (!s_boot) {
		return;
	}
	bb_snap_t s;
	empty_snap(&s);
	s.uptime_s = uptime_s;
	if (s_src) {
		s.utc = s_src->utc ? s_src->utc() : 0;
		s.temp_c10 = s_src->temp_c10 ? s_src->temp_c10() : BB_TEMP_NONE;
		s.gnss_age_s = age(s_src->gnss_sentences, &s_gnss, uptime_s);
		s.imu_age_s = age(s_src->imu_samples, &s_imu, uptime_s);
		const uint32_t clients = s_src->stream_clients ? s_src->stream_clients() : 0;
		s.clients = (uint8_t)(clients < 255 ? clients : 255);
		if (s_src->gnss_sentences && !reset_ctl_part_on(RP_PART_GNSS)) {
			s.flags |= BB_F_GNSS_OFF;
		}
		if (s_src->imu_samples && !reset_ctl_part_on(RP_PART_IMU)) {
			s.flags |= BB_F_IMU_OFF;
		}
	}
	s.heap_kb = kb(esp_get_free_heap_size());
	s.heap_min_kb = kb(esp_get_minimum_free_heap_size());
	s.cpu_mhz = (uint8_t)esp_rom_get_cpu_ticks_per_us();
	wifi_sta_list_t list;
	if (esp_wifi_ap_get_sta_list(&list) == ESP_OK) {
		s.stations = (uint8_t)list.num;
		for (int i = 0; i < list.num; i++) {
			if (s.rssi == 0 || list.sta[i].rssi > s.rssi) {
				s.rssi = list.sta[i].rssi;
			}
		}
	} else {
		s.flags |= BB_F_NO_WIFI;
	}

	taskENTER_CRITICAL(&s_lock);
	s_rtc.snap[s_rtc.head] = s;
	s_rtc.head = (uint16_t)((s_rtc.head + 1) % BB_SNAPS);
	if (s_rtc.count < BB_SNAPS) {
		s_rtc.count++;
	}
	if (s.temp_c10 != BB_TEMP_NONE &&
	    (s_rtc.temp_max_c10 == BB_TEMP_NONE || s.temp_c10 > s_rtc.temp_max_c10)) {
		s_rtc.temp_max_c10 = s.temp_c10;
	}
	taskEXIT_CRITICAL(&s_lock);

	bb_event_t ev[8];
	const int n = bb_detect(&s_det, &s, ev, 8);
	for (int i = 0; i < n; i++) {
		push_event(&ev[i]);
	}
	if (uptime_s >= s_next_ckpt) {
		checkpoint(&s);
		s_next_ckpt = uptime_s + CHECKPOINT_S;
	}
}

/* --- Wi-Fi stations --- */

static void wifi_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
	if (id == WIFI_EVENT_AP_STACONNECTED) {
		const wifi_event_ap_staconnected_t *e = data;
		blackbox_event(BB_EV_STA_JOIN, e->aid, 0);
	} else if (id == WIFI_EVENT_AP_STADISCONNECTED) {
		const wifi_event_ap_stadisconnected_t *e = data;
		blackbox_event(BB_EV_STA_LEAVE, e->aid, (int16_t)e->reason);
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

static esp_err_t send(httpd_req_t *req, const char *s, size_t len)
{
	return httpd_resp_send_chunk(req, s, (ssize_t)len);
}

static esp_err_t send_str(httpd_req_t *req, const char *s)
{
	return send(req, s, strlen(s));
}

static esp_err_t blackbox_get(httpd_req_t *req)
{
	char *buf = malloc(JSON_BUF);
	bb_record_t *r = malloc(sizeof *r);
	if (!buf || !r) {
		free(buf);
		free(r);
		return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "no memory");
	}
	bb_snap_t now;
	char elf[BB_ELF_LEN + 3];
	taskENTER_CRITICAL(&s_lock);
	const bool have_now = s_rtc.count > 0;
	if (have_now) {
		now = s_rtc.snap[(s_rtc.head + BB_SNAPS - 1) % BB_SNAPS];
	}
	memcpy(elf, s_rtc.elf, sizeof elf);
	taskEXIT_CRITICAL(&s_lock);
	elf[BB_ELF_LEN - 1] = '\0';

	nvs_stats_t st = { 0 };
	nvs_get_stats(NULL, &st);
	flash_count_t fc;
	flash_count_get(&fc);
	httpd_resp_set_type(req, "application/json");
	esp_err_t err;
	int n = snprintf(buf, JSON_BUF,
			 "{\"boot\":%u,\"boot_after\":\"%s\",\"meaning\":\"%s\",\"elf\":\"%s\",\"uptime_s\":%u,"
			 "\"nvs_entries_used\":%u,\"nvs_entries_free\":%u,\"flash_writes\":%lu,\"flash_writes_ota\":%lu,"
			 "\"flash_last\":",
			 (unsigned)s_boot, bb_reason_name(s_reason), bb_reason_text(s_reason), elf,
			 (unsigned)(esp_timer_get_time() / 1000000), (unsigned)st.used_entries,
			 (unsigned)st.free_entries, (unsigned long)fc.writes, (unsigned long)fc.writes_ota);
	n += fc.writes ? snprintf(buf + n, JSON_BUF - n, "{\"op\":\"%s\",\"addr\":\"0x%06lx\",\"len\":%lu},\"now\":",
				  fc.last_op == 'e' ? "erase" : "write", (unsigned long)fc.last_addr,
				  (unsigned long)fc.last_len)
			 : snprintf(buf + n, JSON_BUF - n, "null,\"now\":");
	err = send(req, buf, (size_t)n);
	if (err == ESP_OK) {
		const size_t len = have_now ? bb_json_snap(buf, JSON_BUF, &now) : (size_t)snprintf(buf, JSON_BUF, "null");
		err = send(req, buf, len);
	}
	if (err == ESP_OK) {
		err = send_str(req, ",\"records\":[");
	}
	bool first = true;
	for (uint32_t i = 0; err == ESP_OK && i < BLACKBOX_RECORDS && i < s_meta.next_seq; i++) {
		if (!record_read(s_meta.next_seq - 1 - i, r)) {
			continue;
		}
		if (!first) {
			err = send_str(req, ",");
		}
		first = false;
		if (err == ESP_OK) {
			err = send(req, buf, bb_json_record(buf, JSON_BUF, r));
		}
	}
	if (err == ESP_OK) {
		err = send_str(req, "],\"previous_boot_last_minute\":[");
	}
	for (int i = 0; err == ESP_OK && i < s_prev_count; i++) {
		size_t len = 0;
		if (i) {
			buf[len++] = ',';
		}
		len += bb_json_snap(buf + len, JSON_BUF - len, &s_prev[i]);
		err = send(req, buf, len);
	}
	if (err == ESP_OK) {
		err = send_str(req, "]}\n");
	}
	if (err == ESP_OK) {
		err = httpd_resp_send_chunk(req, NULL, 0);
	}
	free(buf);
	free(r);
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
