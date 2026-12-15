/* Bench test hooks: see test_hooks.h. Compiled to nothing without CONFIG_POWER_TEST_HOOKS. */
#include "test_hooks.h"

#if CONFIG_POWER_TEST_HOOKS

#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_attr.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "reset_policy.h"

#define TH_MAGIC 0x54485331u /* "THS1": the RTC record below is valid */
#define TH_PANIC_DELAY_US 300000

static const char *TAG = "test_hooks";

static const char *const TASK_NAMES[TH_TASKS] = { "gnss_uart", "fusion", "supervisor" };

/* Survives a panic, so a crash hook counts down across the crash loop it causes. */
typedef struct {
	uint32_t magic;
	uint8_t crash_part;
	uint8_t crash_left;
	uint16_t crash_after_s;
} th_rtc_t;

static RTC_NOINIT_ATTR th_rtc_t s_rtc;
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static volatile int s_hang = -1; /* th_task_t to hang, this boot only */
static volatile bool s_armed_here; /* a crash hook armed in this boot fires from the next one */
static esp_timer_handle_t s_panic_timer;
static esp_err_t (*s_mount)(void);

void test_hooks_set_mount(esp_err_t (*inject)(void))
{
	s_mount = inject;
}

static void rtc_valid(void)
{
	if (s_rtc.magic != TH_MAGIC) {
		memset(&s_rtc, 0, sizeof s_rtc);
		s_rtc.magic = TH_MAGIC;
	}
}

void test_hooks_point(th_task_t task, uint8_t part, uint32_t part_up_s)
{
	if (s_hang == (int)task) {
		ESP_LOGE(TAG, "test hang: %s stops feeding the task watchdog", TASK_NAMES[task]);
		for (;;) {
			vTaskDelay(pdMS_TO_TICKS(1000));
		}
	}
	if (!part || s_armed_here) {
		return;
	}
	bool fire = false;
	portENTER_CRITICAL(&s_lock);
	rtc_valid();
	if (s_rtc.crash_part == part && s_rtc.crash_left > 0 && part_up_s >= s_rtc.crash_after_s) {
		s_rtc.crash_left--;
		fire = true;
	}
	const unsigned left = s_rtc.crash_left;
	portEXIT_CRITICAL(&s_lock);
	if (fire) {
		ESP_LOGE(TAG, "test crash: %s after %u s, %u more armed", rp_parts_name(part), (unsigned)part_up_s, left);
		esp_system_abort(part == RP_PART_IMU ? "test crash imu" : "test crash gnss");
	}
}

static void panic_cb(void *arg)
{
	esp_system_abort("test panic");
}

static esp_err_t send(httpd_req_t *req, const char *status, const char *text)
{
	httpd_resp_set_status(req, status);
	httpd_resp_set_type(req, "text/plain");
	return httpd_resp_sendstr(req, text);
}

static esp_err_t test_handler(httpd_req_t *req)
{
	char q[128] = "";
	char action[16] = "";
	char arg[16] = "";
	httpd_req_get_url_query_str(req, q, sizeof q);
	httpd_query_key_value(q, "action", action, sizeof action);
	char out[160];

	if (!strcmp(action, "state")) {
		portENTER_CRITICAL(&s_lock);
		rtc_valid();
		const th_rtc_t r = s_rtc;
		portEXIT_CRITICAL(&s_lock);
		snprintf(out, sizeof out, "crash_part=%s crash_left=%u crash_after_s=%u hang=%s\n",
			 rp_parts_name(r.crash_part), r.crash_left, r.crash_after_s,
			 s_hang >= 0 ? TASK_NAMES[s_hang] : "none");
		return send(req, "200 OK", out);
	}
	if (!strcmp(action, "clear")) {
		portENTER_CRITICAL(&s_lock);
		memset(&s_rtc, 0, sizeof s_rtc);
		s_rtc.magic = TH_MAGIC;
		portEXIT_CRITICAL(&s_lock);
		s_hang = -1;
		s_armed_here = false;
		ESP_LOGW(TAG, "hooks cleared");
		return send(req, "200 OK", "cleared\n");
	}
	if (!strcmp(action, "panic")) {
		if (!s_panic_timer) {
			const esp_timer_create_args_t t = { .callback = panic_cb, .name = "test_panic" };
			esp_timer_create(&t, &s_panic_timer);
		}
		ESP_LOGE(TAG, "test panic in %d ms", TH_PANIC_DELAY_US / 1000);
		esp_timer_start_once(s_panic_timer, TH_PANIC_DELAY_US);
		return send(req, "200 OK", "panic armed\n");
	}
	if (!strcmp(action, "hang")) {
		httpd_query_key_value(q, "task", arg, sizeof arg);
		for (int i = 0; i < TH_TASKS; i++) {
			if (!strcmp(arg, TASK_NAMES[i])) {
				s_hang = i;
				ESP_LOGE(TAG, "test hang armed: %s", arg);
				return send(req, "200 OK", "hang armed\n");
			}
		}
		return send(req, "400 Bad Request", "task: gnss_uart, fusion or supervisor\n");
	}
	if (!strcmp(action, "crash")) {
		char count[8] = "";
		char after[8] = "";
		httpd_query_key_value(q, "part", arg, sizeof arg);
		httpd_query_key_value(q, "count", count, sizeof count);
		httpd_query_key_value(q, "after", after, sizeof after);
		const uint8_t part = !strcmp(arg, "imu") ? RP_PART_IMU : !strcmp(arg, "gnss") ? RP_PART_GNSS : 0;
		const int n = atoi(count);
		const int s = atoi(after);
		if (!part || n < 1 || n > 20 || s < 0 || s > 3600) {
			return send(req, "400 Bad Request", "part=imu|gnss count=1..20 after=0..3600\n");
		}
		portENTER_CRITICAL(&s_lock);
		s_rtc.magic = TH_MAGIC;
		s_rtc.crash_part = part;
		s_rtc.crash_left = (uint8_t)n;
		s_rtc.crash_after_s = (uint16_t)s;
		portEXIT_CRITICAL(&s_lock);
		s_armed_here = true;
		ESP_LOGE(TAG, "test crash armed: %s, the next %d boots, %d s after it starts", arg, n, s);
		return send(req, "200 OK", "crash armed\n");
	}
	if (!strcmp(action, "mount")) {
		const esp_err_t err = s_mount ? s_mount() : ESP_ERR_NOT_SUPPORTED;
		if (err != ESP_OK) {
			snprintf(out, sizeof out, "mount not injected: %s\n", esp_err_to_name(err));
			return send(req, "409 Conflict", out);
		}
		ESP_LOGW(TAG, "test mount injected");
		return send(req, "200 OK", "mount injected; offered as imu.mount after 120 s in use\n");
	}
	return send(req, "400 Bad Request", "action: state, clear, panic, hang, crash, mount\n");
}

static const httpd_uri_t s_uri = {
	.uri = "/test",
	.method = HTTP_POST,
	.handler = test_handler,
};

esp_err_t test_hooks_register_http_handlers(httpd_handle_t server)
{
	ESP_LOGW(TAG, "bench test hooks are on: POST /test (test build)");
	return httpd_register_uri_handler(server, &s_uri);
}

#endif /* CONFIG_POWER_TEST_HOOKS */
