/* /keep: see keep.h. */
#include "keep.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_attr.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include "blackbox.h"

#define BUSY_WAIT_MS 500   /* a POST or GET waits this long for another one, then 409 */
#define OFFER_WAIT_MS 1000 /* an owner's offer waits this long (the holders take microseconds) */
#define WHY_MAX 96

static const char *TAG = "keep";

/* Pending replace items, revisions and wants, sealed and bound to the boot token. Never in flash. */
static RTC_NOINIT_ATTR keep_state_t s_state;
static SemaphoreHandle_t s_mutex; /* guards s_state and the owners' restores */
static bool s_fresh;              /* s_state started empty at this boot (power-on) */
static bool (*s_restore[KEEP_REPLACE_KINDS])(const uint8_t *data, size_t len);

void keep_boot(void)
{
	s_mutex = xSemaphoreCreateMutex();
	configASSERT(s_mutex);
	s_fresh = !kc_open(&s_state, blackbox_boot_token());
	uint32_t events, dropped;
	blackbox_events_counts(&events, &dropped);
	ESP_LOGI(TAG, "state %s; %u item(s) for the tablet, want mask 0x%lx",
		 s_fresh ? "new (power-on)" : "kept in RTC memory", kc_pending(&s_state, events),
		 (unsigned long)s_state.want);
}

void keep_register(keep_kind_t kind, bool (*restore)(const uint8_t *data, size_t len))
{
	if ((unsigned)kind >= KEEP_REPLACE_KINDS || !s_mutex) {
		return;
	}
	xSemaphoreTake(s_mutex, portMAX_DELAY);
	s_restore[kind] = restore;
	if (s_fresh) {
		kc_want(&s_state, kind);
	}
	xSemaphoreGive(s_mutex);
	if (s_fresh) {
		ESP_LOGI(TAG, "%s: no value since power-on; asking the tablet for it", keep_kind_name(kind));
	}
}

void keep_unwant(keep_kind_t kind)
{
	if (!s_mutex) {
		return;
	}
	if (xSemaphoreTake(s_mutex, pdMS_TO_TICKS(OFFER_WAIT_MS)) != pdTRUE) {
		ESP_LOGW(TAG, "%s still wanted: /keep busy", keep_kind_name(kind));
		return;
	}
	const bool was = s_state.want & (1u << kind);
	kc_unwant(&s_state, kind);
	xSemaphoreGive(s_mutex);
	if (was) {
		ESP_LOGI(TAG, "%s no longer wanted: the tablet's copy is not restored", keep_kind_name(kind));
	}
}

void keep_offer(keep_kind_t kind, const uint8_t *data, size_t len)
{
	if (!s_mutex) {
		return;
	}
	if (xSemaphoreTake(s_mutex, pdMS_TO_TICKS(OFFER_WAIT_MS)) != pdTRUE) {
		ESP_LOGW(TAG, "%s not offered: /keep busy", keep_kind_name(kind));
		return;
	}
	const bool ok = kc_offer(&s_state, kind, data, len);
	const uint32_t rev = ok ? s_state.slot[kind].rev : 0;
	const bool wanted = ok && (s_state.want & (1u << kind));
	xSemaphoreGive(s_mutex);
	if (ok) {
		ESP_LOGI(TAG, "%s rev %lu%s offered to the tablet%s", keep_kind_name(kind), (unsigned long)rev,
			 data ? "" : " (forget)", wanted ? " once it closes the restore" : "");
	} else {
		ESP_LOGE(TAG, "%s: offer of %u bytes refused", keep_kind_name(kind), (unsigned)len);
	}
}

void keep_counts(unsigned *pending, bool *want, uint32_t *dropped)
{
	uint32_t events;
	blackbox_events_counts(&events, dropped);
	/* word reads of RTC memory: a torn read at worst shows an item one request early or late */
	const bool locked = s_mutex && xSemaphoreTake(s_mutex, pdMS_TO_TICKS(100)) == pdTRUE;
	*pending = kc_pending(&s_state, events);
	*want = s_state.want != 0;
	if (locked) {
		xSemaphoreGive(s_mutex);
	}
}

/* --- HTTP --- */

static esp_err_t reply(httpd_req_t *req, const char *status, const char *text)
{
	httpd_resp_set_status(req, status);
	httpd_resp_set_type(req, "text/plain");
	httpd_resp_set_hdr(req, "Cache-Control", "no-store");
	return httpd_resp_sendstr(req, text);
}

static bool identity(char mac[18])
{
	uint8_t m[6];
	if (esp_read_mac(m, ESP_MAC_WIFI_STA) != ESP_OK) {
		return false;
	}
	snprintf(mac, 18, "%02x:%02x:%02x:%02x:%02x:%02x", m[0], m[1], m[2], m[3], m[4], m[5]);
	return true;
}

typedef struct {
	keep_state_t st;
	bb_log_t log;
	char body[KEEP_BODY_MAX + 1];
} view_t;

/* The GET body from a state copy taken under s_mutex. */
static esp_err_t send_view(httpd_req_t *req, view_t *v, const char *mac)
{
	blackbox_log_copy(&v->log);
	const size_t n = kc_format(v->body, sizeof v->body, &v->st, &v->log, mac, blackbox_now_s());
	return n ? reply(req, "200 OK", v->body) : httpd_resp_send_500(req);
}

static esp_err_t keep_get(httpd_req_t *req)
{
	char mac[18];
	view_t *v = malloc(sizeof *v);
	if (!v || !identity(mac)) {
		free(v);
		return httpd_resp_send_500(req);
	}
	if (xSemaphoreTake(s_mutex, pdMS_TO_TICKS(BUSY_WAIT_MS)) != pdTRUE) {
		free(v);
		return reply(req, "409 Conflict", "busy; retry\n");
	}
	v->st = s_state;
	xSemaphoreGive(s_mutex);
	const esp_err_t err = send_view(req, v, mac);
	free(v);
	return err;
}

static bool restore(keep_kind_t kind, const uint8_t *data, size_t len, void *ctx)
{
	(void)ctx;
	return (unsigned)kind < KEEP_REPLACE_KINDS && s_restore[kind] && s_restore[kind](data, len);
}

static void events_ack(uint32_t seq, void *ctx)
{
	(void)ctx;
	blackbox_events_ack(seq);
}

static esp_err_t keep_post(httpd_req_t *req)
{
	if (req->content_len > KEEP_BODY_MAX) {
		httpd_resp_set_hdr(req, "Connection", "close"); /* the unread body is not the next request */
		return reply(req, "400 Bad Request", "body longer than 4096 bytes; nothing applied\n");
	}
	char mac[18];
	char *body = malloc(req->content_len + 1);
	keep_req_t *q = malloc(sizeof *q);
	view_t *v = malloc(sizeof *v);
	esp_err_t err;
	if (!body || !q || !v || !identity(mac)) {
		err = httpd_resp_send_500(req);
		goto out;
	}
	size_t n = 0;
	while (n < req->content_len) {
		const int got = httpd_req_recv(req, body + n, req->content_len - n);
		if (got <= 0) {
			httpd_resp_set_hdr(req, "Connection", "close");
			err = reply(req, "408 Request Timeout", "incomplete body; nothing applied\n");
			goto out;
		}
		n += (size_t)got;
	}
	char why[WHY_MAX];
	const int code = kc_parse(body, n, mac, blackbox_boot_token(), q, why, sizeof why);
	if (code != 200) {
		ESP_LOGW(TAG, "POST refused (%d): %s", code, why);
		err = reply(req, code == 412 ? "412 Precondition Failed" : "400 Bad Request", why);
		goto out;
	}
	if (xSemaphoreTake(s_mutex, pdMS_TO_TICKS(BUSY_WAIT_MS)) != pdTRUE) {
		err = reply(req, "409 Conflict", "busy; retry; nothing applied\n");
		goto out;
	}
	const keep_ops_t ops = { .restore = restore, .events_ack = events_ack };
	const unsigned taken = kc_apply(&s_state, q, &ops);
	v->st = s_state;
	xSemaphoreGive(s_mutex);
	ESP_LOGI(TAG, "POST: %u ack, %u put (%u taken)%s; want mask now 0x%lx", q->n_ack, q->n_put, taken,
		 q->done ? ", done=restore" : "", (unsigned long)v->st.want);
	err = send_view(req, v, mac);
out:
	free(body);
	free(q);
	free(v);
	return err;
}

esp_err_t keep_register_http_handlers(httpd_handle_t server)
{
	const httpd_uri_t get = { .uri = KEEP_ROUTE, .method = HTTP_GET, .handler = keep_get };
	const httpd_uri_t post = { .uri = KEEP_ROUTE, .method = HTTP_POST, .handler = keep_post };
	esp_err_t err = httpd_register_uri_handler(server, &get);
	return err == ESP_OK ? httpd_register_uri_handler(server, &post) : err;
}
